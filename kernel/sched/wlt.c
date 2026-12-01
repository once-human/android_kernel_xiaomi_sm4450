// SPDX-License-Identifier: GPL-2.0
/*
 * Window based CPU load for schedutil (WALT-lite).
 *
 * PELT decays a CPU's utilization slowly after its work ends, so the clock
 * stays up for a while after every burst. This counts how long CFS tasks ran
 * on each CPU in fixed windows, scaled by the clock they ran at, and lets
 * schedutil pick the frequency from the busier of the last complete window and
 * the current one. The clock follows work up within the window it arrives in
 * and comes down one window after it ends. RT util, deadline bandwidth and
 * uclamp are applied the way schedutil applies them; rt_window=1 counts RT and
 * deadline run time in the windows instead, which on redwood raised the little
 * cores' idle clock (short periodic RT work peaks above its average), so it is
 * off by default. The headroom over the window load shrinks above a zone near
 * the top of each cluster, where the OPPs cost the most voltage for the least
 * extra work.
 *
 * While a finger is on the touchscreen, and for input_boost_ms after its last
 * event, each cluster's clock is held at least at a share of its top clock,
 * so a scroll or fling starts at a usable speed instead of ramping up from
 * idle over the first windows. On sky both the little cores (55%) and the A78
 * pair (50%) land near 1.1 GHz.
 *
 * Task placement is untouched; CASS and the kernel still use PELT for it.
 *
 * Tunables are in /sys/module/wlt/parameters; mode=0 hands the clock back to
 * PELT.
 */
#include <linux/arch_topology.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/sched/clock.h>
#include <linux/sched/cputime.h>
#include <linux/slab.h>
#include <linux/tracepoint.h>
#include <trace/events/sched.h>
#include <trace/hooks/sched.h>
#include "sched.h"

static unsigned int mode = 1;
module_param(mode, uint, 0644);
MODULE_PARM_DESC(mode, "Frequency signal: 0 PELT, 1 window load (default), 2 the higher of the two");

static unsigned int window_ms = 8;
module_param(window_ms, uint, 0644);
MODULE_PARM_DESC(window_ms, "Window length in ms (2-50)");

static unsigned int headroom_pct = 125;
module_param(headroom_pct, uint, 0644);
MODULE_PARM_DESC(headroom_pct, "Clock headroom over the window load on the little cores, in % (100-150)");

static unsigned int headroom_big_pct = 125;
module_param(headroom_big_pct, uint, 0644);
MODULE_PARM_DESC(headroom_big_pct, "Clock headroom on the big cores, in % (100-150)");

static unsigned int headroom_prime_pct = 125;
module_param(headroom_prime_pct, uint, 0644);
MODULE_PARM_DESC(headroom_prime_pct, "Clock headroom on the biggest cores, in % (100-150)");

static unsigned int rt_window;
module_param(rt_window, uint, 0644);
MODULE_PARM_DESC(rt_window, "Count RT and deadline run time in the window (1) instead of adding PELT RT util (0, default)");

static unsigned int zone_pct = 65;
module_param(zone_pct, uint, 0644);
MODULE_PARM_DESC(zone_pct, "Start of the top zone, in % of the CPU's capacity (0 = off, 50-100)");

static unsigned int zone_headroom_pct = 110;
module_param(zone_headroom_pct, uint, 0644);
MODULE_PARM_DESC(zone_headroom_pct, "Clock headroom inside the top zone, in % (100-150)");

static unsigned int input_boost_ms = 250;
module_param(input_boost_ms, uint, 0644);
MODULE_PARM_DESC(input_boost_ms, "Hold the touch boost this long after the last touch event, in ms (0 = off, max 1000)");

static unsigned int input_boost_pct = 55;
module_param(input_boost_pct, uint, 0644);
MODULE_PARM_DESC(input_boost_pct, "Touch boost floor on the little cores, in % of their top clock (0-100)");

static unsigned int input_boost_big_pct = 50;
module_param(input_boost_big_pct, uint, 0644);
MODULE_PARM_DESC(input_boost_big_pct, "Touch boost floor on the big cores, in % of their top clock (0-100)");

static unsigned int input_boost_prime_pct = 50;
module_param(input_boost_prime_pct, uint, 0644);
MODULE_PARM_DESC(input_boost_prime_pct, "Touch boost floor on the biggest cores, in % of their top clock (0-100)");

/* sched_clock() until which the touch boost holds */
static u64 wlt_boost_until;

static void wlt_input_event(struct input_handle *handle, unsigned int type,
			    unsigned int code, int value)
{
	unsigned int ms = min(READ_ONCE(input_boost_ms), 1000U);

	if (ms)
		WRITE_ONCE(wlt_boost_until, sched_clock() + (u64)ms * NSEC_PER_MSEC);
}

static int wlt_input_connect(struct input_handler *handler,
			     struct input_dev *dev, const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "wlt";

	ret = input_register_handle(handle);
	if (ret)
		goto err_free;
	ret = input_open_device(handle);
	if (ret)
		goto err_unregister;
	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void wlt_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

/* Multi-touch screens only */
static const struct input_device_id wlt_input_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{ },
};

static struct input_handler wlt_input_handler = {
	.event		= wlt_input_event,
	.connect	= wlt_input_connect,
	.disconnect	= wlt_input_disconnect,
	.name		= "wlt",
	.id_table	= wlt_input_ids,
};

/* Touch boost floor for @cpu's cluster in capacity units, 0 when not boosted */
static unsigned long wlt_boost_floor(int cpu, u64 now)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);
	unsigned int pct;

	if (!READ_ONCE(input_boost_ms) || now >= READ_ONCE(wlt_boost_until))
		return 0;

	if (cap >= SCHED_CAPACITY_SCALE)
		pct = READ_ONCE(input_boost_prime_pct);
	else if (cap >= SCHED_CAPACITY_SCALE / 2)
		pct = READ_ONCE(input_boost_big_pct);
	else
		pct = READ_ONCE(input_boost_pct);

	return cap * min(pct, 100U) / 100;
}

/*
 * @act with headroom: the cluster's headroom up to the zone, then the smaller
 * zone headroom, held at the zone start where the two meet so the result never
 * goes down as @act goes up.
 */
static unsigned long wlt_apply_headroom(unsigned long act, unsigned long cap,
					unsigned int hr)
{
	unsigned int zp = READ_ONCE(zone_pct);
	unsigned long full = act * hr / 100, zone;
	unsigned int zhr;

	if (!zp)
		return full;
	zone = cap * clamp_t(unsigned int, zp, 50, 100) / 100;
	if (full <= zone)
		return full;
	zhr = clamp_t(unsigned int, READ_ONCE(zone_headroom_pct), 100, hr);
	return max(zone, act * zhr / 100);
}

/* The biggest cores have full capacity, the big ones at least half of it */
static unsigned int wlt_headroom(int cpu)
{
	unsigned long cap = arch_scale_cpu_capacity(cpu);
	unsigned int pct;

	if (cap >= SCHED_CAPACITY_SCALE)
		pct = READ_ONCE(headroom_prime_pct);
	else if (cap >= SCHED_CAPACITY_SCALE / 2)
		pct = READ_ONCE(headroom_big_pct);
	else
		pct = READ_ONCE(headroom_pct);

	return clamp_t(unsigned int, pct, 100, 150);
}

struct wlt_cpu {
	u64 win_start;	/* start of the current window */
	u64 busy_since;	/* a CFS task has run since then, 0 if none is running */
	u64 cur;	/* scaled CFS run time in the current window */
	u64 prev;	/* scaled CFS run time in the last complete window */
};

static DEFINE_PER_CPU(struct wlt_cpu, wlt_cpu);

static inline u64 wlt_window_ns(void)
{
	return (u64)clamp_t(unsigned int, READ_ONCE(window_ms), 2, 50) * NSEC_PER_MSEC;
}

static inline u64 wlt_align(u64 now, u64 win)
{
	u64 rem;

	div64_u64_rem(now, win, &rem);
	return now - rem;
}

/* Run time at the CPU's current clock, as run time at its highest clock */
static inline u64 wlt_scale(int cpu, u64 delta)
{
	return (delta * per_cpu(arch_freq_scale, cpu)) >> SCHED_CAPACITY_SHIFT;
}

/* Bring this CPU's windows up to @now; runs in the context switch */
static void wlt_account(struct wlt_cpu *w, int cpu, u64 now, u64 win)
{
	u64 end;

	if (!w->win_start || now < w->win_start) {
		w->win_start = wlt_align(now, win);
		w->cur = w->prev = 0;
		if (w->busy_since)
			w->busy_since = w->win_start;
	}

	end = w->win_start + win;
	if (now >= end) {
		if (w->busy_since)
			w->cur += wlt_scale(cpu, end - max(w->busy_since, w->win_start));
		if (now - end >= win) {
			/* Whole windows passed without a switch: all busy or all idle */
			w->prev = w->busy_since ? wlt_scale(cpu, win) : 0;
			end = wlt_align(now, win);
		} else {
			w->prev = w->cur;
		}
		w->cur = 0;
		w->win_start = end;
		if (w->busy_since)
			w->busy_since = end;
	}

	if (w->busy_since) {
		w->cur += wlt_scale(cpu, now - max(w->busy_since, w->win_start));
		w->busy_since = now;
	}
}

static void wlt_sched_switch(void *unused, bool preempt, struct task_struct *prev,
			     struct task_struct *next, unsigned int prev_state)
{
	int cpu = smp_processor_id();
	struct wlt_cpu *w = per_cpu_ptr(&wlt_cpu, cpu);
	u64 now = sched_clock();
	bool busy = !is_idle_task(next);

	if (busy && !READ_ONCE(rt_window))
		busy = !rt_prio(next->prio) && !dl_prio(next->prio);

	wlt_account(w, cpu, now, wlt_window_ns());
	WRITE_ONCE(w->busy_since, busy ? now : 0);
}

/*
 * Scaled CFS run time of @cpu in its last complete window and in the current
 * one up to @now. Read from another CPU without the runqueue lock, so a value
 * can be a window old; that only shifts the clock by one window.
 */
static void wlt_read(int cpu, u64 now, u64 win, u64 *last, u64 *cur)
{
	struct wlt_cpu *w = per_cpu_ptr(&wlt_cpu, cpu);
	u64 start = READ_ONCE(w->win_start);
	u64 since = READ_ONCE(w->busy_since);
	u64 c = READ_ONCE(w->cur);
	u64 p = READ_ONCE(w->prev);
	u64 full = wlt_scale(cpu, win);

	*last = *cur = 0;
	if (!start || now < start)
		return;

	if (now - start >= 2 * win) {
		*last = *cur = since ? full : 0;
	} else if (now >= start + win) {
		*last = min(c + (since ? wlt_scale(cpu, start + win - max(since, start)) : 0), full);
		*cur = since ? min(wlt_scale(cpu, now - (start + win)), full) : 0;
	} else {
		*last = min(p, full);
		*cur = min(c + (since ? wlt_scale(cpu, now - max(since, start)) : 0), full);
	}
}

static void wlt_map_util_freq(void *unused, unsigned long util, unsigned long freq,
			      unsigned long cap, unsigned long *next_freq,
			      struct cpufreq_policy *policy, bool *need_freq_update)
{
	unsigned int m = READ_ONCE(mode);
	unsigned long perf = 0, hr;
	unsigned int rtw;
	u64 win, now, last, cur;
	int cpu;

	if (!m || !cap)
		return;
	rtw = READ_ONCE(rt_window);

	win = wlt_window_ns();
	now = sched_clock();
	hr = wlt_headroom(policy->cpu);

	for_each_cpu(cpu, policy->cpus) {
		struct rq *rq = cpu_rq(cpu);
		unsigned long cpu_cap = arch_scale_cpu_capacity(cpu);
		unsigned long act, lo, hi;

		wlt_read(cpu, now, win, &last, &cur);
		act = div64_u64(max(last, cur) * cpu_cap, win);
		if (!rtw)
			act += READ_ONCE(rq->avg_rt.util_avg);
		act = wlt_apply_headroom(act, cpu_cap, hr);

		/* As sugov_effective_cpu_perf(): uclamp and deadline bandwidth */
		lo = max(uclamp_rq_get(rq, UCLAMP_MIN), cpu_bw_dl(rq));
		hi = uclamp_rq_get(rq, UCLAMP_MAX);
		act = max(lo, min(act, hi));
		perf = max(perf, min(act, cpu_cap));
	}

	if (m == 2)
		perf = max(perf, util);
	perf = max(perf, wlt_boost_floor(policy->cpu, now));

	*next_freq = max_t(unsigned long, freq * perf / cap, policy->cpuinfo.min_freq);
}

static int __init wlt_init(void)
{
	int ret;

	ret = register_trace_sched_switch(wlt_sched_switch, NULL);
	if (ret)
		return ret;

	ret = register_trace_android_vh_map_util_freq(wlt_map_util_freq, NULL);
	if (ret) {
		unregister_trace_sched_switch(wlt_sched_switch, NULL);
		return ret;
	}

	/* The clock still follows the load without it */
	if (input_register_handler(&wlt_input_handler))
		pr_warn("wlt: no touch boost, input handler not registered\n");

	return 0;
}

late_initcall(wlt_init);

