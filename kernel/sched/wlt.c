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
 * Each task also keeps its own run time over the same windows, scaled to the
 * capacity it ran at. When a task wakes up, the CPU it lands on is clocked for
 * at least the demand that task showed in its last windows, for up to two
 * windows. A RenderThread or UI thread that needed 6 ms of an 8 ms window gets
 * that clock when it wakes, instead of ramping up again from idle while the
 * frame deadline runs out.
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

static unsigned int predict = 1;
module_param(predict, uint, 0644);
MODULE_PARM_DESC(predict, "Clock a waking task's CPU for the task's recent demand (1, default) or not (0)");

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
	u64 task_in;	/* when the running task was switched in */
	unsigned long pred;	/* demand of the tasks that woke here, capacity units */
	u64 pred_until;	/* sched_clock() until which pred holds */
};

/*
 * A task's run time in windows, as run time x capacity / 1024 so it compares
 * across clusters. Kept in the vendor data WALT would use; WALT is not built.
 */
struct wlt_task {
	u64 win_start;
	u64 cur;
	u64 prev;
};

#define WLT_TASK_SLOT	60

static inline struct wlt_task *wlt_task(struct task_struct *p)
{
	BUILD_BUG_ON((WLT_TASK_SLOT + 3) * sizeof(u64) > sizeof(p->android_vendor_data1));
	return (struct wlt_task *)&p->android_vendor_data1[WLT_TASK_SLOT];
}

void wlt_task_fork(struct task_struct *p)
{
	memset(wlt_task(p), 0, sizeof(struct wlt_task));
}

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

static inline bool wlt_counted(struct task_struct *p)
{
	if (is_idle_task(p))
		return false;
	return READ_ONCE(rt_window) || (!rt_prio(p->prio) && !dl_prio(p->prio));
}

/* Run time and capacity scaled, as wlt_scale() times the CPU's capacity */
static inline u64 wlt_task_scale(int cpu, u64 delta)
{
	return (wlt_scale(cpu, delta) * arch_scale_cpu_capacity(cpu)) >> SCHED_CAPACITY_SHIFT;
}

/* Add the run from @start to @now on @cpu to @p's windows */
static void wlt_task_account(struct task_struct *p, int cpu, u64 start, u64 now, u64 win)
{
	struct wlt_task *t = wlt_task(p);
	u64 ws = wlt_align(now, win);

	if (t->win_start != ws) {
		t->prev = t->win_start + win == ws ? t->cur : 0;
		t->cur = 0;
		t->win_start = ws;
		if (start < ws) {
			t->prev += wlt_task_scale(cpu, ws - max(start, ws - win));
			start = ws;
		}
	}
	t->cur += wlt_task_scale(cpu, now - max(start, ws));
}

/* @p's demand in capacity units: the busier of its last and current window */
static unsigned long wlt_task_demand(struct task_struct *p, u64 now, u64 win)
{
	struct wlt_task *t = wlt_task(p);
	u64 ws = wlt_align(now, win), d;

	if (t->win_start == ws)
		d = max(t->prev, t->cur);
	else if (t->win_start + win == ws)
		d = t->cur;
	else
		return 0;

	return min_t(u64, div64_u64(d, win), SCHED_CAPACITY_SCALE);
}

/* Called with @cpu's runqueue locked, before @p is enqueued there */
void wlt_task_wakeup(struct task_struct *p, int cpu)
{
	struct wlt_cpu *w = per_cpu_ptr(&wlt_cpu, cpu);
	u64 now, win;
	unsigned long d;

	if (!READ_ONCE(predict) || !wlt_counted(p))
		return;

	now = sched_clock();
	win = wlt_window_ns();
	d = wlt_task_demand(p, now, win);
	if (!d)
		return;

	if (now >= w->pred_until)
		w->pred = 0;
	WRITE_ONCE(w->pred, max(w->pred, d));
	WRITE_ONCE(w->pred_until, wlt_align(now, win) + 2 * win);
}

static void wlt_sched_switch(void *unused, bool preempt, struct task_struct *prev,
			     struct task_struct *next, unsigned int prev_state)
{
	int cpu = smp_processor_id();
	struct wlt_cpu *w = per_cpu_ptr(&wlt_cpu, cpu);
	u64 now = sched_clock(), win = wlt_window_ns();

	if (w->task_in && now > w->task_in && wlt_counted(prev))
		wlt_task_account(prev, cpu, w->task_in, now, win);
	w->task_in = now;

	wlt_account(w, cpu, now, win);
	WRITE_ONCE(w->busy_since, wlt_counted(next) ? now : 0);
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
		if (now < READ_ONCE(per_cpu(wlt_cpu, cpu).pred_until))
			act = max(act, min(READ_ONCE(per_cpu(wlt_cpu, cpu).pred), cpu_cap));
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

