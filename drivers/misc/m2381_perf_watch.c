// SPDX-License-Identifier: GPL-2.0
/*
 * m2381_perf_watch.c - Event-driven LMH / SmartFreq / Thermal / BCL monitor
 *
 * Optional loadable kernel module for Meizu 20 (SM8550, ACK 6.18).
 * Zero overhead when unloaded; attaches to kernel tracepoints on insmod
 * and logs state transitions + root-cause attribution to dmesg.
 */

#include <linux/arch_topology.h>
#include <linux/atomic.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/percpu.h>
#include <linux/power_supply.h>
#include <linux/suspend.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/tracepoint.h>
#include <linux/workqueue.h>

#define WATCH_TAG "m2381_watch"
#define NUM_CLUSTERS 3
#define NUM_CPUS 8
#define NUM_CPUSS 4

static bool log_lmh = true;
module_param(log_lmh, bool, 0644);
MODULE_PARM_DESC(log_lmh, "Log LMH hw_pressure enter/step/exit events");

static bool log_ipc = true;
module_param(log_ipc, bool, 0644);
MODULE_PARM_DESC(log_ipc, "Log SmartFreq ipc_freq state transitions");

static bool log_uncap = true;
module_param(log_uncap, bool, 0644);
MODULE_PARM_DESC(log_uncap, "Log SmartFreq sched_freq_uncap state transitions");

static bool log_temp = true;
module_param(log_temp, bool, 0644);
MODULE_PARM_DESC(log_temp, "Log 8-core thermal + BCL + live LMH freq snapshots");

static int temp_thresh_mc = 80000;
module_param(temp_thresh_mc, int, 0644);
MODULE_PARM_DESC(temp_thresh_mc, "Minimum max-CPU temp (mC) for periodic thermal log");

static int lmh_therm_mc = 88000;
module_param(lmh_therm_mc, int, 0644);
MODULE_PARM_DESC(lmh_therm_mc, "Cluster temp threshold (mC) to classify LMH as THERM vs CUR/DROOP");

static int bcl_vbat_mv = 3400;
module_param(bcl_vbat_mv, int, 0644);
MODULE_PARM_DESC(bcl_vbat_mv, "Battery voltage threshold (mV) to flag BCL droop");

static unsigned int temp_interval_ms = 1000;
module_param(temp_interval_ms, uint, 0644);
MODULE_PARM_DESC(temp_interval_ms, "Minimum interval (ms) between periodic thermal snapshots");

/* Tracepoint handles discovered at init */
static struct tracepoint *tp_hw_pressure;
static struct tracepoint *tp_ipc_freq;
static struct tracepoint *tp_sched_freq_uncap;
static struct tracepoint *tp_thermal_temp;

/* Per-cluster LMH state (0: c0-2, 1: c3-6, 2: c7) */
static raw_spinlock_t lmh_lock[NUM_CLUSTERS];
static bool lmh_active[NUM_CLUSTERS];
static u64 lmh_enter_ns[NUM_CLUSTERS];
static unsigned long lmh_last_press[NUM_CLUSTERS];
static unsigned int lmh_min_mhz[NUM_CLUSTERS];

/* Per-cluster SmartFreq dedup state */
static int last_ipc_idx[NUM_CLUSTERS] = { -1, -1, -1 };
static unsigned int last_ipc_freq[NUM_CLUSTERS];
static u32 last_uncap_reasons[NUM_CLUSTERS];
static u32 last_uncap_active[NUM_CLUSTERS];
static int last_uncap_max_rsn[NUM_CLUSTERS] = { -1, -1, -1 };

/* Previous BCL thermal zone readings to detect new trips */
static int prev_bcl[3] = { -1, -1, -1 };

/* Deferred work for sleeping thermal / power_supply / cpufreq_get reads */
static struct work_struct diag_work;
static atomic64_t last_periodic_ns;
static atomic_t pending_lmh_mask; /* bitmask of CPUs that entered LMH */
static atomic_t watch_suspended;
static struct notifier_block watch_pm_nb;

/*
 * Lockless, NMI/rq-lock safe ratelimiter for scheduler hot-path tracepoints.
 * Avoids ___ratelimit() which internally invokes printk() and can deadlock
 * when called under rq->__lock + IRQs disabled.
 */
struct watch_rl {
	atomic64_t last_ns;
	atomic_t suppressed;
};

static struct watch_rl rl_ipc = { ATOMIC64_INIT(0), ATOMIC_INIT(0) };
static struct watch_rl rl_uncap = { ATOMIC64_INIT(0), ATOMIC_INIT(0) };
static struct watch_rl rl_lmh_step = { ATOMIC64_INIT(0), ATOMIC_INIT(0) };

static bool watch_rl_allow(struct watch_rl *rl, u64 min_interval_ns, int *sup_out)
{
	u64 now = ktime_get_mono_fast_ns();
	u64 prev = atomic64_read(&rl->last_ns);

	if (prev && now >= prev && (now - prev) < min_interval_ns) {
		atomic_inc(&rl->suppressed);
		return false;
	}
	if (atomic64_cmpxchg(&rl->last_ns, prev, now) != prev) {
		atomic_inc(&rl->suppressed);
		return false;
	}
	*sup_out = atomic_xchg(&rl->suppressed, 0);
	return true;
}

static int cpu_to_cluster(int cpu)
{
	if (cpu <= 2)
		return 0;
	if (cpu <= 6)
		return 1;
	return 2;
}

static unsigned int read_req_mhz(int cpu)
{
	struct cpufreq_policy *pol = cpufreq_cpu_get_raw(cpu);

	return pol ? READ_ONCE(pol->cur) / 1000 : 0;
}

static unsigned int read_sw_max_mhz(int cpu)
{
	struct cpufreq_policy *pol = cpufreq_cpu_get_raw(cpu);

	return pol ? READ_ONCE(pol->max) / 1000 : 0;
}

static bool is_sw_capped(int cpu)
{
	struct cpufreq_policy *pol = cpufreq_cpu_get_raw(cpu);

	if (!pol)
		return false;
	return READ_ONCE(pol->max) < pol->cpuinfo.max_freq;
}

static unsigned int hw_pressure_to_mhz(int cpu, unsigned long pressure)
{
	struct cpufreq_policy *pol = cpufreq_cpu_get_raw(cpu);
	unsigned long max_cap = arch_scale_cpu_capacity(cpu);
	unsigned int max_khz;

	if (!pol || !max_cap)
		return 0;

	max_khz = pol->cpuinfo.max_freq;
	if (pressure >= max_cap)
		return 0;

	return (unsigned int)(((u64)max_khz * (max_cap - pressure)) / max_cap) / 1000;
}

static int read_tz_temp_safe(const char *name)
{
	struct thermal_zone_device *tz;
	int temp = 0;

	tz = thermal_zone_get_zone_by_name(name);
	if (IS_ERR(tz))
		return -1;
	if (thermal_zone_get_temp(tz, &temp))
		return -1;
	return temp;
}

static int read_bcl_level(int lvl)
{
	static const char * const primary[3] = {
		"pm8550b-bcl-lvl0", "pm8550b-bcl-lvl1", "pm8550b-bcl-lvl2"
	};
	static const char * const fallback[3] = {
		"bcl-lvl0", "bcl-lvl1", "bcl-lvl2"
	};
	int val;

	val = read_tz_temp_safe(primary[lvl]);
	if (val >= 0)
		return val;
	return read_tz_temp_safe(fallback[lvl]);
}

static void read_battery_vi(int *vbat_mv_out, int *ibat_ma_out)
{
	struct power_supply *psy;
	union power_supply_propval val;

	*vbat_mv_out = -1;
	*ibat_ma_out = 0;

	psy = power_supply_get_by_name("battery");
	if (!psy)
		return;

	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		*vbat_mv_out = val.intval / 1000;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val))
		*ibat_ma_out = val.intval / 1000;

	power_supply_put(psy);
}

static void diag_work_fn(struct work_struct *work)
{
	static const char * const cpuss_names[NUM_CPUSS] = {
		"cpuss-0", "cpuss-1", "cpuss-2", "cpuss-3"
	};
	int t[NUM_CPUS], cpuss[NUM_CPUSS];
	int t7a, t7b, t7c, tb, aoss0, ddr;
	int hot_cpu = 0, hot_temp = -1;
	int cl_hot_cpu = -1, cl_hot_temp = -1;
	int cpu_sum = 0, cpu_cnt = 0;
	int cpuss_sum = 0, cpuss_cnt = 0;
	int cpuss_avg = -1000, cpu_avg = -1000, trim7_avg = -1000;
	int tvirt = -1000, tvirt_t7 = -1000;
	int lmh_cpu, i, cid;
	int vbat_mv, ibat_ma;
	int bcl[3], bcl_delta = 0;
	unsigned int r0, r3, r7, cap0, cap3, cap7, hw3, hw7;
	const char *cause = "PERIODIC";
	bool sw_cap = false;

	if (atomic_read(&watch_suspended))
		return;

	{
		unsigned int lmh_mask = atomic_xchg(&pending_lmh_mask, 0);

		lmh_cpu = lmh_mask ? __fls(lmh_mask) : -1;
	}
	if (lmh_cpu < 0 && !READ_ONCE(log_temp))
		return;

	/* Exact SM8550 (Kalama) per-core TSENS zones */
	t[0] = read_tz_temp_safe("cpu-0-0");
	t[1] = read_tz_temp_safe("cpu-0-1");
	t[2] = read_tz_temp_safe("cpu-0-2");
	t[3] = read_tz_temp_safe("cpu-1-0");
	t[4] = read_tz_temp_safe("cpu-1-2");
	t[5] = read_tz_temp_safe("cpu-1-4");
	t[6] = read_tz_temp_safe("cpu-1-6");
	t7a = read_tz_temp_safe("cpu-1-8");
	t7b = read_tz_temp_safe("cpu-1-9");
	t7c = read_tz_temp_safe("cpu-1-10");
	t[7] = max(t7a, max(t7b, t7c));
	tb = read_tz_temp_safe("battery");

	for (i = 0; i < NUM_CPUS; i++) {
		if (t[i] >= 0) {
			cpu_sum += t[i];
			cpu_cnt++;
		}
		if (t[i] > hot_temp) {
			hot_temp = t[i];
			hot_cpu = i;
		}
	}

	if (lmh_cpu < 0 && hot_temp < READ_ONCE(temp_thresh_mc))
		return;

	/* Substrate / package reference TSENS zones for T_virt calibration */
	for (i = 0; i < NUM_CPUSS; i++) {
		cpuss[i] = read_tz_temp_safe(cpuss_names[i]);
		if (cpuss[i] >= 0) {
			cpuss_sum += cpuss[i];
			cpuss_cnt++;
		} else {
			cpuss[i] = -1000;
		}
	}
	aoss0 = read_tz_temp_safe("aoss-0");
	if (aoss0 < 0)
		aoss0 = -1000;
	ddr = read_tz_temp_safe("ddr");
	if (ddr < 0)
		ddr = -1000;

	if (cpuss_cnt > 0)
		cpuss_avg = cpuss_sum / cpuss_cnt;
	if (cpu_cnt > 0)
		cpu_avg = cpu_sum / cpu_cnt;
	if (cpu_cnt > 1 && hot_temp >= 0)
		trim7_avg = (cpu_sum - hot_temp) / (cpu_cnt - 1);
	if (cpuss_avg >= 0 && cpu_avg >= 0)
		tvirt = (cpuss_avg + cpu_avg) / 2;
	if (cpuss_avg >= 0 && trim7_avg >= 0)
		tvirt_t7 = (cpuss_avg + trim7_avg) / 2;

	read_battery_vi(&vbat_mv, &ibat_ma);

	for (i = 0; i < 3; i++) {
		bcl[i] = read_bcl_level(i);
		if (bcl[i] >= 0) {
			if (prev_bcl[i] >= 0 && bcl[i] > prev_bcl[i])
				bcl_delta += (bcl[i] - prev_bcl[i]);
			prev_bcl[i] = bcl[i];
		}
	}

	r0 = read_req_mhz(0);
	r3 = read_req_mhz(3);
	r7 = read_req_mhz(7);
	cap0 = read_sw_max_mhz(0);
	cap3 = read_sw_max_mhz(3);
	cap7 = read_sw_max_mhz(7);

	/* cpufreq_get() invokes qcom_cpufreq_hw_get() -> live LMH register */
	hw3 = cpufreq_get(3) / 1000;
	hw7 = cpufreq_get(7) / 1000;

	if (lmh_cpu >= 0) {
		cid = cpu_to_cluster(lmh_cpu);
		if (cid == 1) {
			for (i = 3; i <= 6; i++) {
				if (t[i] > cl_hot_temp) {
					cl_hot_temp = t[i];
					cl_hot_cpu = i;
				}
			}
			sw_cap = is_sw_capped(3);
		} else if (cid == 2) {
			cl_hot_cpu = 7;
			cl_hot_temp = t[7];
			sw_cap = is_sw_capped(7);
		} else {
			cl_hot_cpu = hot_cpu;
			cl_hot_temp = hot_temp;
			sw_cap = is_sw_capped(0);
		}

		if (bcl_delta > 0 || (vbat_mv > 0 && vbat_mv < READ_ONCE(bcl_vbat_mv)))
			cause = sw_cap ? "BCL+SW_CAP" : "BCL";
		else if (cl_hot_temp >= READ_ONCE(lmh_therm_mc))
			cause = sw_cap ? "THERM+SW_CAP" : "THERM";
		else
			cause = sw_cap ? "CUR/DROOP+SW_CAP" : "CUR/DROOP";

		pr_info(WATCH_TAG ": [LMH DIAG] trig=c%d suspect=%s hot=c%d:%dC | req=%u/%u/%u sw_max=%u/%u/%u hw3=%u hw7=%uMHz | vbat=%dmV ibat=%dmA bcl=%d/%d/%d(+%d) | temp(C)=c0:%d c1:%d c2:%d c3:%d c4:%d c5:%d c6:%d c7:%d batt:%d.%d | cpuss(C)=%d/%d/%d/%d(avg:%d.%d) virt=%d.%d(t7:%d.%d) aoss0=%d ddr=%d\n",
			lmh_cpu, cause, cl_hot_cpu, cl_hot_temp / 1000,
			r0, r3, r7, cap0, cap3, cap7, hw3, hw7,
			vbat_mv, ibat_ma, bcl[0], bcl[1], bcl[2], bcl_delta,
			t[0] / 1000, t[1] / 1000, t[2] / 1000, t[3] / 1000,
			t[4] / 1000, t[5] / 1000, t[6] / 1000, t[7] / 1000,
			tb / 1000, abs(tb % 1000) / 100,
			cpuss[0] / 1000, cpuss[1] / 1000, cpuss[2] / 1000, cpuss[3] / 1000,
			cpuss_avg / 1000, abs(cpuss_avg % 1000) / 100,
			tvirt / 1000, abs(tvirt % 1000) / 100,
			tvirt_t7 / 1000, abs(tvirt_t7 % 1000) / 100,
			aoss0 / 1000, ddr / 1000);
	} else {
		pr_info(WATCH_TAG ": [THERM] hot=c%d:%dC | req=%u/%u/%u sw_max=%u/%u/%u hw3=%u hw7=%uMHz | vbat=%dmV ibat=%dmA bcl=%d/%d/%d(+%d) | temp(C)=c0:%d c1:%d c2:%d c3:%d c4:%d c5:%d c6:%d c7:%d batt:%d.%d | cpuss(C)=%d/%d/%d/%d(avg:%d.%d) virt=%d.%d(t7:%d.%d) aoss0=%d ddr=%d\n",
			hot_cpu, hot_temp / 1000,
			r0, r3, r7, cap0, cap3, cap7, hw3, hw7,
			vbat_mv, ibat_ma, bcl[0], bcl[1], bcl[2], bcl_delta,
			t[0] / 1000, t[1] / 1000, t[2] / 1000, t[3] / 1000,
			t[4] / 1000, t[5] / 1000, t[6] / 1000, t[7] / 1000,
			tb / 1000, abs(tb % 1000) / 100,
			cpuss[0] / 1000, cpuss[1] / 1000, cpuss[2] / 1000, cpuss[3] / 1000,
			cpuss_avg / 1000, abs(cpuss_avg % 1000) / 100,
			tvirt / 1000, abs(tvirt % 1000) / 100,
			tvirt_t7 / 1000, abs(tvirt_t7 % 1000) / 100,
			aoss0 / 1000, ddr / 1000);
	}
}

static void schedule_lmh_diag(int cpu)
{
	if (!READ_ONCE(log_temp) || atomic_read(&watch_suspended))
		return;
	if (cpu >= 0 && cpu < NUM_CPUS)
		atomic_or(BIT(cpu), &pending_lmh_mask);
	schedule_work(&diag_work);
}

static void maybe_schedule_periodic_diag(void)
{
	u64 now, prev, min_ns;

	if (!READ_ONCE(log_temp) || atomic_read(&watch_suspended))
		return;

	now = ktime_get_ns();
	min_ns = (u64)READ_ONCE(temp_interval_ms) * NSEC_PER_MSEC;
	prev = atomic64_read(&last_periodic_ns);

	if ((now - prev) < min_ns)
		return;

	if (atomic64_cmpxchg(&last_periodic_ns, prev, now) == prev)
		schedule_work(&diag_work);
}

static void probe_hw_pressure(void *data, int cpu, unsigned long pressure)
{
	enum { LMH_NONE, LMH_ENTER, LMH_STEP, LMH_EXIT } ev = LMH_NONE;
	unsigned long flags;
	int cid, sup;
	u64 now, dur_ms = 0;
	unsigned int hw_mhz, min_hw = 0;

	if (!READ_ONCE(log_lmh) || atomic_read(&watch_suspended))
		return;

	cid = cpu_to_cluster(cpu);
	now = ktime_get_mono_fast_ns();
	hw_mhz = hw_pressure_to_mhz(cpu, pressure);

	raw_spin_lock_irqsave(&lmh_lock[cid], flags);
	if (pressure > 0) {
		if (!lmh_active[cid]) {
			lmh_active[cid] = true;
			lmh_enter_ns[cid] = now;
			lmh_min_mhz[cid] = hw_mhz;
			lmh_last_press[cid] = pressure;
			ev = LMH_ENTER;
		} else if (pressure != lmh_last_press[cid]) {
			lmh_last_press[cid] = pressure;
			if (hw_mhz < lmh_min_mhz[cid])
				lmh_min_mhz[cid] = hw_mhz;
			ev = LMH_STEP;
		}
	} else if (lmh_active[cid]) {
		u64 enter_ns = lmh_enter_ns[cid];

		dur_ms = (now > enter_ns) ? (now - enter_ns) / NSEC_PER_MSEC : 0;
		min_hw = lmh_min_mhz[cid];
		lmh_active[cid] = false;
		lmh_last_press[cid] = 0;
		ev = LMH_EXIT;
	}
	raw_spin_unlock_irqrestore(&lmh_lock[cid], flags);

	if (ev == LMH_ENTER) {
		printk_deferred(KERN_INFO WATCH_TAG ": [LMH ENTER] c%d hw~%uMHz (press=%lu) req=%u/%u/%uMHz sw_max=%u/%u/%uMHz\n",
				cpu, hw_mhz, pressure,
				read_req_mhz(0), read_req_mhz(3), read_req_mhz(7),
				read_sw_max_mhz(0), read_sw_max_mhz(3), read_sw_max_mhz(7));
		schedule_lmh_diag(cpu);
	} else if (ev == LMH_STEP) {
		if (watch_rl_allow(&rl_lmh_step, 500ULL * NSEC_PER_MSEC, &sup))
			printk_deferred(KERN_INFO WATCH_TAG ": [LMH STEP]  c%d hw~%uMHz (press=%lu) req=%u/%u/%uMHz (sup=%d)\n",
					cpu, hw_mhz, pressure,
					read_req_mhz(0), read_req_mhz(3), read_req_mhz(7), sup);
	} else if (ev == LMH_EXIT) {
		printk_deferred(KERN_INFO WATCH_TAG ": [LMH EXIT]  c%d dur=%llums%s min_hw~%uMHz req=%u/%u/%uMHz\n",
				cpu, dur_ms, (dur_ms < 20) ? "(short_droop)" : "",
				min_hw,
				read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
	}
}

static void probe_ipc_freq(void *data, int id, int cpu, int index,
			   unsigned int freq, u64 time, u64 deactivate_ns,
			   int curr_cpu, unsigned long ipc_cnt)
{
	u64 elap_ms;
	int sup;

	if (!READ_ONCE(log_ipc) || atomic_read(&watch_suspended) ||
	    id < 0 || id >= NUM_CLUSTERS)
		return;

	if (READ_ONCE(last_ipc_idx[id]) == index &&
	    READ_ONCE(last_ipc_freq[id]) == freq)
		return;

	WRITE_ONCE(last_ipc_idx[id], index);
	WRITE_ONCE(last_ipc_freq[id], freq);

	if (!watch_rl_allow(&rl_ipc, 500ULL * NSEC_PER_MSEC, &sup))
		return;

	elap_ms = (deactivate_ns && time > deactivate_ns) ?
		  (time - deactivate_ns) / NSEC_PER_MSEC : 0;

	/* Called under rq->__lock + wg_policy->update_lock + IRQs off: must use printk_deferred */
	printk_deferred(KERN_INFO WATCH_TAG ": [IPC] cl%d(c%d) idx=%d cap=%uMHz deact_elap=%llums ipc=%lu req=%u/%u/%uMHz (sup=%d)\n",
			id, cpu, index, freq / 1000, elap_ms, ipc_cnt,
			read_req_mhz(0), read_req_mhz(3), read_req_mhz(7), sup);
}

static void probe_sched_freq_uncap(void *data, int id, int nr_big,
				   u32 wakeup_ctr_sum, uint32_t reasons,
				   uint32_t cluster_active_reason,
				   unsigned long max_cap, int max_reason)
{
	int sup;

	if (!READ_ONCE(log_uncap) || atomic_read(&watch_suspended) ||
	    id < 0 || id >= NUM_CLUSTERS)
		return;

	if (READ_ONCE(last_uncap_reasons[id]) == reasons &&
	    READ_ONCE(last_uncap_active[id]) == cluster_active_reason &&
	    READ_ONCE(last_uncap_max_rsn[id]) == max_reason)
		return;

	WRITE_ONCE(last_uncap_reasons[id], reasons);
	WRITE_ONCE(last_uncap_active[id], cluster_active_reason);
	WRITE_ONCE(last_uncap_max_rsn[id], max_reason);

	if (!watch_rl_allow(&rl_uncap, 500ULL * NSEC_PER_MSEC, &sup))
		return;

	printk_deferred(KERN_INFO WATCH_TAG ": [UNCAP] cl%d nr_big=%d rsn=0x%x act=0x%x max_cap=%lu max_rsn=%d req=%u/%u/%uMHz (sup=%d)\n",
			id, nr_big, reasons, cluster_active_reason,
			max_cap, max_reason,
			read_req_mhz(0), read_req_mhz(3), read_req_mhz(7), sup);
}

static void probe_thermal_temp(void *data, struct thermal_zone_device *tz)
{
	const char *type;

	if (!READ_ONCE(log_temp) || !tz)
		return;

	type = thermal_zone_device_type(tz);
	if (!type)
		return;

	if (!strncmp(type, "cpu-", 4) || !strncmp(type, "cpuss-", 6) ||
	    !strcmp(type, "battery") || strstr(type, "bcl"))
		maybe_schedule_periodic_diag();
}

static void lookup_tracepoints(struct tracepoint *tp, void *priv)
{
	if (!strcmp(tp->name, "hw_pressure_update"))
		tp_hw_pressure = tp;
	else if (!strcmp(tp->name, "ipc_freq"))
		tp_ipc_freq = tp;
	else if (!strcmp(tp->name, "sched_freq_uncap"))
		tp_sched_freq_uncap = tp;
	else if (!strcmp(tp->name, "thermal_temperature"))
		tp_thermal_temp = tp;
}

static int watch_pm_notify(struct notifier_block *nb,
			   unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
		atomic_set(&watch_suspended, 1);
		cancel_work_sync(&diag_work);
		break;
	case PM_POST_SUSPEND:
		atomic_set(&watch_suspended, 0);
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static int __init m2381_perf_watch_init(void)
{
	int ret = 0, hooked = 0;

	{
		int i;

		for (i = 0; i < NUM_CLUSTERS; i++)
			raw_spin_lock_init(&lmh_lock[i]);
	}
	INIT_WORK(&diag_work, diag_work_fn);
	atomic64_set(&last_periodic_ns, 0);
	atomic_set(&pending_lmh_mask, 0);
	atomic_set(&watch_suspended, 0);

	for_each_kernel_tracepoint(lookup_tracepoints, NULL);

	if (tp_hw_pressure) {
		ret = tracepoint_probe_register(tp_hw_pressure,
						probe_hw_pressure, NULL);
		if (!ret)
			hooked++;
		else
			tp_hw_pressure = NULL;
	}
	if (tp_ipc_freq) {
		ret = tracepoint_probe_register(tp_ipc_freq,
						probe_ipc_freq, NULL);
		if (!ret)
			hooked++;
		else
			tp_ipc_freq = NULL;
	}
	if (tp_sched_freq_uncap) {
		ret = tracepoint_probe_register(tp_sched_freq_uncap,
						probe_sched_freq_uncap, NULL);
		if (!ret)
			hooked++;
		else
			tp_sched_freq_uncap = NULL;
	}
	if (tp_thermal_temp) {
		ret = tracepoint_probe_register(tp_thermal_temp,
						probe_thermal_temp, NULL);
		if (!ret)
			hooked++;
		else
			tp_thermal_temp = NULL;
	}

	if (!hooked) {
		pr_err(WATCH_TAG ": no target tracepoints found\n");
		return -ENODEV;
	}

	watch_pm_nb.notifier_call = watch_pm_notify;
	register_pm_notifier(&watch_pm_nb);

	pr_info(WATCH_TAG ": loaded (hooks: lmh=%d ipc=%d uncap=%d therm=%d)\n",
		!!tp_hw_pressure, !!tp_ipc_freq,
		!!tp_sched_freq_uncap, !!tp_thermal_temp);
	return 0;
}

static void __exit m2381_perf_watch_exit(void)
{
	if (tp_hw_pressure)
		tracepoint_probe_unregister(tp_hw_pressure,
					    probe_hw_pressure, NULL);
	if (tp_ipc_freq)
		tracepoint_probe_unregister(tp_ipc_freq,
					    probe_ipc_freq, NULL);
	if (tp_sched_freq_uncap)
		tracepoint_probe_unregister(tp_sched_freq_uncap,
					    probe_sched_freq_uncap, NULL);
	if (tp_thermal_temp)
		tracepoint_probe_unregister(tp_thermal_temp,
					    probe_thermal_temp, NULL);

	unregister_pm_notifier(&watch_pm_nb);
	atomic_set(&watch_suspended, 1);
	tracepoint_synchronize_unregister();
	cancel_work_sync(&diag_work);
	pr_info(WATCH_TAG ": unloaded\n");
}

module_init(m2381_perf_watch_init);
module_exit(m2381_perf_watch_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("m2381");
MODULE_DESCRIPTION("Event-driven LMH, SmartFreq, Thermal, and BCL dmesg monitor");
