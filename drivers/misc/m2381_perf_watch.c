// SPDX-License-Identifier: GPL-2.0
/*
 * m2381_perf_watch.c - Event-driven LMH / SmartFreq / Thermal dmesg monitor
 *
 * Optional loadable kernel module for Meizu 20 (SM8550, ACK 6.18).
 * Zero overhead when unloaded; attaches to kernel tracepoints on insmod
 * and logs state transitions to dmesg.
 */

#include <linux/arch_topology.h>
#include <linux/atomic.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/percpu.h>
#include <linux/ratelimit.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/tracepoint.h>
#include <linux/workqueue.h>

#define WATCH_TAG "m2381_watch"
#define NUM_CLUSTERS 3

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
MODULE_PARM_DESC(log_temp, "Log CPU/battery thermal + live LMH freq snapshot");

static int temp_thresh_mc = 80000;
module_param(temp_thresh_mc, int, 0644);
MODULE_PARM_DESC(temp_thresh_mc, "Minimum max-CPU temp (mC) to log thermal snapshot");

static unsigned int temp_interval_ms = 1000;
module_param(temp_interval_ms, uint, 0644);
MODULE_PARM_DESC(temp_interval_ms, "Minimum interval (ms) between thermal snapshots");

/* Tracepoint handles discovered at init */
static struct tracepoint *tp_hw_pressure;
static struct tracepoint *tp_ipc_freq;
static struct tracepoint *tp_sched_freq_uncap;
static struct tracepoint *tp_thermal_temp;

/* Per-cluster LMH state (0: c0-2, 1: c3-6, 2: c7) */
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

/* Deferred work for sleeping thermal_zone_get_temp() & cpufreq_get() reads */
static struct work_struct temp_work;
static atomic64_t last_temp_sched_ns;
static atomic_t force_temp_log;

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

static void temp_work_fn(struct work_struct *work)
{
	int t0, t3, t5, t7, tb, tmax;
	unsigned int r0, r3, r7, hw3, hw7;
	bool forced;

	if (!READ_ONCE(log_temp))
		return;

	forced = atomic_xchg(&force_temp_log, 0) != 0;

	t0 = read_tz_temp_safe("cpu-0-0");
	t3 = read_tz_temp_safe("cpu-1-0");
	t5 = read_tz_temp_safe("cpu-1-4");
	t7 = read_tz_temp_safe("cpu-1-8");
	tb = read_tz_temp_safe("battery");

	tmax = max(max(t0, t3), max(t5, t7));
	if (!forced && tmax < READ_ONCE(temp_thresh_mc))
		return;

	r0 = read_req_mhz(0);
	r3 = read_req_mhz(3);
	r7 = read_req_mhz(7);
	/* cpufreq_get() invokes qcom_cpufreq_hw_get() -> live LMH register */
	hw3 = cpufreq_get(3) / 1000;
	hw7 = cpufreq_get(7) / 1000;

	pr_info(WATCH_TAG ": [THERM] temp(C)=c0:%d c3:%d c5:%d c7:%d batt:%d.%d | req=%u/%u/%u hw3=%u hw7=%u MHz\n",
		t0 / 1000, t3 / 1000, t5 / 1000, t7 / 1000,
		tb / 1000, abs(tb % 1000) / 100,
		r0, r3, r7, hw3, hw7);
}

static void maybe_schedule_temp_work(bool force)
{
	u64 now, prev, min_ns;

	if (!READ_ONCE(log_temp))
		return;

	now = ktime_get_ns();
	min_ns = (u64)READ_ONCE(temp_interval_ms) * NSEC_PER_MSEC;
	prev = atomic64_read(&last_temp_sched_ns);

	if (!force && (now - prev) < min_ns)
		return;

	if (force)
		atomic_set(&force_temp_log, 1);

	if (atomic64_cmpxchg(&last_temp_sched_ns, prev, now) == prev)
		schedule_work(&temp_work);
}

static void probe_hw_pressure(void *data, int cpu, unsigned long pressure)
{
	int cid;
	u64 now;
	unsigned int hw_mhz;

	if (!READ_ONCE(log_lmh))
		return;

	cid = cpu_to_cluster(cpu);
	now = ktime_get_ns();
	hw_mhz = hw_pressure_to_mhz(cpu, pressure);

	if (pressure > 0) {
		if (!lmh_active[cid]) {
			lmh_active[cid] = true;
			lmh_enter_ns[cid] = now;
			lmh_min_mhz[cid] = hw_mhz;
			lmh_last_press[cid] = pressure;
			pr_info(WATCH_TAG ": [LMH ENTER] c%d hw~%uMHz (press=%lu) req=%u/%u/%uMHz\n",
				cpu, hw_mhz, pressure,
				read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
			maybe_schedule_temp_work(true);
		} else if (pressure != lmh_last_press[cid]) {
			lmh_last_press[cid] = pressure;
			if (hw_mhz < lmh_min_mhz[cid])
				lmh_min_mhz[cid] = hw_mhz;
			pr_info_ratelimited(WATCH_TAG ": [LMH STEP]  c%d hw~%uMHz (press=%lu) req=%u/%u/%uMHz\n",
					    cpu, hw_mhz, pressure,
					    read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
		}
	} else if (lmh_active[cid]) {
		u64 dur_ms = (now - lmh_enter_ns[cid]) / NSEC_PER_MSEC;

		lmh_active[cid] = false;
		lmh_last_press[cid] = 0;
		pr_info(WATCH_TAG ": [LMH EXIT]  c%d dur=%llums min_hw~%uMHz req=%u/%u/%uMHz\n",
			cpu, dur_ms, lmh_min_mhz[cid],
			read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
	}
}

static void probe_ipc_freq(void *data, int id, int cpu, int index,
			   unsigned int freq, u64 time, u64 deactivate_ns,
			   int curr_cpu, unsigned long ipc_cnt)
{
	u64 elap_ms;

	if (!READ_ONCE(log_ipc) || id < 0 || id >= NUM_CLUSTERS)
		return;

	if (last_ipc_idx[id] == index && last_ipc_freq[id] == freq)
		return;

	last_ipc_idx[id] = index;
	last_ipc_freq[id] = freq;
	elap_ms = (deactivate_ns && time > deactivate_ns) ?
		  (time - deactivate_ns) / NSEC_PER_MSEC : 0;

	pr_info_ratelimited(WATCH_TAG ": [IPC] cl%d(c%d) idx=%d cap=%uMHz deact_elap=%llums ipc=%lu req=%u/%u/%uMHz\n",
			    id, cpu, index, freq / 1000, elap_ms, ipc_cnt,
			    read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
}

static void probe_sched_freq_uncap(void *data, int id, int nr_big,
				   u32 wakeup_ctr_sum, uint32_t reasons,
				   uint32_t cluster_active_reason,
				   unsigned long max_cap, int max_reason)
{
	if (!READ_ONCE(log_uncap) || id < 0 || id >= NUM_CLUSTERS)
		return;

	if (last_uncap_reasons[id] == reasons &&
	    last_uncap_active[id] == cluster_active_reason &&
	    last_uncap_max_rsn[id] == max_reason)
		return;

	last_uncap_reasons[id] = reasons;
	last_uncap_active[id] = cluster_active_reason;
	last_uncap_max_rsn[id] = max_reason;

	pr_info_ratelimited(WATCH_TAG ": [UNCAP] cl%d nr_big=%d rsn=0x%x act=0x%x max_cap=%lu max_rsn=%d req=%u/%u/%uMHz\n",
			    id, nr_big, reasons, cluster_active_reason,
			    max_cap, max_reason,
			    read_req_mhz(0), read_req_mhz(3), read_req_mhz(7));
}

static void probe_thermal_temp(void *data, struct thermal_zone_device *tz)
{
	const char *type;

	if (!READ_ONCE(log_temp) || !tz)
		return;

	type = thermal_zone_device_type(tz);
	if (!type)
		return;

	if (!strncmp(type, "cpu-", 4) || !strcmp(type, "battery"))
		maybe_schedule_temp_work(false);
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

static int __init m2381_perf_watch_init(void)
{
	int ret = 0, hooked = 0;

	INIT_WORK(&temp_work, temp_work_fn);
	atomic64_set(&last_temp_sched_ns, 0);
	atomic_set(&force_temp_log, 0);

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

	tracepoint_synchronize_unregister();
	cancel_work_sync(&temp_work);
	pr_info(WATCH_TAG ": unloaded\n");
}

module_init(m2381_perf_watch_init);
module_exit(m2381_perf_watch_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("m2381");
MODULE_DESCRIPTION("Event-driven LMH, SmartFreq, and Thermal dmesg monitor");
