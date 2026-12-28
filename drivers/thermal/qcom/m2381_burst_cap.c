// SPDX-License-Identifier: GPL-2.0-only
/*
 * m2381_burst_cap - Dual-channel proactive thermal cap for Meizu 20 (SM8550)
 *
 * Architecture:
 *  - Outer loop (hard fallback): 4-zone virtual substrate temperature (t7)
 *    modulated per-core overheat voting on APC1 (c3..c7) with strict 1:1
 *    lockstep over native {L0, L2, L4} OPP steps, plus independent t7-driven
 *    3-step hysteresis on little cluster (c0..c2).
 *  - Inner loop (temperature-gated disturbance feedforward): lockless, zero-IPI
 *    snapshots from WALT AMU IPC/util and DCVS DDR/LLCC bwmon to protect
 *    single-core bursts, pre-empt LMH on multi-core high-IPC / streaming
 *    workloads when t7 >= Z1, relax trip on low-IPC/low-BW stalls, and speed up
 *    recovery when load retreats.
 */

#define pr_fmt(fmt) "m2381_burst_cap: " fmt

#include <linux/arch_topology.h>
#include <linux/cpufreq.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/m2381_thermal_hint.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/sort.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/tick.h>

#define NUM_CLUSTERS		3
#define NUM_CPUS		8
#define NUM_CPUSS		4
#define NUM_ZONES		4
#define MAX_OPPS		32
#define HINT_STALE_NS		(50ULL * NSEC_PER_MSEC)
#define FALLBACK_BUSY_TH_PCT	60U
#define APC1_STEP_STRIDE	2

/* Cluster representative CPUs on SM8550: 0-2 little, 3-6 mid, 7 big */
static const int cluster_cpus[NUM_CLUSTERS] = { 0, 3, 7 };

static const char * const cpuss_tz_names[NUM_CPUSS] = {
	"cpuss-0", "cpuss-1", "cpuss-2", "cpuss-3"
};
static const char * const core_tz_names[NUM_CPUS - 1] = {
	"cpu-0-0", "cpu-0-1", "cpu-0-2",
	"cpu-1-0", "cpu-1-2", "cpu-1-4", "cpu-1-6"
};
static const char * const c7_tz_names[3] = {
	"cpu-1-8", "cpu-1-9", "cpu-1-10"
};

/* Lockless feedforward snapshot storage (written by walt.c & bwmon.c) */
struct m2381_cpu_thermal_hint m2381_cpu_hints[M2381_THINT_NR_CPUS];
struct m2381_bw_thermal_hint m2381_bw_hint;

enum ff_mode {
	FF_MODE_STALL = 0,
	FF_MODE_NORM,
	FF_MODE_COMP,
	FF_MODE_STREAM,
};

static const char * const ff_mode_names[] = {
	[FF_MODE_STALL]  = "stall",
	[FF_MODE_NORM]   = "norm",
	[FF_MODE_COMP]   = "comp",
	[FF_MODE_STREAM] = "stream",
};

/* ---------------- Sysfs module parameters ---------------- */

static bool enable = true;
static bool ff_enable = true;
static bool ff_observe_only;
static bool log_transitions = true;

module_param(ff_enable, bool, 0644);
MODULE_PARM_DESC(ff_enable, "Enable inner-loop feedforward modulation");
module_param(ff_observe_only, bool, 0644);
MODULE_PARM_DESC(ff_observe_only, "Compute/log feedforward metrics without altering cap decisions");
module_param(log_transitions, bool, 0644);
MODULE_PARM_DESC(log_transitions, "Log [STEP] telemetry to dmesg on cap level transitions");

static unsigned int fast_poll_ms = 4;
static unsigned int slow_poll_ms = 50;
module_param(fast_poll_ms, uint, 0644);
module_param(slow_poll_ms, uint, 0644);

/* Outer-loop 4-zone t7 table (Z0..Z3) */
static int z0_t7_mc = 70000;
static int z1_t7_mc = 75000;
static int z2_t7_mc = 79000;
static int z3_t7_mc = 82000;
module_param(z0_t7_mc, int, 0644);
module_param(z1_t7_mc, int, 0644);
module_param(z2_t7_mc, int, 0644);
module_param(z3_t7_mc, int, 0644);

static int z0_trip_mc = 91000;
static int z1_trip_mc = 91000;
static int z2_trip_mc = 91000;
static int z3_trip_mc = 90000;
module_param(z0_trip_mc, int, 0644);
module_param(z1_trip_mc, int, 0644);
module_param(z2_trip_mc, int, 0644);
module_param(z3_trip_mc, int, 0644);

static unsigned int z0_delay_ms = 32;
static unsigned int z1_delay_ms = 16;
static unsigned int z2_delay_ms = 12;
static unsigned int z3_delay_ms = 4;
module_param(z0_delay_ms, uint, 0644);
module_param(z1_delay_ms, uint, 0644);
module_param(z2_delay_ms, uint, 0644);
module_param(z3_delay_ms, uint, 0644);

static unsigned int z0_cooldown_ms = 60;
static unsigned int z1_cooldown_ms = 50;
static unsigned int z2_cooldown_ms = 40;
static unsigned int z3_cooldown_ms = 40;
module_param(z0_cooldown_ms, uint, 0644);
module_param(z1_cooldown_ms, uint, 0644);
module_param(z2_cooldown_ms, uint, 0644);
module_param(z3_cooldown_ms, uint, 0644);

static unsigned int z0_recover_ms = 100;
static unsigned int z1_recover_ms = 150;
static unsigned int z2_recover_ms = 200;
static unsigned int z3_recover_ms = 200;
module_param(z0_recover_ms, uint, 0644);
module_param(z1_recover_ms, uint, 0644);
module_param(z2_recover_ms, uint, 0644);
module_param(z3_recover_ms, uint, 0644);

static unsigned int z0_max_lvl = 2;
static unsigned int z1_max_lvl = 2;
static unsigned int z2_max_lvl = 4;
static unsigned int z3_max_lvl = 4;
module_param(z0_max_lvl, uint, 0644);
module_param(z1_max_lvl, uint, 0644);
module_param(z2_max_lvl, uint, 0644);
module_param(z3_max_lvl, uint, 0644);

static int c7_trip_offset_mc = 3000;
static int hyst_core_mc = 6000;
static int soft_decay_margin_mc = 2000;
module_param(c7_trip_offset_mc, int, 0644);
module_param(hyst_core_mc, int, 0644);
module_param(soft_decay_margin_mc, int, 0644);

/* Independent little cluster (policy0) 3-step hysteresis thresholds */
static int lit_l1_on_mc = 69000;
static int lit_l1_off_mc = 66000;
static int lit_l2_on_mc = 75000;
static int lit_l2_off_mc = 72000;
module_param(lit_l1_on_mc, int, 0644);
module_param(lit_l1_off_mc, int, 0644);
module_param(lit_l2_on_mc, int, 0644);
module_param(lit_l2_off_mc, int, 0644);

/* Inner-loop feedforward thresholds (scales: IPC*100, MB/s, relative util %) */
static unsigned int ipc_low_th = 90;
static unsigned int ipc_high_th = 180;
static unsigned int bw_high_mbps = 12000;
static unsigned int active_util_pct = 55;
static int low_heat_trip_relax_mc = 2000;
module_param(ipc_low_th, uint, 0644);
MODULE_PARM_DESC(ipc_low_th, "Low-IPC stall threshold (IPC * 100, e.g. 90 = 0.90 IPC)");
module_param(ipc_high_th, uint, 0644);
MODULE_PARM_DESC(ipc_high_th, "High-IPC compute threshold (IPC * 100, e.g. 180 = 1.80 IPC)");
module_param(bw_high_mbps, uint, 0644);
MODULE_PARM_DESC(bw_high_mbps, "High-bandwidth streaming threshold in MB/s");
module_param(active_util_pct, uint, 0644);
MODULE_PARM_DESC(active_util_pct, "Per-core relative capacity utilization % to count as active");
module_param(low_heat_trip_relax_mc, int, 0644);
MODULE_PARM_DESC(low_heat_trip_relax_mc, "Trip relaxation (mC) in Z1+ during low-IPC/low-BW stalls");

/* ---------------- Driver state ---------------- */

struct cluster_qos {
	int rep_cpu;
	struct freq_qos_request qos_req;
	bool qos_added;
	unsigned int opps_khz[MAX_OPPS]; /* descending: idx 0 = max freq */
	int num_opps;
	int cur_level;
	s32 cur_req_khz;
};

struct zone_cfg {
	int trip_mc;
	unsigned int delay_ms;
	unsigned int cooldown_ms;
	unsigned int recover_ms;
	int max_lvl;
};

struct burst_cap_state {
	struct mutex lock;
	bool ready;
	bool suspended;
	bool fast_mode;

	struct cluster_qos cl[NUM_CLUSTERS];
	struct thermal_zone_device *tz_core[NUM_CPUS - 1];
	struct thermal_zone_device *tz_c7[3];
	struct thermal_zone_device *tz_cpuss[NUM_CPUSS];

	struct kthread_worker *worker;
	struct kthread_work poll_work;
	struct hrtimer poll_timer;
	struct notifier_block pm_nb;

	/* Per-core outer-loop voting state (indices 3..7) */
	int vote[NUM_CPUS];
	u64 over_since_ns[NUM_CPUS];
	u64 cool_since_ns[NUM_CPUS];
	u64 last_step_up_ns[NUM_CPUS];

	/* Idle-time fallback tracking */
	u64 prev_idle_us[NUM_CPUS];
	u64 prev_wall_us[NUM_CPUS];

	/* Feedforward EMA & mode state */
	u32 ema_ipc;
	u32 ema_bw;
	bool ema_inited;
	enum ff_mode mode;

	/* Active cap levels */
	int level_apc1;		/* {0, 2, 4} applied strictly to mid + big */
	int level_little;	/* {0, 1, 2} applied to little */

	/* Telemetry snapshot */
	int last_zone;
	int last_t7_mc;
	int last_cpuss_mc;
	int last_core_mc[NUM_CPUS];
	unsigned int last_active_cnt;
	u32 last_ipc_avg;
	u32 last_ipc_max;
	u32 last_bw_mbps;
	u32 last_ddr_mbps;
	u32 last_llcc_mbps;
	u32 last_p_apc1;

	/* Hit counters */
	u64 apc1_hits[3];	/* idx 0=L0, 1=L2, 2=L4 */
	u64 lit_hits[3];	/* idx 0=L0, 1=L1, 2=L2 */
	u64 sensor_err_cnt;
};

static struct burst_cap_state bcap;

/* ---------------- Helpers ---------------- */

static int cmp_int_asc(const void *a, const void *b)
{
	int ia = *(const int *)a;
	int ib = *(const int *)b;

	return (ia > ib) - (ia < ib);
}

static int cmp_uint_desc(const void *a, const void *b)
{
	unsigned int ua = *(const unsigned int *)a;
	unsigned int ub = *(const unsigned int *)b;

	return (ub > ua) - (ub < ua);
}

static unsigned int cluster_level_khz(const struct cluster_qos *cl, int level)
{
	int idx;

	if (cl->num_opps <= 0)
		return 0;
	if (level <= 0)
		return cl->opps_khz[0];
	idx = min(level, cl->num_opps - 1);
	return cl->opps_khz[idx];
}

static int apc1_hit_idx(int level)
{
	if (level >= 4)
		return 2;
	if (level >= 2)
		return 1;
	return 0;
}

static void sync_scaling_cur_freq(struct cluster_qos *cl,
				  unsigned int target_khz,
				  unsigned int prev_cur_khz)
{
	struct cpufreq_policy *pol;
	unsigned int hw_khz, real_khz, cur_khz, min_khz, disp_khz;

	hw_khz = cpufreq_get(cl->rep_cpu);
	real_khz = (hw_khz > 0) ? min(hw_khz, target_khz) : target_khz;

	pol = cpufreq_cpu_get(cl->rep_cpu);
	if (!pol)
		return;

	cur_khz = READ_ONCE(pol->cur);
	min_khz = READ_ONCE(pol->min);

	if (real_khz > 0 && (real_khz < prev_cur_khz || real_khz < cur_khz)) {
		disp_khz = cpufreq_cur_freq_clamp_enabled() ?
			   max(real_khz, min_khz) : real_khz;
		if (disp_khz != cur_khz)
			WRITE_ONCE(pol->cur, disp_khz);
	}

	cpufreq_cpu_put(pol);
}

static void apply_cluster_level(struct cluster_qos *cl, int level)
{
	struct cpufreq_policy *pol;
	unsigned int prev_cur_khz = 0;
	s32 target_khz;

	if (!cl->qos_added || cl->num_opps <= 0)
		return;

	if (level <= 0) {
		level = 0;
		target_khz = FREQ_QOS_MAX_DEFAULT_VALUE;
	} else {
		int idx = min(level, cl->num_opps - 1);

		target_khz = (s32)cl->opps_khz[idx];
	}

	if (cl->cur_level == level && cl->cur_req_khz == target_khz)
		return;

	if (target_khz != FREQ_QOS_MAX_DEFAULT_VALUE) {
		pol = cpufreq_cpu_get(cl->rep_cpu);
		if (pol) {
			prev_cur_khz = READ_ONCE(pol->cur);
			cpufreq_cpu_put(pol);
		}
	}

	freq_qos_update_request(&cl->qos_req, target_khz);
	cl->cur_level = level;
	cl->cur_req_khz = target_khz;

	if (target_khz != FREQ_QOS_MAX_DEFAULT_VALUE)
		sync_scaling_cur_freq(cl, (unsigned int)target_khz, prev_cur_khz);
}

static void release_all_caps_locked(void)
{
	int i;

	for (i = 0; i < NUM_CLUSTERS; i++)
		apply_cluster_level(&bcap.cl[i], 0);

	for (i = 0; i < NUM_CPUS; i++) {
		bcap.vote[i] = 0;
		bcap.over_since_ns[i] = 0;
		bcap.cool_since_ns[i] = 0;
	}

	bcap.level_apc1 = 0;
	bcap.level_little = 0;
}

/* ---------------- Lazy resource discovery ---------------- */

static int init_cluster_qos(struct cluster_qos *cl, int rep_cpu)
{
	struct cpufreq_policy *pol;
	struct cpufreq_frequency_table *pos;
	unsigned int freqs[MAX_OPPS];
	int n = 0, i, j, ret;

	if (cl->qos_added)
		return 0;

	pol = cpufreq_cpu_get(rep_cpu);
	if (!pol)
		return -EPROBE_DEFER;

	if (!pol->freq_table) {
		cpufreq_cpu_put(pol);
		return -EPROBE_DEFER;
	}

	cpufreq_for_each_valid_entry(pos, pol->freq_table) {
		bool dup = false;

		for (j = 0; j < n; j++) {
			if (freqs[j] == pos->frequency) {
				dup = true;
				break;
			}
		}
		if (!dup && n < MAX_OPPS)
			freqs[n++] = pos->frequency;
	}

	if (n == 0) {
		cpufreq_cpu_put(pol);
		return -EINVAL;
	}

	sort(freqs, n, sizeof(freqs[0]), cmp_uint_desc, NULL);
	for (i = 0; i < n; i++)
		cl->opps_khz[i] = freqs[i];
	cl->num_opps = n;
	cl->rep_cpu = rep_cpu;
	cl->cur_level = 0;
	cl->cur_req_khz = FREQ_QOS_MAX_DEFAULT_VALUE;

	ret = freq_qos_add_request(&pol->constraints, &cl->qos_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	cpufreq_cpu_put(pol);
	if (ret < 0)
		return ret;

	cl->qos_added = true;
	return 0;
}

static bool ensure_resources_ready_locked(void)
{
	int i;

	if (bcap.ready)
		return true;

	for (i = 0; i < NUM_CLUSTERS; i++) {
		if (init_cluster_qos(&bcap.cl[i], cluster_cpus[i]) < 0)
			return false;
	}

	for (i = 0; i < NUM_CPUS - 1; i++) {
		if (!bcap.tz_core[i]) {
			struct thermal_zone_device *tz =
				thermal_zone_get_zone_by_name(core_tz_names[i]);
			if (IS_ERR(tz))
				return false;
			bcap.tz_core[i] = tz;
		}
	}

	for (i = 0; i < 3; i++) {
		if (!bcap.tz_c7[i]) {
			struct thermal_zone_device *tz =
				thermal_zone_get_zone_by_name(c7_tz_names[i]);
			if (IS_ERR(tz))
				return false;
			bcap.tz_c7[i] = tz;
		}
	}

	for (i = 0; i < NUM_CPUSS; i++) {
		if (!bcap.tz_cpuss[i]) {
			struct thermal_zone_device *tz =
				thermal_zone_get_zone_by_name(cpuss_tz_names[i]);
			if (IS_ERR(tz))
				return false;
			bcap.tz_cpuss[i] = tz;
		}
	}

	bcap.ready = true;
	pr_info("initialized: lit=%d opps (%u..%u kHz), mid=%d opps (%u..%u kHz), big=%d opps (%u..%u kHz)\n",
		bcap.cl[0].num_opps, bcap.cl[0].opps_khz[0],
		bcap.cl[0].opps_khz[bcap.cl[0].num_opps - 1],
		bcap.cl[1].num_opps, bcap.cl[1].opps_khz[0],
		bcap.cl[1].opps_khz[bcap.cl[1].num_opps - 1],
		bcap.cl[2].num_opps, bcap.cl[2].opps_khz[0],
		bcap.cl[2].opps_khz[bcap.cl[2].num_opps - 1]);
	return true;
}

/* ---------------- Sensor & feedforward sampling ---------------- */

static bool valid_temp_mc(int t)
{
	return t > -20000 && t < 150000;
}

static bool sample_temperatures_locked(int core_mc[NUM_CPUS],
				       int *cpuss_avg_mc, int *t7_mc)
{
	int sorted[NUM_CPUS];
	int i, t, sum_cpuss = 0, sum_7 = 0, c7_max = INT_MIN;

	for (i = 0; i < NUM_CPUS - 1; i++) {
		if (thermal_zone_get_temp(bcap.tz_core[i], &t) || !valid_temp_mc(t))
			return false;
		core_mc[i] = t;
	}

	for (i = 0; i < 3; i++) {
		if (thermal_zone_get_temp(bcap.tz_c7[i], &t) || !valid_temp_mc(t))
			return false;
		if (t > c7_max)
			c7_max = t;
	}
	core_mc[7] = c7_max;

	for (i = 0; i < NUM_CPUSS; i++) {
		if (thermal_zone_get_temp(bcap.tz_cpuss[i], &t) || !valid_temp_mc(t))
			return false;
		sum_cpuss += t;
	}
	*cpuss_avg_mc = sum_cpuss / NUM_CPUSS;

	memcpy(sorted, core_mc, sizeof(sorted));
	sort(sorted, NUM_CPUS, sizeof(sorted[0]), cmp_int_asc, NULL);
	for (i = 0; i < 7; i++)
		sum_7 += sorted[i];

	*t7_mc = (*cpuss_avg_mc + (sum_7 / 7)) / 2;
	return true;
}

static unsigned int fallback_cpu_busy_pct(int cpu)
{
	u64 wall_us = 0, idle_us;
	u64 d_wall, d_idle;
	unsigned int busy_pct = 0;

	idle_us = get_cpu_idle_time_us(cpu, &wall_us);
	if (idle_us == (u64)-1 || !wall_us)
		return 0;

	if (bcap.prev_wall_us[cpu] && wall_us > bcap.prev_wall_us[cpu]) {
		d_wall = wall_us - bcap.prev_wall_us[cpu];
		d_idle = (idle_us >= bcap.prev_idle_us[cpu]) ?
			 (idle_us - bcap.prev_idle_us[cpu]) : 0;
		if (d_idle >= d_wall)
			busy_pct = 0;
		else
			busy_pct = (unsigned int)div64_u64((d_wall - d_idle) * 100ULL, d_wall);
	}

	bcap.prev_idle_us[cpu] = idle_us;
	bcap.prev_wall_us[cpu] = wall_us;
	return busy_pct;
}

static void sample_feedforward_locked(u64 now_ns)
{
	unsigned int active_cnt = 0;
	unsigned int active_util_sum_pct = 0;
	unsigned int ipc_valid_cnt = 0;
	u32 ipc_sum = 0, ipc_max = 0;
	u32 ddr_mbps = 0, llcc_mbps = 0, bw_mbps;
	u64 ddr_ts, llcc_ts;
	u32 cur_ipc_avg;
	u32 opp_w, mode_w;
	enum ff_mode mode;
	int cpu;

	for (cpu = 3; cpu < NUM_CPUS; cpu++) {
		u64 util_ts = READ_ONCE(m2381_cpu_hints[cpu].util_ts_ns);
		u64 ipc_ts = READ_ONCE(m2381_cpu_hints[cpu].ipc_ts_ns);
		unsigned int pct;
		bool active;

		if (util_ts && now_ns >= util_ts &&
		    (now_ns - util_ts) <= HINT_STALE_NS) {
			u32 util = READ_ONCE(m2381_cpu_hints[cpu].util);
			unsigned long cap = arch_scale_cpu_capacity(cpu);

			if (!cap)
				cap = 1024;
			pct = min_t(unsigned int, (util * 100U) / (unsigned int)cap, 100U);
			active = (pct >= active_util_pct);
		} else {
			pct = fallback_cpu_busy_pct(cpu);
			active = (pct >= FALLBACK_BUSY_TH_PCT);
		}

		if (active) {
			active_cnt++;
			active_util_sum_pct += pct;
			if (ipc_ts && now_ns >= ipc_ts &&
			    (now_ns - ipc_ts) <= HINT_STALE_NS) {
				u32 ipc = READ_ONCE(m2381_cpu_hints[cpu].ipc);

				ipc_sum += ipc;
				if (ipc > ipc_max)
					ipc_max = ipc;
				ipc_valid_cnt++;
			}
		}
	}

	ddr_ts = READ_ONCE(m2381_bw_hint.ddr_ts_ns);
	if (ddr_ts && now_ns >= ddr_ts && (now_ns - ddr_ts) <= HINT_STALE_NS)
		ddr_mbps = READ_ONCE(m2381_bw_hint.ddr_mbps);

	llcc_ts = READ_ONCE(m2381_bw_hint.llcc_ts_ns);
	if (llcc_ts && now_ns >= llcc_ts && (now_ns - llcc_ts) <= HINT_STALE_NS)
		llcc_mbps = READ_ONCE(m2381_bw_hint.llcc_mbps);

	bw_mbps = max(ddr_mbps, llcc_mbps);
	cur_ipc_avg = ipc_valid_cnt ? (ipc_sum / ipc_valid_cnt) : 0;

	/* Lightweight integer EMA (tau ~16ms at 4ms poll) to avoid chatter */
	if (!bcap.ema_inited) {
		bcap.ema_ipc = cur_ipc_avg;
		bcap.ema_bw = bw_mbps;
		bcap.ema_inited = true;
	} else {
		if (ipc_valid_cnt)
			bcap.ema_ipc = (3U * bcap.ema_ipc + cur_ipc_avg) >> 2;
		else if (active_cnt == 0)
			bcap.ema_ipc = 0;
		bcap.ema_bw = (3U * bcap.ema_bw + bw_mbps) >> 2;
	}

	/* Classify workload mode with 15% exit hysteresis on stream bandwidth */
	if (bcap.ema_bw >= bw_high_mbps ||
	    (bcap.mode == FF_MODE_STREAM &&
	     bcap.ema_bw >= (bw_high_mbps * 85U) / 100U)) {
		mode = FF_MODE_STREAM;
		mode_w = 130;
	} else if (ipc_valid_cnt && bcap.ema_ipc >= ipc_high_th) {
		mode = FF_MODE_COMP;
		mode_w = 110;
	} else if (ipc_valid_cnt && bcap.ema_ipc <= ipc_low_th &&
		   bcap.ema_bw < bw_high_mbps) {
		mode = FF_MODE_STALL;
		mode_w = 50;
	} else {
		mode = FF_MODE_NORM;
		mode_w = 100;
	}

	if (bcap.level_apc1 >= 4)
		opp_w = 70;
	else if (bcap.level_apc1 >= 2)
		opp_w = 100;
	else
		opp_w = 115;

	bcap.mode = mode;
	bcap.last_active_cnt = active_cnt;
	bcap.last_ipc_avg = cur_ipc_avg;
	bcap.last_ipc_max = ipc_max;
	bcap.last_ddr_mbps = ddr_mbps;
	bcap.last_llcc_mbps = llcc_mbps;
	bcap.last_bw_mbps = bw_mbps;
	bcap.last_p_apc1 = (opp_w * mode_w * active_util_sum_pct) / 10000U;
}

/* ---------------- Control loop ---------------- */

static int select_zone(int t7_mc, struct zone_cfg *cfg)
{
	if (t7_mc >= z3_t7_mc) {
		cfg->trip_mc = z3_trip_mc;
		cfg->delay_ms = z3_delay_ms;
		cfg->cooldown_ms = z3_cooldown_ms;
		cfg->recover_ms = z3_recover_ms;
		cfg->max_lvl = (z3_max_lvl >= 4) ? 4 : (z3_max_lvl >= 2 ? 2 : 0);
		return 3;
	}
	if (t7_mc >= z2_t7_mc) {
		cfg->trip_mc = z2_trip_mc;
		cfg->delay_ms = z2_delay_ms;
		cfg->cooldown_ms = z2_cooldown_ms;
		cfg->recover_ms = z2_recover_ms;
		cfg->max_lvl = (z2_max_lvl >= 4) ? 4 : (z2_max_lvl >= 2 ? 2 : 0);
		return 2;
	}
	if (t7_mc >= z1_t7_mc) {
		cfg->trip_mc = z1_trip_mc;
		cfg->delay_ms = z1_delay_ms;
		cfg->cooldown_ms = z1_cooldown_ms;
		cfg->recover_ms = z1_recover_ms;
		cfg->max_lvl = (z1_max_lvl >= 4) ? 4 : (z1_max_lvl >= 2 ? 2 : 0);
		return 1;
	}
	if (t7_mc >= z0_t7_mc) {
		cfg->trip_mc = z0_trip_mc;
		cfg->delay_ms = z0_delay_ms;
		cfg->cooldown_ms = z0_cooldown_ms;
		cfg->recover_ms = z0_recover_ms;
		cfg->max_lvl = (z0_max_lvl >= 4) ? 4 : (z0_max_lvl >= 2 ? 2 : 0);
		return 0;
	}

	/* Cold zone: no new escalation, allow smooth recovery */
	cfg->trip_mc = z0_trip_mc;
	cfg->delay_ms = z0_delay_ms;
	cfg->cooldown_ms = z0_cooldown_ms;
	cfg->recover_ms = z0_recover_ms;
	cfg->max_lvl = 0;
	return -1;
}

static int compute_little_level(int cur_lvl, int t7_mc)
{
	if (t7_mc >= lit_l2_on_mc)
		return 2;
	if (cur_lvl >= 2 && t7_mc > lit_l2_off_mc)
		return 2;
	if (t7_mc >= lit_l1_on_mc)
		return 1;
	if (cur_lvl >= 1 && t7_mc > lit_l1_off_mc)
		return 1;
	return 0;
}

static void log_step_locked(int prev_apc1, int prev_lit)
{
	if (!log_transitions)
		return;

	pr_info("[STEP] apc1=L%d->L%d(mid=%u,big=%u) lit=L%d->L%d(%u) "
		"sub=Z%d t7=%d cpuss=%d cores=[%d,%d,%d,%d,%d,%d,%d,%d] "
		"act=%u ipc=%u/%u bw=%u(d=%u/l=%u) mode=%s p=%u "
		"hits=apc1(%llu/%llu/%llu),lit(%llu/%llu/%llu)\n",
		prev_apc1, bcap.level_apc1,
		cluster_level_khz(&bcap.cl[1], bcap.level_apc1),
		cluster_level_khz(&bcap.cl[2], bcap.level_apc1),
		prev_lit, bcap.level_little,
		cluster_level_khz(&bcap.cl[0], bcap.level_little),
		bcap.last_zone, bcap.last_t7_mc, bcap.last_cpuss_mc,
		bcap.last_core_mc[0], bcap.last_core_mc[1],
		bcap.last_core_mc[2], bcap.last_core_mc[3],
		bcap.last_core_mc[4], bcap.last_core_mc[5],
		bcap.last_core_mc[6], bcap.last_core_mc[7],
		bcap.last_active_cnt, bcap.last_ipc_avg, bcap.last_ipc_max,
		bcap.last_bw_mbps, bcap.last_ddr_mbps, bcap.last_llcc_mbps,
		ff_mode_names[bcap.mode], bcap.last_p_apc1,
		bcap.apc1_hits[0], bcap.apc1_hits[1], bcap.apc1_hits[2],
		bcap.lit_hits[0], bcap.lit_hits[1], bcap.lit_hits[2]);
}

static void poll_work_fn(struct kthread_work *work)
{
	int core_mc[NUM_CPUS];
	int cpuss_mc, t7_mc, zone;
	struct zone_cfg zcfg;
	bool ff_active;
	int ff_trip_delta_mc = 0;
	unsigned int eff_delay_ms, eff_recover_ms;
	int new_apc1 = 0, new_lit;
	int prev_apc1, prev_lit;
	bool need_fast = false;
	u64 now_ns;
	int i;

	mutex_lock(&bcap.lock);

	if (!enable || bcap.suspended)
		goto out_unlock;

	if (!ensure_resources_ready_locked()) {
		bcap.fast_mode = false;
		goto rearm;
	}

	if (!sample_temperatures_locked(core_mc, &cpuss_mc, &t7_mc)) {
		bcap.sensor_err_cnt++;
		release_all_caps_locked();
		bcap.fast_mode = false;
		goto rearm;
	}

	now_ns = ktime_get_mono_fast_ns();
	sample_feedforward_locked(now_ns);

	zone = select_zone(t7_mc, &zcfg);
	bcap.last_zone = zone;
	bcap.last_t7_mc = t7_mc;
	bcap.last_cpuss_mc = cpuss_mc;
	memcpy(bcap.last_core_mc, core_mc, sizeof(core_mc));

	ff_active = ff_enable && !ff_observe_only;
	eff_delay_ms = zcfg.delay_ms;
	eff_recover_ms = zcfg.recover_ms;

	/* Thermal-zone-gated feedforward modulation: strictly 0 gain when t7 < Z1 */
	if (ff_active && zone >= 1) {
		if (bcap.last_active_cnt >= 3 &&
		    (bcap.mode == FF_MODE_COMP || bcap.mode == FF_MODE_STREAM)) {
			eff_delay_ms = (zone >= 3) ? 0U : (zcfg.delay_ms / 2U);
		} else if (bcap.mode == FF_MODE_STALL) {
			ff_trip_delta_mc = low_heat_trip_relax_mc;
		}
	}

	/* Per-core voting on APC1 (c3..c7) */
	for (i = 3; i < NUM_CPUS; i++) {
		int eff_trip = zcfg.trip_mc +
			       ((i == 7) ? c7_trip_offset_mc : 0) +
			       ff_trip_delta_mc;
		int v = bcap.vote[i];

		/* Single-core / light-concurrency hard protection */
		if (ff_active && bcap.last_active_cnt <= 1) {
			bcap.over_since_ns[i] = 0;
		} else if (zone >= 0 && v < zcfg.max_lvl && core_mc[i] >= eff_trip) {
			if (!bcap.over_since_ns[i])
				bcap.over_since_ns[i] = now_ns;
			if ((now_ns - bcap.over_since_ns[i]) >=
			    (u64)eff_delay_ms * NSEC_PER_MSEC &&
			    (!bcap.last_step_up_ns[i] ||
			     (now_ns - bcap.last_step_up_ns[i]) >=
			     (u64)zcfg.cooldown_ms * NSEC_PER_MSEC)) {
				v = min(v + APC1_STEP_STRIDE, zcfg.max_lvl);
				bcap.vote[i] = v;
				bcap.over_since_ns[i] = 0;
				bcap.cool_since_ns[i] = 0;
				bcap.last_step_up_ns[i] = now_ns;
			}
		} else {
			bcap.over_since_ns[i] = 0;
		}

		/* Recovery (normal hysteresis or soft zone decay) */
		if (v > 0) {
			int rec_th = (v > zcfg.max_lvl) ?
				     (eff_trip - soft_decay_margin_mc) :
				     (eff_trip - hyst_core_mc);
			unsigned int core_rec_ms = eff_recover_ms;

			if (ff_active && bcap.last_active_cnt <= 1)
				core_rec_ms = max(core_rec_ms / 2U, 10U);

			if (core_mc[i] <= rec_th) {
				if (!bcap.cool_since_ns[i])
					bcap.cool_since_ns[i] = now_ns;
				if ((now_ns - bcap.cool_since_ns[i]) >=
				    (u64)core_rec_ms * NSEC_PER_MSEC) {
					v = max(v - APC1_STEP_STRIDE, 0);
					bcap.vote[i] = v;
					bcap.cool_since_ns[i] = 0;
				}
			} else {
				bcap.cool_since_ns[i] = 0;
			}
		} else {
			bcap.cool_since_ns[i] = 0;
		}

		if (v > new_apc1)
			new_apc1 = v;
		if (core_mc[i] >= eff_trip - 6000 || v > 0)
			need_fast = true;
	}

	new_lit = compute_little_level(bcap.level_little, t7_mc);

	prev_apc1 = bcap.level_apc1;
	prev_lit = bcap.level_little;

	/* Strict 1:1 lockstep on APC1 (mid + big) */
	apply_cluster_level(&bcap.cl[1], new_apc1);
	apply_cluster_level(&bcap.cl[2], new_apc1);
	apply_cluster_level(&bcap.cl[0], new_lit);

	bcap.level_apc1 = new_apc1;
	bcap.level_little = new_lit;

	bcap.apc1_hits[apc1_hit_idx(new_apc1)]++;
	bcap.lit_hits[clamp(new_lit, 0, 2)]++;

	if (new_apc1 != prev_apc1 || new_lit != prev_lit)
		log_step_locked(prev_apc1, prev_lit);

	if (zone >= 0 || t7_mc >= z0_t7_mc - 4000 || new_apc1 > 0 || new_lit > 0)
		need_fast = true;
	bcap.fast_mode = need_fast;

rearm:
	if (enable && !bcap.suspended) {
		unsigned int ms = bcap.fast_mode ?
				  max(fast_poll_ms, 2U) : max(slow_poll_ms, 10U);
		hrtimer_start(&bcap.poll_timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
	}

out_unlock:
	mutex_unlock(&bcap.lock);
}

static enum hrtimer_restart poll_timer_cb(struct hrtimer *timer)
{
	if (READ_ONCE(enable) && !READ_ONCE(bcap.suspended) && bcap.worker)
		kthread_queue_work(bcap.worker, &bcap.poll_work);
	return HRTIMER_NORESTART;
}

/* ---------------- Sysfs enable & status ---------------- */

static int param_set_enable(const char *val, const struct kernel_param *kp)
{
	bool prev = enable;
	int ret;

	ret = param_set_bool(val, kp);
	if (ret)
		return ret;

	if (!bcap.worker)
		return 0;

	if (!enable && prev) {
		hrtimer_cancel(&bcap.poll_timer);
		kthread_flush_work(&bcap.poll_work);
		mutex_lock(&bcap.lock);
		release_all_caps_locked();
		mutex_unlock(&bcap.lock);
		pr_info("disabled; all caps released\n");
	} else if (enable && !prev) {
		mutex_lock(&bcap.lock);
		if (!bcap.suspended)
			hrtimer_start(&bcap.poll_timer, ms_to_ktime(fast_poll_ms),
				      HRTIMER_MODE_REL);
		mutex_unlock(&bcap.lock);
		pr_info("enabled\n");
	}

	return 0;
}

static const struct kernel_param_ops enable_ops = {
	.set = param_set_enable,
	.get = param_get_bool,
};
module_param_cb(enable, &enable_ops, &enable, 0644);
MODULE_PARM_DESC(enable, "Master enable switch (writing 0 releases all caps immediately)");

static int param_get_status(char *buf, const struct kernel_param *kp)
{
	int len;

	mutex_lock(&bcap.lock);
	len = sysfs_emit(buf,
			 "enable=%d ff=%d obs=%d ready=%d susp=%d fast=%d\n"
			 "mid=L%d(%u) big=L%d(%u) lit=L%d(%u)\n"
			 "sub=Z%d t7=%d cpuss=%d cores=[%d,%d,%d,%d,%d,%d,%d,%d]\n"
			 "act=%u ipc=%u/%u ema_ipc=%u bw=%u(d=%u/l=%u) ema_bw=%u mode=%s p=%u\n"
			 "hits: apc1=L0:%llu/L2:%llu/L4:%llu lit=L0:%llu/L1:%llu/L2:%llu err=%llu\n",
			 enable, ff_enable, ff_observe_only,
			 bcap.ready, bcap.suspended, bcap.fast_mode,
			 bcap.level_apc1, cluster_level_khz(&bcap.cl[1], bcap.level_apc1),
			 bcap.level_apc1, cluster_level_khz(&bcap.cl[2], bcap.level_apc1),
			 bcap.level_little, cluster_level_khz(&bcap.cl[0], bcap.level_little),
			 bcap.last_zone, bcap.last_t7_mc, bcap.last_cpuss_mc,
			 bcap.last_core_mc[0], bcap.last_core_mc[1],
			 bcap.last_core_mc[2], bcap.last_core_mc[3],
			 bcap.last_core_mc[4], bcap.last_core_mc[5],
			 bcap.last_core_mc[6], bcap.last_core_mc[7],
			 bcap.last_active_cnt, bcap.last_ipc_avg, bcap.last_ipc_max,
			 bcap.ema_ipc, bcap.last_bw_mbps,
			 bcap.last_ddr_mbps, bcap.last_llcc_mbps,
			 bcap.ema_bw, ff_mode_names[bcap.mode], bcap.last_p_apc1,
			 bcap.apc1_hits[0], bcap.apc1_hits[1], bcap.apc1_hits[2],
			 bcap.lit_hits[0], bcap.lit_hits[1], bcap.lit_hits[2],
			 bcap.sensor_err_cnt);
	mutex_unlock(&bcap.lock);

	return len;
}

static const struct kernel_param_ops status_ops = {
	.get = param_get_status,
};
module_param_cb(status, &status_ops, NULL, 0444);
MODULE_PARM_DESC(status, "Read-only live telemetry snapshot");

/* ---------------- Suspend / Resume ---------------- */

static int bcap_pm_notify(struct notifier_block *nb,
			  unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
		WRITE_ONCE(bcap.suspended, true);
		hrtimer_cancel(&bcap.poll_timer);
		kthread_flush_work(&bcap.poll_work);
		mutex_lock(&bcap.lock);
		release_all_caps_locked();
		mutex_unlock(&bcap.lock);
		break;
	case PM_POST_SUSPEND:
		mutex_lock(&bcap.lock);
		WRITE_ONCE(bcap.suspended, false);
		bcap.ema_inited = false;
		if (enable)
			hrtimer_start(&bcap.poll_timer, ms_to_ktime(slow_poll_ms),
				      HRTIMER_MODE_REL);
		mutex_unlock(&bcap.lock);
		break;
	default:
		break;
	}

	return NOTIFY_DONE;
}

/* ---------------- Init ---------------- */

static int __init m2381_burst_cap_init(void)
{
	mutex_init(&bcap.lock);
	bcap.last_zone = -1;
	bcap.mode = FF_MODE_NORM;

	bcap.worker = kthread_create_worker(0, "m2381_bcap");
	if (IS_ERR(bcap.worker)) {
		int err = PTR_ERR(bcap.worker);

		bcap.worker = NULL;
		pr_err("failed to create kthread_worker: %d\n", err);
		return err;
	}
	set_user_nice(bcap.worker->task, -10);
	kthread_init_work(&bcap.poll_work, poll_work_fn);

	hrtimer_setup(&bcap.poll_timer, poll_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	bcap.pm_nb.notifier_call = bcap_pm_notify;
	register_pm_notifier(&bcap.pm_nb);

	if (enable)
		hrtimer_start(&bcap.poll_timer, ms_to_ktime(slow_poll_ms),
			      HRTIMER_MODE_REL);

	pr_info("registered (built-in dual-channel thermal cap, ff=%d)\n", ff_enable);
	return 0;
}
late_initcall(m2381_burst_cap_init);
