// SPDX-License-Identifier: GPL-2.0-only
/*
 * m2381_burst_cap - Dual-channel proactive thermal cap for Meizu 20 (SM8550)
 *
 * Architecture:
 *  - Substrate estimator: 10-zone CPU thermal sampling (7 cores + 3 c7 max)
 *    using trim7 (average of 7 coolest cores, or 8-core virt when use_t7=0)
 *    filtered by a time-constant-adaptive integer EMA (sub_ema_tau_ms=300).
 *  - Outer loop (hard fallback): 2-zone (Z0/Z1 + cold Z-1) substrate-modulated
 *    per-core overheat voting on APC1 (c3..c7) with strict 1:1 lockstep over
 *    native {L0, L2, L4} OPP steps, plus independent sub_ema-driven 3-step
 *    {L0, L2, L4} hysteresis on little cluster (c0..c2).
 *  - Inner loop (zone-gated disturbance feedforward): lockless, zero-IPI
 *    snapshots from WALT util and DCVS DDR/LLCC bwmon to protect single-core
 *    bursts (act <= 1), pre-empt LMH on multi-core high-bandwidth streaming
 *    workloads (Z0: half delay, Z1: 0ms), and speed up recovery on load retreat.
 */

#define pr_fmt(fmt) "m2381_burst_cap: " fmt

#include <linux/arch_topology.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/timer.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/m2381_thermal_hint.h>
#include <linux/math64.h>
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
#define NUM_ZONES		2
#define MAX_OPPS		32
#define HINT_STALE_NS		(50ULL * NSEC_PER_MSEC)
#define FALLBACK_BUSY_TH_PCT	60U
#define APC1_STEP_STRIDE	2
#define BW_EMA_TAU_MS		16U

/* Cluster representative CPUs on SM8550: 0-2 little, 3-6 mid, 7 big */
static const int cluster_cpus[NUM_CLUSTERS] = { 0, 3, 7 };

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
	FF_MODE_NORM = 0,
	FF_MODE_STREAM,
};

static const char * const ff_mode_names[] = {
	[FF_MODE_NORM]   = "norm",
	[FF_MODE_STREAM] = "stream",
};

/* ---------------- Sysfs module parameters ---------------- */

static bool enable = true;
static bool ff_enable = true;
static bool ff_observe_only;
static bool log_transitions;
static bool use_t7 = true;

module_param(ff_enable, bool, 0644);
MODULE_PARM_DESC(ff_enable, "Enable inner-loop feedforward modulation");
module_param(ff_observe_only, bool, 0644);
MODULE_PARM_DESC(ff_observe_only, "Compute/log feedforward metrics without altering cap decisions");
module_param(log_transitions, bool, 0644);
MODULE_PARM_DESC(log_transitions, "Log [STEP] telemetry to dmesg on cap level transitions");
module_param(use_t7, bool, 0644);
MODULE_PARM_DESC(use_t7, "Substrate estimator: 1=trim7 (7 coolest cores avg), 0=virt (8-core avg)");

static unsigned int fast_poll_ms = 4;
static unsigned int slow_poll_ms = 40;
static unsigned int sub_ema_tau_ms = 300;
module_param(fast_poll_ms, uint, 0644);
MODULE_PARM_DESC(fast_poll_ms, "Hot-state tick-aligned poll period in ms (default 4ms = 1 tick at HZ=250)");
module_param(slow_poll_ms, uint, 0644);
MODULE_PARM_DESC(slow_poll_ms, "Cold-state WALT-aligned target poll period in ms (default 40ms, adapts to WALT window)");
module_param(sub_ema_tau_ms, uint, 0644);
MODULE_PARM_DESC(sub_ema_tau_ms, "Adaptive EMA time constant for substrate temp in ms (0=bypass)");

/* Outer-loop 2-zone substrate table (Z0, Z1; cold Z-1 below zone_sub_mc[0]) */
static int zone_sub_mc[NUM_ZONES] = { 70000, 81000 };
static int zone_trip_mc[NUM_ZONES] = { 91000, 90000 };
static unsigned int zone_max_lvl[NUM_ZONES] = { 2, 4 };
static unsigned int zone_delay_ms[NUM_ZONES] = { 20, 8 };
static unsigned int zone_cooldown_ms[NUM_ZONES] = { 50, 40 };
static unsigned int zone_recover_ms[NUM_ZONES] = { 120, 200 };

module_param_array(zone_sub_mc, int, NULL, 0644);
module_param_array(zone_trip_mc, int, NULL, 0644);
module_param_array(zone_max_lvl, uint, NULL, 0644);
module_param_array(zone_delay_ms, uint, NULL, 0644);
module_param_array(zone_cooldown_ms, uint, NULL, 0644);
module_param_array(zone_recover_ms, uint, NULL, 0644);

static int zone_hyst_mc = 2000;
static int c7_trip_offset_mc = 3000;
static int hyst_core_mc = 6000;
static int soft_decay_margin_mc = 2000;
module_param(zone_hyst_mc, int, 0644);
MODULE_PARM_DESC(zone_hyst_mc, "Downward hysteresis (mC) for APC1 Z0/Z1 thermal zone transitions");
module_param(c7_trip_offset_mc, int, 0644);
module_param(hyst_core_mc, int, 0644);
module_param(soft_decay_margin_mc, int, 0644);

/* Independent little cluster (policy0, Cortex-A510) L0/L2/L4 hysteresis */
static unsigned int max_drop_little = 4;
static int lit_l2_on_mc = 72000;
static int lit_l2_off_mc = 68000;
static int lit_l4_on_mc = 79000;
static int lit_l4_off_mc = 74000;
module_param(max_drop_little, uint, 0644);
module_param(lit_l2_on_mc, int, 0644);
module_param(lit_l2_off_mc, int, 0644);
module_param(lit_l4_on_mc, int, 0644);
module_param(lit_l4_off_mc, int, 0644);

/* Inner-loop feedforward thresholds (MB/s and relative capacity util %) */
static unsigned int bw_high_mbps = 24000;
static unsigned int active_util_pct = 55;
module_param(bw_high_mbps, uint, 0644);
MODULE_PARM_DESC(bw_high_mbps, "High-bandwidth streaming threshold in MB/s");
module_param(active_util_pct, uint, 0644);
MODULE_PARM_DESC(active_util_pct, "Per-core relative capacity utilization % to count as active");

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
	u8 scout_idx;

	struct kthread_worker *worker;
	struct kthread_work poll_work;
	struct timer_list fast_timer;
#ifndef CONFIG_SCHED_WALT
	struct timer_list cold_timer;
#endif
	u64 last_walt_ws;
	atomic64_t last_walt_kick_ns;
	struct notifier_block pm_nb;

	/* Per-core outer-loop voting state (indices 3..7) */
	int vote[NUM_CPUS];
	u64 over_since_ns[NUM_CPUS];
	u64 cool_since_ns[NUM_CPUS];
	u64 last_step_up_ns[NUM_CPUS];

	/* Substrate adaptive EMA state */
	int sub_ema_mc;
	bool sub_ema_inited;
	u64 last_sub_ts_ns;

	/* Idle-time fallback tracking */
	u64 prev_idle_us[NUM_CPUS];
	u64 prev_wall_us[NUM_CPUS];

	/* Feedforward EMA & mode state */
	u32 ema_bw;
	bool ema_inited;
	u64 last_bw_ts_ns;
	enum ff_mode mode;

	/* Active cap levels */
	int level_apc1;		/* {0, 2, 4} applied strictly to mid + big */
	int level_little;	/* {0, 2, 4} applied to little (clamped by max_drop_little) */

	/* Telemetry snapshot */
	int last_zone;
	int last_t7_mc;		/* raw trim7 (7 coolest cores avg) */
	int last_core_mc[NUM_CPUS];
	unsigned int last_active_cnt;
	u32 last_bw_mbps;
	u32 last_ddr_mbps;
	u32 last_llcc_mbps;
	u32 last_p_apc1;

	/* Hit counters: 3 buckets mapped to L0 / L2 / L4 */
	u64 apc1_hits[3];
	u64 lit_lvl_hits[3];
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

static int lit_hit_idx(int level)
{
	if (level <= 0)
		return 0;
	return (level <= 2) ? 1 : 2;
}

static void sync_scaling_cur_freq(struct cluster_qos *cl,
				  unsigned int target_khz,
				  unsigned int prev_cur_khz)
{
	struct cpufreq_policy *pol;
	unsigned int cur_khz, disp_khz;

	pol = cpufreq_cpu_get(cl->rep_cpu);
	if (!pol)
		return;

	down_write(&pol->rwsem);
	cur_khz = pol->cur;
	if (target_khz > 0 && target_khz < cur_khz) {
		disp_khz = cpufreq_cur_freq_clamp_enabled() ?
			   max(target_khz, pol->min) : target_khz;
		if (disp_khz != cur_khz)
			WRITE_ONCE(pol->cur, disp_khz);
	}
	up_write(&pol->rwsem);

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
	bcap.last_zone = -1;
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
				       int *trim7_mc, int *raw_sub_mc)
{
	int sorted[NUM_CPUS];
	int i, t, sum_7 = 0, sum_8 = 0, c7_max = INT_MIN;

	for (i = 0; i < NUM_CPUS - 1; i++) {
		if (thermal_zone_get_temp(bcap.tz_core[i], &t) || !valid_temp_mc(t))
			return false;
		core_mc[i] = t;
		sum_8 += t;
	}

	for (i = 0; i < 3; i++) {
		if (thermal_zone_get_temp(bcap.tz_c7[i], &t) || !valid_temp_mc(t))
			return false;
		if (t > c7_max)
			c7_max = t;
	}
	core_mc[7] = c7_max;
	sum_8 += c7_max;

	memcpy(sorted, core_mc, sizeof(sorted));
	sort(sorted, NUM_CPUS, sizeof(sorted[0]), cmp_int_asc, NULL);
	for (i = 0; i < 7; i++)
		sum_7 += sorted[i];

	*trim7_mc = sum_7 / 7;
	*raw_sub_mc = use_t7 ? *trim7_mc : (sum_8 / NUM_CPUS);
	return true;
}

static int update_sub_ema_locked(int raw_sub_mc, u64 now_ns)
{
	unsigned int tau = sub_ema_tau_ms;
	u64 dt_ms = 0;

	if (bcap.sub_ema_inited && now_ns > bcap.last_sub_ts_ns)
		dt_ms = div_u64(now_ns - bcap.last_sub_ts_ns, NSEC_PER_MSEC);

	if (!bcap.sub_ema_inited || !tau || dt_ms >= tau) {
		bcap.sub_ema_mc = raw_sub_mc;
		bcap.sub_ema_inited = true;
	} else if (dt_ms > 0) {
		s64 diff = (s64)raw_sub_mc - (s64)bcap.sub_ema_mc;

		bcap.sub_ema_mc += (int)div_s64(diff * (s64)dt_ms, (s64)tau);
	}

	bcap.last_sub_ts_ns = now_ns;
	return bcap.sub_ema_mc;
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
	u32 ddr_mbps = 0, llcc_mbps = 0, bw_mbps;
	u64 ddr_ts, llcc_ts;
	u32 opp_w, mode_w;
	enum ff_mode mode;
	int cpu;

	for (cpu = 3; cpu < NUM_CPUS; cpu++) {
		u64 util_ts = READ_ONCE(m2381_cpu_hints[cpu].util_ts_ns);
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
		}
	}

	ddr_ts = READ_ONCE(m2381_bw_hint.ddr_ts_ns);
	if (ddr_ts && now_ns >= ddr_ts && (now_ns - ddr_ts) <= HINT_STALE_NS)
		ddr_mbps = READ_ONCE(m2381_bw_hint.ddr_mbps);

	llcc_ts = READ_ONCE(m2381_bw_hint.llcc_ts_ns);
	if (llcc_ts && now_ns >= llcc_ts && (now_ns - llcc_ts) <= HINT_STALE_NS)
		llcc_mbps = READ_ONCE(m2381_bw_hint.llcc_mbps);

	bw_mbps = max(ddr_mbps, llcc_mbps);

	/* Time-constant-adaptive integer EMA (tau=16ms) across 4ms/40ms/idle */
	{
		u64 dt_ms = 0;

		if (bcap.ema_inited && now_ns > bcap.last_bw_ts_ns)
			dt_ms = div_u64(now_ns - bcap.last_bw_ts_ns, NSEC_PER_MSEC);

		if (!bcap.ema_inited || dt_ms >= BW_EMA_TAU_MS) {
			bcap.ema_bw = bw_mbps;
			bcap.ema_inited = true;
		} else if (dt_ms > 0) {
			s64 diff = (s64)bw_mbps - (s64)bcap.ema_bw;

			bcap.ema_bw = (u32)((s64)bcap.ema_bw +
					    div_s64(diff * (s64)dt_ms,
						    (s64)BW_EMA_TAU_MS));
		}
		bcap.last_bw_ts_ns = now_ns;
	}

	/* Two-state workload classification with 15% exit hysteresis on stream BW */
	if (bcap.ema_bw >= bw_high_mbps ||
	    (bcap.mode == FF_MODE_STREAM &&
	     bcap.ema_bw >= (bw_high_mbps * 85U) / 100U)) {
		mode = FF_MODE_STREAM;
		mode_w = 130;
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
	bcap.last_ddr_mbps = ddr_mbps;
	bcap.last_llcc_mbps = llcc_mbps;
	bcap.last_bw_mbps = bw_mbps;
	bcap.last_p_apc1 = (opp_w * mode_w * active_util_sum_pct) / 10000U;
}

/* ---------------- Control loop ---------------- */

static int normalize_apc1_max_lvl(unsigned int raw)
{
	if (raw >= 4)
		return 4;
	if (raw >= 2)
		return 2;
	return 0;
}

static int select_zone(int cur_zone, int sub_mc, struct zone_cfg *cfg)
{
	int hyst = max(zone_hyst_mc, 0);
	int z = clamp(cur_zone, -1, NUM_ZONES - 1);

	while (z + 1 < NUM_ZONES && sub_mc >= zone_sub_mc[z + 1])
		z++;

	while (z >= 0 && sub_mc < zone_sub_mc[z] - hyst)
		z--;

	if (z >= 0) {
		cfg->trip_mc = zone_trip_mc[z];
		cfg->delay_ms = zone_delay_ms[z];
		cfg->cooldown_ms = zone_cooldown_ms[z];
		cfg->recover_ms = zone_recover_ms[z];
		cfg->max_lvl = normalize_apc1_max_lvl(zone_max_lvl[z]);
		return z;
	}

	/* Cold zone (Z-1): no new escalation, allow smooth recovery */
	cfg->trip_mc = zone_trip_mc[0];
	cfg->delay_ms = zone_delay_ms[0];
	cfg->cooldown_ms = zone_cooldown_ms[0];
	cfg->recover_ms = zone_recover_ms[0];
	cfg->max_lvl = 0;
	return -1;
}

static int compute_little_level(int cur_lvl, int sub_mc)
{
	int lvl;

	if (cur_lvl <= 0) {
		if (sub_mc >= lit_l4_on_mc)
			lvl = 4;
		else if (sub_mc >= lit_l2_on_mc)
			lvl = 2;
		else
			lvl = 0;
	} else if (cur_lvl <= 2) {
		if (sub_mc >= lit_l4_on_mc)
			lvl = 4;
		else if (sub_mc <= lit_l2_off_mc)
			lvl = 0;
		else
			lvl = 2;
	} else {
		if (sub_mc <= lit_l2_off_mc)
			lvl = 0;
		else if (sub_mc <= lit_l4_off_mc)
			lvl = 2;
		else
			lvl = 4;
	}

	return min(lvl, (int)max_drop_little);
}

static void log_step_locked(int prev_apc1, int prev_lit)
{
	if (!log_transitions)
		return;

	pr_info("[STEP] apc1=L%d->L%d(mid=%u,big=%u) lit=L%d->L%d(%u) "
		"sub=Z%d t7=%d ema=%d cores=[%d,%d,%d,%d,%d,%d,%d,%d] "
		"act=%u bw=%u(d=%u/l=%u) mode=%s p=%u "
		"hits=apc1(%llu/%llu/%llu),lit(%llu/%llu/%llu)\n",
		prev_apc1, bcap.level_apc1,
		cluster_level_khz(&bcap.cl[1], bcap.level_apc1),
		cluster_level_khz(&bcap.cl[2], bcap.level_apc1),
		prev_lit, bcap.level_little,
		cluster_level_khz(&bcap.cl[0], bcap.level_little),
		bcap.last_zone, bcap.last_t7_mc, bcap.sub_ema_mc,
		bcap.last_core_mc[0], bcap.last_core_mc[1],
		bcap.last_core_mc[2], bcap.last_core_mc[3],
		bcap.last_core_mc[4], bcap.last_core_mc[5],
		bcap.last_core_mc[6], bcap.last_core_mc[7],
		bcap.last_active_cnt,
		bcap.last_bw_mbps, bcap.last_ddr_mbps, bcap.last_llcc_mbps,
		ff_mode_names[bcap.mode], bcap.last_p_apc1,
		bcap.apc1_hits[0], bcap.apc1_hits[1], bcap.apc1_hits[2],
		bcap.lit_lvl_hits[0], bcap.lit_lvl_hits[1], bcap.lit_lvl_hits[2]);
}

static void poll_work_fn(struct kthread_work *work)
{
	int core_mc[NUM_CPUS];
	int trim7_mc, raw_sub_mc, sub_ema_mc, zone;
	struct zone_cfg zcfg;
	bool ff_active;
	unsigned int eff_delay_ms, eff_recover_ms;
	int new_apc1 = 0, new_lit;
	int prev_apc1, prev_lit;
	bool was_fast, need_fast = false;
	u64 now_ns;
	int i;

	mutex_lock(&bcap.lock);

	if (!enable || bcap.suspended)
		goto out_unlock;

	if (!ensure_resources_ready_locked()) {
		bcap.fast_mode = false;
		goto rearm;
	}

	now_ns = ktime_get_mono_fast_ns();
	sample_feedforward_locked(now_ns);

	/*
	 * Cold idle round-robin scout fast path (read-only gatekeeper):
	 * feedforward still runs every tick so sudden load bursts immediately
	 * fall through to full 10-zone sampling. When truly cold, uncapped, and
	 * idle (FF_MODE_NORM, <=1 active mid/big core), rotating through all 10
	 * CPU TSENS zones (1 read per cold poll) avoids 9 extra mutex + MMIO
	 * thermal_zone_get_temp() calls without polluting sub_ema_mc or
	 * last_core_mc[]; on exit, dt_ms-adaptive EMA snaps cleanly to trim7.
	 */
	if (!READ_ONCE(bcap.fast_mode) && bcap.last_zone < 0 &&
	    bcap.level_apc1 == 0 && bcap.level_little == 0 &&
	    bcap.sub_ema_inited &&
	    bcap.sub_ema_mc < min(zone_sub_mc[0], lit_l2_on_mc) - 10000 &&
	    bcap.mode == FF_MODE_NORM && bcap.last_active_cnt <= 1) {
		const unsigned int nr_core_tz = ARRAY_SIZE(bcap.tz_core);
		const unsigned int nr_scout_tz = nr_core_tz + ARRAY_SIZE(bcap.tz_c7);
		u8 idx = bcap.scout_idx;
		struct thermal_zone_device *tz;
		int scout_mc;
		int scout_lim = min(zone_sub_mc[0], lit_l2_on_mc) - 10000;

		bcap.scout_idx = (idx + 1) % nr_scout_tz;
		tz = (idx < nr_core_tz) ? bcap.tz_core[idx] :
					  bcap.tz_c7[idx - nr_core_tz];

		if (!thermal_zone_get_temp(tz, &scout_mc) &&
		    valid_temp_mc(scout_mc) && scout_mc < scout_lim)
			goto rearm;
	}

	if (!sample_temperatures_locked(core_mc, &trim7_mc, &raw_sub_mc)) {
		bcap.sensor_err_cnt++;
		bcap.sub_ema_inited = false;
		release_all_caps_locked();
		bcap.fast_mode = false;
		goto rearm;
	}

	sub_ema_mc = update_sub_ema_locked(raw_sub_mc, now_ns);

	zone = select_zone(bcap.last_zone, sub_ema_mc, &zcfg);
	bcap.last_zone = zone;
	bcap.last_t7_mc = trim7_mc;
	memcpy(bcap.last_core_mc, core_mc, sizeof(core_mc));

	ff_active = ff_enable && !ff_observe_only;
	eff_delay_ms = zcfg.delay_ms;
	eff_recover_ms = zcfg.recover_ms;

	/* Zone-gated streaming pre-emption: Z0 halves delay, Z1 -> 0ms */
	if (ff_active && zone >= 0 && bcap.last_active_cnt >= 3 &&
	    bcap.mode == FF_MODE_STREAM)
		eff_delay_ms = (zone >= 1) ? 0U : (zcfg.delay_ms / 2U);

	was_fast = READ_ONCE(bcap.fast_mode);

	/* Per-core voting on APC1 (c3..c7) */
	for (i = 3; i < NUM_CPUS; i++) {
		int eff_trip = zcfg.trip_mc + ((i == 7) ? c7_trip_offset_mc : 0);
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
		if (core_mc[i] >= eff_trip - (was_fast ? 9000 : 6000) || v > 0)
			need_fast = true;
	}

	new_lit = compute_little_level(bcap.level_little, sub_ema_mc);

	prev_apc1 = bcap.level_apc1;
	prev_lit = bcap.level_little;

	/* Strict 1:1 lockstep on APC1 (mid + big) */
	apply_cluster_level(&bcap.cl[1], new_apc1);
	apply_cluster_level(&bcap.cl[2], new_apc1);
	apply_cluster_level(&bcap.cl[0], new_lit);

	bcap.level_apc1 = new_apc1;
	bcap.level_little = new_lit;

	bcap.apc1_hits[apc1_hit_idx(new_apc1)]++;
	bcap.lit_lvl_hits[lit_hit_idx(new_lit)]++;

	if (new_apc1 != prev_apc1 || new_lit != prev_lit)
		log_step_locked(prev_apc1, prev_lit);

	{
		int sub_fast_margin = was_fast ? 6000 : 4000;

		if (zone >= 0 || sub_ema_mc >= zone_sub_mc[0] - sub_fast_margin ||
		    new_apc1 > 0 || new_lit > 0)
			need_fast = true;
		WRITE_ONCE(bcap.fast_mode, need_fast);
#ifdef CONFIG_SCHED_WALT
		if (!need_fast && (was_fast || !atomic64_read(&bcap.last_walt_kick_ns)))
			atomic64_set(&bcap.last_walt_kick_ns,
				     READ_ONCE(bcap.last_walt_ws));
#endif
	}

rearm:
	if (enable && !bcap.suspended) {
		if (READ_ONCE(bcap.fast_mode)) {
			unsigned int ms = max(READ_ONCE(fast_poll_ms), 4U);
			unsigned long delay_jiffies =
				max_t(unsigned long, msecs_to_jiffies(ms), 1UL);

#ifndef CONFIG_SCHED_WALT
			timer_delete(&bcap.cold_timer);
#endif
			mod_timer(&bcap.fast_timer, jiffies + delay_jiffies);
		} else {
			timer_delete(&bcap.fast_timer);
#ifdef CONFIG_SCHED_WALT
			/* Cold mode is driven by m2381_burst_cap_on_walt_window(). */
#else
			{
				unsigned int ms = max(READ_ONCE(slow_poll_ms), 8U);
				unsigned long delay_jiffies =
					max_t(unsigned long, msecs_to_jiffies(ms), 1UL);
				mod_timer(&bcap.cold_timer, jiffies + delay_jiffies);
			}
#endif
		}
	}

out_unlock:
	mutex_unlock(&bcap.lock);
}

/*
 * Called from walt_irq_work() after all rq locks are released on each
 * whole-SoC WALT window rollover (!is_migration). Drives cold-mode polling
 * strictly in phase with WALT rollovers with zero standalone timers and
 * zero idle wakeups, adapting to any WALT window length (8/12/16/20/32ms)
 * to stay near slow_poll_ms (default 40ms).
 */
void m2381_burst_cap_on_walt_window(u64 window_start, u32 window_ns)
{
	struct kthread_worker *worker;
	u64 target_ns, thresh_ns, prev;

	WRITE_ONCE(bcap.last_walt_ws, window_start);

	if (!READ_ONCE(enable) || READ_ONCE(bcap.suspended) ||
	    READ_ONCE(bcap.fast_mode))
		return;

	worker = smp_load_acquire(&bcap.worker);
	if (unlikely(!worker))
		return;

	target_ns = (u64)max(READ_ONCE(slow_poll_ms), 8U) * NSEC_PER_MSEC;
	thresh_ns = (target_ns > (window_ns >> 1)) ?
		    (target_ns - (window_ns >> 1)) : 0;

	prev = atomic64_read(&bcap.last_walt_kick_ns);
	if (window_start >= prev && (window_start - prev) < thresh_ns)
		return;

	if (atomic64_cmpxchg(&bcap.last_walt_kick_ns, prev, window_start) == prev)
		kthread_queue_work(worker, &bcap.poll_work);
}

static void poll_timer_cb(struct timer_list *t)
{
	struct kthread_worker *worker = smp_load_acquire(&bcap.worker);

	if (READ_ONCE(enable) && !READ_ONCE(bcap.suspended) && worker)
		kthread_queue_work(worker, &bcap.poll_work);
}

static void bcap_cancel_timers_sync(void)
{
	timer_delete_sync(&bcap.fast_timer);
#ifndef CONFIG_SCHED_WALT
	timer_delete_sync(&bcap.cold_timer);
#endif
}

static void bcap_kick_cold_locked(void)
{
	WRITE_ONCE(bcap.fast_mode, false);
	timer_delete(&bcap.fast_timer);
#ifdef CONFIG_SCHED_WALT
	atomic64_set(&bcap.last_walt_kick_ns, 0);
#else
	{
		unsigned int ms = max(READ_ONCE(slow_poll_ms), 8U);
		unsigned long delay_jiffies =
			max_t(unsigned long, msecs_to_jiffies(ms), 1UL);
		mod_timer(&bcap.cold_timer, jiffies + delay_jiffies);
	}
#endif
}

/* ---------------- Sysfs enable & status ---------------- */

static int param_set_enable(const char *val, const struct kernel_param *kp)
{
	bool new_val, prev;
	int ret;

	ret = kstrtobool(val, &new_val);
	if (ret)
		return ret;

	mutex_lock(&bcap.lock);
	prev = enable;
	enable = new_val;
	if (!bcap.worker) {
		mutex_unlock(&bcap.lock);
		return 0;
	}
	if (!new_val && prev) {
		WRITE_ONCE(bcap.fast_mode, false);
		release_all_caps_locked();
		mutex_unlock(&bcap.lock);
		bcap_cancel_timers_sync();
		kthread_flush_work(&bcap.poll_work);
		bcap_cancel_timers_sync();
		pr_info("disabled; all caps released\n");
	} else if (new_val && !prev) {
		bcap.sub_ema_inited = false;
		bcap.ema_inited = false;
		if (!bcap.suspended)
			kthread_queue_work(bcap.worker, &bcap.poll_work);
		mutex_unlock(&bcap.lock);
		pr_info("enabled\n");
	} else {
		mutex_unlock(&bcap.lock);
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
			 "enable=%d ff=%d obs=%d use_t7=%d ready=%d susp=%d fast=%d\n"
			 "mid=L%d(%u) big=L%d(%u) lit=L%d(%u)\n"
			 "sub=Z%d t7=%d ema=%d cores=[%d,%d,%d,%d,%d,%d,%d,%d]\n"
			 "act=%u bw=%u(d=%u/l=%u) ema_bw=%u mode=%s p=%u\n"
			 "hits: apc1=L0:%llu/L2:%llu/L4:%llu lit=L0:%llu/L2:%llu/L4:%llu err=%llu\n",
			 enable, ff_enable, ff_observe_only, use_t7,
			 bcap.ready, bcap.suspended, bcap.fast_mode,
			 bcap.level_apc1, cluster_level_khz(&bcap.cl[1], bcap.level_apc1),
			 bcap.level_apc1, cluster_level_khz(&bcap.cl[2], bcap.level_apc1),
			 bcap.level_little, cluster_level_khz(&bcap.cl[0], bcap.level_little),
			 bcap.last_zone, bcap.last_t7_mc, bcap.sub_ema_mc,
			 bcap.last_core_mc[0], bcap.last_core_mc[1],
			 bcap.last_core_mc[2], bcap.last_core_mc[3],
			 bcap.last_core_mc[4], bcap.last_core_mc[5],
			 bcap.last_core_mc[6], bcap.last_core_mc[7],
			 bcap.last_active_cnt, bcap.last_bw_mbps,
			 bcap.last_ddr_mbps, bcap.last_llcc_mbps,
			 bcap.ema_bw, ff_mode_names[bcap.mode], bcap.last_p_apc1,
			 bcap.apc1_hits[0], bcap.apc1_hits[1], bcap.apc1_hits[2],
			 bcap.lit_lvl_hits[0], bcap.lit_lvl_hits[1], bcap.lit_lvl_hits[2],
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
		mutex_lock(&bcap.lock);
		WRITE_ONCE(bcap.suspended, true);
		WRITE_ONCE(bcap.fast_mode, false);
		release_all_caps_locked();
		mutex_unlock(&bcap.lock);
		bcap_cancel_timers_sync();
		kthread_flush_work(&bcap.poll_work);
		bcap_cancel_timers_sync();
		break;
	case PM_POST_SUSPEND:
		mutex_lock(&bcap.lock);
		WRITE_ONCE(bcap.suspended, false);
		bcap.sub_ema_inited = false;
		bcap.ema_inited = false;
		if (enable)
			bcap_kick_cold_locked();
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

	{
		struct kthread_worker *worker =
			kthread_create_worker(0, "m2381_bcap");

		if (IS_ERR(worker)) {
			int err = PTR_ERR(worker);

			pr_err("failed to create kthread_worker: %d\n", err);
			return err;
		}
		set_user_nice(worker->task, -10);
		kthread_init_work(&bcap.poll_work, poll_work_fn);

		timer_setup(&bcap.fast_timer, poll_timer_cb, 0);
#ifndef CONFIG_SCHED_WALT
		timer_setup(&bcap.cold_timer, poll_timer_cb, TIMER_DEFERRABLE);
#endif

		bcap.pm_nb.notifier_call = bcap_pm_notify;
		register_pm_notifier(&bcap.pm_nb);

		atomic64_set(&bcap.last_walt_kick_ns, 0);
		smp_store_release(&bcap.worker, worker);
		if (enable) {
			mutex_lock(&bcap.lock);
			bcap_kick_cold_locked();
			mutex_unlock(&bcap.lock);
		}
	}

	pr_info("registered (built-in dual-channel thermal cap, ff=%d)\n", ff_enable);
	return 0;
}
late_initcall(m2381_burst_cap_init);
