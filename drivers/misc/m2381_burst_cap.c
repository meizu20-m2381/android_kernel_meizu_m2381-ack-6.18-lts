// SPDX-License-Identifier: GPL-2.0
/*
 * m2381_burst_cap.c - Proactive substrate-modulated OPP step-down cap
 *
 * Target: Meizu 20 (M2381, SM8550 / Kalama, ACK 6.18 LTS)
 *
 * Design (V4 - Run 6 lockstep + 2-OPP stride L0/L2/L4):
 *  - Virtual substrate temperature:
 *      t7   = 0.5 * avg(cpuss-0..3) + 0.5 * avg(7 coolest CPU cores)
 *      virt = 0.5 * avg(cpuss-0..3) + 0.5 * avg(all 8 CPU cores)
 *  - Mid/Big coupled clusters (c3-c6 + c7, shared APC1 rail):
 *      Strict lockstep by default (mid_lag_on_c7_only=false) to avoid APC1
 *      shared-rail voltage/frequency back-pulling. Per-core overheat voting
 *      (c3..c7) modulated by t7 4-zone table with big_step_opps=2 (skipping
 *      L1 and L3: L0 <-> L2 <-> L4). Prime core c7 uses +c7_trip_offset_mc
 *      (+3C) to avoid zero-LMH false capping. Substrate floor is off by default
 *      (floor_level_big=0).
 *  - Soft zone decay:
 *      When t7 drops to a cooler zone and vote[i] > z_max, allow recovery
 *      once core temp <= eff_trip - soft_decay_margin_mc (2C).
 *  - Little cluster (c0-c2):
 *      Driven directly by t7 with hysteresis (L1 69/66C, L2 75/72C) and
 *      independent max_drop_little cap (default 2 -> 1785 MHz).
 *  - Enforcement:
 *      FREQ_QOS_MAX per cpufreq policy (coexists cleanly with thermal-engine-v2).
 *  - Polling:
 *      hrtimer + high-priority kthread_worker; 4 ms fast mode when hot/active,
 *      50 ms slow mode when cool/idle, paused on system suspend.
 */

#include <linux/cpufreq.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/ratelimit.h>
#include <linux/sort.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/version.h>

#define CAP_TAG			"m2381_burst_cap"
#define CLAMP_COMPAT_PATH	"/sys/devices/system/cpu/cpufreq/cur_freq_clamp_to_max"
#define NUM_CLUSTERS		3
#define NUM_CPUS	8
#define NUM_CPUSS	4
#define NUM_ZONES	4
#define MAX_OPPS	32

/* Cluster representative CPUs on SM8550 (M2381): 0-2 little, 3-6 mid, 7 big */
static const int cluster_cpus[NUM_CLUSTERS] = { 0, 3, 7 };
static const char * const cpuss_names[NUM_CPUSS] = {
	"cpuss-0", "cpuss-1", "cpuss-2", "cpuss-3"
};
static const char * const core_tz_names[NUM_CPUS - 1] = {
	"cpu-0-0", "cpu-0-1", "cpu-0-2",
	"cpu-1-0", "cpu-1-2", "cpu-1-4", "cpu-1-6"
};
static const char * const c7_tz_names[3] = {
	"cpu-1-8", "cpu-1-9", "cpu-1-10"
};

/* ---------------- Tunable module parameters (sysfs) ---------------- */

static bool enable = true;
static bool use_t7 = true;
module_param(use_t7, bool, 0644);
MODULE_PARM_DESC(use_t7, "1: use trimmed 7-core t7 (default), 0: use 8-core virt");

static bool log_transitions = true;
module_param(log_transitions, bool, 0644);
MODULE_PARM_DESC(log_transitions, "Log every OPP step-down/step-up transition with temps and reason");

static unsigned int fast_poll_ms = 4;
module_param(fast_poll_ms, uint, 0644);
MODULE_PARM_DESC(fast_poll_ms, "Fast polling period (ms) when hot or capped");

static unsigned int slow_poll_ms = 50;
module_param(slow_poll_ms, uint, 0644);
MODULE_PARM_DESC(slow_poll_ms, "Slow polling period (ms) when cool and uncapped");

static int fast_enter_sub_mc = 60000;
module_param(fast_enter_sub_mc, int, 0644);
MODULE_PARM_DESC(fast_enter_sub_mc, "Substrate temp (mC) to enter fast polling");

static int fast_enter_core_mc = 80000;
module_param(fast_enter_core_mc, int, 0644);
MODULE_PARM_DESC(fast_enter_core_mc, "Any core temp (mC) to enter fast polling");

static unsigned int max_drop_big = 4;
module_param(max_drop_big, uint, 0644);
MODULE_PARM_DESC(max_drop_big, "Max OPP step-down level for coupled mid+big clusters");

static unsigned int big_step_opps = 2;
module_param(big_step_opps, uint, 0644);
MODULE_PARM_DESC(big_step_opps, "OPP stride per vote step for mid+big clusters (2 = L0<->L2<->L4)");

static unsigned int max_drop_little = 2;
module_param(max_drop_little, uint, 0644);
MODULE_PARM_DESC(max_drop_little, "Max OPP step-down level for little cluster");

static int hyst_core_mc = 6000;
module_param(hyst_core_mc, int, 0644);
MODULE_PARM_DESC(hyst_core_mc, "Core temp hysteresis (mC) below T_trip for vote release");

static int c7_trip_offset_mc = 3000;
module_param(c7_trip_offset_mc, int, 0644);
MODULE_PARM_DESC(c7_trip_offset_mc, "Extra trip temp offset (mC) for prime core c7 above zone_trip_mc");

static bool mid_lag_on_c7_only = false;
module_param(mid_lag_on_c7_only, bool, 0644);
MODULE_PARM_DESC(mid_lag_on_c7_only, "Allow mid cluster to lag behind big when only c7 is voting (default 0 = lockstep)");

static int mid_lag_off_sub_mc = 79000;
module_param(mid_lag_off_sub_mc, int, 0644);
MODULE_PARM_DESC(mid_lag_off_sub_mc, "Substrate temp (mC) to disable mid_lag and force full lockstep");

static int mid_lag_on_sub_mc = 77000;
module_param(mid_lag_on_sub_mc, int, 0644);
MODULE_PARM_DESC(mid_lag_on_sub_mc, "Substrate temp (mC) below which mid_lag re-enables (hysteresis)");

static bool soft_zone_decay = true;
module_param(soft_zone_decay, bool, 0644);
MODULE_PARM_DESC(soft_zone_decay, "Allow votes above cooler zone_max_lvl to decay once core cools by margin");

static int soft_decay_margin_mc = 2000;
module_param(soft_decay_margin_mc, int, 0644);
MODULE_PARM_DESC(soft_decay_margin_mc, "Core temp margin (mC) below eff_trip required for soft zone decay");

static unsigned int floor_level_big = 0;
module_param(floor_level_big, uint, 0644);
MODULE_PARM_DESC(floor_level_big, "Substrate floor OPP level for big/mid (0 = disabled, default 0)");

static int floor_on_mc = 75000;
module_param(floor_on_mc, int, 0644);
MODULE_PARM_DESC(floor_on_mc, "Substrate temp (mC) to engage big/mid floor when floor_level_big > 0");

static int floor_off_mc = 71000;
module_param(floor_off_mc, int, 0644);
MODULE_PARM_DESC(floor_off_mc, "Substrate temp (mC) to release big/mid floor");

static int lit_l1_on_mc = 69000;
module_param(lit_l1_on_mc, int, 0644);
MODULE_PARM_DESC(lit_l1_on_mc, "Substrate temp (mC) to drop little cluster to L1");

static int lit_l1_off_mc = 66000;
module_param(lit_l1_off_mc, int, 0644);
MODULE_PARM_DESC(lit_l1_off_mc, "Substrate temp (mC) to restore little cluster to L0");

static int lit_l2_on_mc = 75000;
module_param(lit_l2_on_mc, int, 0644);
MODULE_PARM_DESC(lit_l2_on_mc, "Substrate temp (mC) to drop little cluster to L2");

static int lit_l2_off_mc = 72000;
module_param(lit_l2_off_mc, int, 0644);
MODULE_PARM_DESC(lit_l2_off_mc, "Substrate temp (mC) to restore little cluster from L2 to L1");

/* V4 4-zone substrate table (Run 6 verified + L0/L2/L4 2-OPP stride) */
static int zone_sub_mc[NUM_ZONES] = { 70000, 75000, 79000, 82000 };
static int zone_sub_cnt = NUM_ZONES;
module_param_array(zone_sub_mc, int, &zone_sub_cnt, 0644);
MODULE_PARM_DESC(zone_sub_mc, "4 substrate zone entry thresholds (mC)");

static int zone_trip_mc[NUM_ZONES] = { 91000, 91000, 91000, 90000 };
static int zone_trip_cnt = NUM_ZONES;
module_param_array(zone_trip_mc, int, &zone_trip_cnt, 0644);
MODULE_PARM_DESC(zone_trip_mc, "Per-core trip temp (mC) for each substrate zone (c3..c6; c7 adds offset)");

static int zone_delay_ms[NUM_ZONES] = { 32, 16, 12, 4 };
static int zone_delay_cnt = NUM_ZONES;
module_param_array(zone_delay_ms, int, &zone_delay_cnt, 0644);
MODULE_PARM_DESC(zone_delay_ms, "Pre-step delay (ms) for each substrate zone");

static int zone_cooldown_ms[NUM_ZONES] = { 60, 50, 40, 40 };
static int zone_cooldown_cnt = NUM_ZONES;
module_param_array(zone_cooldown_ms, int, &zone_cooldown_cnt, 0644);
MODULE_PARM_DESC(zone_cooldown_ms, "Post-step settling cooldown (ms) for each zone");

static int zone_max_lvl[NUM_ZONES] = { 2, 2, 4, 4 };
static int zone_max_cnt = NUM_ZONES;
module_param_array(zone_max_lvl, int, &zone_max_cnt, 0644);
MODULE_PARM_DESC(zone_max_lvl, "Max allowed big/mid OPP drop level per zone");

static int zone_recover_ms[NUM_ZONES] = { 100, 150, 200, 200 };
static int zone_recover_cnt = NUM_ZONES;
module_param_array(zone_recover_ms, int, &zone_recover_cnt, 0644);
MODULE_PARM_DESC(zone_recover_ms, "Sustained cool time (ms) to release 1 vote per zone");

/* ---------------- Runtime state ---------------- */

struct cluster_qos {
	int rep_cpu;
	struct freq_qos_request qos_req;
	bool qos_added;
	unsigned int opps_khz[MAX_OPPS]; /* descending: idx 0 = max freq */
	int num_opps;
	int cur_level;
	s32 cur_req_khz;
};

struct burst_cap_state {
	struct mutex lock;
	struct cluster_qos cl[NUM_CLUSTERS];

	/* Cached thermal zone handles */
	struct thermal_zone_device *tz_core[NUM_CPUS - 1];
	struct thermal_zone_device *tz_c7[3];
	struct thermal_zone_device *tz_cpuss[NUM_CPUSS];

	/* Scheduling & power management */
	struct kthread_worker *worker;
	struct kthread_work poll_work;
	struct hrtimer poll_timer;
	struct notifier_block pm_nb;
	bool stopping;
	bool suspended;
	bool fast_mode;
	u64 last_sample_ns;

	/* Per-core voting state (indices 3..7 used for mid+big) */
	int vote[NUM_CPUS];
	int hot_ms[NUM_CPUS];
	int cool_ms[NUM_CPUS];
	int cd_ms[NUM_CPUS];

	int floor_big;
	bool mid_lag_disabled;
	int level_mid;
	int level_big;
	int level_little;

	/* Last telemetry snapshot for sysfs status */
	int last_core_mc[NUM_CPUS];
	int last_cpuss_avg_mc;
	int last_virt_mc;
	int last_t7_mc;
	int last_sub_mc;
	int last_zone;
	u64 sample_cnt;
	u64 mid_lvl_hits[8];
	u64 big_lvl_hits[8];
	u64 lit_lvl_hits[4];
};

static struct burst_cap_state g_cap;

static int cmp_u32_desc(const void *a, const void *b)
{
	unsigned int va = *(const unsigned int *)a;
	unsigned int vb = *(const unsigned int *)b;

	if (va < vb)
		return 1;
	if (va > vb)
		return -1;
	return 0;
}

static int init_cluster_qos(struct cluster_qos *cl, int rep_cpu)
{
	struct cpufreq_policy *pol;
	struct cpufreq_frequency_table *pos;
	unsigned int tmp[MAX_OPPS];
	int n = 0, i, out = 0, ret;

	cl->rep_cpu = rep_cpu;
	cl->cur_level = 0;
	cl->cur_req_khz = FREQ_QOS_MAX_DEFAULT_VALUE;

	pol = cpufreq_cpu_get(rep_cpu);
	if (!pol) {
		pr_err(CAP_TAG ": cpufreq policy unavailable for cpu%d\n", rep_cpu);
		return -ENODEV;
	}

	if (pol->freq_table) {
		cpufreq_for_each_valid_entry(pos, pol->freq_table) {
			if (n < MAX_OPPS)
				tmp[n++] = pos->frequency;
		}
	}

	if (n == 0) {
		cpufreq_cpu_put(pol);
		pr_err(CAP_TAG ": empty freq_table for cpu%d\n", rep_cpu);
		return -EINVAL;
	}

	sort(tmp, n, sizeof(unsigned int), cmp_u32_desc, NULL);
	for (i = 0; i < n; i++) {
		if (out == 0 || tmp[i] != cl->opps_khz[out - 1])
			cl->opps_khz[out++] = tmp[i];
	}
	cl->num_opps = out;

	ret = freq_qos_add_request(&pol->constraints, &cl->qos_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	cpufreq_cpu_put(pol);
	if (ret < 0) {
		pr_err(CAP_TAG ": freq_qos_add_request failed for cpu%d: %d\n",
		       rep_cpu, ret);
		return ret;
	}

	cl->qos_added = true;
	pr_info(CAP_TAG ": cpu%d init %d OPPs (L0=%u L1=%u L2=%u kHz)\n",
		rep_cpu, cl->num_opps,
		cl->opps_khz[0],
		cl->num_opps > 1 ? cl->opps_khz[1] : cl->opps_khz[0],
		cl->num_opps > 2 ? cl->opps_khz[2] : cl->opps_khz[0]);
	return 0;
}

/*
 * Read /sys/devices/system/cpu/cpufreq/cur_freq_clamp_to_max (cached 500ms).
 * Returns true (compat enabled) if unreadable or non-zero; false if 0.
 */
static bool read_cur_freq_clamp_compat(void)
{
	static bool cached_compat = true;
	static u64 last_check_ns;
	u64 now_ns = ktime_get_ns();
	struct file *f;
	char buf[16];
	loff_t pos = 0;
	ssize_t n;
	int val = 1;

	if (last_check_ns && (now_ns - last_check_ns) < 500ULL * NSEC_PER_MSEC)
		return cached_compat;

	last_check_ns = now_ns;
	f = filp_open(CLAMP_COMPAT_PATH, O_RDONLY, 0);
	if (IS_ERR(f)) {
		cached_compat = true;
		return cached_compat;
	}

	n = kernel_read(f, buf, sizeof(buf) - 1, &pos);
	filp_close(f, NULL);
	if (n > 0) {
		buf[n] = '\0';
		if (!kstrtoint(strim(buf), 10, &val))
			cached_compat = (val != 0);
	}
	return cached_compat;
}

static void sync_scaling_cur_freq(struct cluster_qos *cl,
				  unsigned int target_khz,
				  unsigned int prev_cur_khz)
{
	struct cpufreq_policy *pol;
	unsigned int hw_khz, real_khz, cur_khz, min_khz, disp_khz;
	bool clamp_compat;

	/* Query live HW frequency (qcom_cpufreq_hw_get) after QoS update */
	hw_khz = cpufreq_get(cl->rep_cpu);
	real_khz = (hw_khz > 0) ? min(hw_khz, target_khz) : target_khz;

	pol = cpufreq_cpu_get(cl->rep_cpu);
	if (!pol)
		return;

	cur_khz = READ_ONCE(pol->cur);
	min_khz = READ_ONCE(pol->min);

	/* Only sync scaling_cur_freq if capping actually lowered the frequency */
	if (real_khz > 0 && (real_khz < prev_cur_khz || real_khz < cur_khz)) {
		clamp_compat = read_cur_freq_clamp_compat();
		disp_khz = clamp_compat ? max(real_khz, min_khz) : real_khz;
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
		if (level >= cl->num_opps)
			level = cl->num_opps - 1;
		target_khz = (s32)cl->opps_khz[level];
	}

	if (cl->cur_req_khz == target_khz && cl->cur_level == level)
		return;

	if (level > 0) {
		pol = cpufreq_cpu_get(cl->rep_cpu);
		if (pol) {
			prev_cur_khz = READ_ONCE(pol->cur);
			cpufreq_cpu_put(pol);
		}
	}

	freq_qos_update_request(&cl->qos_req, target_khz);
	cl->cur_level = level;
	cl->cur_req_khz = target_khz;

	if (level > 0)
		sync_scaling_cur_freq(cl, (unsigned int)target_khz, prev_cur_khz);
}

static void reset_state_locked(const char *reason)
{
	int i;
	int prev_mid = g_cap.level_mid;
	int prev_big = g_cap.level_big;
	int prev_lit = g_cap.level_little;

	for (i = 0; i < NUM_CPUS; i++) {
		g_cap.vote[i] = 0;
		g_cap.hot_ms[i] = 0;
		g_cap.cool_ms[i] = 0;
		g_cap.cd_ms[i] = 0;
	}
	g_cap.floor_big = 0;
	g_cap.mid_lag_disabled = false;
	g_cap.level_mid = 0;
	g_cap.level_big = 0;
	g_cap.level_little = 0;
	g_cap.last_zone = -1;
	g_cap.last_sample_ns = 0;

	for (i = 0; i < NUM_CLUSTERS; i++)
		apply_cluster_level(&g_cap.cl[i], 0);

	if (READ_ONCE(log_transitions) && (prev_mid > 0 || prev_big > 0 || prev_lit > 0))
		pr_info(CAP_TAG ": [STEP UP]   mid L%d->L0(%uMHz) big L%d->L0(%uMHz) lit L%d->L0(%uMHz) | reason=reset(%s)\n",
			prev_mid,
			g_cap.cl[1].num_opps > 0 ? g_cap.cl[1].opps_khz[0] / 1000 : 0,
			prev_big,
			g_cap.cl[2].num_opps > 0 ? g_cap.cl[2].opps_khz[0] / 1000 : 0,
			prev_lit,
			g_cap.cl[0].num_opps > 0 ? g_cap.cl[0].opps_khz[0] / 1000 : 0,
			reason ? reason : "unknown");
}

static int read_tz_cached(struct thermal_zone_device **slot, const char *name)
{
	int temp = 0;

	if (!*slot) {
		struct thermal_zone_device *tz = thermal_zone_get_zone_by_name(name);

		if (!IS_ERR(tz))
			*slot = tz;
	}
	if (!*slot)
		return -1;
	if (thermal_zone_get_temp(*slot, &temp))
		return -1;
	return temp;
}

static bool sample_temperatures(int core_mc[NUM_CPUS], int *cpuss_avg_out,
				int *virt_out, int *t7_out, int *hot_core_out)
{
	int i, c7a, c7b, c7c;
	int cpu_sum = 0, cpu_cnt = 0, max_core = -1;
	int cpuss_sum = 0, cpuss_cnt = 0;
	int cpuss_avg, cpu_avg, trim7_avg;

	for (i = 0; i < NUM_CPUS - 1; i++)
		core_mc[i] = read_tz_cached(&g_cap.tz_core[i], core_tz_names[i]);

	c7a = read_tz_cached(&g_cap.tz_c7[0], c7_tz_names[0]);
	c7b = read_tz_cached(&g_cap.tz_c7[1], c7_tz_names[1]);
	c7c = read_tz_cached(&g_cap.tz_c7[2], c7_tz_names[2]);
	core_mc[7] = max(c7a, max(c7b, c7c));

	for (i = 0; i < NUM_CPUS; i++) {
		if (core_mc[i] >= 0) {
			cpu_sum += core_mc[i];
			cpu_cnt++;
			if (core_mc[i] > max_core)
				max_core = core_mc[i];
		}
	}

	for (i = 0; i < NUM_CPUSS; i++) {
		int t = read_tz_cached(&g_cap.tz_cpuss[i], cpuss_names[i]);

		if (t >= 0) {
			cpuss_sum += t;
			cpuss_cnt++;
		}
	}

	if (cpu_cnt < 2 || cpuss_cnt == 0)
		return false;

	cpuss_avg = cpuss_sum / cpuss_cnt;
	cpu_avg = cpu_sum / cpu_cnt;
	trim7_avg = (cpu_sum - max_core) / (cpu_cnt - 1);

	*cpuss_avg_out = cpuss_avg;
	*virt_out = (cpuss_avg + cpu_avg) / 2;
	*t7_out = (cpuss_avg + trim7_avg) / 2;
	*hot_core_out = max_core;
	return true;
}

static int find_substrate_zone(int t_sub_mc)
{
	int z;

	for (z = NUM_ZONES - 1; z >= 0; z--) {
		if (t_sub_mc >= READ_ONCE(zone_sub_mc[z]))
			return z;
	}
	return -1;
}

static void schedule_next_poll_locked(void)
{
	unsigned int period_ms;

	if (g_cap.stopping || g_cap.suspended || !READ_ONCE(enable))
		return;

	period_ms = g_cap.fast_mode ? READ_ONCE(fast_poll_ms)
				    : READ_ONCE(slow_poll_ms);
	if (period_ms < 2)
		period_ms = 2;
	if (period_ms > 500)
		period_ms = 500;

	hrtimer_start(&g_cap.poll_timer, ms_to_ktime(period_ms),
		      HRTIMER_MODE_REL);
}

static void poll_work_fn(struct kthread_work *work)
{
	int core_mc[NUM_CPUS];
	int cpuss_avg, virt_mc, t7_mc, t_sub_mc, hot_core;
	int z, i, dt_ms;
	int t_trip, delay_ms, step_cd, z_max, rec_ms, hyst_mc;
	int c7_off_mc, decay_margin_mc, step, floor_lvl;
	bool use_soft_decay, lag_active;
	int new_mid, new_big, new_lit;
	int max_vote_all = 0, max_vote_mid = 0;
	int coupled_cap, lit_cap;
	int prev_mid, prev_big, prev_lit, prev_floor;
	u32 vote_up_mask = 0, vote_dn_mask = 0, soft_dn_mask = 0;
	u64 now_ns;

	mutex_lock(&g_cap.lock);
	if (g_cap.stopping || g_cap.suspended || !READ_ONCE(enable)) {
		mutex_unlock(&g_cap.lock);
		return;
	}

	now_ns = ktime_get_ns();
	if (g_cap.last_sample_ns == 0) {
		dt_ms = READ_ONCE(fast_poll_ms);
	} else {
		u64 delta_ms = (now_ns - g_cap.last_sample_ns) / NSEC_PER_MSEC;

		if (delta_ms > 500) {
			/* Long gap (e.g., slow mode transition): clear stale hot timers */
			for (i = 0; i < NUM_CPUS; i++)
				g_cap.hot_ms[i] = 0;
			dt_ms = READ_ONCE(fast_poll_ms);
		} else {
			dt_ms = clamp_t(int, (int)delta_ms, 1, 200);
		}
	}
	g_cap.last_sample_ns = now_ns;

	if (!sample_temperatures(core_mc, &cpuss_avg, &virt_mc, &t7_mc, &hot_core)) {
		/* Fail-open: never leave CPU capped if sensors fail */
		reset_state_locked("sensor_fail");
		g_cap.fast_mode = false;
		schedule_next_poll_locked();
		mutex_unlock(&g_cap.lock);
		return;
	}

	t_sub_mc = READ_ONCE(use_t7) ? t7_mc : virt_mc;
	z = find_substrate_zone(t_sub_mc);

	/* Save snapshot for sysfs status */
	for (i = 0; i < NUM_CPUS; i++)
		g_cap.last_core_mc[i] = core_mc[i];
	g_cap.last_cpuss_avg_mc = cpuss_avg;
	g_cap.last_virt_mc = virt_mc;
	g_cap.last_t7_mc = t7_mc;
	g_cap.last_sub_mc = t_sub_mc;
	g_cap.last_zone = z;
	g_cap.sample_cnt++;

	/* Optional substrate efficiency floor hysteresis for mid+big (default 0 = off) */
	prev_floor = g_cap.floor_big;
	step = clamp_t(int, (int)READ_ONCE(big_step_opps), 1, 4);
	floor_lvl = clamp_t(int, (int)READ_ONCE(floor_level_big), 0,
			    (int)READ_ONCE(max_drop_big));
	floor_lvl = (floor_lvl / step) * step;
	if (floor_lvl == 0)
		g_cap.floor_big = 0;
	else if (t_sub_mc >= READ_ONCE(floor_on_mc))
		g_cap.floor_big = floor_lvl;
	else if (t_sub_mc < READ_ONCE(floor_off_mc))
		g_cap.floor_big = 0;

	/* Hysteresis latch for mid_lag_on_c7_only (prevents 79C boundary chatter) */
	if (t_sub_mc >= READ_ONCE(mid_lag_off_sub_mc))
		g_cap.mid_lag_disabled = true;
	else if (t_sub_mc < READ_ONCE(mid_lag_on_sub_mc))
		g_cap.mid_lag_disabled = false;

	/* Independent little cluster control driven directly by substrate temp */
	new_lit = g_cap.level_little;
	if (new_lit == 0) {
		if (t_sub_mc >= READ_ONCE(lit_l2_on_mc))
			new_lit = 2;
		else if (t_sub_mc >= READ_ONCE(lit_l1_on_mc))
			new_lit = 1;
	} else if (new_lit == 1) {
		if (t_sub_mc >= READ_ONCE(lit_l2_on_mc))
			new_lit = 2;
		else if (t_sub_mc < READ_ONCE(lit_l1_off_mc))
			new_lit = 0;
	} else {
		if (t_sub_mc < READ_ONCE(lit_l1_off_mc))
			new_lit = 0;
		else if (t_sub_mc < READ_ONCE(lit_l2_off_mc))
			new_lit = 1;
	}

	/* Per-core voting for mid (c3..c6) and big (c7 with independent offset) */
	hyst_mc = READ_ONCE(hyst_core_mc);
	c7_off_mc = READ_ONCE(c7_trip_offset_mc);
	use_soft_decay = READ_ONCE(soft_zone_decay);
	decay_margin_mc = READ_ONCE(soft_decay_margin_mc);
	if (z >= 0) {
		t_trip = READ_ONCE(zone_trip_mc[z]);
		delay_ms = READ_ONCE(zone_delay_ms[z]);
		step_cd = READ_ONCE(zone_cooldown_ms[z]);
		z_max = READ_ONCE(zone_max_lvl[z]);
		rec_ms = READ_ONCE(zone_recover_ms[z]);
	} else {
		t_trip = 999000;
		delay_ms = 999999;
		step_cd = 50;
		z_max = 0;
		rec_ms = READ_ONCE(zone_recover_ms[0]);
	}

	coupled_cap = min3((int)READ_ONCE(max_drop_big),
			   g_cap.cl[1].num_opps - 1,
			   g_cap.cl[2].num_opps - 1);
	if (coupled_cap < 0)
		coupled_cap = 0;
	coupled_cap = (coupled_cap / step) * step;
	if (z_max > coupled_cap)
		z_max = coupled_cap;
	z_max = (z_max / step) * step;

	for (i = 3; i < NUM_CPUS; i++) {
		int tc = core_mc[i];
		int eff_trip = t_trip + (i == 7 ? c7_off_mc : 0);
		bool normal_cool, soft_cool;

		if (g_cap.cd_ms[i] > 0)
			g_cap.cd_ms[i] = max(0, g_cap.cd_ms[i] - dt_ms);

		if (z >= 0 && tc >= eff_trip) {
			g_cap.cool_ms[i] = 0;
			if (g_cap.cd_ms[i] == 0 && g_cap.vote[i] < z_max) {
				g_cap.hot_ms[i] += dt_ms;
				if (delay_ms <= 0 || g_cap.hot_ms[i] >= delay_ms) {
					g_cap.vote[i] = min(z_max, g_cap.vote[i] + step);
					vote_up_mask |= BIT(i);
					g_cap.hot_ms[i] = 0;
					g_cap.cd_ms[i] = step_cd;
				}
			}
		} else {
			g_cap.hot_ms[i] = 0;
			normal_cool = (z < 0) || (tc >= 0 && tc <= eff_trip - hyst_mc);
			soft_cool = use_soft_decay && (g_cap.vote[i] > z_max) &&
				    (tc >= 0 && tc <= eff_trip - decay_margin_mc);
			if (normal_cool || soft_cool) {
				g_cap.cool_ms[i] += dt_ms;
				if (g_cap.cool_ms[i] >= rec_ms) {
					if (g_cap.vote[i] > 0) {
						g_cap.vote[i] = max(0, g_cap.vote[i] - step);
						vote_dn_mask |= BIT(i);
						if (!normal_cool && soft_cool)
							soft_dn_mask |= BIT(i);
					}
					g_cap.cool_ms[i] = 0;
				}
			} else {
				g_cap.cool_ms[i] = 0;
			}
		}

		if (g_cap.vote[i] > max_vote_all)
			max_vote_all = g_cap.vote[i];
		if (i < 7 && g_cap.vote[i] > max_vote_mid)
			max_vote_mid = g_cap.vote[i];
	}

	new_big = clamp(max(max_vote_all, g_cap.floor_big), 0, coupled_cap);
	lag_active = READ_ONCE(mid_lag_on_c7_only) && !g_cap.mid_lag_disabled &&
		     (max_vote_mid == 0) && (g_cap.vote[7] > 0);
	if (lag_active)
		new_mid = clamp(max(g_cap.floor_big, new_big - step), 0, coupled_cap);
	else
		new_mid = new_big;

	lit_cap = min((int)READ_ONCE(max_drop_little), g_cap.cl[0].num_opps - 1);
	if (lit_cap < 0)
		lit_cap = 0;
	new_lit = clamp(new_lit, 0, lit_cap);

	prev_mid = g_cap.level_mid;
	prev_big = g_cap.level_big;
	prev_lit = g_cap.level_little;
	g_cap.level_mid = new_mid;
	g_cap.level_big = new_big;
	g_cap.level_little = new_lit;

	/* Apply semi-coupled mid (cl[1]) + big (cl[2]) and independent little (cl[0]) */
	apply_cluster_level(&g_cap.cl[1], new_mid);
	apply_cluster_level(&g_cap.cl[2], new_big);
	apply_cluster_level(&g_cap.cl[0], new_lit);

	if (new_mid < ARRAY_SIZE(g_cap.mid_lvl_hits))
		g_cap.mid_lvl_hits[new_mid]++;
	if (new_big < ARRAY_SIZE(g_cap.big_lvl_hits))
		g_cap.big_lvl_hits[new_big]++;
	if (new_lit < ARRAY_SIZE(g_cap.lit_lvl_hits))
		g_cap.lit_lvl_hits[new_lit]++;

	if (READ_ONCE(log_transitions) &&
	    (new_mid != prev_mid || new_big != prev_big || new_lit != prev_lit)) {
		char rsn[192];
		int rlen = 0;
		const char *act;
		bool any_down = (new_mid > prev_mid) || (new_big > prev_big) || (new_lit > prev_lit);
		bool any_up = (new_mid < prev_mid) || (new_big < prev_big) || (new_lit < prev_lit);

		if (any_down && any_up)
			act = "[STEP MIX] ";
		else if (any_down)
			act = "[STEP DOWN]";
		else
			act = "[STEP UP]  ";

		if (new_big > prev_big) {
			if (vote_up_mask) {
				bool first = true;

				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, "big:vote(");
				for (i = 3; i < NUM_CPUS; i++) {
					if (vote_up_mask & BIT(i)) {
						rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
							"%sc%d:%dC", first ? "" : ",", i, core_mc[i] / 1000);
						first = false;
					}
				}
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					">=%d/%dC,d=%dms)", t_trip / 1000,
					(t_trip + c7_off_mc) / 1000, delay_ms);
			} else if (g_cap.floor_big > prev_floor) {
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					"big:floor_on(sub>=%dC)", READ_ONCE(floor_on_mc) / 1000);
			} else {
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, "big:cap_down");
			}
		} else if (new_big < prev_big) {
			if (vote_dn_mask) {
				bool first = true;

				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					z < 0 ? "big:zone_exit(" :
					(soft_dn_mask ? "big:z_decay(" : "big:cool("));
				for (i = 3; i < NUM_CPUS; i++) {
					if (vote_dn_mask & BIT(i)) {
						rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
							"%sc%d:%dC", first ? "" : ",", i, core_mc[i] / 1000);
						first = false;
					}
				}
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, ")");
			} else if (g_cap.floor_big < prev_floor) {
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					"big:floor_off(sub<%dC)", READ_ONCE(floor_off_mc) / 1000);
			} else {
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, "big:cap_up");
			}
		}

		if (new_mid != prev_mid && new_big == prev_big) {
			if (rlen > 0)
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, " ");
			rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
				"mid:%s", lag_active ? "lag_on" : "lockstep");
		} else if (lag_active && new_mid < new_big) {
			if (rlen > 0)
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, " ");
			rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, "mid:lag");
		}

		if (new_lit != prev_lit) {
			if (rlen > 0)
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen, " ");
			if (new_lit > prev_lit)
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					"lit:sub>=%dC",
					(new_lit >= 2 ? READ_ONCE(lit_l2_on_mc) : READ_ONCE(lit_l1_on_mc)) / 1000);
			else
				rlen += scnprintf(rsn + rlen, sizeof(rsn) - rlen,
					"lit:sub<%dC",
					(new_lit == 0 ? READ_ONCE(lit_l1_off_mc) : READ_ONCE(lit_l2_off_mc)) / 1000);
		}

		pr_info(CAP_TAG ": %s mid L%d->L%d(%uMHz) big L%d->L%d(%uMHz) lit L%d->L%d(%uMHz) | reason=%s | sub=%d.%dC(t7:%d.%d virt:%d.%d cpuss:%d.%d z=%d) | temp(C)=c0:%d c1:%d c2:%d c3:%d c4:%d c5:%d c6:%d c7:%d | votes=%d/%d/%d/%d/%d\n",
			act,
			prev_mid, new_mid,
			g_cap.cl[1].opps_khz[new_mid] / 1000,
			prev_big, new_big,
			g_cap.cl[2].opps_khz[new_big] / 1000,
			prev_lit, new_lit,
			g_cap.cl[0].opps_khz[new_lit] / 1000,
			rsn,
			t_sub_mc / 1000, abs(t_sub_mc % 1000) / 100,
			t7_mc / 1000, abs(t7_mc % 1000) / 100,
			virt_mc / 1000, abs(virt_mc % 1000) / 100,
			cpuss_avg / 1000, abs(cpuss_avg % 1000) / 100, z,
			core_mc[0] / 1000, core_mc[1] / 1000, core_mc[2] / 1000,
			core_mc[3] / 1000, core_mc[4] / 1000, core_mc[5] / 1000,
			core_mc[6] / 1000, core_mc[7] / 1000,
			g_cap.vote[3], g_cap.vote[4], g_cap.vote[5],
			g_cap.vote[6], g_cap.vote[7]);
	}

	/* Dual-rate mode decision: fast 4ms when hot/capped, slow 50ms when cool/idle */
	g_cap.fast_mode = (new_mid > 0 || new_big > 0 || new_lit > 0 ||
			   t_sub_mc >= READ_ONCE(fast_enter_sub_mc) ||
			   hot_core >= READ_ONCE(fast_enter_core_mc));

	schedule_next_poll_locked();
	mutex_unlock(&g_cap.lock);
}

static enum hrtimer_restart poll_timer_cb(struct hrtimer *timer)
{
	if (!READ_ONCE(g_cap.stopping) && !READ_ONCE(g_cap.suspended) &&
	    READ_ONCE(enable) && g_cap.worker)
		kthread_queue_work(g_cap.worker, &g_cap.poll_work);

	return HRTIMER_NORESTART;
}

static int burst_cap_pm_notify(struct notifier_block *nb,
			       unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
		mutex_lock(&g_cap.lock);
		WRITE_ONCE(g_cap.suspended, true);
		hrtimer_cancel(&g_cap.poll_timer);
		mutex_unlock(&g_cap.lock);

		if (g_cap.worker)
			kthread_flush_work(&g_cap.poll_work);

		mutex_lock(&g_cap.lock);
		reset_state_locked("suspend");
		g_cap.fast_mode = false;
		mutex_unlock(&g_cap.lock);
		break;

	case PM_POST_SUSPEND:
		mutex_lock(&g_cap.lock);
		WRITE_ONCE(g_cap.suspended, false);
		g_cap.fast_mode = false;
		schedule_next_poll_locked();
		mutex_unlock(&g_cap.lock);
		break;
	}
	return NOTIFY_OK;
}

/* ---------------- Custom sysfs parameter callbacks ---------------- */

static int enable_param_set(const char *val, const struct kernel_param *kp)
{
	bool prev = enable;
	int ret;

	ret = param_set_bool(val, kp);
	if (ret || prev == enable)
		return ret;

	if (!g_cap.worker)
		return 0;

	if (!enable) {
		mutex_lock(&g_cap.lock);
		hrtimer_cancel(&g_cap.poll_timer);
		mutex_unlock(&g_cap.lock);

		kthread_flush_work(&g_cap.poll_work);

		mutex_lock(&g_cap.lock);
		reset_state_locked("disable");
		g_cap.fast_mode = false;
		mutex_unlock(&g_cap.lock);
		pr_info(CAP_TAG ": disabled, all FREQ_QOS_MAX caps released\n");
	} else {
		mutex_lock(&g_cap.lock);
		g_cap.fast_mode = false;
		schedule_next_poll_locked();
		mutex_unlock(&g_cap.lock);
		pr_info(CAP_TAG ": enabled\n");
	}
	return 0;
}

static const struct kernel_param_ops enable_param_ops = {
	.set = enable_param_set,
	.get = param_get_bool,
};
module_param_cb(enable, &enable_param_ops, &enable, 0644);
MODULE_PARM_DESC(enable, "Master enable switch (0 immediately releases all caps)");

static int status_param_get(char *buf, const struct kernel_param *kp)
{
	int len = 0;

	mutex_lock(&g_cap.lock);
	len += sysfs_emit_at(buf, len,
		"enable=%d mode=%s metric=%s zone=%d samples=%llu\n",
		enable ? 1 : 0,
		g_cap.fast_mode ? "FAST" : "SLOW",
		use_t7 ? "t7" : "virt",
		g_cap.last_zone,
		g_cap.sample_cnt);
	len += sysfs_emit_at(buf, len,
		"sub=%d.%dC t7=%d.%dC virt=%d.%dC cpuss_avg=%d.%dC\n",
		g_cap.last_sub_mc / 1000, abs(g_cap.last_sub_mc % 1000) / 100,
		g_cap.last_t7_mc / 1000, abs(g_cap.last_t7_mc % 1000) / 100,
		g_cap.last_virt_mc / 1000, abs(g_cap.last_virt_mc % 1000) / 100,
		g_cap.last_cpuss_avg_mc / 1000,
		abs(g_cap.last_cpuss_avg_mc % 1000) / 100);
	len += sysfs_emit_at(buf, len,
		"cores(C)=c0:%d c1:%d c2:%d c3:%d c4:%d c5:%d c6:%d c7:%d\n",
		g_cap.last_core_mc[0] / 1000, g_cap.last_core_mc[1] / 1000,
		g_cap.last_core_mc[2] / 1000, g_cap.last_core_mc[3] / 1000,
		g_cap.last_core_mc[4] / 1000, g_cap.last_core_mc[5] / 1000,
		g_cap.last_core_mc[6] / 1000, g_cap.last_core_mc[7] / 1000);
	len += sysfs_emit_at(buf, len,
		"mid/big: L%d/L%d (floor=L%d, lag=%s, cap=%u/%u MHz) votes(c3..c7)=%d/%d/%d/%d/%d\n",
		g_cap.level_mid, g_cap.level_big, g_cap.floor_big,
		(mid_lag_on_c7_only && !g_cap.mid_lag_disabled) ? "ready" : "lockstep",
		g_cap.cl[1].num_opps > g_cap.level_mid ?
			g_cap.cl[1].opps_khz[g_cap.level_mid] / 1000 : 0,
		g_cap.cl[2].num_opps > g_cap.level_big ?
			g_cap.cl[2].opps_khz[g_cap.level_big] / 1000 : 0,
		g_cap.vote[3], g_cap.vote[4], g_cap.vote[5],
		g_cap.vote[6], g_cap.vote[7]);
	len += sysfs_emit_at(buf, len,
		"little:  L%d (cap=%u MHz)\n",
		g_cap.level_little,
		g_cap.cl[0].num_opps > g_cap.level_little ?
			g_cap.cl[0].opps_khz[g_cap.level_little] / 1000 : 0);
	len += sysfs_emit_at(buf, len,
		"mid_hits(L0..L5)=%llu/%llu/%llu/%llu/%llu/%llu\n",
		g_cap.mid_lvl_hits[0], g_cap.mid_lvl_hits[1],
		g_cap.mid_lvl_hits[2], g_cap.mid_lvl_hits[3],
		g_cap.mid_lvl_hits[4], g_cap.mid_lvl_hits[5]);
	len += sysfs_emit_at(buf, len,
		"big_hits(L0..L5)=%llu/%llu/%llu/%llu/%llu/%llu lit_hits(L0..L2)=%llu/%llu/%llu\n",
		g_cap.big_lvl_hits[0], g_cap.big_lvl_hits[1],
		g_cap.big_lvl_hits[2], g_cap.big_lvl_hits[3],
		g_cap.big_lvl_hits[4], g_cap.big_lvl_hits[5],
		g_cap.lit_lvl_hits[0], g_cap.lit_lvl_hits[1],
		g_cap.lit_lvl_hits[2]);
	mutex_unlock(&g_cap.lock);

	return len;
}

static const struct kernel_param_ops status_param_ops = {
	.get = status_param_get,
};
module_param_cb(status, &status_param_ops, NULL, 0444);
MODULE_PARM_DESC(status, "Live read-only telemetry and OPP hit counters");

/* ---------------- Module init / exit ---------------- */

static int __init m2381_burst_cap_init(void)
{
	int i, ret;

	mutex_init(&g_cap.lock);
	g_cap.last_zone = -1;

	for (i = 0; i < NUM_CLUSTERS; i++) {
		ret = init_cluster_qos(&g_cap.cl[i], cluster_cpus[i]);
		if (ret)
			goto err_qos;
	}

	g_cap.worker = kthread_create_worker(0, CAP_TAG);
	if (IS_ERR(g_cap.worker)) {
		ret = PTR_ERR(g_cap.worker);
		g_cap.worker = NULL;
		goto err_qos;
	}
	set_user_nice(g_cap.worker->task, -10);
	kthread_init_work(&g_cap.poll_work, poll_work_fn);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
	hrtimer_setup(&g_cap.poll_timer, poll_timer_cb,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
#else
	hrtimer_init(&g_cap.poll_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	g_cap.poll_timer.function = poll_timer_cb;
#endif

	g_cap.pm_nb.notifier_call = burst_cap_pm_notify;
	register_pm_notifier(&g_cap.pm_nb);

	if (READ_ONCE(enable)) {
		mutex_lock(&g_cap.lock);
		schedule_next_poll_locked();
		mutex_unlock(&g_cap.lock);
	}

	pr_info(CAP_TAG ": loaded V4 (metric=%s fast=%ums slow=%ums max_drop=%u/%u step=%u c7_off=+%dC floor=L%u(%d/%dC) lit=%d/%dC)\n",
		use_t7 ? "t7" : "virt", fast_poll_ms, slow_poll_ms,
		max_drop_big, max_drop_little, big_step_opps,
		c7_trip_offset_mc / 1000, floor_level_big,
		floor_on_mc / 1000, floor_off_mc / 1000,
		lit_l1_on_mc / 1000, lit_l2_on_mc / 1000);
	return 0;

err_qos:
	for (i = 0; i < NUM_CLUSTERS; i++) {
		if (g_cap.cl[i].qos_added) {
			freq_qos_remove_request(&g_cap.cl[i].qos_req);
			g_cap.cl[i].qos_added = false;
		}
	}
	return ret;
}

static void __exit m2381_burst_cap_exit(void)
{
	int i;

	unregister_pm_notifier(&g_cap.pm_nb);

	mutex_lock(&g_cap.lock);
	WRITE_ONCE(g_cap.stopping, true);
	hrtimer_cancel(&g_cap.poll_timer);
	mutex_unlock(&g_cap.lock);

	if (g_cap.worker) {
		kthread_flush_work(&g_cap.poll_work);
		kthread_destroy_worker(g_cap.worker);
		g_cap.worker = NULL;
	}

	mutex_lock(&g_cap.lock);
	reset_state_locked("unload");
	for (i = 0; i < NUM_CLUSTERS; i++) {
		if (g_cap.cl[i].qos_added) {
			freq_qos_remove_request(&g_cap.cl[i].qos_req);
			g_cap.cl[i].qos_added = false;
		}
	}
	mutex_unlock(&g_cap.lock);

	pr_info(CAP_TAG ": unloaded\n");
}

module_init(m2381_burst_cap_init);
module_exit(m2381_burst_cap_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("M2381");
MODULE_DESCRIPTION("Meizu 20 (SM8550) substrate-modulated proactive OPP burst cap");
MODULE_IMPORT_NS("ANDROID_GKI_VFS_internal_I_am_really_a_filesystem_and_am_NOT_a_driver");
