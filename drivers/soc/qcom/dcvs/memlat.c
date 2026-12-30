// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "qcom-memlat: " fmt

#include <linux/jump_label.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/cpu_pm.h>
#include <linux/cpu.h>
#include <linux/of_fdt.h>
#include <linux/of_device.h>
#include <linux/mutex.h>
#include <linux/cpu.h>
#include <linux/spinlock.h>
#include <linux/math64.h>
#ifdef CONFIG_ARM64_AMU_EXTN
#include <asm/cpufeature.h>
#include <asm/sysreg.h>
#endif
#include <trace/hooks/sched.h>
#include <linux/cpufreq.h>
#include <soc/qcom/dcvs.h>
#include <soc/qcom/pmu_lib.h>
#include <linux/scmi_protocol.h>
#include <linux/scmi_memlat.h>
#include "trace-dcvs.h"
#include "dcvs-map.h"

#define MAX_MEMLAT_GRPS	NUM_DCVS_HW_TYPES
#define FP_NAME		"memlat_fp"
#define MAX_SPM_WINDOW_SIZE 20U
#define MISS_DELTA_PCT_THRES 30U
#define SPM_CPU_FREQ_IGN 200U
#define LUT_MAX_ENTRIES			40U

#define ADAPTIVE_DEF_ENTER_IPM		250U
#define ADAPTIVE_DEF_EXIT_IPM		350U
#define ADAPTIVE_DEF_MIN_MISS		1000U
#define ADAPTIVE_DEF_MIN_CPU_MHZ	600U
#define ADAPTIVE_DEF_ENTER_STALL_PCT	20U
#define ADAPTIVE_DEF_EXIT_STALL_PCT	10U
#define ADAPTIVE_DEF_ENTER_IPC_X1000	0U
#define ADAPTIVE_DEF_EXIT_IPC_X1000	0U
#define ADAPTIVE_DEF_PERF_IPM_CEIL	0U
#define ADAPTIVE_PRIME_ENTER_STALL_PCT	0U
#define ADAPTIVE_PRIME_EXIT_STALL_PCT	0U
#define ADAPTIVE_PRIME_ENTER_IPC_X1000	1200U
#define ADAPTIVE_PRIME_EXIT_IPC_X1000	1600U
#define ADAPTIVE_DEF_UP_SAMPLES		2U
#define ADAPTIVE_DEF_DOWN_SAMPLES	6U
#define ADAPTIVE_LM_SRC_MHZ		1401U
#define ADAPTIVE_LM_ORIG_DDR_KHZ	1708000U
#define ADAPTIVE_LM_PERF_DDR_KHZ	2736000U

enum memlat_stall_src {
	STALL_SRC_NONE,
	STALL_SRC_DT_PMU,
	STALL_SRC_AMU,
};

enum memlat_vote_reason {
	MEMLAT_VOTE_FLOOR,
	MEMLAT_VOTE_NORMAL_IPM,
	MEMLAT_VOTE_ADAPTIVE_PERF,
	MEMLAT_VOTE_COMPUTE_WB,
	MEMLAT_VOTE_SPM_BOOST,
};

enum memlat_adaptive_state {
	ADAPTIVE_STATE_NORMAL,
	ADAPTIVE_STATE_PERF,
};

static const char * const memlat_reason_names[] = {
	[MEMLAT_VOTE_FLOOR] = "floor",
	[MEMLAT_VOTE_NORMAL_IPM] = "normal_ipm",
	[MEMLAT_VOTE_ADAPTIVE_PERF] = "adaptive_perf",
	[MEMLAT_VOTE_COMPUTE_WB] = "compute_wb",
	[MEMLAT_VOTE_SPM_BOOST] = "spm_boost",
};

static const char * const memlat_stall_src_names[] = {
	[STALL_SRC_NONE] = "none",
	[STALL_SRC_DT_PMU] = "dt_pmu",
	[STALL_SRC_AMU] = "amu_mem_stall",
};


enum common_ev_idx {
	INST_IDX,
	CYC_IDX,
	FE_STALL_IDX,
	BE_STALL_IDX,
	NUM_COMMON_EVS
};

enum grp_ev_idx {
	MISS_IDX,
	WB_IDX,
	ACC_IDX,
	NUM_GRP_EVS
};

enum mon_type {
	SAMPLING_MON	= BIT(0),
	THREADLAT_MON	= BIT(1),
	CPUCP_MON	= BIT(2),
	NUM_MON_TYPES
};

#define SAMPLING_VOTER	max(num_possible_cpus(), 8U)
#define NUM_FP_VOTERS	(SAMPLING_VOTER + 1)

enum memlat_type {
	MEMLAT_DEV,
	MEMLAT_GRP,
	MEMLAT_MON,
	NUM_MEMLAT_TYPES
};

struct memlat_spec {
	enum memlat_type type;
};

struct cpu_ctrs {
	u64				common_ctrs[NUM_COMMON_EVS];
	u64				grp_ctrs[MAX_MEMLAT_GRPS][NUM_GRP_EVS];
};

struct cpu_stats {
	struct cpu_ctrs			prev;
	struct cpu_ctrs			curr;
	struct cpu_ctrs			delta;
	struct qcom_pmu_data		raw_ctrs;
	bool				idle_sample;
	ktime_t				sample_ts;
	ktime_t				last_sample_ts;
	spinlock_t			ctrs_lock;
	u32				freq_mhz;
	u32				fe_stall_pct;
	u32				be_stall_pct;
	u32				ipm[MAX_MEMLAT_GRPS];
	u32				wb_pct[MAX_MEMLAT_GRPS];
	u32				spm[MAX_MEMLAT_GRPS];
	u32				ipc_x1000;
	u32				mem_stall_pct;
	u64				mem_stall_delta;
	u64				prev_amu_mem_stall;
	u64				curr_amu_mem_stall;
	bool				amu_stall_inited;
	bool				amu_stall_nonzero;
	bool				mem_stall_valid;
};

struct memlat_adaptive_cpu {
	enum memlat_adaptive_state	state;
	u32				up_streak;
	u32				down_streak;
};

struct memlat_adaptive {
	spinlock_t			lock;
	u32				enable;
	u32				enter_ipm;
	u32				exit_ipm;
	u32				min_miss;
	u32				min_cpu_mhz;
	u32				enter_stall_pct;
	u32				exit_stall_pct;
	u32				enter_ipc_x1000;
	u32				exit_ipc_x1000;
	u32				perf_ipm_ceil;
	u32				up_samples;
	u32				down_samples;
	u32				def_enter_stall_pct;
	u32				def_exit_stall_pct;
	u32				def_enter_ipc_x1000;
	u32				def_exit_ipc_x1000;
	struct memlat_adaptive_cpu	*cpu_states;
	u32				num_cpu_states;
	enum memlat_adaptive_state	state;
	u32				up_streak;
	u32				down_streak;
	u64				samples_total;
	u64				normal_votes;
	u64				perf_votes;
	u64				boosted_votes;
	u64				enter_count;
	u64				exit_count;
	u64				low_miss_rejects;
	u64				stall_rejects;
	u64				ipc_rejects;
	int				last_trigger_cpu;
	u32				last_ipm;
	u32				last_ipc_x1000;
	u32				last_stall_pct;
	u64				last_miss;
	u64				last_inst;
	u32				last_cpu_mhz;
	u32				last_normal_freq;
	u32				last_perf_freq;
	u32				last_voted_freq;
	bool				last_stall_valid;
};

/* cur_freq is maintained by sampling algorithm only */
struct memlat_mon {
	struct device			*dev;
	struct memlat_group		*memlat_grp;
	enum mon_type			type;
	u32				cpus_mpidr;
	cpumask_t			cpus;
	struct dcvs_map			map;
	u32				ipm_ceil;
	u32				fe_stall_floor;
	u32				be_stall_floor;
	u32				freq_scale_pct;
	u32				freq_scale_ceil_mhz;
	u32				freq_scale_floor_mhz;
	u32				wb_pct_thres;
	u32				wb_filter_ipm;
	u32				min_freq;
	u32				max_freq;
	u32				mon_min_freq;
	u32				mon_max_freq;
	u32				cur_freq;
	struct kobject			kobj;
	bool				is_compute;
	u32				index;
	u32			spm_enable_voting;
	u32			spm_thres;
	u32			spm_drop_pct;
	u32			spm_window_size;
	u32			spm_sampled_max_spm[MAX_SPM_WINDOW_SIZE];
	u32			spm_sampled_max_cpu_freq[MAX_SPM_WINDOW_SIZE];
	u32			spm_sampled_spm_idx;
	u32			spm_vote_inc_steps;
	u32			spm_max_vote;
	u32			spm_disable_spm_value;
	u64			spm_prev_max_miss;
	bool			adaptive_supported;
	struct dcvs_map		perf_map;
	struct memlat_adaptive	adaptive;
	enum memlat_vote_reason	last_reason;
};

struct memlat_group {
	struct device			*dev;
	struct kobject			*dcvs_kobj;
	enum dcvs_hw_type		hw_type;
	enum dcvs_path_type		sampling_path_type;
	enum dcvs_path_type		threadlat_path_type;
	bool				cpucp_enabled;
	u32				sampling_cur_freq;
	u32				adaptive_cur_freq;
	u32				adaptive_high_freq;
	u32				adaptive_low_freq;
	u32				adaptive_level_1;
	bool				fp_voting_enabled;
	u32				fp_freq;
	u32				*fp_votes;
	u32				grp_ev_ids[NUM_GRP_EVS];
	struct memlat_mon		*mons;
	u32				num_mons;
	u32				num_inited_mons;
	struct mutex			mons_lock;
	struct kobject			kobj;
};

struct memlat_dev_data {
	struct device			*dev;
	struct kobject			kobj;
	u32				common_ev_ids[NUM_COMMON_EVS];
	enum memlat_stall_src		stall_src;
	cpumask_t			amu_stall_cpus;
	struct work_struct		work;
	struct workqueue_struct		*memlat_wq;
	u32				sample_ms;
	struct hrtimer			timer;
	ktime_t				last_update_ts;
	ktime_t				last_jiffy_ts;
	struct memlat_group		*groups[MAX_MEMLAT_GRPS];
	int				num_grps;
	int				num_inited_grps;
	spinlock_t			fp_agg_lock;
	spinlock_t			fp_commit_lock;
	bool				fp_enabled;
	bool				sampling_enabled;
	bool				inited;
/* CPUCP related struct fields */
	const struct scmi_memlat_vendor_ops *memlat_ops;
	struct scmi_protocol_handle	*ph;
	u32				cpucp_sample_ms;
	u32				cpucp_log_level;
	unsigned int    *max_cpu_freq_array;
};

static bool force_cpucp;
module_param(force_cpucp, bool, 0444);
MODULE_PARM_DESC(force_cpucp,
		 "Override qcom,sampling-enabled monitors to run on CPUCP via SCMI (cmdline: memlat.force_cpucp=1)");

static struct memlat_dev_data		*memlat_data;
static DEFINE_PER_CPU(struct cpu_stats *, sampling_stats);
static DEFINE_MUTEX(memlat_lock);

struct qcom_memlat_attr {
	struct attribute		attr;
	ssize_t (*show)(struct kobject *kobj, struct attribute *attr,
			char *buf);
	ssize_t (*store)(struct kobject *kobj, struct attribute *attr,
			const char *buf, size_t count);
};

#define to_memlat_attr(_attr) \
	container_of(_attr, struct qcom_memlat_attr, attr)
#define to_memlat_mon(k) container_of(k, struct memlat_mon, kobj)
#define to_memlat_grp(k) container_of(k, struct memlat_group, kobj)

#define MEMLAT_ATTR_RW(_name)						\
static struct qcom_memlat_attr _name =					\
__ATTR(_name, 0644, show_##_name, store_##_name)			\

#define MEMLAT_ATTR_RO(_name)						\
static struct qcom_memlat_attr _name =					\
__ATTR(_name, 0444, show_##_name, NULL)

#define MEMLAT_ATTR_WO(_name)						\
static struct qcom_memlat_attr _name =					\
__ATTR(_name, 0200, NULL, store_##_name)

#ifdef CONFIG_ARM64_AMU_EXTN
static inline u64 read_amu_mem_stall(void)
{
	return read_sysreg_s(SYS_AMEVCNTR0_MEM_STALL);
}
#else
static inline u64 read_amu_mem_stall(void)
{
	return 0;
}
#endif

static DEFINE_STATIC_KEY_FALSE(memlat_telemetry_key);
static DEFINE_MUTEX(memlat_telemetry_lock);
static unsigned int memlat_telemetry_users;
static bool memlat_telemetry_force;

static inline u32 memlat_calc_mpki_x100(u64 miss, u64 inst)
{
	if (!inst)
		return 0;
	return (u32)min_t(u64, div64_u64(miss * 100000ULL, inst), U32_MAX);
}

static void memlat_telemetry_reset_amu_anchors(void)
{
	struct cpu_stats *stats;
	unsigned long flags;
	int cpu;

	for_each_possible_cpu(cpu) {
		stats = per_cpu(sampling_stats, cpu);
		if (!stats)
			continue;
		spin_lock_irqsave(&stats->ctrs_lock, flags);
		stats->amu_stall_inited = false;
		stats->mem_stall_delta = 0;
		spin_unlock_irqrestore(&stats->ctrs_lock, flags);
	}
}

static void memlat_telemetry_get_locked(void)
{
	if (memlat_telemetry_users == 0) {
		memlat_telemetry_reset_amu_anchors();
		static_branch_enable(&memlat_telemetry_key);
	}
	memlat_telemetry_users++;
}

static void memlat_telemetry_put_locked(void)
{
	if (WARN_ON_ONCE(memlat_telemetry_users == 0))
		return;
	memlat_telemetry_users--;
	if (memlat_telemetry_users == 0)
		static_branch_disable(&memlat_telemetry_key);
}

static inline void sample_amu_mem_stall(struct cpu_stats *stats, int cpu)
{
	if (!static_branch_unlikely(&memlat_telemetry_key))
		return;
	if (!cpumask_test_cpu(cpu, &memlat_data->amu_stall_cpus))
		return;
	stats->curr_amu_mem_stall = read_amu_mem_stall();
	if (!stats->amu_stall_inited) {
		stats->prev_amu_mem_stall = stats->curr_amu_mem_stall;
		stats->amu_stall_inited = true;
	}
}

static void memlat_adaptive_reset_state_locked(struct memlat_adaptive *a)
{
	u32 i;

	a->state = ADAPTIVE_STATE_NORMAL;
	a->up_streak = 0;
	a->down_streak = 0;
	if (a->cpu_states) {
		for (i = 0; i < a->num_cpu_states; i++) {
			a->cpu_states[i].state = ADAPTIVE_STATE_NORMAL;
			a->cpu_states[i].up_streak = 0;
			a->cpu_states[i].down_streak = 0;
		}
	}
}

static void memlat_adaptive_reset_all_locked(struct memlat_adaptive *a)
{
	WRITE_ONCE(a->enable, 0);
	a->enter_ipm = ADAPTIVE_DEF_ENTER_IPM;
	a->exit_ipm = ADAPTIVE_DEF_EXIT_IPM;
	a->min_miss = ADAPTIVE_DEF_MIN_MISS;
	a->min_cpu_mhz = ADAPTIVE_DEF_MIN_CPU_MHZ;
	a->enter_stall_pct = a->def_enter_stall_pct;
	a->exit_stall_pct = a->def_exit_stall_pct;
	a->enter_ipc_x1000 = a->def_enter_ipc_x1000;
	a->exit_ipc_x1000 = a->def_exit_ipc_x1000;
	a->perf_ipm_ceil = ADAPTIVE_DEF_PERF_IPM_CEIL;
	a->up_samples = ADAPTIVE_DEF_UP_SAMPLES;
	a->down_samples = ADAPTIVE_DEF_DOWN_SAMPLES;
	memlat_adaptive_reset_state_locked(a);
	a->samples_total = 0;
	a->normal_votes = 0;
	a->perf_votes = 0;
	a->boosted_votes = 0;
	a->enter_count = 0;
	a->exit_count = 0;
	a->low_miss_rejects = 0;
	a->stall_rejects = 0;
	a->ipc_rejects = 0;
	a->last_trigger_cpu = -1;
	a->last_ipm = 0;
	a->last_ipc_x1000 = 0;
	a->last_stall_pct = 0;
	a->last_miss = 0;
	a->last_inst = 0;
	a->last_cpu_mhz = 0;
	a->last_normal_freq = 0;
	a->last_perf_freq = 0;
	WRITE_ONCE(a->last_voted_freq, 0);
	a->last_stall_valid = false;
}

#define show_attr(name)							\
static ssize_t show_##name(struct kobject *kobj,			\
			struct attribute *attr, char *buf)		\
{									\
	struct memlat_mon *mon = to_memlat_mon(kobj);			\
	return scnprintf(buf, PAGE_SIZE, "%u\n", mon->name);		\
}

#define store_attr(name, _min, _max)					\
static ssize_t store_##name(struct kobject *kobj,			\
			struct attribute *attr, const char *buf,	\
			size_t count)					\
{									\
	int ret;							\
	unsigned int val;						\
	struct memlat_mon *mon = to_memlat_mon(kobj);			\
	struct memlat_group *grp = mon->memlat_grp;			\
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;	\
	ret = kstrtouint(buf, 10, &val);				\
	if (ret < 0)							\
		return ret;						\
	val = max(val, _min);						\
	val = min(val, _max);						\
	mon->name = val;						\
	if (mon->type == CPUCP_MON && ops) {					\
		ret = ops->name(memlat_data->ph, grp->hw_type,		\
				mon->index, mon->name);			\
		if (ret < 0) {						\
			pr_err("failed to set mon tunable :%d\n", ret);	\
			return ret;					\
		}							\
	}								\
	return count;							\
}									\

#define show_grp_attr(name)						\
static ssize_t show_##name(struct kobject *kobj,			\
			struct attribute *attr, char *buf)		\
{									\
	struct memlat_group *grp = to_memlat_grp(kobj);			\
	return scnprintf(buf, PAGE_SIZE, "%u\n", grp->name);		\
}									\

#define store_grp_attr(name, _min, _max)				\
static ssize_t store_##name(struct kobject *kobj,			\
			struct attribute *attr, const char *buf,	\
			size_t count)					\
{									\
	int ret;							\
	unsigned int val;						\
	struct memlat_group *grp = to_memlat_grp(kobj);			\
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;	\
	ret = kstrtouint(buf, 10, &val);				\
	if (ret < 0)							\
		return ret;						\
	val = max(val, _min);						\
	val = min(val, _max);						\
	grp->name = val;						\
	if (grp->cpucp_enabled && ops) {					\
		ret = ops->name(memlat_data->ph, grp->hw_type,		\
				0, grp->name);				\
		if (ret < 0) {						\
			pr_err("failed to set grp tunable :%d\n", ret);	\
			return ret;					\
		}							\
	}								\
	return count;							\
}									\

static ssize_t store_min_freq(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	unsigned int freq;
	struct memlat_mon *mon = to_memlat_mon(kobj);
	struct memlat_group *grp = mon->memlat_grp;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;

	ret = kstrtouint(buf, 10, &freq);
	if (ret < 0)
		return ret;
	freq = max(freq, mon->mon_min_freq);
	freq = min(freq, mon->max_freq);
	mon->min_freq = freq;

	if (mon->type == CPUCP_MON && ops) {
		ret = ops->min_freq(memlat_data->ph, grp->hw_type,
				    mon->index, mon->min_freq);
		if (ret < 0) {
			pr_err("failed to set min_freq :%d\n", ret);
			return ret;
		}
	}

	return count;
}

static ssize_t store_max_freq(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	unsigned int freq;
	struct memlat_mon *mon = to_memlat_mon(kobj);
	struct memlat_group *grp = mon->memlat_grp;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;

	ret = kstrtouint(buf, 10, &freq);
	if (ret < 0)
		return ret;
	freq = max(freq, mon->min_freq);
	freq = min(freq, mon->mon_max_freq);
	mon->max_freq = freq;

	if (mon->type == CPUCP_MON && ops) {
		ret = ops->max_freq(memlat_data->ph, grp->hw_type,
				    mon->index, mon->max_freq);
		if (ret < 0) {
			pr_err("failed to set max_freq :%d\n", ret);
			return ret;
		}
	}

	return count;
}

static ssize_t show_freq_map(struct kobject *kobj, struct attribute *attr, char *buf)
{
	return dcvs_map_show(&to_memlat_mon(kobj)->map, buf, false);
}

static ssize_t show_freq_map_default(struct kobject *kobj, struct attribute *attr,
				     char *buf)
{
	return dcvs_map_show(&to_memlat_mon(kobj)->map, buf, true);
}

static ssize_t store_freq_map(struct kobject *kobj, struct attribute *attr,
			      const char *buf, size_t count)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	if (mon->type != SAMPLING_MON)
		return -EOPNOTSUPP;
	return dcvs_map_store(&mon->map, buf, count);
}

static ssize_t show_perf_freq_map(struct kobject *kobj, struct attribute *attr,
				  char *buf)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;
	return dcvs_map_show(&mon->perf_map, buf, false);
}

static ssize_t show_perf_freq_map_default(struct kobject *kobj,
					  struct attribute *attr, char *buf)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;
	return dcvs_map_show(&mon->perf_map, buf, true);
}

static ssize_t store_perf_freq_map(struct kobject *kobj, struct attribute *attr,
				   const char *buf, size_t count)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;
	return dcvs_map_store(&mon->perf_map, buf, count);
}

static ssize_t show_adaptive_enable(struct kobject *kobj,
				    struct attribute *attr, char *buf)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	return sysfs_emit(buf, "%u\n", READ_ONCE(mon->adaptive.enable));
}

static ssize_t store_adaptive_enable(struct kobject *kobj,
				     struct attribute *attr, const char *buf,
				     size_t count)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);
	bool val;
	u32 old_en, new_en;
	int ret;

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;
	ret = kstrtobool(buf, &val);
	if (ret < 0)
		return ret;

	new_en = val ? 1U : 0U;
	mutex_lock(&memlat_telemetry_lock);
	spin_lock(&mon->adaptive.lock);
	old_en = mon->adaptive.enable;
	WRITE_ONCE(mon->adaptive.enable, new_en);
	memlat_adaptive_reset_state_locked(&mon->adaptive);
	spin_unlock(&mon->adaptive.lock);
	if (!old_en && new_en)
		memlat_telemetry_get_locked();
	else if (old_en && !new_en)
		memlat_telemetry_put_locked();
	mutex_unlock(&memlat_telemetry_lock);

	return count;
}

#define show_adaptive_attr(field)					\
static ssize_t show_adaptive_##field(struct kobject *kobj,		\
				     struct attribute *attr, char *buf)	\
{									\
	struct memlat_mon *mon = to_memlat_mon(kobj);			\
	u32 val;							\
	if (!mon->adaptive_supported)					\
		return -EOPNOTSUPP;					\
	spin_lock(&mon->adaptive.lock);					\
	val = mon->adaptive.field;					\
	spin_unlock(&mon->adaptive.lock);				\
	return sysfs_emit(buf, "%u\n", val);				\
}

#define store_adaptive_attr(field, _min, _max)				\
static ssize_t store_adaptive_##field(struct kobject *kobj,		\
				      struct attribute *attr,		\
				      const char *buf, size_t count)	\
{									\
	struct memlat_mon *mon = to_memlat_mon(kobj);			\
	u32 val;							\
	int ret;							\
	if (!mon->adaptive_supported)					\
		return -EOPNOTSUPP;					\
	ret = kstrtou32(buf, 10, &val);					\
	if (ret < 0)							\
		return ret;						\
	if (val < (_min) || val > (_max))				\
		return -EINVAL;						\
	spin_lock(&mon->adaptive.lock);					\
	mon->adaptive.field = val;					\
	spin_unlock(&mon->adaptive.lock);				\
	return count;							\
}

show_adaptive_attr(enter_ipm);
store_adaptive_attr(enter_ipm, 1U, 20000000U);
show_adaptive_attr(exit_ipm);
store_adaptive_attr(exit_ipm, 1U, 20000000U);
show_adaptive_attr(min_miss);
store_adaptive_attr(min_miss, 0U, 100000000U);
show_adaptive_attr(min_cpu_mhz);
store_adaptive_attr(min_cpu_mhz, 0U, 5000U);
show_adaptive_attr(enter_stall_pct);
store_adaptive_attr(enter_stall_pct, 0U, 100U);
show_adaptive_attr(exit_stall_pct);
store_adaptive_attr(exit_stall_pct, 0U, 100U);
show_adaptive_attr(enter_ipc_x1000);
store_adaptive_attr(enter_ipc_x1000, 0U, 10000U);
show_adaptive_attr(exit_ipc_x1000);
store_adaptive_attr(exit_ipc_x1000, 0U, 10000U);
show_adaptive_attr(perf_ipm_ceil);
store_adaptive_attr(perf_ipm_ceil, 0U, 20000000U);
show_adaptive_attr(up_samples);
store_adaptive_attr(up_samples, 1U, 100U);
show_adaptive_attr(down_samples);
store_adaptive_attr(down_samples, 1U, 200U);

static ssize_t store_adaptive_reset(struct kobject *kobj,
				    struct attribute *attr, const char *buf,
				    size_t count)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);
	u32 old_en;
	int ret;

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;
	if (memchr(buf, 0, count) || !sysfs_streq(buf, "1"))
		return -EINVAL;

	mutex_lock(&memlat_telemetry_lock);
	spin_lock(&mon->adaptive.lock);
	old_en = mon->adaptive.enable;
	memlat_adaptive_reset_all_locked(&mon->adaptive);
	spin_unlock(&mon->adaptive.lock);
	if (old_en)
		memlat_telemetry_put_locked();
	mutex_unlock(&memlat_telemetry_lock);

	ret = dcvs_map_reset(&mon->perf_map);
	return ret ? ret : count;
}

static ssize_t show_adaptive_stats(struct kobject *kobj,
				   struct attribute *attr, char *buf)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);
	struct memlat_adaptive snap;
	enum memlat_vote_reason reason;

	if (!mon->adaptive_supported)
		return -EOPNOTSUPP;

	spin_lock(&mon->adaptive.lock);
	snap = mon->adaptive;
	spin_unlock(&mon->adaptive.lock);
	reason = READ_ONCE(mon->last_reason);

	return sysfs_emit(buf,
		"enable=%u state=%s up_streak=%u/%u down_streak=%u/%u\n"
		"stall_src=%s last_stall_valid=%u\n"
		"samples_total=%llu normal_votes=%llu perf_votes=%llu boosted_votes=%llu\n"
		"enter_count=%llu exit_count=%llu\n"
		"low_miss_rejects=%llu stall_rejects=%llu ipc_rejects=%llu\n"
		"last_reason=%s last_cpu=%d last_cpu_mhz=%u\n"
		"last_miss=%llu last_ipm=%u last_mpki_x100=%u last_ipc_x1000=%u last_stall_pct=%u\n"
		"last_normal_freq=%u last_perf_freq=%u last_voted_freq=%u\n",
		snap.enable,
		snap.state == ADAPTIVE_STATE_PERF ? "perf" : "normal",
		snap.up_streak, snap.up_samples,
		snap.down_streak, snap.down_samples,
		memlat_stall_src_names[memlat_data->stall_src],
		snap.last_stall_valid ? 1U : 0U,
		snap.samples_total, snap.normal_votes, snap.perf_votes,
		snap.boosted_votes,
		snap.enter_count, snap.exit_count,
		snap.low_miss_rejects, snap.stall_rejects, snap.ipc_rejects,
		memlat_reason_names[reason],
		snap.last_trigger_cpu, snap.last_cpu_mhz,
		snap.last_miss, snap.last_ipm,
		memlat_calc_mpki_x100(snap.last_miss, snap.last_inst),
		snap.last_ipc_x1000, snap.last_stall_pct,
		snap.last_normal_freq, snap.last_perf_freq,
		READ_ONCE(mon->adaptive.last_voted_freq));
}

static ssize_t show_pressure_stats(struct kobject *kobj,
				   struct attribute *attr, char *buf)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);
	u32 hw = mon->memlat_grp->hw_type;
	int cpu, len;

	if (!(mon->type & SAMPLING_MON) || hw >= NUM_DCVS_HW_TYPES)
		return -EOPNOTSUPP;

	len = sysfs_emit(buf, "cur_freq=%u last_reason=%s stall_src=%s\n"
			 "cpu\tfreq_mhz\tinst\tcyc\tmiss\tipm\tmpki_x100\tipc_x1000\tstall_pct\tstall_valid\n",
			 READ_ONCE(mon->cur_freq),
			 memlat_reason_names[READ_ONCE(mon->last_reason)],
			 memlat_stall_src_names[memlat_data->stall_src]);

	for_each_cpu(cpu, &mon->cpus) {
		struct cpu_stats *stats = per_cpu(sampling_stats, cpu);
		unsigned long flags;
		u64 inst, cyc, miss;
		u32 freq_mhz, ipm, mpki, ipc, stall_pct;
		bool stall_valid;

		if (!stats)
			continue;
		spin_lock_irqsave(&stats->ctrs_lock, flags);
		freq_mhz = stats->freq_mhz;
		inst = stats->delta.common_ctrs[INST_IDX];
		cyc = stats->delta.common_ctrs[CYC_IDX];
		miss = stats->delta.grp_ctrs[hw][MISS_IDX];
		ipm = stats->ipm[hw];
		spin_unlock_irqrestore(&stats->ctrs_lock, flags);

		mpki = memlat_calc_mpki_x100(miss, inst);
		if (static_branch_unlikely(&memlat_telemetry_key)) {
			ipc = READ_ONCE(stats->ipc_x1000);
			stall_pct = READ_ONCE(stats->mem_stall_pct);
			stall_valid = READ_ONCE(stats->mem_stall_valid);
		} else {
			ipc = cyc ? (u32)min_t(u64, div64_u64(inst * 1000ULL, cyc),
					       U32_MAX) : 0;
			stall_pct = 0;
			stall_valid = false;
		}

		len += sysfs_emit_at(buf, len,
				     "%d\t%u\t%llu\t%llu\t%llu\t%u\t%u\t%u\t%u\t%u\n",
				     cpu, freq_mhz, inst, cyc, miss, ipm, mpki,
				     ipc, stall_pct, stall_valid ? 1U : 0U);
	}

	return len;
}

#define MIN_SAMPLE_MS	4U
#define MAX_SAMPLE_MS	1000U
static ssize_t store_sample_ms(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	unsigned int val;

	ret = kstrtouint(buf, 10, &val);
	if (ret < 0)
		return ret;
	val = max(val, MIN_SAMPLE_MS);
	val = min(val, MAX_SAMPLE_MS);

	memlat_data->sample_ms = val;

	return count;
}

static ssize_t show_sample_ms(struct kobject *kobj,
			struct attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", memlat_data->sample_ms);
}

static ssize_t store_cpucp_sample_ms(struct kobject *kobj,
				     struct attribute *attr, const char *buf,
				     size_t count)
{
	int ret, i;
	unsigned int val;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	struct memlat_group *grp;

	if (!ops)
		return -ENODEV;

	for (i = 0; i < MAX_MEMLAT_GRPS; i++) {
		grp = memlat_data->groups[i];
		if (grp && grp->cpucp_enabled)
			break;
	}
	if (i == MAX_MEMLAT_GRPS)
		return count;

	ret = kstrtouint(buf, 10, &val);
	if (ret < 0)
		return ret;
	val = max(val, MIN_SAMPLE_MS);
	val = min(val, MAX_SAMPLE_MS);

	ret = ops->sample_ms(memlat_data->ph, val);
	if (ret < 0) {
		pr_err("Failed to set cpucp sample ms :%d\n", ret);
		return ret;
	}

	memlat_data->cpucp_sample_ms = val;
	return count;
}

static ssize_t show_cpucp_sample_ms(struct kobject *kobj,
				    struct attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", memlat_data->cpucp_sample_ms);
}

static ssize_t store_cpucp_log_level(struct kobject *kobj,
				     struct attribute *attr, const char *buf,
				     size_t count)
{
	int ret, i;
	unsigned int val;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	struct memlat_group *grp;

	if (!ops)
		return -ENODEV;

	for (i = 0; i < MAX_MEMLAT_GRPS; i++) {
		grp = memlat_data->groups[i];
		if (grp && grp->cpucp_enabled)
			break;
	}
	if (i == MAX_MEMLAT_GRPS)
		return count;

	ret = kstrtouint(buf, 10, &val);
	if (ret < 0)
		return ret;

	ret = ops->set_log_level(memlat_data->ph, val);
	if (ret < 0) {
		pr_err("failed to configure log_level, ret = %d\n", ret);
		return ret;
	}

	memlat_data->cpucp_log_level = val;
	return count;
}

#define MIN_SPM_WINDOW_SIZE 1U
static ssize_t store_spm_window_size(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	u32 spm_window_size;
	struct memlat_mon *mon = to_memlat_mon(kobj);

	ret = kstrtouint(buf, 10, &spm_window_size);
	if (ret < 0)
		return ret;
	spm_window_size = max(spm_window_size, MIN_SPM_WINDOW_SIZE);
	spm_window_size = min(spm_window_size, MAX_SPM_WINDOW_SIZE);
	mon->spm_window_size = spm_window_size;
	return count;
}

#define MIN_SPM_DROP_PCT 1U
#define MAX_SPM_DROP_PCT 100U
static ssize_t store_spm_drop_pct(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	u32 spm_drop_pct;
	struct memlat_mon *mon = to_memlat_mon(kobj);

	ret = kstrtouint(buf, 10, &spm_drop_pct);
	if (ret < 0)
		return ret;
	spm_drop_pct = max(spm_drop_pct, MIN_SPM_DROP_PCT);
	spm_drop_pct = min(spm_drop_pct, MAX_SPM_DROP_PCT);
	mon->spm_drop_pct = spm_drop_pct;
	mon->spm_disable_spm_value = mon->spm_thres -
				mult_frac(mon->spm_thres, mon->spm_drop_pct, 100);

	return count;
}

#define MIN_SPM_THRES 1U
#define MAX_SPM_THRES 1000U
static ssize_t store_spm_thres(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	u32 spm_thres;
	struct memlat_mon *mon = to_memlat_mon(kobj);

	ret = kstrtouint(buf, 10, &spm_thres);
	if (ret < 0)
		return ret;
	spm_thres = max(spm_thres, MIN_SPM_THRES);
	spm_thres = min(spm_thres, MAX_SPM_THRES);
	mon->spm_thres = spm_thres;
	if (mon->spm_thres < MAX_SPM_THRES)
		mon->spm_enable_voting = 1;
	else
		mon->spm_enable_voting = 0;
	mon->spm_disable_spm_value = mon->spm_thres -
				mult_frac(mon->spm_thres, mon->spm_drop_pct, 100);
	return count;
}
static ssize_t store_spm_max_vote(struct kobject *kobj,
			struct attribute *attr, const char *buf,
			size_t count)
{
	int ret;
	u32 spm_max_vote;
	struct memlat_mon *mon = to_memlat_mon(kobj);

	ret = kstrtouint(buf, 10, &spm_max_vote);
	if (ret < 0)
		return ret;
	spm_max_vote = max(spm_max_vote, mon->min_freq);
	spm_max_vote = min(spm_max_vote, mon->max_freq);
	mon->spm_max_vote = spm_max_vote;
	return count;
}

static ssize_t show_cpucp_log_level(struct kobject *kobj,
				    struct attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", memlat_data->cpucp_log_level);
}

static ssize_t store_flush_cpucp_log(struct kobject *kobj,
				     struct attribute *attr, const char *buf,
				     size_t count)
{
	int ret;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;

	if (!ops)
		return -ENODEV;

	ret = ops->flush_cpucp_log(memlat_data->ph);
	if (ret < 0) {
		pr_err("failed to flush cpucp log, ret = %d\n", ret);
		return ret;
	}

	return count;
}

static ssize_t show_flush_cpucp_log(struct kobject *kobj,
				    struct attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "Echo here to flush cpucp logs\n");
}

static ssize_t show_hlos_cpucp_offset(struct kobject *kobj,
				      struct attribute *attr, char *buf)
{
	int ret;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	uint64_t cpucp_ts, hlos_ts;

	if (!ops)
		return -ENODEV;

	ret = ops->get_timestamp(memlat_data->ph, &cpucp_ts);
	if (ret < 0) {
		pr_err("failed to get cpucp timestamp\n");
		return ret;
	}

	hlos_ts = ktime_get()/1000;

	return scnprintf(buf, PAGE_SIZE, "%lld\n", (s64)(le64_to_cpu(cpucp_ts) - hlos_ts));
}

static ssize_t show_cur_freq(struct kobject *kobj,
			     struct attribute *attr, char *buf)
{
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	struct memlat_mon *mon = to_memlat_mon(kobj);
	struct memlat_group *grp = mon->memlat_grp;
	uint32_t cur_freq;
	int ret;

	if (mon->type != CPUCP_MON)
		return scnprintf(buf, PAGE_SIZE, "%u\n", mon->cur_freq);

	if (!ops)
		return -ENODEV;

	ret = ops->get_cur_freq(memlat_data->ph, grp->hw_type, mon->index, &cur_freq);
	if (ret < 0) {
		pr_err("failed to get mon current frequency\n");
		return ret;
	}
	return scnprintf(buf, PAGE_SIZE, "%u\n", le32_to_cpu(cur_freq));
}

static ssize_t show_adaptive_cur_freq(struct kobject *kobj,
				      struct attribute *attr, char *buf)
{
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	uint32_t adaptive_cur_freq;
	struct memlat_group *grp = to_memlat_grp(kobj);
	int ret;

	if (!grp->cpucp_enabled)
		return scnprintf(buf, PAGE_SIZE, "%u\n", grp->adaptive_cur_freq);

	if (!ops)
		return -ENODEV;

	ret = ops->get_adaptive_cur_freq(memlat_data->ph, grp->hw_type, 0, &adaptive_cur_freq);
	if (ret < 0) {
		pr_err("failed to get grp adaptive current frequency\n");
		return ret;
	}
	return scnprintf(buf, PAGE_SIZE, "%u\n", le32_to_cpu(adaptive_cur_freq));
}

show_grp_attr(sampling_cur_freq);
show_grp_attr(adaptive_high_freq);
store_grp_attr(adaptive_high_freq, 0U, 8000000U);
show_grp_attr(adaptive_low_freq);
store_grp_attr(adaptive_low_freq, 0U, 8000000U);
show_grp_attr(adaptive_level_1);
static ssize_t store_adaptive_level_1(struct kobject *kobj,
				      struct attribute *attr, const char *buf,
				      size_t count)
{
	int ret;
	unsigned int val;
	struct memlat_group *grp = to_memlat_grp(kobj);

	if (grp->cpucp_enabled)
		return -EOPNOTSUPP;

	ret = kstrtouint(buf, 10, &val);
	if (ret < 0)
		return ret;
	val = max(val, 0U);
	val = min(val, 8000000U);
	grp->adaptive_level_1 = val;
	return count;
}

show_attr(min_freq);
show_attr(max_freq);
show_attr(ipm_ceil);
store_attr(ipm_ceil, 1U, 20000000U);
show_attr(fe_stall_floor);
store_attr(fe_stall_floor, 0U, 100U);
show_attr(be_stall_floor);
store_attr(be_stall_floor, 0U, 100U);
show_attr(freq_scale_pct);
store_attr(freq_scale_pct, 0U, 1000U);
show_attr(wb_pct_thres);
store_attr(wb_pct_thres, 0U, 100U);
show_attr(wb_filter_ipm);
store_attr(wb_filter_ipm, 0U, 50000U);
store_attr(freq_scale_ceil_mhz, 0U, 5000U);
show_attr(freq_scale_ceil_mhz);
store_attr(freq_scale_floor_mhz, 0U, 5000U);
show_attr(freq_scale_floor_mhz);
show_attr(spm_drop_pct);
show_attr(spm_thres);
show_attr(spm_max_vote);
show_attr(spm_window_size);

MEMLAT_ATTR_RW(sample_ms);
MEMLAT_ATTR_RW(cpucp_sample_ms);
MEMLAT_ATTR_RW(cpucp_log_level);
MEMLAT_ATTR_RW(flush_cpucp_log);
MEMLAT_ATTR_RO(hlos_cpucp_offset);

MEMLAT_ATTR_RO(sampling_cur_freq);
MEMLAT_ATTR_RO(adaptive_cur_freq);
MEMLAT_ATTR_RW(adaptive_low_freq);
MEMLAT_ATTR_RW(adaptive_high_freq);
MEMLAT_ATTR_RW(adaptive_level_1);

MEMLAT_ATTR_RW(min_freq);
MEMLAT_ATTR_RW(max_freq);
MEMLAT_ATTR_RW(freq_map);
MEMLAT_ATTR_RO(freq_map_default);
MEMLAT_ATTR_RO(cur_freq);
MEMLAT_ATTR_RW(ipm_ceil);
MEMLAT_ATTR_RW(fe_stall_floor);
MEMLAT_ATTR_RW(be_stall_floor);
MEMLAT_ATTR_RW(freq_scale_pct);
MEMLAT_ATTR_RW(wb_pct_thres);
MEMLAT_ATTR_RW(wb_filter_ipm);
MEMLAT_ATTR_RW(freq_scale_ceil_mhz);
MEMLAT_ATTR_RW(freq_scale_floor_mhz);
MEMLAT_ATTR_RW(spm_thres);
MEMLAT_ATTR_RW(spm_max_vote);
MEMLAT_ATTR_RW(spm_drop_pct);
MEMLAT_ATTR_RW(spm_window_size);
MEMLAT_ATTR_RW(perf_freq_map);
MEMLAT_ATTR_RO(perf_freq_map_default);
MEMLAT_ATTR_RW(adaptive_enable);
MEMLAT_ATTR_RW(adaptive_enter_ipm);
MEMLAT_ATTR_RW(adaptive_exit_ipm);
MEMLAT_ATTR_RW(adaptive_min_miss);
MEMLAT_ATTR_RW(adaptive_min_cpu_mhz);
MEMLAT_ATTR_RW(adaptive_enter_stall_pct);
MEMLAT_ATTR_RW(adaptive_exit_stall_pct);
MEMLAT_ATTR_RW(adaptive_enter_ipc_x1000);
MEMLAT_ATTR_RW(adaptive_exit_ipc_x1000);
MEMLAT_ATTR_RW(adaptive_perf_ipm_ceil);
MEMLAT_ATTR_RW(adaptive_up_samples);
MEMLAT_ATTR_RW(adaptive_down_samples);
MEMLAT_ATTR_RO(adaptive_stats);
MEMLAT_ATTR_WO(adaptive_reset);
MEMLAT_ATTR_RO(pressure_stats);

static ssize_t show_telemetry_enable(struct kobject *kobj,
				     struct attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n",
			  static_branch_unlikely(&memlat_telemetry_key) ? 1U : 0U);
}

static ssize_t store_telemetry_enable(struct kobject *kobj,
				      struct attribute *attr, const char *buf,
				      size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret < 0)
		return ret;

	if (val && (!memlat_data || !memlat_data->sampling_enabled))
		return -EAGAIN;

	mutex_lock(&memlat_telemetry_lock);
	if (val && !memlat_telemetry_force) {
		memlat_telemetry_force = true;
		memlat_telemetry_get_locked();
	} else if (!val && memlat_telemetry_force) {
		memlat_telemetry_force = false;
		memlat_telemetry_put_locked();
	}
	mutex_unlock(&memlat_telemetry_lock);

	return count;
}
MEMLAT_ATTR_RW(telemetry_enable);

static struct attribute *memlat_settings_attrs[] = {
	&sample_ms.attr,
	&cpucp_sample_ms.attr,
	&cpucp_log_level.attr,
	&flush_cpucp_log.attr,
	&hlos_cpucp_offset.attr,
	&telemetry_enable.attr,
	NULL,
};

static struct attribute *memlat_grp_attrs[] = {
	&sampling_cur_freq.attr,
	&adaptive_cur_freq.attr,
	&adaptive_high_freq.attr,
	&adaptive_low_freq.attr,
	&adaptive_level_1.attr,
	NULL,
};

static struct attribute *memlat_mon_attrs[] = {
	&min_freq.attr,
	&max_freq.attr,
	&freq_map.attr,
	&freq_map_default.attr,
	&cur_freq.attr,
	&ipm_ceil.attr,
	&fe_stall_floor.attr,
	&be_stall_floor.attr,
	&freq_scale_pct.attr,
	&wb_pct_thres.attr,
	&wb_filter_ipm.attr,
	&freq_scale_ceil_mhz.attr,
	&freq_scale_floor_mhz.attr,
	&spm_max_vote.attr,
	&spm_thres.attr,
	&spm_drop_pct.attr,
	&spm_window_size.attr,
	&perf_freq_map.attr,
	&perf_freq_map_default.attr,
	&adaptive_enable.attr,
	&adaptive_enter_ipm.attr,
	&adaptive_exit_ipm.attr,
	&adaptive_min_miss.attr,
	&adaptive_min_cpu_mhz.attr,
	&adaptive_enter_stall_pct.attr,
	&adaptive_exit_stall_pct.attr,
	&adaptive_enter_ipc_x1000.attr,
	&adaptive_exit_ipc_x1000.attr,
	&adaptive_perf_ipm_ceil.attr,
	&adaptive_up_samples.attr,
	&adaptive_down_samples.attr,
	&adaptive_stats.attr,
	&adaptive_reset.attr,
	&pressure_stats.attr,
	NULL,
};

static struct attribute *compute_mon_attrs[] = {
	&min_freq.attr,
	&max_freq.attr,
	&freq_map.attr,
	&freq_map_default.attr,
	&cur_freq.attr,
	&pressure_stats.attr,
	NULL,
};

static ssize_t attr_show(struct kobject *kobj, struct attribute *attr,
				char *buf)
{
	struct qcom_memlat_attr *memlat_attr = to_memlat_attr(attr);
	ssize_t ret = -EIO;

	if (memlat_attr->show)
		ret = memlat_attr->show(kobj, attr, buf);

	return ret;
}

static ssize_t attr_store(struct kobject *kobj, struct attribute *attr,
				const char *buf, size_t count)
{
	struct qcom_memlat_attr *memlat_attr = to_memlat_attr(attr);
	ssize_t ret = -EIO;

	if (memlat_attr->store)
		ret = memlat_attr->store(kobj, attr, buf, count);

	return ret;
}

static const struct sysfs_ops memlat_sysfs_ops = {
	.show	= attr_show,
	.store	= attr_store,
};

ATTRIBUTE_GROUPS(memlat_settings);

static struct kobj_type memlat_settings_ktype = {
	.sysfs_ops	= &memlat_sysfs_ops,
	.default_groups	= memlat_settings_groups,

};

static bool is_adaptive_attr(struct attribute *attr)
{
	return attr == &perf_freq_map.attr ||
	       attr == &perf_freq_map_default.attr ||
	       attr == &adaptive_enable.attr ||
	       attr == &adaptive_enter_ipm.attr ||
	       attr == &adaptive_exit_ipm.attr ||
	       attr == &adaptive_min_miss.attr ||
	       attr == &adaptive_min_cpu_mhz.attr ||
	       attr == &adaptive_enter_stall_pct.attr ||
	       attr == &adaptive_exit_stall_pct.attr ||
	       attr == &adaptive_enter_ipc_x1000.attr ||
	       attr == &adaptive_exit_ipc_x1000.attr ||
	       attr == &adaptive_perf_ipm_ceil.attr ||
	       attr == &adaptive_up_samples.attr ||
	       attr == &adaptive_down_samples.attr ||
	       attr == &adaptive_stats.attr ||
	       attr == &adaptive_reset.attr;
}

static umode_t mon_visible(struct kobject *kobj, struct attribute *attr, int index)
{
	struct memlat_mon *mon = to_memlat_mon(kobj);

	if (attr == &freq_map.attr && mon->type != SAMPLING_MON)
		return 0444;
	if (attr == &pressure_stats.attr && !(mon->type & SAMPLING_MON))
		return 0;
	if (is_adaptive_attr(attr) && !mon->adaptive_supported)
		return 0;
	return attr->mode;
}

static const struct attribute_group memlat_mon_group = {
	.attrs = memlat_mon_attrs,
	.is_visible = mon_visible,
};
__ATTRIBUTE_GROUPS(memlat_mon);

static struct kobj_type memlat_mon_ktype = {
	.sysfs_ops	= &memlat_sysfs_ops,
	.default_groups	= memlat_mon_groups,

};

static const struct attribute_group compute_mon_group = {
	.attrs = compute_mon_attrs,
	.is_visible = mon_visible,
};
__ATTRIBUTE_GROUPS(compute_mon);

static struct kobj_type compute_mon_ktype = {
	.sysfs_ops	= &memlat_sysfs_ops,
	.default_groups	= compute_mon_groups,

};

ATTRIBUTE_GROUPS(memlat_grp);

static struct kobj_type memlat_grp_ktype = {
	.sysfs_ops	= &memlat_sysfs_ops,
	.default_groups	= memlat_grp_groups,

};

static void calculate_sampling_stats(void)
{
	int i, grp, cpu, level = 0;
	unsigned long flags;
	struct cpu_stats *stats;
	struct cpu_ctrs *delta;
	struct memlat_group *memlat_grp;
	ktime_t now = ktime_get();
	s64 delta_us, update_us;

	update_us = ktime_us_delta(now, memlat_data->last_update_ts);
	memlat_data->last_update_ts = now;

	local_irq_save(flags);
	for_each_possible_cpu(cpu) {
		stats = per_cpu(sampling_stats, cpu);
		if (level == 0)
			spin_lock(&stats->ctrs_lock);
		else
			spin_lock_nested(&stats->ctrs_lock, level);
		level++;
	}

	for_each_possible_cpu(cpu) {
		stats = per_cpu(sampling_stats, cpu);
		delta = &stats->delta;
		/* use update_us and now to synchronize idle cpus */
		if (stats->idle_sample) {
			delta_us = update_us;
			WRITE_ONCE(stats->last_sample_ts, now);
		} else {
			delta_us = ktime_us_delta(stats->sample_ts,
							stats->last_sample_ts);
			WRITE_ONCE(stats->last_sample_ts, stats->sample_ts);
		}
		for (i = 0; i < NUM_COMMON_EVS; i++) {
			if (!memlat_data->common_ev_ids[i])
				continue;
			delta->common_ctrs[i] = stats->curr.common_ctrs[i] -
						stats->prev.common_ctrs[i];
		}

		for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
			memlat_grp = memlat_data->groups[grp];
			if (!memlat_grp)
				continue;
			for (i = 0; i < NUM_GRP_EVS; i++) {
				if (!memlat_grp->grp_ev_ids[i])
					continue;
				delta->grp_ctrs[grp][i] =
					    stats->curr.grp_ctrs[grp][i] -
					    stats->prev.grp_ctrs[grp][i];
			}
		}

		{
			u64 cyc = delta->common_ctrs[CYC_IDX];

			stats->freq_mhz = delta_us > 0 ? cyc / delta_us : 0;
			if (!memlat_data->common_ev_ids[FE_STALL_IDX])
				stats->fe_stall_pct = 100;
			else
				stats->fe_stall_pct = cyc ? mult_frac(100,
						delta->common_ctrs[FE_STALL_IDX], cyc) : 0;
			if (!memlat_data->common_ev_ids[BE_STALL_IDX])
				stats->be_stall_pct = 100;
			else
				stats->be_stall_pct = cyc ? mult_frac(100,
						delta->common_ctrs[BE_STALL_IDX], cyc) : 0;

			if (static_branch_unlikely(&memlat_telemetry_key)) {
				if (memlat_data->stall_src == STALL_SRC_DT_PMU) {
					stats->mem_stall_delta =
						delta->common_ctrs[BE_STALL_IDX];
					WRITE_ONCE(stats->mem_stall_valid, true);
				} else if (cpumask_test_cpu(cpu, &memlat_data->amu_stall_cpus)) {
					if (stats->amu_stall_inited &&
					    stats->curr_amu_mem_stall >= stats->prev_amu_mem_stall)
						stats->mem_stall_delta =
							stats->curr_amu_mem_stall -
							stats->prev_amu_mem_stall;
					else
						stats->mem_stall_delta = 0;
					stats->prev_amu_mem_stall = stats->curr_amu_mem_stall;
					if (stats->mem_stall_delta > 0)
						stats->amu_stall_nonzero = true;
					WRITE_ONCE(stats->mem_stall_valid,
						   stats->amu_stall_nonzero);
				} else {
					stats->mem_stall_delta = 0;
					WRITE_ONCE(stats->mem_stall_valid, false);
				}
			}
		}
		for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
			memlat_grp = memlat_data->groups[grp];
			if (!memlat_grp) {
				stats->ipm[grp] = 0;
				stats->wb_pct[grp] = 0;
				continue;
			}
			stats->ipm[grp] = delta->common_ctrs[INST_IDX];
			if (delta->grp_ctrs[grp][MISS_IDX])
				stats->ipm[grp] /=
					delta->grp_ctrs[grp][MISS_IDX];

			stats->spm[grp] = delta->common_ctrs[BE_STALL_IDX];
			if ((grp == DCVS_DDR) && (delta->grp_ctrs[DCVS_L3][MISS_IDX]))
				stats->spm[DCVS_DDR] /=
					(delta->grp_ctrs[DCVS_L3][MISS_IDX]);
			else
				stats->spm[grp] = 0;
			if (!memlat_grp->grp_ev_ids[WB_IDX]
					|| !memlat_grp->grp_ev_ids[ACC_IDX])
				stats->wb_pct[grp] = 0;
			else
				stats->wb_pct[grp] = mult_frac(100,
						delta->grp_ctrs[grp][WB_IDX],
						delta->grp_ctrs[grp][ACC_IDX]);

			/* one meas event per memlat_group with group name */
			trace_memlat_dev_meas(dev_name(memlat_grp->dev), cpu,
					delta->common_ctrs[INST_IDX],
					delta->grp_ctrs[grp][MISS_IDX],
					stats->freq_mhz, stats->be_stall_pct,
					stats->wb_pct[grp], stats->ipm[grp],
					stats->fe_stall_pct);

		}
		memcpy(&stats->prev, &stats->curr, sizeof(stats->curr));
	}

	for_each_possible_cpu(cpu) {
		stats = per_cpu(sampling_stats, cpu);
		spin_unlock(&stats->ctrs_lock);
	}
	local_irq_restore(flags);

	if (static_branch_unlikely(&memlat_telemetry_key)) {
		for_each_possible_cpu(cpu) {
			u64 cyc, inst, stall;

			stats = per_cpu(sampling_stats, cpu);
			cyc = stats->delta.common_ctrs[CYC_IDX];
			inst = stats->delta.common_ctrs[INST_IDX];
			stall = stats->mem_stall_delta;
			WRITE_ONCE(stats->ipc_x1000, cyc ?
				   (u32)min_t(u64, div64_u64(inst * 1000ULL, cyc),
					      U32_MAX) : 0);
			WRITE_ONCE(stats->mem_stall_pct, cyc ?
				   min(100U, (u32)div64_u64(stall * 100ULL, cyc)) : 0);
		}
	}
}

static inline u32 memlat_read_cpu_khz(int cpu)
{
	struct cpufreq_policy *policy;

	if (cpu < 0 || !cpu_possible(cpu))
		return 0;
	policy = cpufreq_cpu_get_raw(cpu);
	return policy ? READ_ONCE(policy->cur) : 0;
}

static inline u32 memlat_read_cluster_khz(int first_cpu, int last_cpu)
{
	int cpu;
	u32 khz;

	for (cpu = first_cpu; cpu <= last_cpu; cpu++) {
		if (!cpu_online(cpu))
			continue;
		khz = memlat_read_cpu_khz(cpu);
		if (khz)
			return khz;
	}
	return 0;
}

static inline void set_higher_freq(int *max_cpu, int cpu, u32 *max_cpufreq,
			    u32 cpufreq)
{
	if (cpufreq > *max_cpufreq) {
		*max_cpu = cpu;
		*max_cpufreq = cpufreq;
	}
}

static inline void apply_adaptive_freq(struct memlat_group *memlat_grp,
					u32 *max_freq)
{
	u32 prev_freq = memlat_grp->adaptive_cur_freq;

	if (*max_freq < memlat_grp->adaptive_level_1) {
		*max_freq = memlat_grp->adaptive_level_1;
		memlat_grp->adaptive_cur_freq = memlat_grp->adaptive_level_1;
	} else if (*max_freq < memlat_grp->adaptive_low_freq) {
		*max_freq = memlat_grp->adaptive_low_freq;
		memlat_grp->adaptive_cur_freq = memlat_grp->adaptive_low_freq;
	} else if (*max_freq < memlat_grp->adaptive_high_freq) {
		*max_freq = memlat_grp->adaptive_high_freq;
		memlat_grp->adaptive_cur_freq = memlat_grp->adaptive_high_freq;
	} else
		memlat_grp->adaptive_cur_freq = memlat_grp->adaptive_high_freq;

	if (prev_freq != memlat_grp->adaptive_cur_freq)
		trace_memlat_dev_update(dev_name(memlat_grp->dev),
				0, 0, 0, 0, memlat_grp->adaptive_cur_freq);
}

static void calculate_spm_boost(struct memlat_mon *mon, unsigned int *max_memfreq,
	unsigned int max_spm_cpufreq, unsigned int max_spm, unsigned long long max_miss,
	int max_cpu, unsigned int max_cpufreq, const struct dcvs_table *table)
{
	char flags = 'N';
	u32 i, j, vote_idx;
	int factor;
	u32 miss_delta, max_max_spm_cpufreq = 0, base_vote = 0, indexed_spm_thres = 0,
		avg_spm = 0, indexed_disable_spm_value = 0, miss_delta_pct = 0;
	const struct dcvs_pair *map = table->rows;

	base_vote = *max_memfreq;
	mon->spm_sampled_max_spm[mon->spm_sampled_spm_idx] = max_spm;
	mon->spm_sampled_max_cpu_freq[mon->spm_sampled_spm_idx] = max_spm_cpufreq;
	mon->spm_sampled_spm_idx = (mon->spm_sampled_spm_idx + 1) % mon->spm_window_size;
	for (i = 0; i < mon->spm_window_size; i++) {
		avg_spm += mon->spm_sampled_max_spm[i];
		max_max_spm_cpufreq = max(max_max_spm_cpufreq,
			mon->spm_sampled_max_cpu_freq[i]);
	}
	avg_spm = avg_spm / mon->spm_window_size;
	factor = mult_frac(100, memlat_data->max_cpu_freq_array[max_cpu],
		max_max_spm_cpufreq * 1000);
	indexed_spm_thres = mult_frac(factor, mon->spm_thres, 100);
	indexed_disable_spm_value = mult_frac(factor, mon->spm_disable_spm_value, 100);
	if (avg_spm >= indexed_spm_thres) {
		mon->spm_vote_inc_steps++;
		flags = 'I';
	} else if (avg_spm < indexed_disable_spm_value
		&& mon->spm_vote_inc_steps >= 1) {
		mon->spm_vote_inc_steps--;
		flags = 'D';
	}

	if (mon->spm_vote_inc_steps && max_miss < mon->spm_prev_max_miss) {
		miss_delta = mon->spm_prev_max_miss - max_miss;
		miss_delta_pct = mult_frac(100, miss_delta, mon->spm_prev_max_miss);
		if (miss_delta_pct >= MISS_DELTA_PCT_THRES) {
			mon->spm_vote_inc_steps = 0;
			flags = 'R';
		}
	}
	mon->spm_prev_max_miss = max_miss;
	if (max_spm_cpufreq < SPM_CPU_FREQ_IGN) {
		mon->spm_vote_inc_steps = 0;
		flags = 'O';
	}
	if (mon->spm_vote_inc_steps && *max_memfreq < mon->spm_max_vote) {
		for (i = 0; i < table->nr && map[i].src; i++) {
			if (map[i].dst >= *max_memfreq)
				break;
		}
		for (j = i; j < table->nr && map[j].src; j++) {
			if (map[j].dst >= mon->spm_max_vote)
				break;
		}
		if (i != table->nr && j != table->nr) {
			vote_idx = i + mon->spm_vote_inc_steps;
			vote_idx = min(vote_idx, j);
			if (i + mon->spm_vote_inc_steps > j)
				mon->spm_vote_inc_steps = j - i;
			if (vote_idx < table->nr && map[vote_idx].dst)
				*max_memfreq = min(map[vote_idx].dst,
			mon->spm_max_vote);
		}
	}

	*max_memfreq = max(*max_memfreq, mon->min_freq);
	*max_memfreq = min(*max_memfreq, mon->max_freq);

	if (max_cpufreq || mon->cur_freq != mon->min_freq) {
		trace_memlat_spm_update(dev_name(mon->dev),
			max_spm_cpufreq, max_max_spm_cpufreq, base_vote,
			*max_memfreq, mon->spm_vote_inc_steps,
			flags, indexed_spm_thres, avg_spm,
			indexed_disable_spm_value, miss_delta_pct, max_miss);
	}
}

static void memlat_adaptive_step_cpu(struct memlat_adaptive_cpu *cs,
				     bool cpu_enter, bool cpu_hold,
				     u32 up_samples, u32 down_samples)
{
	if (cs->state == ADAPTIVE_STATE_NORMAL) {
		if (cpu_enter) {
			cs->up_streak++;
			cs->down_streak = 0;
			if (cs->up_streak >= up_samples) {
				cs->state = ADAPTIVE_STATE_PERF;
				cs->up_streak = 0;
			}
		} else {
			cs->up_streak = 0;
		}
	} else {
		if (cpu_hold || cpu_enter) {
			cs->down_streak = 0;
		} else {
			cs->down_streak++;
			cs->up_streak = 0;
			if (cs->down_streak >= down_samples) {
				cs->state = ADAPTIVE_STATE_NORMAL;
				cs->down_streak = 0;
			}
		}
	}
}

static void calculate_mon_sampling_freq(struct memlat_mon *mon)
{
	const struct dcvs_table *table, *normal_table, *perf_table = NULL;
	struct cpu_stats *stats;
	int cpu, max_cpu = cpumask_first(&mon->cpus), trig_cpu = -1;
	u32 max_memfreq, normal_freq, perf_freq = 0, pre_spm_freq;
	u32 max_cpufreq = 0, max_spm_cpufreq = 0, max_cpufreq_scaled = 0;
	u32 ipm_diff, max_spm = 0;
	u32 hw = mon->memlat_grp->hw_type;
	u64 max_miss = 0, trig_miss = 0, trig_inst = 0;
	u32 trig_ipm = U32_MAX, trig_mpki = 0, trig_ipc = 0, trig_stall = 0, trig_mhz = 0;
	bool trig_stall_valid = false;
	bool wb_or_compute = false;
	bool adaptive_on = mon->adaptive_supported &&
			   static_branch_unlikely(&memlat_telemetry_key) &&
			   READ_ONCE(mon->adaptive.enable);
	enum memlat_vote_reason reason = MEMLAT_VOTE_FLOOR;
	enum memlat_adaptive_state cur_state = ADAPTIVE_STATE_NORMAL;

	if (hw >= NUM_DCVS_HW_TYPES)
		return;

	normal_table = rcu_dereference(mon->map.active);
	table = normal_table;

	if (adaptive_on) {
		struct memlat_adaptive *a = &mon->adaptive;
		u32 enter_ipm, exit_ipm, min_miss, min_cpu_mhz;
		u32 enter_stall, exit_stall, enter_ipc, exit_ipc, perf_ipm_ceil;
		u32 up_samples, down_samples;
		u32 adaptive_max_freq = mon->min_freq;
		u32 normal_max_freq = mon->min_freq;
		u32 perf_max_freq = mon->min_freq;
		u32 max_up_streak = 0, max_down_streak = 0;
		bool any_perf = false, any_enter = false;
		bool saw_low_miss = false, saw_stall = false, saw_ipc = false;
		int perf_dom_cpu = -1;
		u32 perf_dom_freq = 0;

		perf_table = rcu_dereference(mon->perf_map.active);
		spin_lock(&a->lock);
		if (a->enable && a->cpu_states) {
			enter_ipm = a->enter_ipm;
			exit_ipm = max(a->enter_ipm, a->exit_ipm);
			min_miss = a->min_miss;
			min_cpu_mhz = a->min_cpu_mhz;
			enter_stall = a->enter_stall_pct;
			exit_stall = min(a->enter_stall_pct, a->exit_stall_pct);
			enter_ipc = a->enter_ipc_x1000;
			exit_ipc = a->exit_ipc_x1000 ?
				   max(a->enter_ipc_x1000, a->exit_ipc_x1000) : 0;
			perf_ipm_ceil = a->perf_ipm_ceil ?
					a->perf_ipm_ceil :
					max(mon->ipm_ceil, exit_ipm);
			up_samples = a->up_samples;
			down_samples = a->down_samples;

			for_each_cpu(cpu, &mon->cpus) {
				struct memlat_adaptive_cpu *cs;
				u32 cpu_scaled = 0;
				u32 cpu_norm_vote = mon->min_freq;
				u32 cpu_perf_vote = mon->min_freq;
				u32 cpu_vote;
				bool cpu_wb = false;
				bool cpu_enter = false, cpu_hold = false;
				u64 miss, inst;
				u32 ipm, ipc, stall_pct;
				bool stall_valid;

				stats = per_cpu(sampling_stats, cpu);
				miss = stats->delta.grp_ctrs[hw][MISS_IDX];
				inst = stats->delta.common_ctrs[INST_IDX];
				ipm = stats->ipm[hw];
				ipc = READ_ONCE(stats->ipc_x1000);
				stall_pct = READ_ONCE(stats->mem_stall_pct);
				stall_valid = READ_ONCE(stats->mem_stall_valid);

				max_miss = max(miss, max_miss);
				max_spm_cpufreq = max(stats->freq_mhz, max_spm_cpufreq);

				if (mon->is_compute || (stats->wb_pct[hw] >= mon->wb_pct_thres &&
				    ipm <= mon->wb_filter_ipm)) {
					cpu_scaled = stats->freq_mhz;
					cpu_wb = true;
					if (cpu_scaled > max_cpufreq)
						wb_or_compute = true;
					set_higher_freq(&max_cpu, cpu, &max_cpufreq, cpu_scaled);
				} else if (ipm <= mon->ipm_ceil) {
					ipm_diff = mon->ipm_ceil - ipm;
					cpu_scaled = stats->freq_mhz;
					if (mon->spm_enable_voting &&
					    stats->freq_mhz >= SPM_CPU_FREQ_IGN)
						max_spm = max(stats->spm[hw], max_spm);
					if (mon->freq_scale_pct &&
					    (stats->freq_mhz > mon->freq_scale_floor_mhz &&
					     stats->freq_mhz < mon->freq_scale_ceil_mhz) &&
					    (stats->fe_stall_pct >= mon->fe_stall_floor ||
					     stats->be_stall_pct >= mon->be_stall_floor)) {
						cpu_scaled += (stats->freq_mhz * ipm_diff *
							mon->freq_scale_pct) /
							(mon->ipm_ceil * 100);
						cpu_scaled = min(mon->freq_scale_ceil_mhz,
								 cpu_scaled);
					}
					if (cpu_scaled > max_cpufreq)
						wb_or_compute = false;
					set_higher_freq(&max_cpu, cpu, &max_cpufreq, cpu_scaled);
				}

				if (cpu_scaled)
					cpu_norm_vote = dcvs_lookup(normal_table, cpu_scaled);
				normal_max_freq = max(normal_max_freq, cpu_norm_vote);

				if (inst > 0 && stats->freq_mhz >= min_cpu_mhz && !cpu_wb) {
					if (ipm <= enter_ipm && miss < min_miss) {
						saw_low_miss = true;
					} else if (ipm <= enter_ipm && enter_stall &&
						   stall_valid && stall_pct < enter_stall) {
						saw_stall = true;
					} else if (ipm <= enter_ipm && enter_ipc &&
						   ipc > enter_ipc) {
						saw_ipc = true;
					} else if (ipm <= enter_ipm) {
						cpu_enter = true;
						any_enter = true;
					}
					if (ipm <= exit_ipm && miss >= min_miss &&
					    (!exit_stall || !stall_valid ||
					     stall_pct >= exit_stall) &&
					    (!exit_ipc || ipc <= exit_ipc))
						cpu_hold = true;
				}

				cs = &a->cpu_states[cpu];
				memlat_adaptive_step_cpu(cs, cpu_enter, cpu_hold,
							 up_samples, down_samples);

				max_up_streak = max(max_up_streak, cs->up_streak);
				max_down_streak = max(max_down_streak, cs->down_streak);

				if (cs->state == ADAPTIVE_STATE_PERF &&
				    !cpu_wb && ipm <= perf_ipm_ceil &&
				    stats->freq_mhz) {
					u32 perf_mhz = cpu_scaled ? cpu_scaled : stats->freq_mhz;

					cpu_perf_vote = dcvs_lookup(perf_table, perf_mhz);
					any_perf = true;
					cpu_vote = cpu_perf_vote;
					perf_max_freq = max(perf_max_freq, cpu_perf_vote);
					if (cpu_perf_vote > perf_dom_freq ||
					    (cpu_perf_vote == perf_dom_freq &&
					     (perf_dom_cpu < 0 || ipm < trig_ipm))) {
						perf_dom_freq = cpu_perf_vote;
						perf_dom_cpu = cpu;
						trig_cpu = cpu;
						trig_ipm = ipm;
						trig_miss = miss;
						trig_inst = inst;
						trig_ipc = ipc;
						trig_stall = stall_pct;
						trig_stall_valid = stall_valid;
						trig_mhz = stats->freq_mhz;
					}
				} else {
					cpu_vote = cpu_norm_vote;
				}

				adaptive_max_freq = max(adaptive_max_freq, cpu_vote);
			}

			normal_freq = normal_max_freq;
			perf_freq = any_perf ? perf_max_freq : normal_max_freq;
			max_memfreq = adaptive_max_freq;

			a->samples_total++;
			if (!any_enter && !any_perf) {
				if (saw_low_miss)
					a->low_miss_rejects++;
				else if (saw_stall)
					a->stall_rejects++;
				else if (saw_ipc)
					a->ipc_rejects++;
			}

			if (any_perf) {
				if (a->state == ADAPTIVE_STATE_NORMAL)
					a->enter_count++;
				a->state = ADAPTIVE_STATE_PERF;
				a->perf_votes++;
				if (max_memfreq > normal_freq) {
					a->boosted_votes++;
					table = perf_table;
					reason = MEMLAT_VOTE_ADAPTIVE_PERF;
				} else if (max_cpufreq) {
					reason = wb_or_compute ?
						MEMLAT_VOTE_COMPUTE_WB : MEMLAT_VOTE_NORMAL_IPM;
				}
			} else {
				if (a->state == ADAPTIVE_STATE_PERF)
					a->exit_count++;
				a->state = ADAPTIVE_STATE_NORMAL;
				a->normal_votes++;
				if (max_cpufreq)
					reason = wb_or_compute ?
						MEMLAT_VOTE_COMPUTE_WB : MEMLAT_VOTE_NORMAL_IPM;
			}
			a->up_streak = max_up_streak;
			a->down_streak = max_down_streak;
			cur_state = a->state;

			if (trig_cpu < 0) {
				stats = per_cpu(sampling_stats, max_cpu);
				trig_cpu = max_cpu;
				trig_ipm = stats->ipm[hw];
				trig_miss = stats->delta.grp_ctrs[hw][MISS_IDX];
				trig_inst = stats->delta.common_ctrs[INST_IDX];
				trig_ipc = READ_ONCE(stats->ipc_x1000);
				trig_stall = READ_ONCE(stats->mem_stall_pct);
				trig_stall_valid = READ_ONCE(stats->mem_stall_valid);
				trig_mhz = stats->freq_mhz;
			}
			a->last_trigger_cpu = trig_cpu;
			a->last_ipm = trig_ipm;
			a->last_ipc_x1000 = trig_ipc;
			a->last_stall_pct = trig_stall;
			a->last_stall_valid = trig_stall_valid;
			a->last_miss = trig_miss;
			a->last_inst = trig_inst;
			a->last_cpu_mhz = trig_mhz;
			a->last_normal_freq = normal_freq;
			a->last_perf_freq = perf_freq;
		} else {
			adaptive_on = false;
		}
		spin_unlock(&a->lock);
	}

	if (!adaptive_on) {
		for_each_cpu(cpu, &mon->cpus) {
			stats = per_cpu(sampling_stats, cpu);
			/* these are max of any CPU (for SPM algo) */
			max_miss = max(stats->delta.grp_ctrs[hw][MISS_IDX], max_miss);
			max_spm_cpufreq = max(stats->freq_mhz, max_spm_cpufreq);
			if (mon->is_compute || (stats->wb_pct[hw] >= mon->wb_pct_thres
			    && stats->ipm[hw] <= mon->wb_filter_ipm)) {
				if (stats->freq_mhz > max_cpufreq)
					wb_or_compute = true;
				set_higher_freq(&max_cpu, cpu, &max_cpufreq,
						stats->freq_mhz);
			} else if (stats->ipm[hw] <= mon->ipm_ceil) {
				ipm_diff = mon->ipm_ceil - stats->ipm[hw];
				max_cpufreq_scaled = stats->freq_mhz;
				if (mon->spm_enable_voting && stats->freq_mhz >= SPM_CPU_FREQ_IGN)
					max_spm = max(stats->spm[hw], max_spm);
				if (mon->freq_scale_pct &&
				    (stats->freq_mhz > mon->freq_scale_floor_mhz &&
				     stats->freq_mhz < mon->freq_scale_ceil_mhz) &&
				    (stats->fe_stall_pct >= mon->fe_stall_floor ||
				     stats->be_stall_pct >= mon->be_stall_floor)) {
					max_cpufreq_scaled += (stats->freq_mhz * ipm_diff *
						mon->freq_scale_pct) / (mon->ipm_ceil * 100);
					max_cpufreq_scaled = min(mon->freq_scale_ceil_mhz,
								 max_cpufreq_scaled);
				}
				if (max_cpufreq_scaled > max_cpufreq)
					wb_or_compute = false;
				set_higher_freq(&max_cpu, cpu, &max_cpufreq,
						max_cpufreq_scaled);
			}
		}

		normal_freq = max_cpufreq ? dcvs_lookup(normal_table, max_cpufreq) : mon->min_freq;
		max_memfreq = normal_freq;
		if (max_cpufreq)
			reason = wb_or_compute ? MEMLAT_VOTE_COMPUTE_WB : MEMLAT_VOTE_NORMAL_IPM;
	}

	pre_spm_freq = max_memfreq;
	if (mon->spm_enable_voting) {
		calculate_spm_boost(mon, &max_memfreq, max_spm_cpufreq, max_spm, max_miss,
			max_cpu, max_cpufreq, table);
		if (max_memfreq > pre_spm_freq)
			reason = MEMLAT_VOTE_SPM_BOOST;
	}

	max_memfreq = max(max_memfreq, mon->min_freq);
	max_memfreq = min(max_memfreq, mon->max_freq);
	WRITE_ONCE(mon->last_reason, reason);

	if (adaptive_on) {
		WRITE_ONCE(mon->adaptive.last_voted_freq, max_memfreq);
		if (trace_memlat_adaptive_update_enabled()) {
			trig_mpki = memlat_calc_mpki_x100(trig_miss, trig_inst);
			trace_memlat_adaptive_update(dev_name(mon->dev), trig_cpu,
				cur_state, reason, trig_mhz, trig_ipm, trig_mpki,
				trig_ipc, trig_stall, trig_miss, normal_freq, max_memfreq);
		}
	}

	if (trace_memlat_freq_change_enabled() && max_memfreq != mon->cur_freq) {
		bool use_trig = (reason == MEMLAT_VOTE_ADAPTIVE_PERF && trig_cpu >= 0);
		int log_cpu = use_trig ? trig_cpu : max_cpu;
		u32 log_mhz, log_ipm, log_mpki, log_ipc, log_stall;
		u64 log_miss, log_inst;
		bool log_stall_valid;

		if (use_trig) {
			log_mhz = trig_mhz;
			log_ipm = trig_ipm;
			log_ipc = trig_ipc;
			log_stall = trig_stall;
			log_stall_valid = trig_stall_valid;
			log_miss = trig_miss;
			log_inst = trig_inst;
		} else {
			stats = per_cpu(sampling_stats, log_cpu);
			log_mhz = stats->freq_mhz;
			log_ipm = stats->ipm[hw];
			log_miss = stats->delta.grp_ctrs[hw][MISS_IDX];
			log_inst = stats->delta.common_ctrs[INST_IDX];
			if (static_branch_unlikely(&memlat_telemetry_key)) {
				log_ipc = READ_ONCE(stats->ipc_x1000);
				log_stall = READ_ONCE(stats->mem_stall_pct);
				log_stall_valid = READ_ONCE(stats->mem_stall_valid);
			} else {
				u64 cyc = stats->delta.common_ctrs[CYC_IDX];

				log_ipc = cyc ? (u32)min_t(u64,
					div64_u64(log_inst * 1000ULL, cyc),
					U32_MAX) : 0;
				log_stall = 0;
				log_stall_valid = false;
			}
		}
		log_mpki = memlat_calc_mpki_x100(log_miss, log_inst);
		{
			struct memlat_freq_change_data td = {
				.prev_freq = mon->cur_freq,
				.new_freq = max_memfreq,
				.state = cur_state,
				.cpu = log_cpu,
				.cpu_mhz = log_mhz,
				.cpu_khz = memlat_read_cpu_khz(log_cpu),
				.c0_khz = memlat_read_cluster_khz(0, 2),
				.c3_khz = memlat_read_cluster_khz(3, 6),
				.c7_khz = memlat_read_cluster_khz(7, 7),
				.ipm = log_ipm,
				.mpki_x100 = log_mpki,
				.ipc_x1000 = log_ipc,
				.stall_pct = log_stall,
				.stall_valid = log_stall_valid,
				.miss = log_miss,
				.inst = log_inst,
			};

			trace_memlat_freq_change(dev_name(mon->dev),
				memlat_reason_names[reason], &td);
		}
	}

	if (max_cpufreq || mon->cur_freq != mon->min_freq) {
		stats = per_cpu(sampling_stats, max_cpu);
		trace_memlat_dev_update(dev_name(mon->dev), max_cpu,
				stats->delta.common_ctrs[INST_IDX],
				stats->delta.grp_ctrs[hw][MISS_IDX],
				max_cpufreq, max_memfreq);
	}

	WRITE_ONCE(mon->cur_freq, max_memfreq);
}

/*
 * updates fast path votes for "cpu" (i.e. fp_votes index)
 * fp_freqs array length MAX_MEMLAT_GRPS (i.e. one freq per grp)
 */
static void update_memlat_fp_vote(int cpu, u32 *fp_freqs)
{
	struct dcvs_freq voted_freqs[MAX_MEMLAT_GRPS];
	u32 max_freqs[MAX_MEMLAT_GRPS] = { 0 };
	int grp, i, ret;
	unsigned long flags;
	struct memlat_group *memlat_grp;
	u32 commit_mask = 0;

	if (!memlat_data->fp_enabled || cpu > NUM_FP_VOTERS)
		return;

	local_irq_save(flags);
	spin_lock(&memlat_data->fp_agg_lock);
	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		memlat_grp = memlat_data->groups[grp];
		if (!memlat_grp || !memlat_grp->fp_voting_enabled)
			continue;
		memlat_grp->fp_votes[cpu] = fp_freqs[grp];

		/* aggregate across all "cpus" */
		for (i = 0; i < NUM_FP_VOTERS; i++)
			max_freqs[grp] = max(memlat_grp->fp_votes[i],
							max_freqs[grp]);
		if (max_freqs[grp] != memlat_grp->fp_freq)
			commit_mask |= BIT(grp);
	}

	if (!commit_mask) {
		spin_unlock(&memlat_data->fp_agg_lock);
		local_irq_restore(flags);
		return;
	}

	spin_lock_nested(&memlat_data->fp_commit_lock, SINGLE_DEPTH_NESTING);
	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		if (!(commit_mask & BIT(grp)))
			continue;
		memlat_grp = memlat_data->groups[grp];
		memlat_grp->fp_freq = max_freqs[grp];
	}
	spin_unlock(&memlat_data->fp_agg_lock);

	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		if (!(commit_mask & BIT(grp)))
			continue;
		voted_freqs[grp].ib = max_freqs[grp];
		voted_freqs[grp].hw_type = grp;
	}
	ret = qcom_dcvs_update_votes(FP_NAME, voted_freqs, commit_mask,
							DCVS_FAST_PATH);
	if (ret < 0)
		pr_err("error updating qcom dcvs fp: %d\n", ret);
	spin_unlock(&memlat_data->fp_commit_lock);
	local_irq_restore(flags);
}

/* sampling path update work */
static void memlat_update_work(struct work_struct *work)
{
	int i, grp, ret;
	struct memlat_group *memlat_grp;
	struct memlat_mon *mon;
	struct dcvs_freq new_freq;
	u32 max_freqs[MAX_MEMLAT_GRPS] = { 0 };

	if (!memlat_data->sampling_enabled)
		return;

	/* A single read-side section for the whole sampling pass. */
	rcu_read_lock();
	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		memlat_grp = memlat_data->groups[grp];
		if (!memlat_grp)
			continue;
		for (i = 0; i < memlat_grp->num_inited_mons; i++) {
			mon = &memlat_grp->mons[i];
			if (!mon || !(mon->type & SAMPLING_MON))
				continue;
			calculate_mon_sampling_freq(mon);
			max_freqs[grp] = max(mon->cur_freq, max_freqs[grp]);
		}
		if (memlat_grp->adaptive_high_freq ||
				memlat_grp->adaptive_low_freq ||
				memlat_grp->adaptive_level_1 ||
				memlat_grp->adaptive_cur_freq)
			apply_adaptive_freq(memlat_grp, &max_freqs[grp]);
	}

	rcu_read_unlock();
	update_memlat_fp_vote(SAMPLING_VOTER, max_freqs);

	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		memlat_grp = memlat_data->groups[grp];
		if (!memlat_grp || memlat_grp->sampling_cur_freq == max_freqs[grp] ||
		    memlat_grp->sampling_path_type == NUM_DCVS_PATHS)
			continue;
		memlat_grp->sampling_cur_freq = max_freqs[grp];
		if (memlat_grp->fp_voting_enabled)
			continue;
		new_freq.ib = max_freqs[grp];
		new_freq.ab = 0;
		new_freq.hw_type = grp;
		ret = qcom_dcvs_update_votes(dev_name(memlat_grp->dev),
				&new_freq, 1, memlat_grp->sampling_path_type);
		if (ret < 0)
			dev_err(memlat_grp->dev, "qcom dcvs err: %d\n", ret);
	}
}

static enum hrtimer_restart memlat_hrtimer_handler(struct hrtimer *timer)
{
	if (memlat_data->sampling_enabled)
		calculate_sampling_stats();
	queue_work(memlat_data->memlat_wq, &memlat_data->work);

	return HRTIMER_NORESTART;
}

static const u64 HALF_TICK_NS = (NSEC_PER_SEC / HZ) >> 1;
#define MEMLAT_UPDATE_DELAY (100 * NSEC_PER_USEC)
static void memlat_jiffies_update_cb(void *unused, void *extra)
{
	ktime_t now;
	s64 delta_ns;

	if (unlikely(!memlat_data->inited || !memlat_data->sampling_enabled))
		return;

	now = ktime_get();
	delta_ns = now - memlat_data->last_jiffy_ts + HALF_TICK_NS;

	if (delta_ns > ms_to_ktime(memlat_data->sample_ms) &&
	    !hrtimer_active(&memlat_data->timer)) {
		hrtimer_start(&memlat_data->timer, MEMLAT_UPDATE_DELAY,
			      HRTIMER_MODE_REL_PINNED);
		memlat_data->last_jiffy_ts = now;
	}
}

/*
 * Note: must hold stats->ctrs_lock and populate stats->raw_ctrs
 * before calling this API.
 */
static void process_raw_ctrs(struct cpu_stats *stats)
{
	int i, grp, idx;
	struct cpu_ctrs *curr_ctrs = &stats->curr;
	struct qcom_pmu_data *raw_ctrs = &stats->raw_ctrs;
	struct memlat_group *memlat_grp;
	u32 event_id;
	u64 ev_data;

	for (i = 0; i < raw_ctrs->num_evs; i++) {
		event_id = raw_ctrs->event_ids[i];
		ev_data = raw_ctrs->ev_data[i];
		if (!event_id)
			break;

		for (idx = 0; idx < NUM_COMMON_EVS; idx++) {
			if (event_id != memlat_data->common_ev_ids[idx])
				continue;
			curr_ctrs->common_ctrs[idx] = ev_data;
			break;
		}
		if (idx < NUM_COMMON_EVS)
			continue;

		for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
			memlat_grp = memlat_data->groups[grp];
			if (!memlat_grp)
				continue;
			for (idx = 0; idx < NUM_GRP_EVS; idx++) {
				if (event_id != memlat_grp->grp_ev_ids[idx])
					continue;
				curr_ctrs->grp_ctrs[grp][idx] = ev_data;
				break;
			}
		}
	}
}

static void memlat_pmu_idle_cb(struct qcom_pmu_data *data, int cpu, int state)
{
	struct cpu_stats *stats = per_cpu(sampling_stats, cpu);
	unsigned long flags;

	if (unlikely(!memlat_data->inited))
		return;

	spin_lock_irqsave(&stats->ctrs_lock, flags);
	memcpy(&stats->raw_ctrs, data, sizeof(*data));
	process_raw_ctrs(stats);
	sample_amu_mem_stall(stats, cpu);
	stats->idle_sample = true;
	spin_unlock_irqrestore(&stats->ctrs_lock, flags);
}

static struct qcom_pmu_notif_node memlat_idle_notif = {
	.idle_cb = memlat_pmu_idle_cb,
};

static void memlat_sched_tick_cb(void *unused, struct rq *rq)
{
	int ret, cpu = smp_processor_id();
	struct cpu_stats *stats;
	ktime_t now;
	s64 delta_ns, sample_ns;
	unsigned long flags;

	if (unlikely(!memlat_data->inited || !memlat_data->sampling_enabled))
		return;

	stats = per_cpu(sampling_stats, cpu);
	if (unlikely(!stats))
		return;

	now = ktime_get();
	sample_ns = ms_to_ktime(memlat_data->sample_ms);
	delta_ns = now - READ_ONCE(stats->last_sample_ts) + HALF_TICK_NS;
	if (delta_ns < sample_ns)
		return;

	spin_lock_irqsave(&stats->ctrs_lock, flags);
	delta_ns = now - stats->last_sample_ts + HALF_TICK_NS;
	if (delta_ns < sample_ns)
		goto out;
	stats->sample_ts = now;
	stats->idle_sample = false;
	stats->raw_ctrs.num_evs = 0;
	ret = qcom_pmu_read_all_local(&stats->raw_ctrs);
	if (ret < 0 || stats->raw_ctrs.num_evs == 0) {
		pr_err_ratelimited("error reading pmu counters on cpu%d: %d\n",
				   cpu, ret);
		goto out;
	}
	process_raw_ctrs(stats);
	sample_amu_mem_stall(stats, cpu);

out:
	spin_unlock_irqrestore(&stats->ctrs_lock, flags);
}

static void get_mpidr_cpu(void *cpu)
{
	u64 mpidr = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;

	*((uint32_t *)cpu) = MPIDR_AFFINITY_LEVEL(mpidr, 1);
}

static int get_mask_and_mpidr_from_pdev(struct platform_device *pdev,
					cpumask_t *mask, u32 *cpus_mpidr)
{
	struct device *dev = &pdev->dev;
	struct device_node *dev_phandle;
	struct device *cpu_dev;
	int cpu, i = 0;
	uint32_t physical_cpu;
	int ret = -ENODEV;

	dev_phandle = of_parse_phandle(dev->of_node, "qcom,cpulist", i++);
	while (dev_phandle) {
		for_each_possible_cpu(cpu) {
			cpu_dev = get_cpu_device(cpu);
			if (cpu_dev && cpu_dev->of_node == dev_phandle) {
				cpumask_set_cpu(cpu, mask);
				smp_call_function_single(cpu, get_mpidr_cpu,
							 &physical_cpu, true);
				*cpus_mpidr |= BIT(physical_cpu);
				ret = 0;
				break;
			}
		}
		of_node_put(dev_phandle);
		dev_phandle = of_parse_phandle(dev->of_node, "qcom,cpulist", i++);
	}

	return ret;
}

#define COREDEV_TBL_PROP	"qcom,cpufreq-memfreq-tbl"

static bool memlat_grps_and_mons_inited(void)
{
	struct memlat_group *memlat_grp;
	int grp;

	if (memlat_data->num_inited_grps < memlat_data->num_grps)
		return false;

	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		memlat_grp = memlat_data->groups[grp];
		if (!memlat_grp)
			continue;
		if (memlat_grp->num_inited_mons < memlat_grp->num_mons)
			return false;
	}

	return true;
}

static int memlat_sampling_init(void)
{
	int cpu;
	struct device *dev = memlat_data->dev;
	struct cpu_stats *stats;

	for_each_possible_cpu(cpu) {
		stats = devm_kzalloc(dev, sizeof(*stats), GFP_KERNEL);
		if (!stats)
			return -ENOMEM;
		per_cpu(sampling_stats, cpu) = stats;
		spin_lock_init(&stats->ctrs_lock);
	}

	memlat_data->memlat_wq = create_freezable_workqueue("memlat_wq");
	if (!memlat_data->memlat_wq) {
		dev_err(dev, "Couldn't create memlat workqueue.\n");
		return -ENOMEM;
	}
	INIT_WORK(&memlat_data->work, &memlat_update_work);

	hrtimer_setup(&memlat_data->timer, memlat_hrtimer_handler, CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	register_trace_android_vh_scheduler_tick(memlat_sched_tick_cb, NULL);
	register_trace_android_vh_jiffies_update(memlat_jiffies_update_cb, NULL);
	qcom_pmu_idle_register(&memlat_idle_notif);

	return 0;
}

static inline bool should_enable_memlat_fp(void)
{
	int grp;
	struct memlat_group *memlat_grp;

	/* wait until all groups have inited before enabling */
	if (memlat_data->num_inited_grps < memlat_data->num_grps)
		return false;

	for (grp = 0; grp < MAX_MEMLAT_GRPS; grp++) {
		memlat_grp = memlat_data->groups[grp];
		if (memlat_grp && memlat_grp->fp_voting_enabled)
			return true;
	}

	return false;
}

static int configure_cpucp_common_events(void)
{
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	int ret = 0, i, j = 0;
	u8 ev_map[NUM_COMMON_EVS];

	memset(ev_map, 0xFF, NUM_COMMON_EVS);
	for (i = 0; i < NUM_COMMON_EVS; i++, j++) {
		if (!memlat_data->common_ev_ids[i])
			continue;

		ret = qcom_get_cpucp_id(memlat_data->common_ev_ids[i], 0);
		if (ret >= 0 && ret < MAX_CPUCP_EVT)
			ev_map[j] = ret;
	}

	ret = ops->set_common_ev_map(memlat_data->ph, ev_map, NUM_COMMON_EVS);
	return ret;
}

static int configure_cpucp_grp(struct memlat_group *grp)
{
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	int ret = 0, i, j = 0;
	struct device_node *of_node = grp->dev->of_node;
	u8 ev_map[NUM_GRP_EVS];

	ret = ops->set_mem_grp(memlat_data->ph, *cpumask_bits(cpu_possible_mask),
			       grp->hw_type);
	if (ret < 0) {
		pr_err("Failed to configure mem grp %s\n", of_node->name);
		return ret;
	}

	memset(ev_map, 0xFF, NUM_GRP_EVS);
	for (i = 0; i < NUM_GRP_EVS; i++, j++) {
		if (!grp->grp_ev_ids[i])
			continue;

		ret = qcom_get_cpucp_id(grp->grp_ev_ids[i], 0);
		if (ret >= 0 && ret < MAX_CPUCP_EVT)
			ev_map[j] = ret;
	}

	ret = ops->set_grp_ev_map(memlat_data->ph, grp->hw_type, ev_map, NUM_GRP_EVS);
	if (ret < 0) {
		pr_err("Failed to configure event map for mem grp %s\n",
							of_node->name);
		return ret;
	}

	ret = ops->adaptive_low_freq(memlat_data->ph, grp->hw_type, 0, grp->adaptive_low_freq);
	if (ret < 0) {
		pr_err("Failed to configure grp adaptive low freq for mem grp %s\n",
								of_node->name);
		return ret;
	}

	ret = ops->adaptive_high_freq(memlat_data->ph, grp->hw_type, 0, grp->adaptive_high_freq);
	if (ret < 0)
		pr_err("Failed to configure grp adaptive high freq for mem grp %s\n",
									of_node->name);
	return ret;
}

static int configure_cpucp_mon(struct memlat_mon *mon)
{
	struct memlat_group *grp = mon->memlat_grp;
	const struct scmi_memlat_vendor_ops *ops = memlat_data->memlat_ops;
	struct device_node *of_node = mon->dev->of_node;
	int ret;
	const char c = ':';

	ret = ops->set_mon(memlat_data->ph, mon->cpus_mpidr, grp->hw_type,
			   mon->is_compute, mon->index, (strrchr(dev_name(mon->dev), c) + 1));
	if (ret < 0) {
		pr_err("failed to configure monitor %s\n", of_node->name);
		return ret;
	}

	ret = ops->ipm_ceil(memlat_data->ph, grp->hw_type, mon->index,
			    mon->ipm_ceil);
	if (ret < 0) {
		pr_err("failed to set ipm ceil for %s\n", of_node->name);
		return ret;
	}

	ret = ops->fe_stall_floor(memlat_data->ph, grp->hw_type, mon->index,
				  mon->fe_stall_floor);
	if (ret < 0) {
		pr_err("failed to set fe stall floor for %s\n", of_node->name);
		return ret;
	}

	ret = ops->be_stall_floor(memlat_data->ph, grp->hw_type, mon->index,
				  mon->be_stall_floor);
	if (ret < 0) {
		pr_err("failed to set be stall floor for %s\n", of_node->name);
		return ret;
	}

	ret = ops->wb_pct_thres(memlat_data->ph, grp->hw_type, mon->index,
				mon->wb_pct_thres);
	if (ret < 0) {
		pr_err("failed to set wb pct for %s\n", of_node->name);
		return ret;
	}

	ret = ops->wb_filter_ipm(memlat_data->ph, grp->hw_type, mon->index,
				 mon->wb_filter_ipm);
	if (ret < 0) {
		pr_err("failed to set wb filter ipm for %s\n", of_node->name);
		return ret;
	}

	ret = ops->freq_scale_pct(memlat_data->ph, grp->hw_type, mon->index,
				  mon->freq_scale_pct);
	if (ret < 0) {
		pr_err("failed to set freq_scale_pct for %s\n", of_node->name);
		return ret;
	}

	ret = ops->freq_scale_ceil_mhz(memlat_data->ph, grp->hw_type, mon->index,
					mon->freq_scale_ceil_mhz);
	if (ret < 0) {
		pr_err("failed to set freq_scale_ceil for %s\n", of_node->name);
		return ret;
	}

	ret = ops->freq_scale_floor_mhz(memlat_data->ph, grp->hw_type, mon->index,
					mon->freq_scale_floor_mhz);
	if (ret < 0) {
		pr_err("failed to set freq_scale_floor on %s\n", of_node->name);
		return ret;
	}

	ret = ops->freq_map(memlat_data->ph, grp->hw_type, mon->index,
			    mon->map.boot->nr, mon->map.boot->rows);
	if (ret < 0) {
		pr_err("failed to configure freq_map for %s\n", of_node->name);
		return ret;
	}

	ret = ops->min_freq(memlat_data->ph, grp->hw_type, mon->index,
			    mon->min_freq);
	if (ret < 0) {
		pr_err("failed to set min_freq for %s\n", of_node->name);
		return ret;
	}

	ret = ops->max_freq(memlat_data->ph, grp->hw_type, mon->index,
			    mon->max_freq);
	if (ret < 0)
		pr_err("failed to set max_freq for %s\n", of_node->name);

	return ret;
}

int cpucp_memlat_init(struct scmi_device *sdev)
{
	int ret = 0, i, j;
	struct scmi_protocol_handle *ph;
	const struct scmi_memlat_vendor_ops *ops;
	struct memlat_group *grp;
	bool start_cpucp_timer = false;

	if (!memlat_data || !memlat_data->inited)
		return -EPROBE_DEFER;

	if (!sdev || !sdev->handle)
		return -EINVAL;

	ops = sdev->handle->devm_protocol_get(sdev, SCMI_PROTOCOL_MEMLAT, &ph);
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	mutex_lock(&memlat_lock);
	memlat_data->ph = ph;
	memlat_data->memlat_ops = ops;

	/* Configure common events */
	ret = configure_cpucp_common_events();
	if (ret < 0) {
		pr_err("Failed to configure common events: %d\n", ret);
		goto memlat_unlock;
	}

	/* Configure group/mon parameters */
	for (i = 0; i < MAX_MEMLAT_GRPS; i++) {
		grp = memlat_data->groups[i];
		if (!grp || !grp->cpucp_enabled)
			continue;
		ret = configure_cpucp_grp(grp);
		if (ret < 0) {
			pr_err("Failed to configure mem group: %d\n", ret);
			goto memlat_unlock;
		}

		mutex_lock(&grp->mons_lock);
		for (j = 0; j < grp->num_inited_mons; j++) {
			if (grp->mons[j].type != CPUCP_MON)
				continue;
			/* Configure per monitor parameters */
			ret = configure_cpucp_mon(&grp->mons[j]);
			if (ret < 0) {
				pr_err("failed to configure mon: %d\n", ret);
				goto mons_unlock;
			}
			start_cpucp_timer = true;
		}
		mutex_unlock(&grp->mons_lock);
	}

	ret = ops->sample_ms(memlat_data->ph, memlat_data->cpucp_sample_ms);
	if (ret < 0) {
		pr_err("failed to set cpucp sample_ms\n");
		goto memlat_unlock;
	}

	/* Start sampling and voting timer */
	if (start_cpucp_timer) {
		ret = ops->start_timer(memlat_data->ph);
		if (ret < 0)
			pr_err("Error in starting the mem group timer %d\n", ret);
	}
	pr_info("cpucp_memlat_init done (force_cpucp=%d, timer_started=%d, ret=%d)\n",
		force_cpucp, start_cpucp_timer, ret);
	goto memlat_unlock;

mons_unlock:
	mutex_unlock(&grp->mons_lock);
memlat_unlock:
	if (ret < 0)
		memlat_data->memlat_ops = NULL;
	mutex_unlock(&memlat_lock);
	return ret;
}
EXPORT_SYMBOL(cpucp_memlat_init);

#define INST_EV		0x08
#define CYC_EV		0x11
static int memlat_dev_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct kobject *dcvs_kobj;
	struct memlat_dev_data *dev_data;
	int i, cpu, ret, num_cpus;
	u32 event_id;
	struct cpufreq_policy *policy;
	struct cpufreq_frequency_table *table;

	dev_data = devm_kzalloc(dev, sizeof(*dev_data), GFP_KERNEL);
	if (!dev_data)
		return -ENOMEM;

	dev_data->dev = dev;
	dev_data->sample_ms = 8;
	dev_data->cpucp_sample_ms = 8;

	dev_data->num_grps = of_get_available_child_count(dev->of_node);
	if (!dev_data->num_grps) {
		dev_err(dev, "No memlat grps provided!\n");
		return -ENODEV;
	}

	ret = of_property_read_u32(dev->of_node, "qcom,inst-ev", &event_id);
	if (ret < 0) {
		dev_dbg(dev, "Inst event not specified. Using def:0x%x\n",
			INST_EV);
		event_id = INST_EV;
	}
	dev_data->common_ev_ids[INST_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,cyc-ev", &event_id);
	if (ret < 0) {
		dev_dbg(dev, "Cyc event not specified. Using def:0x%x\n",
			CYC_EV);
		event_id = CYC_EV;
	}
	dev_data->common_ev_ids[CYC_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,fe-stall-ev", &event_id);
	if (ret < 0)
		dev_dbg(dev, "FE Stall event not specified. Skipping.\n");
	else
		dev_data->common_ev_ids[FE_STALL_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,be-stall-ev", &event_id);
	if (ret < 0) {
		dev_dbg(dev, "BE Stall event not specified. Probing AMU.\n");
	} else {
		dev_data->common_ev_ids[BE_STALL_IDX] = event_id;
		dev_data->stall_src = STALL_SRC_DT_PMU;
	}

	for_each_possible_cpu(cpu) {
		for (i = 0; i < NUM_COMMON_EVS; i++) {
			event_id = dev_data->common_ev_ids[i];
			if (!event_id)
				continue;
			ret = qcom_pmu_event_supported(event_id, cpu);
			if (!ret)
				continue;
			if (ret != -EPROBE_DEFER) {
				dev_err(dev, "ev=%u not found on cpu%d: %d\n",
						event_id, cpu, ret);
				if (event_id == INST_EV || event_id == CYC_EV)
					return ret;
			} else
				return ret;
		}
	}

	dcvs_kobj = qcom_dcvs_kobject_get(NUM_DCVS_HW_TYPES);
	if (IS_ERR(dcvs_kobj)) {
		ret = PTR_ERR(dcvs_kobj);
		dev_err(dev, "error getting kobj from qcom_dcvs: %d\n", ret);
		return ret;
	}
	ret = kobject_init_and_add(&dev_data->kobj, &memlat_settings_ktype,
					dcvs_kobj, "memlat_settings");
	if (ret < 0) {
		dev_err(dev, "failed to init memlat settings kobj: %d\n", ret);
		kobject_put(&dev_data->kobj);
		return ret;
	}

	if (dev_data->stall_src == STALL_SRC_NONE &&
	    IS_ENABLED(CONFIG_ARM64_AMU_EXTN)) {
		cpumask_clear(&dev_data->amu_stall_cpus);
		for_each_possible_cpu(cpu) {
			if (cpu_has_amu_feat(cpu))
				cpumask_set_cpu(cpu, &dev_data->amu_stall_cpus);
		}
		if (!cpumask_empty(&dev_data->amu_stall_cpus)) {
			dev_data->stall_src = STALL_SRC_AMU;
			dev_info(dev, "AMU mem_stall enabled on cpus %*pbl\n",
				 cpumask_pr_args(&dev_data->amu_stall_cpus));
		} else {
			dev_info(dev, "No DT or AMU backend stall counter available\n");
		}
	}

	memlat_data = dev_data;
	num_cpus = cpumask_last(cpu_possible_mask) + 1;
	memlat_data->max_cpu_freq_array = devm_kzalloc(dev,
			num_cpus * sizeof(unsigned int), GFP_KERNEL);
	if (!memlat_data->max_cpu_freq_array)
		return -ENOMEM;
	for_each_possible_cpu(cpu) {
		policy = cpufreq_cpu_get_raw(cpu);
		if (!policy)
			continue;
		table = policy->freq_table;
		for (i = 0; i < LUT_MAX_ENTRIES &&
				table[i].frequency != CPUFREQ_TABLE_END; i++) {
			if (table[i].flags == CPUFREQ_BOOST_FREQ)
				break;
		}
		if (i > 0)
			memlat_data->max_cpu_freq_array[cpu] =
				table[i - 1].frequency;
	}

	return 0;
}

static int memlat_grp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct memlat_group *memlat_grp;
	int i, cpu, ret;
	u32 event_id, num_mons;
	u32 hw_type = NUM_DCVS_PATHS, path_type = NUM_DCVS_PATHS;
	struct device_node *of_node;

	of_node = of_parse_phandle(dev->of_node, "qcom,target-dev", 0);
	if (!of_node) {
		dev_err(dev, "Unable to find target-dev for grp\n");
		return -EINVAL;
	}

	ret = of_property_read_u32(of_node, "qcom,dcvs-hw-type", &hw_type);
	if (ret < 0 || hw_type >= NUM_DCVS_HW_TYPES) {
		dev_err(dev, "invalid dcvs hw_type=%d, ret=%d\n", hw_type, ret);
		of_node_put(of_node);
		return -EINVAL;
	}
	of_node_put(of_node);

	memlat_grp = devm_kzalloc(dev, sizeof(*memlat_grp), GFP_KERNEL);
	if (!memlat_grp)
		return -ENOMEM;

	memlat_grp->hw_type = hw_type;
	memlat_grp->dev = dev;

	memlat_grp->dcvs_kobj = qcom_dcvs_kobject_get(hw_type);
	if (IS_ERR(memlat_grp->dcvs_kobj)) {
		ret = PTR_ERR(memlat_grp->dcvs_kobj);
		dev_err(dev, "error getting kobj from qcom_dcvs: %d\n", ret);
		return ret;
	}

	of_node = of_parse_phandle(dev->of_node, "qcom,sampling-path", 0);
	if (of_node) {
		ret = of_property_read_u32(of_node, "qcom,dcvs-path-type",
								&path_type);
		if (ret < 0 || path_type >= NUM_DCVS_PATHS) {
			dev_err(dev, "invalid dcvs path: %d, ret=%d\n",
							path_type, ret);
			of_node_put(of_node);
			return -EINVAL;
		}
		if (path_type == DCVS_FAST_PATH)
			ret = qcom_dcvs_register_voter(FP_NAME, hw_type,
								path_type);
		else
			ret = qcom_dcvs_register_voter(dev_name(dev), hw_type,
								path_type);
		if (ret < 0) {
			dev_err(dev, "qcom dcvs registration error: %d\n", ret);
			of_node_put(of_node);
			return ret;
		}
		memlat_grp->sampling_path_type = path_type;
	} else
		memlat_grp->sampling_path_type = NUM_DCVS_PATHS;
	of_node_put(of_node);

	of_node = of_parse_phandle(dev->of_node, "qcom,threadlat-path", 0);
	if (of_node) {
		ret = of_property_read_u32(of_node, "qcom,dcvs-path-type",
								&path_type);
		if (ret < 0 || path_type >= NUM_DCVS_PATHS) {
			dev_err(dev, "invalid dcvs path: %d, ret=%d\n",
							path_type, ret);
			of_node_put(of_node);
			return -EINVAL;
		}
		memlat_grp->threadlat_path_type = path_type;
	} else
		memlat_grp->threadlat_path_type = NUM_DCVS_PATHS;
	of_node_put(of_node);

	if (path_type >= NUM_DCVS_PATHS) {
		dev_err(dev, "error: no dcvs voting paths\n");
		return -ENODEV;
	}
	if (memlat_grp->sampling_path_type == DCVS_FAST_PATH ||
			memlat_grp->threadlat_path_type == DCVS_FAST_PATH) {
		memlat_grp->fp_voting_enabled = true;
		memlat_grp->fp_votes = devm_kzalloc(dev, NUM_FP_VOTERS *
						sizeof(*memlat_grp->fp_votes),
						GFP_KERNEL);
	}

	num_mons = of_get_available_child_count(dev->of_node);
	if (!num_mons) {
		dev_err(dev, "No mons provided!\n");
		return -ENODEV;
	}
	memlat_grp->mons =
		devm_kzalloc(dev, num_mons * sizeof(*memlat_grp->mons),
				GFP_KERNEL);
	if (!memlat_grp->mons)
		return -ENOMEM;
	memlat_grp->num_mons = num_mons;
	memlat_grp->num_inited_mons = 0;
	mutex_init(&memlat_grp->mons_lock);

	ret = of_property_read_u32(dev->of_node, "qcom,miss-ev", &event_id);
	if (ret < 0) {
		dev_err(dev, "Cache miss event missing for grp: %d\n", ret);
		return -EINVAL;
	}
	memlat_grp->grp_ev_ids[MISS_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,access-ev",
				   &event_id);
	if (ret < 0)
		dev_dbg(dev, "Access event not specified. Skipping.\n");
	else
		memlat_grp->grp_ev_ids[ACC_IDX] = event_id;

	ret = of_property_read_u32(dev->of_node, "qcom,wb-ev", &event_id);
	if (ret < 0)
		dev_dbg(dev, "WB event not specified. Skipping.\n");
	else
		memlat_grp->grp_ev_ids[WB_IDX] = event_id;

	for_each_possible_cpu(cpu) {
		for (i = 0; i < NUM_GRP_EVS; i++) {
			event_id = memlat_grp->grp_ev_ids[i];
			if (!event_id)
				continue;
			ret = qcom_pmu_event_supported(event_id, cpu);
			if (!ret)
				continue;
			if (ret != -EPROBE_DEFER)
				dev_err(dev, "ev=%u not found on cpu%d: %d\n",
						event_id, cpu, ret);
			return ret;
		}
	}

	ret = kobject_init_and_add(&memlat_grp->kobj, &memlat_grp_ktype,
				memlat_grp->dcvs_kobj, "memlat");

	mutex_lock(&memlat_lock);
	memlat_data->num_inited_grps++;
	memlat_data->groups[hw_type] = memlat_grp;
	if (!memlat_data->fp_enabled && should_enable_memlat_fp()) {
		spin_lock_init(&memlat_data->fp_agg_lock);
		spin_lock_init(&memlat_data->fp_commit_lock);
		memlat_data->fp_enabled = true;
	}
	mutex_unlock(&memlat_lock);

	dev_set_drvdata(dev, memlat_grp);

	return 0;
}

static int memlat_mon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	struct memlat_group *memlat_grp;
	struct memlat_mon *mon;
	struct device_node *of_node = dev->of_node;
	u32 num_cpus;

	memlat_grp = dev_get_drvdata(dev->parent);
	if (!memlat_grp) {
		dev_err(dev, "Mon probe called without memlat_grp inited.\n");
		return -ENODEV;
	}

	mutex_lock(&memlat_grp->mons_lock);
	mon = &memlat_grp->mons[memlat_grp->num_inited_mons];
	mon->memlat_grp = memlat_grp;
	mon->dev = dev;

	if (get_mask_and_mpidr_from_pdev(pdev, &mon->cpus, &mon->cpus_mpidr)) {
		dev_err(dev, "Mon missing cpulist\n");
		ret = -ENODEV;
		memlat_grp->num_mons--;
		goto unlock_out_init;
	}

	num_cpus = cpumask_weight(&mon->cpus);

	{
		bool use_sampling = of_property_read_bool(dev->of_node, "qcom,sampling-enabled");
		bool use_cpucp = of_property_read_bool(dev->of_node, "qcom,cpucp-enabled");

		if (force_cpucp && use_sampling) {
			use_cpucp = true;
			use_sampling = false;
		}

		if (use_sampling) {
			mutex_lock(&memlat_lock);
			if (!memlat_data->sampling_enabled) {
				ret = memlat_sampling_init();
				if (ret < 0) {
					mutex_unlock(&memlat_lock);
					goto unlock_out;
				}
				memlat_data->sampling_enabled = true;
			}
			mutex_unlock(&memlat_lock);
			mon->type |= SAMPLING_MON;
		}

		if (of_property_read_bool(dev->of_node, "qcom,threadlat-enabled"))
			mon->type |= THREADLAT_MON;

		if (use_cpucp) {
			mon->type |= CPUCP_MON;
			memlat_grp->cpucp_enabled = true;
		}
	}

	if (!mon->type) {
		dev_err(dev, "No types configured for mon!\n");
		ret = -ENODEV;
		goto unlock_out;
	}

	if (of_property_read_bool(dev->of_node, "qcom,compute-mon"))
		mon->is_compute = true;

	mon->ipm_ceil = 400;
	mon->fe_stall_floor = 0;
	mon->be_stall_floor = 0;
	mon->freq_scale_pct = 0;
	mon->wb_pct_thres = 100;
	mon->wb_filter_ipm = 25000;
	mon->freq_scale_ceil_mhz = 5000;
	mon->freq_scale_floor_mhz = 5000;
	mon->spm_thres = MAX_SPM_THRES;
	mon->spm_drop_pct = 20;
	mon->spm_window_size = 10;

	if (of_parse_phandle(of_node, COREDEV_TBL_PROP, 0))
		of_node = of_parse_phandle(of_node, COREDEV_TBL_PROP, 0);
	if (of_get_child_count(of_node))
		of_node = qcom_dcvs_get_ddr_child_node(of_node);

	ret = dcvs_map_init(&mon->map, dev, of_node, COREDEV_TBL_PROP,
			    memlat_grp->hw_type, false);
	if (ret)
		goto unlock_out;

	mon->mon_min_freq = mon->min_freq = dcvs_lookup(mon->map.boot, 0);
	mon->mon_max_freq = mon->max_freq = dcvs_lookup(mon->map.boot, U32_MAX);
	mon->cur_freq = mon->min_freq;
	mon->spm_max_vote = mon->min_freq;
	mon->last_reason = MEMLAT_VOTE_FLOOR;

	if (memlat_grp->hw_type == DCVS_DDR && mon->type == SAMPLING_MON &&
	    !mon->is_compute &&
	    (of_node_name_eq(dev->of_node, "gold") ||
	     of_node_name_eq(dev->of_node, "prime"))) {
		struct dcvs_pair *perf_rows;
		u32 nr = mon->map.boot->nr;
		u32 i;

		perf_rows = kmemdup_array(mon->map.boot->rows, nr,
					  sizeof(*perf_rows), GFP_KERNEL);
		if (!perf_rows) {
			ret = -ENOMEM;
			goto unlock_out;
		}
		for (i = 0; i < nr; i++) {
			if (perf_rows[i].src == ADAPTIVE_LM_SRC_MHZ &&
			    perf_rows[i].dst == ADAPTIVE_LM_ORIG_DDR_KHZ &&
			    mon->mon_max_freq >= ADAPTIVE_LM_PERF_DDR_KHZ &&
			    dcvs_valid_target(DCVS_DDR, ADAPTIVE_LM_PERF_DDR_KHZ))
				perf_rows[i].dst = ADAPTIVE_LM_PERF_DDR_KHZ;
			if (i > 0 && perf_rows[i].dst < perf_rows[i - 1].dst)
				perf_rows[i].dst = perf_rows[i - 1].dst;
		}
		ret = dcvs_map_init_rows(&mon->perf_map, dev, perf_rows, nr,
					 memlat_grp->hw_type);
		kfree(perf_rows);
		if (ret)
			goto unlock_out;
		mon->adaptive.cpu_states = devm_kcalloc(dev, nr_cpu_ids,
				sizeof(*mon->adaptive.cpu_states), GFP_KERNEL);
		if (!mon->adaptive.cpu_states) {
			ret = -ENOMEM;
			goto unlock_out;
		}
		mon->adaptive.num_cpu_states = nr_cpu_ids;
		if (of_node_name_eq(dev->of_node, "prime")) {
			mon->adaptive.def_enter_stall_pct = ADAPTIVE_PRIME_ENTER_STALL_PCT;
			mon->adaptive.def_exit_stall_pct = ADAPTIVE_PRIME_EXIT_STALL_PCT;
			mon->adaptive.def_enter_ipc_x1000 = ADAPTIVE_PRIME_ENTER_IPC_X1000;
			mon->adaptive.def_exit_ipc_x1000 = ADAPTIVE_PRIME_EXIT_IPC_X1000;
		} else {
			mon->adaptive.def_enter_stall_pct = ADAPTIVE_DEF_ENTER_STALL_PCT;
			mon->adaptive.def_exit_stall_pct = ADAPTIVE_DEF_EXIT_STALL_PCT;
			mon->adaptive.def_enter_ipc_x1000 = ADAPTIVE_DEF_ENTER_IPC_X1000;
			mon->adaptive.def_exit_ipc_x1000 = ADAPTIVE_DEF_EXIT_IPC_X1000;
		}
		spin_lock_init(&mon->adaptive.lock);
		memlat_adaptive_reset_all_locked(&mon->adaptive);
		mon->adaptive_supported = true;
	}

	if (mon->is_compute)
		ret = kobject_init_and_add(&mon->kobj, &compute_mon_ktype,
					memlat_grp->dcvs_kobj, dev_name(dev));
	else
		ret = kobject_init_and_add(&mon->kobj, &memlat_mon_ktype,
					memlat_grp->dcvs_kobj, dev_name(dev));
	if (ret < 0) {
		dev_err(dev, "failed to init memlat mon kobj: %d\n", ret);
		kobject_put(&mon->kobj);
		goto unlock_out;
	}

	mon->index = memlat_grp->num_inited_mons++;
unlock_out_init:
	if (memlat_grps_and_mons_inited())
		memlat_data->inited = true;

unlock_out:
	mutex_unlock(&memlat_grp->mons_lock);
	return ret;
}

static int qcom_memlat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret = 0;
	const struct memlat_spec *spec = of_device_get_match_data(dev);
	enum memlat_type type = NUM_MEMLAT_TYPES;

	if (spec)
		type = spec->type;

	switch (type) {
	case MEMLAT_DEV:
		if (memlat_data) {
			dev_err(dev, "only one memlat device allowed\n");
			ret = -ENODEV;
		}
		ret = memlat_dev_probe(pdev);
		if (!ret && of_get_available_child_count(dev->of_node))
			of_platform_populate(dev->of_node, NULL, NULL, dev);
		break;
	case MEMLAT_GRP:
		ret = memlat_grp_probe(pdev);
		if (!ret && of_get_available_child_count(dev->of_node))
			of_platform_populate(dev->of_node, NULL, NULL, dev);
		break;
	case MEMLAT_MON:
		ret = memlat_mon_probe(pdev);
		break;
	default:
		/*
		 * This should never happen.
		 */
		dev_err(dev, "Invalid memlat mon type specified: %u\n", type);
		return -EINVAL;
	}

	if (ret < 0) {
		dev_err(dev, "Failure to probe memlat device: %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct memlat_spec spec[] = {
	[0] = { MEMLAT_DEV },
	[1] = { MEMLAT_GRP },
	[2] = { MEMLAT_MON },
};

static const struct of_device_id memlat_match_table[] = {
	{ .compatible = "qcom,memlat", .data = &spec[0] },
	{ .compatible = "qcom,memlat-grp", .data = &spec[1] },
	{ .compatible = "qcom,memlat-mon", .data = &spec[2] },
	{}
};

static struct platform_driver qcom_memlat_driver = {
	.probe = qcom_memlat_probe,
	.driver = {
		.name = "qcom-memlat",
		.of_match_table = memlat_match_table,
		.suppress_bind_attrs = true,
	},
};

static int __init qcom_memlat_init(void)
{
	return platform_driver_register(&qcom_memlat_driver);
}

#if IS_MODULE(CONFIG_QCOM_MEMLAT)
module_init(qcom_memlat_init);
#else
arch_initcall(qcom_memlat_init);
#endif

MODULE_DESCRIPTION("QCOM MEMLAT Driver");
MODULE_LICENSE("GPL v2");
