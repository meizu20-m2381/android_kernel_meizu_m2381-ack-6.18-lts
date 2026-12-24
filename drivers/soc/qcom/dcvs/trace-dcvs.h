/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2020-2021, The Linux Foundation. All rights reserved.
 */

#if !defined(_TRACE_DCVS_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_DCVS_H

#undef TRACE_SYSTEM
#define TRACE_SYSTEM dcvs

#include <linux/tracepoint.h>
#include <soc/qcom/dcvs.h>

TRACE_EVENT(qcom_dcvs_update,

	TP_PROTO(const char *name, int hw, int path, unsigned long ib,
		 unsigned long path_ib, unsigned long ab, unsigned long path_ab,
		 unsigned long boost_freq),

	TP_ARGS(name, hw, path, ib, path_ib, ab, path_ab, boost_freq),

	TP_STRUCT__entry(
		__string(name, name)
		__field(int, hw)
		__field(int, path)
		__field(unsigned long, ib)
		__field(unsigned long, path_ib)
		__field(unsigned long, ab)
		__field(unsigned long, path_ab)
		__field(unsigned long, boost_freq)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->hw = hw;
		__entry->path = path;
		__entry->ib = ib;
		__entry->path_ib = path_ib;
		__entry->ab = ab;
		__entry->path_ab = path_ab;
		__entry->boost_freq = boost_freq;
	),

	TP_printk("name=%s hw=%d path=%d ib=%lu path_ib=%lu ab=%lu path_ab=%lu boost=%lu",
		__get_str(name),
		__entry->hw,
		__entry->path,
		__entry->ib,
		__entry->path_ib,
		__entry->ab,
		__entry->path_ab,
		__entry->boost_freq)
);

TRACE_EVENT(qcom_dcvs_boost,

	TP_PROTO(int hw, int path, unsigned long boost, unsigned long path_ib,
		 unsigned long path_ab),

	TP_ARGS(hw, path, boost, path_ib, path_ab),

	TP_STRUCT__entry(
		__field(int, hw)
		__field(int, path)
		__field(unsigned long, boost)
		__field(unsigned long, path_ib)
		__field(unsigned long, path_ab)
	),

	TP_fast_assign(
		__entry->hw = hw;
		__entry->path = path;
		__entry->boost = boost;
		__entry->path_ib = path_ib;
		__entry->path_ab = path_ab;
	),

	TP_printk("hw=%d path=%d boost=%lu path_ib=%lu path_ab=%lu",
		__entry->hw,
		__entry->path,
		__entry->boost,
		__entry->path_ib,
		__entry->path_ab)
);

TRACE_EVENT(memlat_dev_meas,

	TP_PROTO(const char *name, unsigned int dev_id, unsigned long inst,
		 unsigned long mem, unsigned long freq, unsigned int stall,
		 unsigned int wb, unsigned int ratio, unsigned int fe_stall),

	TP_ARGS(name, dev_id, inst, mem, freq, stall, wb, ratio, fe_stall),

	TP_STRUCT__entry(
		__string(name, name)
		__field(unsigned int, dev_id)
		__field(unsigned long, inst)
		__field(unsigned long, mem)
		__field(unsigned long, freq)
		__field(unsigned int, stall)
		__field(unsigned int, wb)
		__field(unsigned int, ratio)
		__field(unsigned int, fe_stall)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->dev_id = dev_id;
		__entry->inst = inst;
		__entry->mem = mem;
		__entry->freq = freq;
		__entry->stall = stall;
		__entry->wb = wb;
		__entry->ratio = ratio;
		__entry->fe_stall = fe_stall;
	),

	TP_printk("dev: %s, id=%u, inst=%lu, mem=%lu, freq=%lu, stall=%u, wb=%u, ratio=%u, fe_stall=%u",
		__get_str(name),
		__entry->dev_id,
		__entry->inst,
		__entry->mem,
		__entry->freq,
		__entry->stall,
		__entry->wb,
		__entry->ratio,
		__entry->fe_stall)
);

TRACE_EVENT(memlat_dev_update,

	TP_PROTO(const char *name, unsigned int dev_id, unsigned long inst,
		 unsigned long mem, unsigned long freq, unsigned long vote),

	TP_ARGS(name, dev_id, inst, mem, freq, vote),

	TP_STRUCT__entry(
		__string(name, name)
		__field(unsigned int, dev_id)
		__field(unsigned long, inst)
		__field(unsigned long, mem)
		__field(unsigned long, freq)
		__field(unsigned long, vote)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->dev_id = dev_id;
		__entry->inst = inst;
		__entry->mem = mem;
		__entry->freq = freq;
		__entry->vote = vote;
	),

	TP_printk("dev: %s, id=%u, inst=%lu, mem=%lu, freq=%lu, vote=%lu",
		__get_str(name),
		__entry->dev_id,
		__entry->inst,
		__entry->mem,
		__entry->freq,
		__entry->vote)
);

TRACE_EVENT(bw_hwmon_meas,

	TP_PROTO(const char *name, unsigned long mbps,
		 unsigned long us, int wake),

	TP_ARGS(name, mbps, us, wake),

	TP_STRUCT__entry(
		__string(name,			name)
		__field(unsigned long,		mbps)
		__field(unsigned long,		us)
		__field(int,			wake)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->mbps = mbps;
		__entry->us = us;
		__entry->wake = wake;
	),

	TP_printk("dev: %s, mbps = %lu, us = %lu, wake = %d",
		__get_str(name),
		__entry->mbps,
		__entry->us,
		__entry->wake)
);

TRACE_EVENT(bw_hwmon_update,

	TP_PROTO(const char *name, unsigned long mbps, unsigned long freq,
		 unsigned long up_thres, unsigned long down_thres),

	TP_ARGS(name, mbps, freq, up_thres, down_thres),

	TP_STRUCT__entry(
		__string(name,			name)
		__field(unsigned long,		mbps)
		__field(unsigned long,		freq)
		__field(unsigned long,		up_thres)
		__field(unsigned long,		down_thres)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->mbps = mbps;
		__entry->freq = freq;
		__entry->up_thres = up_thres;
		__entry->down_thres = down_thres;
	),

	TP_printk("dev: %s, mbps = %lu, freq = %lu, up = %lu, down = %lu",
		__get_str(name),
		__entry->mbps,
		__entry->freq,
		__entry->up_thres,
		__entry->down_thres)
);

TRACE_EVENT(memlat_spm_update,

	TP_PROTO(const char *name, unsigned long spm_cpu_freq,
		unsigned long max_spm_cpu_freq, unsigned long base_vote,
		unsigned long spm_vote, unsigned long spm_vote_inc_steps,
		char flags, unsigned long indexed_spm_thres, unsigned long avg_spm,
		unsigned long indexed_disable_spm_value, unsigned long miss_delta_pct,
		unsigned long max_miss),

	TP_ARGS(name, spm_cpu_freq, max_spm_cpu_freq, base_vote, spm_vote, spm_vote_inc_steps,
		flags, indexed_spm_thres, avg_spm, indexed_disable_spm_value, miss_delta_pct,
		max_miss),

	TP_STRUCT__entry(
		__string(name, name)
		__field(unsigned long, spm_cpu_freq)
		__field(unsigned long, max_spm_cpu_freq)
		__field(unsigned long, base_vote)
		__field(unsigned long, spm_vote)
		__field(unsigned long, spm_vote_inc_steps)
		__field(char, flags)
		__field(unsigned long, indexed_spm_thres)
		__field(unsigned long, avg_spm)
		__field(unsigned long, indexed_disable_spm_value)
		__field(unsigned long, miss_delta_pct)
		__field(unsigned long, max_miss)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->spm_cpu_freq = spm_cpu_freq;
		__entry->max_spm_cpu_freq = max_spm_cpu_freq;
		__entry->base_vote = base_vote;
		__entry->spm_vote = spm_vote;
		__entry->spm_vote_inc_steps = spm_vote_inc_steps;
		__entry->flags = flags;
		__entry->indexed_spm_thres = indexed_spm_thres;
		__entry->avg_spm = avg_spm;
		__entry->indexed_disable_spm_value = indexed_disable_spm_value;
		__entry->miss_delta_pct = miss_delta_pct;
		__entry->max_miss = max_miss;
	),

	TP_printk("dev: %s spm_cpu_freq=%lu max_spm_cpu_freq=%lu base_vote=%lu spm_vote=%lu spm_vote_inc_steps=%lu flags=%c indexed_spm_thres=%lu avg_spm=%lu indexed_disable_spm_value=%lu miss_delta_pct=%lu max_miss=%lu",
		__get_str(name),
		__entry->spm_cpu_freq,
		__entry->max_spm_cpu_freq,
		__entry->base_vote,
		__entry->spm_vote,
		__entry->spm_vote_inc_steps,
		__entry->flags,
		__entry->indexed_spm_thres,
		__entry->avg_spm,
		__entry->indexed_disable_spm_value,
		__entry->miss_delta_pct,
		__entry->max_miss)
);

TRACE_EVENT(bw_hwmon_debug,

	TP_PROTO(const char *name, unsigned long mbps, unsigned long zone,
		 unsigned long hist_max, unsigned long hist_mem,
		 unsigned long hyst_mbps, unsigned long hyst_len),

	TP_ARGS(name, mbps, zone, hist_max, hist_mem, hyst_mbps, hyst_len),

	TP_STRUCT__entry(
		__string(name,			name)
		__field(unsigned long,		mbps)
		__field(unsigned long,		zone)
		__field(unsigned long,		hist_max)
		__field(unsigned long,		hist_mem)
		__field(unsigned long,		hyst_mbps)
		__field(unsigned long,		hyst_len)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->mbps = mbps;
		__entry->zone = zone;
		__entry->hist_max = hist_max;
		__entry->hist_mem = hist_mem;
		__entry->hyst_mbps = hyst_mbps;
		__entry->hyst_len = hyst_len;
	),

	TP_printk("dev=%s mbps=%lu zone=%lu hist_max=%lu hist_mem=%lu hyst_mbps=%lu hyst_len=%lu",
		__get_str(name),
		__entry->mbps,
		__entry->zone,
		__entry->hist_max,
		__entry->hist_mem,
		__entry->hyst_mbps,
		__entry->hyst_len)
);

TRACE_EVENT(memlat_adaptive_update,

	TP_PROTO(const char *name, int cpu, unsigned int state,
		 unsigned int reason, unsigned int cpu_mhz, unsigned int ipm,
		 unsigned int mpki_x100, unsigned int ipc_x1000,
		 unsigned int stall_pct, unsigned long miss,
		 unsigned int normal_freq, unsigned int voted_freq),

	TP_ARGS(name, cpu, state, reason, cpu_mhz, ipm, mpki_x100, ipc_x1000,
		stall_pct, miss, normal_freq, voted_freq),

	TP_STRUCT__entry(
		__string(name, name)
		__field(int, cpu)
		__field(unsigned int, state)
		__field(unsigned int, reason)
		__field(unsigned int, cpu_mhz)
		__field(unsigned int, ipm)
		__field(unsigned int, mpki_x100)
		__field(unsigned int, ipc_x1000)
		__field(unsigned int, stall_pct)
		__field(unsigned long, miss)
		__field(unsigned int, normal_freq)
		__field(unsigned int, voted_freq)
	),

	TP_fast_assign(
		__assign_str(name);
		__entry->cpu = cpu;
		__entry->state = state;
		__entry->reason = reason;
		__entry->cpu_mhz = cpu_mhz;
		__entry->ipm = ipm;
		__entry->mpki_x100 = mpki_x100;
		__entry->ipc_x1000 = ipc_x1000;
		__entry->stall_pct = stall_pct;
		__entry->miss = miss;
		__entry->normal_freq = normal_freq;
		__entry->voted_freq = voted_freq;
	),

	TP_printk("dev=%s cpu=%d state=%u reason=%u mhz=%u ipm=%u mpki_x100=%u ipc_x1000=%u stall=%u miss=%lu normal=%u voted=%u",
		__get_str(name),
		__entry->cpu,
		__entry->state,
		__entry->reason,
		__entry->cpu_mhz,
		__entry->ipm,
		__entry->mpki_x100,
		__entry->ipc_x1000,
		__entry->stall_pct,
		__entry->miss,
		__entry->normal_freq,
		__entry->voted_freq)
);

#ifndef _TRACE_DCVS_FREQ_CHANGE_DATA
#define _TRACE_DCVS_FREQ_CHANGE_DATA
struct memlat_freq_change_data {
	unsigned int prev_freq;
	unsigned int new_freq;
	unsigned int state;
	int cpu;
	unsigned int cpu_mhz;
	unsigned int cpu_khz;
	unsigned int c0_khz;
	unsigned int c3_khz;
	unsigned int c7_khz;
	unsigned int ipm;
	unsigned int mpki_x100;
	unsigned int ipc_x1000;
	unsigned int stall_pct;
	bool stall_valid;
	unsigned long miss;
	unsigned long inst;
};

struct bwmon_freq_change_data {
	unsigned int prev_freq;
	unsigned int new_freq;
	unsigned int ab_khz;
	unsigned int sec_freq;
	unsigned long meas_mbps;
	unsigned long req_mbps;
	unsigned int ab_mbps;
	unsigned int ib_mbps;
	unsigned int io_pct;
	bool sched_boost;
	bool hyst_en;
	unsigned int c0_khz;
	unsigned int c3_khz;
	unsigned int c7_khz;
};
#endif

TRACE_EVENT(memlat_freq_change,

	TP_PROTO(const char *name, const char *reason,
		 const struct memlat_freq_change_data *d),

	TP_ARGS(name, reason, d),

	TP_STRUCT__entry(
		__string(name, name)
		__string(reason, reason)
		__field(unsigned int, prev_freq)
		__field(unsigned int, new_freq)
		__field(unsigned int, state)
		__field(int, cpu)
		__field(unsigned int, cpu_mhz)
		__field(unsigned int, cpu_khz)
		__field(unsigned int, c0_khz)
		__field(unsigned int, c3_khz)
		__field(unsigned int, c7_khz)
		__field(unsigned int, ipm)
		__field(unsigned int, mpki_x100)
		__field(unsigned int, ipc_x1000)
		__field(unsigned int, stall_pct)
		__field(bool, stall_valid)
		__field(unsigned long, miss)
		__field(unsigned long, inst)
	),

	TP_fast_assign(
		__assign_str(name);
		__assign_str(reason);
		__entry->prev_freq = d->prev_freq;
		__entry->new_freq = d->new_freq;
		__entry->state = d->state;
		__entry->cpu = d->cpu;
		__entry->cpu_mhz = d->cpu_mhz;
		__entry->cpu_khz = d->cpu_khz;
		__entry->c0_khz = d->c0_khz;
		__entry->c3_khz = d->c3_khz;
		__entry->c7_khz = d->c7_khz;
		__entry->ipm = d->ipm;
		__entry->mpki_x100 = d->mpki_x100;
		__entry->ipc_x1000 = d->ipc_x1000;
		__entry->stall_pct = d->stall_pct;
		__entry->stall_valid = d->stall_valid;
		__entry->miss = d->miss;
		__entry->inst = d->inst;
	),

	TP_printk("dev=%s dir=%s %u->%u reason=%s state=%s cpu=%d mhz=%u cpu_khz=%u cl_khz=%u/%u/%u ipm=%u mpki_x100=%u ipc_x1000=%u stall=%u stall_valid=%u miss=%lu inst=%lu",
		__get_str(name),
		__entry->new_freq > __entry->prev_freq ? "UP" : "DOWN",
		__entry->prev_freq,
		__entry->new_freq,
		__get_str(reason),
		__entry->state ? "perf" : "normal",
		__entry->cpu,
		__entry->cpu_mhz,
		__entry->cpu_khz,
		__entry->c0_khz,
		__entry->c3_khz,
		__entry->c7_khz,
		__entry->ipm,
		__entry->mpki_x100,
		__entry->ipc_x1000,
		__entry->stall_pct,
		__entry->stall_valid,
		__entry->miss,
		__entry->inst)
);

TRACE_EVENT(bw_hwmon_freq_change,

	TP_PROTO(const char *name, const char *reason,
		 const struct bwmon_freq_change_data *d),

	TP_ARGS(name, reason, d),

	TP_STRUCT__entry(
		__string(name, name)
		__string(reason, reason)
		__field(unsigned int, prev_freq)
		__field(unsigned int, new_freq)
		__field(unsigned int, ab_khz)
		__field(unsigned int, sec_freq)
		__field(unsigned long, meas_mbps)
		__field(unsigned long, req_mbps)
		__field(unsigned int, ab_mbps)
		__field(unsigned int, ib_mbps)
		__field(unsigned int, io_pct)
		__field(bool, sched_boost)
		__field(bool, hyst_en)
		__field(unsigned int, c0_khz)
		__field(unsigned int, c3_khz)
		__field(unsigned int, c7_khz)
	),

	TP_fast_assign(
		__assign_str(name);
		__assign_str(reason);
		__entry->prev_freq = d->prev_freq;
		__entry->new_freq = d->new_freq;
		__entry->ab_khz = d->ab_khz;
		__entry->sec_freq = d->sec_freq;
		__entry->meas_mbps = d->meas_mbps;
		__entry->req_mbps = d->req_mbps;
		__entry->ab_mbps = d->ab_mbps;
		__entry->ib_mbps = d->ib_mbps;
		__entry->io_pct = d->io_pct;
		__entry->sched_boost = d->sched_boost;
		__entry->hyst_en = d->hyst_en;
		__entry->c0_khz = d->c0_khz;
		__entry->c3_khz = d->c3_khz;
		__entry->c7_khz = d->c7_khz;
	),

	TP_printk("dev=%s dir=%s %u->%u ab_khz=%u sec=%u reason=%s meas_mbps=%lu req_mbps=%lu ab_mbps=%u ib_mbps=%u io_pct=%u sched_boost=%u hyst=%u cl_khz=%u/%u/%u",
		__get_str(name),
		__entry->new_freq > __entry->prev_freq ? "UP" : "DOWN",
		__entry->prev_freq,
		__entry->new_freq,
		__entry->ab_khz,
		__entry->sec_freq,
		__get_str(reason),
		__entry->meas_mbps,
		__entry->req_mbps,
		__entry->ab_mbps,
		__entry->ib_mbps,
		__entry->io_pct,
		__entry->sched_boost,
		__entry->hyst_en,
		__entry->c0_khz,
		__entry->c3_khz,
		__entry->c7_khz)
);

#endif /* _TRACE_DCVS_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .

#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE trace-dcvs

#include <trace/define_trace.h>
