/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Lockless, zero-IPI thermal feedforward hint snapshots for Meizu 20 (SM8550).
 *
 * Producers:
 *  - kernel/sched/walt/walt.c (AMU IPC*100 and 0..1024 WALT util)
 *  - drivers/soc/qcom/dcvs/bwmon.c (DDR and LLCC measured bandwidth in MB/s)
 *
 * Consumer:
 *  - drivers/thermal/qcom/m2381_burst_cap.c
 */
#ifndef _LINUX_M2381_THERMAL_HINT_H
#define _LINUX_M2381_THERMAL_HINT_H

#include <linux/cache.h>
#include <linux/compiler.h>
#include <linux/ktime.h>
#include <linux/types.h>

#define M2381_THINT_NR_CPUS	8

struct m2381_cpu_thermal_hint {
	u32 ipc;		/* IPC * 100 from WALT AMU calculate_ipc() */
	u32 util;		/* 0..1024 WALT util normalized to max cap */
	u32 memlat_ratio;	/* optional miss-to-inst ratio (reserved) */
	u64 ipc_ts_ns;		/* ktime_get_mono_fast_ns() */
	u64 util_ts_ns;		/* ktime_get_mono_fast_ns() */
} ____cacheline_aligned_in_smp;

struct m2381_bw_thermal_hint {
	u32 ddr_mbps;		/* DCVS_DDR bwmon measured MB/s */
	u64 ddr_ts_ns;		/* ktime_get_mono_fast_ns() */
	u32 llcc_mbps;		/* DCVS_LLCC bwmon measured MB/s */
	u64 llcc_ts_ns;		/* ktime_get_mono_fast_ns() */
};

#ifdef CONFIG_M2381_BURST_CAP
extern struct m2381_cpu_thermal_hint m2381_cpu_hints[M2381_THINT_NR_CPUS];
extern struct m2381_bw_thermal_hint m2381_bw_hint;

static inline void m2381_thint_update_ipc(int cpu, u32 ipc)
{
	if ((unsigned int)cpu < M2381_THINT_NR_CPUS) {
		WRITE_ONCE(m2381_cpu_hints[cpu].ipc, ipc);
		WRITE_ONCE(m2381_cpu_hints[cpu].ipc_ts_ns,
			   ktime_get_mono_fast_ns());
	}
}

static inline void m2381_thint_update_util(int cpu, u32 util)
{
	if ((unsigned int)cpu < M2381_THINT_NR_CPUS) {
		WRITE_ONCE(m2381_cpu_hints[cpu].util, util);
		WRITE_ONCE(m2381_cpu_hints[cpu].util_ts_ns,
			   ktime_get_mono_fast_ns());
	}
}

static inline void m2381_thint_update_bw_ddr(u32 mbps)
{
	WRITE_ONCE(m2381_bw_hint.ddr_mbps, mbps);
	WRITE_ONCE(m2381_bw_hint.ddr_ts_ns, ktime_get_mono_fast_ns());
}

static inline void m2381_thint_update_bw_llcc(u32 mbps)
{
	WRITE_ONCE(m2381_bw_hint.llcc_mbps, mbps);
	WRITE_ONCE(m2381_bw_hint.llcc_ts_ns, ktime_get_mono_fast_ns());
}
#else
static inline void m2381_thint_update_ipc(int cpu, u32 ipc) {}
static inline void m2381_thint_update_util(int cpu, u32 util) {}
static inline void m2381_thint_update_bw_ddr(u32 mbps) {}
static inline void m2381_thint_update_bw_llcc(u32 mbps) {}
#endif

#endif /* _LINUX_M2381_THERMAL_HINT_H */
