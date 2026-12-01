/* SPDX-License-Identifier: GPL-2.0-only
 *
 * zstd4k 内核适配头（用 -include 强制最先加载）
 *
 * 为什么要挡 clang 的 stdint.h：
 *   内核 include/linux/types.h 在 __KERNEL__ 下已经定义了 uint8_t..uint64_t / int32_t / int64_t
 *   （落在 u64/s64 = unsigned long long / long long）。而 clang 自带的 stdint.h 在
 *   aarch64 上把 int64_t 定义成 long —— 类型不同 ⇒ "typedef redefinition with
 *   different types"。挡掉前者，统一用内核那份。
 *
 * 同时补上内核不提供的 C99 定宽宏（zstd 会用到）。
 */
#ifndef ZSTD4K_PORT_H
#define ZSTD4K_PORT_H

#define __CLANG_STDINT_H 1

#include <linux/types.h>
/* 注意：内核把 current 定义成宏 get_current()，与 zstd 里的局部变量撞名。
 * 全局 #undef 会炸内核头（sched/mm.h 等还要用），所以改成把 zstd 源码里
 * 那个标识符统一改名（见各 .c 里的 zcur）。 */

#ifndef INT8_MAX
#define INT8_MAX	((s8)0x7f)
#define INT16_MAX	((s16)0x7fff)
#define INT32_MAX	((s32)0x7fffffff)
#define UINT8_MAX	((u8)0xff)
#define UINT16_MAX	((u16)0xffff)
#define UINT32_MAX	((u32)0xffffffffU)
#define UINT64_MAX	((u64)~0ULL)
#define INT64_MAX	((s64)0x7fffffffffffffffLL)
#endif

#include "zstd4k_rename.h"

#endif /* ZSTD4K_PORT_H */
