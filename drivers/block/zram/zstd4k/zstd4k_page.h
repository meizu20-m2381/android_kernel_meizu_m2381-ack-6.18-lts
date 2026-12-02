/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ZSTD4K_PAGE_H
#define ZSTD4K_PAGE_H

#include "zstd.h"

#define ZSTD4K_PAGE_LOG 12
#define ZSTD4K_PAGE_SIZE (1U << ZSTD4K_PAGE_LOG)

typedef struct ZSTD4K_CCtx_s ZSTD4K_CCtx;
typedef struct ZSTD4K_DCtx_s ZSTD4K_DCtx;

size_t ZSTD4K_sizeof_CCtx(void);
size_t ZSTD4K_sizeof_DCtx(void);

ZSTD4K_CCtx *ZSTD4K_initStaticCCtx(void *workspace, size_t workspaceSize,
				  int strategy, unsigned hashLog, unsigned chainLog);
ZSTD4K_DCtx *ZSTD4K_initStaticDCtx(void *workspace, size_t workspaceSize);

size_t ZSTD4K_compressPage(ZSTD4K_CCtx *cctx, void *dst, size_t dstCapacity,
			   const void *src);
size_t ZSTD4K_decompressPage(ZSTD4K_DCtx *dctx, void *dst,
			     const void *src, size_t srcSize);

#endif
