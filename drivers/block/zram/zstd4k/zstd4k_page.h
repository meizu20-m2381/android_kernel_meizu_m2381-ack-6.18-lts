/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ZSTD4K_PAGE_H
#define ZSTD4K_PAGE_H

#include "zstd.h"

#define ZSTD4K_PAGE_LOG 12
#define ZSTD4K_PAGE_SIZE (1U << ZSTD4K_PAGE_LOG)
#define ZSTD4K_FRAME_HEADER_SIZE 2
#define ZSTD4K_WINDOW_DESCRIPTOR ((ZSTD4K_PAGE_LOG - 10) << 3)

size_t ZSTD4K_compressPage(ZSTD_CCtx *cctx, void *dst, size_t dstCapacity,
                         const void *src);
size_t ZSTD4K_decompressBlock(ZSTD_DCtx *dctx, void *dst,
                             const void *src, size_t srcSize);
size_t ZSTD4K_decompressPage(ZSTD_DCtx *dctx, void *dst,
                           const void *src, size_t srcSize);

#endif
