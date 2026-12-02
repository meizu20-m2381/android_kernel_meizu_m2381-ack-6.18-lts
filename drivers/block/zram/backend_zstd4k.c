// SPDX-License-Identifier: GPL-2.0-only
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#define ZSTD_STATIC_LINKING_ONLY
#include "zstd4k/zstd4k_page.h"
#include "zstd4k/zstd_errors.h"
#include "backend_zstd4k.h"

#define ZSTD4K_LEVEL		1

static int zstd4k_strategy = 2;	/* ZSTD_dfast */
module_param(zstd4k_strategy, int, 0644);
MODULE_PARM_DESC(zstd4k_strategy, "zstd4k strategy: 1=fast 2=dfast (default 2)");

static int zstd4k_hashlog = 12;
module_param(zstd4k_hashlog, int, 0644);
MODULE_PARM_DESC(zstd4k_hashlog, "zstd4k ZSTD_c_hashLog (default 12)");

static int zstd4k_chainlog = 11;
module_param(zstd4k_chainlog, int, 0644);
MODULE_PARM_DESC(zstd4k_chainlog, "zstd4k ZSTD_c_chainLog (default 11)");

struct zstd4k_ctx {
	ZSTD_CCtx *cctx;
	ZSTD_DCtx *dctx;
};

static void *z4k_alloc(void *opaque, size_t size)
{
	return kvmalloc(size, GFP_KERNEL);
}

static void z4k_free(void *opaque, void *ptr)
{
	kvfree(ptr);
}

static const ZSTD_customMem z4k_mem = {
	.customAlloc = z4k_alloc,
	.customFree  = z4k_free,
};

static void zstd4k_release_params(struct zcomp_params *params)
{
}

static int zstd4k_setup_params(struct zcomp_params *params)
{
	return 0;
}

static void zstd4k_destroy(struct zcomp_ctx *ctx)
{
	struct zstd4k_ctx *zctx = ctx->context;

	if (!zctx)
		return;
	if (zctx->cctx)
		ZSTD_freeCCtx(zctx->cctx);
	if (zctx->dctx)
		ZSTD_freeDCtx(zctx->dctx);
	kfree(zctx);
	ctx->context = NULL;
}

static int zstd4k_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	struct zstd4k_ctx *zctx;
	ZSTD_CCtx *c;
	ZSTD_DCtx *d;
	size_t z;
	int strat = (params->level == 1 || zstd4k_strategy == 1) ? ZSTD_fast : ZSTD_dfast;

	zctx = kzalloc(sizeof(*zctx), GFP_KERNEL);
	if (!zctx)
		return -ENOMEM;
	c = ZSTD_createCCtx_advanced(z4k_mem);
	d = ZSTD_createDCtx_advanced(z4k_mem);
	if (!c || !d) {
		if (c) ZSTD_freeCCtx(c);
		if (d) ZSTD_freeDCtx(d);
		kfree(zctx);
		return -ENOMEM;
	}
	z = ZSTD_CCtx_setParameter(c, ZSTD_c_compressionLevel, ZSTD4K_LEVEL);
	if (!ZSTD_isError(z))
		z = ZSTD_CCtx_setParameter(c, ZSTD_c_strategy, strat);
	if (!ZSTD_isError(z))
		z = ZSTD_CCtx_setParameter(c, ZSTD_c_hashLog, zstd4k_hashlog);
	if (!ZSTD_isError(z))
		z = ZSTD_CCtx_setParameter(c, ZSTD_c_chainLog, zstd4k_chainlog);
	if (ZSTD_isError(z)) {
		ZSTD_freeCCtx(c);
		ZSTD_freeDCtx(d);
		kfree(zctx);
		return -EINVAL;
	}
	zctx->cctx = c;
	zctx->dctx = d;
	ctx->context = zctx;
	return 0;
}

static int zstd4k_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			   struct zcomp_req *req)
{
	struct zstd4k_ctx *zctx = ctx->context;
	size_t r;

	if (unlikely(req->src_len != ZSTD4K_PAGE_SIZE))
		return -EINVAL;
	r = ZSTD4K_compressPage(zctx->cctx, req->dst, req->dst_len, req->src);
	if (unlikely(ZSTD_isError(r))) {
		if (ZSTD_getErrorCode(r) == ZSTD_error_dstSize_tooSmall) {
			req->dst_len = req->src_len;
			return 0;
		}
		return -EINVAL;
	}
	req->dst_len = r;
	return 0;
}

static int zstd4k_decompress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			     struct zcomp_req *req)
{
	struct zstd4k_ctx *zctx = ctx->context;
	size_t r;

	if (unlikely(req->dst_len != ZSTD4K_PAGE_SIZE))
		return -EINVAL;
	r = ZSTD4K_decompressPage(zctx->dctx, req->dst, req->src, req->src_len);
	if (unlikely(ZSTD_isError(r)))
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_zstd4k = {
	.compress	= zstd4k_compress,
	.decompress	= zstd4k_decompress,
	.create_ctx	= zstd4k_create,
	.destroy_ctx	= zstd4k_destroy,
	.setup_params	= zstd4k_setup_params,
	.release_params	= zstd4k_release_params,
	.name		= "zstd4k",
};
