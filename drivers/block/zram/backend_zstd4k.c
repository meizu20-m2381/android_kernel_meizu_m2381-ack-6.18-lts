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

static int zstd4k_strategy = 2;	/* ZSTD_dfast */
module_param(zstd4k_strategy, int, 0644);
MODULE_PARM_DESC(zstd4k_strategy, "zstd4k strategy: 1=fast 2=dfast (default 2)");

static int zstd4k_hashlog = 12;
module_param(zstd4k_hashlog, int, 0644);
MODULE_PARM_DESC(zstd4k_hashlog, "zstd4k hashLog (default 12)");

static int zstd4k_chainlog = 11;
module_param(zstd4k_chainlog, int, 0644);
MODULE_PARM_DESC(zstd4k_chainlog, "zstd4k chainLog (default 11)");

static void zstd4k_release_params(struct zcomp_params *params)
{
}

static int zstd4k_setup_params(struct zcomp_params *params)
{
	if (params->dict_sz)
		return -EOPNOTSUPP;
	return 0;
}

static void zstd4k_destroy(struct zcomp_ctx *ctx)
{
	kvfree(ctx->context);
}

static int zstd4k_create_cctx(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	size_t size = ZSTD4K_sizeof_CCtx();
	int strat = (params->level == 1 || zstd4k_strategy == 1) ? ZSTD_fast : ZSTD_dfast;
	void *workspace = kvmalloc(size, GFP_KERNEL);

	if (!workspace)
		return -ENOMEM;

	ctx->context = ZSTD4K_initStaticCCtx(workspace, size, strat,
					   (unsigned)zstd4k_hashlog,
					   (unsigned)zstd4k_chainlog);
	if (!ctx->context) {
		kvfree(workspace);
		return -ENOMEM;
	}

	return 0;
}

static int zstd4k_create_dctx(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	size_t size = ZSTD4K_sizeof_DCtx();
	void *workspace = kvmalloc(size, GFP_KERNEL);

	if (!workspace)
		return -ENOMEM;

	ctx->context = ZSTD4K_initStaticDCtx(workspace, size);
	if (!ctx->context) {
		kvfree(workspace);
		return -ENOMEM;
	}

	return 0;
}

static int zstd4k_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			   struct zcomp_req *req)
{
	size_t r;

	if (unlikely(req->src_len != ZSTD4K_PAGE_SIZE))
		return -EINVAL;
	r = ZSTD4K_compressPage(ctx->context, req->dst, req->dst_len, req->src);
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
	size_t r;

	if (unlikely(req->dst_len != ZSTD4K_PAGE_SIZE))
		return -EINVAL;
	r = ZSTD4K_decompressPage(ctx->context, req->dst, req->src, req->src_len);
	if (unlikely(ZSTD_isError(r)))
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_zstd4k = {
	.compress	= zstd4k_compress,
	.decompress	= zstd4k_decompress,
	.create_cctx	= zstd4k_create_cctx,
	.destroy_cctx	= zstd4k_destroy,
	.create_dctx	= zstd4k_create_dctx,
	.destroy_dctx	= zstd4k_destroy,
	.setup_params	= zstd4k_setup_params,
	.release_params	= zstd4k_release_params,
	.name		= "zstd4k",
};
