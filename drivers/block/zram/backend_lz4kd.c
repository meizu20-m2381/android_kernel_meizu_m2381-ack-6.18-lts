// SPDX-License-Identifier: GPL-2.0-only
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "backend_lz4kd.h"
#include "lz4kd/linux/lz4kd.h"

#define LZ4KD_BLOCK_MAX		4096u

struct lz4kd_ctx {
	void *state;
};

static unsigned int lz4kd_out_limit;
module_param(lz4kd_out_limit, uint, 0644);
MODULE_PARM_DESC(lz4kd_out_limit, "lz4kd encoder output soft limit (0 = auto huge_class_size)");

static inline unsigned int lz4kd_limit_get(void)
{
	unsigned int l = READ_ONCE(lz4kd_out_limit);
	size_t huge;

	if (unlikely(l))
		return min(l, LZ4KD_BLOCK_MAX);
	huge = zram_huge_class_size();
	if (likely(huge))
		return min_t(unsigned int, huge, LZ4KD_BLOCK_MAX);
	return PAGE_SIZE * 3 / 4;
}

static void lz4kd_release_params(struct zcomp_params *params)
{
}

static int lz4kd_setup_params(struct zcomp_params *params)
{
	if (params->dict_sz)
		return -EOPNOTSUPP;
	return 0;
}

static void lz4kd_destroy(struct zcomp_ctx *ctx)
{
	struct lz4kd_ctx *zctx = ctx->context;

	if (!zctx)
		return;
	kvfree(zctx->state);
	kfree(zctx);
	ctx->context = NULL;
}

static int lz4kd_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	struct lz4kd_ctx *zctx;
	unsigned int need = lz4kd_encode_state_bytes_min();

	zctx = kzalloc(sizeof(*zctx), GFP_KERNEL);
	if (!zctx)
		return -ENOMEM;
	zctx->state = kvmalloc(need, GFP_KERNEL | __GFP_ZERO);
	if (!zctx->state) {
		kfree(zctx);
		return -ENOMEM;
	}
	ctx->context = zctx;
	return 0;
}

static int lz4kd_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			  struct zcomp_req *req)
{
	struct lz4kd_ctx *zctx = ctx->context;
	int ret;

	if (unlikely(!req->src_len || req->src_len > LZ4KD_BLOCK_MAX))
		return -EINVAL;
	ret = lz4kd_encode(zctx->state, req->src, req->dst, req->src_len,
			   req->dst_len, lz4kd_limit_get());
	if (unlikely(ret < 0))
		return -EINVAL;
	if (ret == 0) {
		req->dst_len = req->src_len;
		return 0;
	}
	if (unlikely((size_t)ret > req->dst_len))
		return -EINVAL;
	req->dst_len = ret;
	return 0;
}

static int lz4kd_decompress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			    struct zcomp_req *req)
{
	int ret;

	if (unlikely(!req->src_len || !req->dst_len))
		return -EINVAL;
	ret = lz4kd_decode(req->src, req->dst, req->src_len, req->dst_len);
	if (unlikely(ret <= 0 || (size_t)ret != req->dst_len))
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_lz4kd = {
	.compress	= lz4kd_compress,
	.decompress	= lz4kd_decompress,
	.create_cctx	= lz4kd_create,
	.destroy_cctx	= lz4kd_destroy,
	.setup_params	= lz4kd_setup_params,
	.release_params	= lz4kd_release_params,
	.name		= "lz4kd",
};
