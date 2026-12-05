// SPDX-License-Identifier: GPL-2.0-only
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/zsmalloc.h>

#include "backend_mixkd.h"
#include "mixkd.h"

static int mixkd_setup(struct zcomp_params *params)
{
	return PAGE_SIZE == MIXED_PAGE ? 0 : -EINVAL;
}

static void mixkd_release(struct zcomp_params *params)
{
}

static int mixkd_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	ctx->context = kvmalloc(mixkd_encode_state_bytes_min(), GFP_KERNEL);
	return ctx->context ? 0 : -ENOMEM;
}

static void mixkd_destroy(struct zcomp_ctx *ctx)
{
	kvfree(ctx->context);
	ctx->context = NULL;
}

static int mixkd_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			  struct zcomp_req *req)
{
	int ret;
	unsigned limit = min_t(unsigned, zram_huge_class_size(), MIXED_PAGE);

	if (req->src_len != MIXED_PAGE || req->dst_len < 2 * MIXED_PAGE || !limit)
		return -EINVAL;
	ret = mixkd_encode(ctx->context, req->src, req->dst, MIXED_PAGE, req->dst_len, limit);
	if (ret < 0)
		return -EINVAL;
	req->dst_len = ret > 0 && ret < limit ? ret : MIXED_PAGE;
	return 0;
}

static int mixkd_decompress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			    struct zcomp_req *req)
{
	if (req->dst_len != MIXED_PAGE || req->src_len >= MIXED_PAGE ||
	    mixkd_decode(req->src, req->src_len, req->dst) != MIXED_PAGE)
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_mixkd = {
	.compress = mixkd_compress,
	.decompress = mixkd_decompress,
	.create_cctx = mixkd_create,
	.destroy_cctx = mixkd_destroy,
	.setup_params = mixkd_setup,
	.release_params = mixkd_release,
	.name = "mixkd",
};
