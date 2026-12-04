// SPDX-License-Identifier: GPL-2.0-only
#include "mixkd.h"
/*
 * Copyright (c) Huawei Technologies Co., Ltd. 2022. All rights reserved.
 * Description: LZ4K compression algorithm with delta compression
 */

#if !defined(__KERNEL__)
#include "lz4kd.h"
#else
#include <linux/lz4kd.h>
#include <linux/module.h>
#endif

#include "lz4kd_private.h"
#include "lz4kd_encode_private.h"

enum {
	HT_LOG2 = 12, /* ==11 #3 max drop in CR */
	STEP_LOG2 = 5 /* ==3 #2 avg drop in CR */
};

static unsigned encode_state_bytes_min(void)
{
	enum {
		BYTES_LOG2 = HT_LOG2 + 2
	};
	const unsigned bytes_total = (1U << BYTES_LOG2);
	return bytes_total;
}

#if !defined(LZ4K_DELTA) && !defined(LZ4K_MAX_CR)

unsigned mixkd_encode_state_bytes_min(void)
{
	return encode_state_bytes_min();
}

#endif /* !defined(LZ4K_DELTA) && !defined(LZ4K_MAX_CR) */

static const uint8_t *repeat_end(
	const uint8_t *q,
	const uint8_t *r,
	const uint8_t *const in_end_safe,
	const uint8_t *const in_end)
{
	q += REPEAT_MIN;
	r += REPEAT_MIN;
	/* caller guarantees r+12<=in_end */
	do {
		const uint64_t x = read8_at(q) ^ read8_at(r);
		if (x) {
			const uint16_t ctz = (uint16_t)__builtin_ctzll(x);
			return r + (ctz >> BYTE_BITS_LOG2);
		}
		/* some bytes differ: count of trailing 0-bits/bytes */
		q += sizeof(uint64_t);
		r += sizeof(uint64_t);
	} while (likely(r <= in_end_safe)); /* once, at input block end */
	while (r < in_end) {
		if (*q != *r) return r;
		++q;
		++r;
	}
	return r;
}

/* CR increase order: +STEP, have OFFSETS, use _5b(most impact) */
/* *_6b to compete with LZ4 */
inline static uint_fast32_t hash(const uint8_t *r)
{
	return hash64_5b(r, HT_LOG2);
}

/*
 * Proof that 'r' increments are safe-NO pointer overflows are possible:
 *
 * While using STEP_LOG2=5, step_start=1<<STEP_LOG2 == 32 we increment s
 * 32 times by 1, 32 times by 2, 32 times by 3, and so on:
 * 32*1+32*2+32*3+...+32*31 == 32*SUM(1..31) == 32*((1+31)*15+16).
 * So, we can safely increment s by at most 31 for input block size <=
 * 1<<13 < 15872.
 *
 * More precisely, STEP_LIMIT == x for any input block  calculated as follows:
 * 1<<off_log2 >= (1<<STEP_LOG2)*((x+1)(x-1)/2+x/2) ==>
 * 1<<(off_log2-STEP_LOG2+1) >= x^2+x-1 ==>
 * x^2+x-1-1<<(off_log2-STEP_LOG2+1) == 0, which is solved by standard
 * method.
 * To avoid overhead here conservative approximate value of x is calculated
 * as average of two nearest square roots, see STEP_LIMIT above.
 */

static const uint8_t *dual_probe(uint16_t *ht, const uint8_t *in0,
		const uint8_t *r, const uint8_t *safe, const uint8_t *end, const uint8_t **match_end)
{
	uint_fast32_t h = hash(r);
	uint16_t *older = ht + (1 << HT_LOG2);
	const uint8_t *second = in0 + older[h];
	const uint8_t *first = hashed(in0, ht, h, r);
	older[h] = (uint16_t)(first - in0);
	bool first_hit = equal4(first, r);
	if (second != first && equal4(second, r)) {
		const uint8_t *second_end = repeat_end(second, r, safe, end);

		if (!first_hit) {
			*match_end = second_end;
			return second;
		}
		*match_end = repeat_end(first, r, safe, end);
		if (second_end > *match_end) {
			*match_end = second_end;
			return second;
		}
		return first;
	}
	if (first_hit)
		*match_end = repeat_end(first, r, safe, end);
	return first_hit ? first : NULL;
}

static int encode_any(
	uint16_t *const ht,
	const uint8_t *const in0,
	const uint8_t *const in_end,
	uint8_t *const out,
	uint8_t *const out_end)
{
	const uint8_t *const in_end_safe = in_end - NR_COPY_MIN;
	const uint8_t *r = in0;
	const uint8_t *nr0 = r++;
	uint8_t *out_at = out + 1;
	unsigned previous = 0;
	for (; ; nr0 = r) {
		const uint8_t *q = 0;
		uint_fast32_t step = 1 << STEP_LOG2;
		uint_fast32_t utag = 0;
		const uint8_t *r_end = 0;
		uint_fast32_t r_bytes_max = 0;
		while (true) {
			if ((q = dual_probe(ht, in0, r, in_end_safe, in_end, &r_end)))
				break;
			++r;
			if ((q = dual_probe(ht, in0, r, in_end_safe, in_end, &r_end)))
				break;
			if (unlikely((r += (++step >> STEP_LOG2)) > in_end_safe))
				goto tail;
		}
		while (r > nr0 && q > in0 && r[-1] == q[-1]) {
			--r;
			--q;
		}
		utag = u_32(r - q);
		r_bytes_max = u_32(r_end - r);
		out_at = mixed_emit(out_at, out_end, nr0, r - nr0, utag,
				    r_bytes_max - REPEAT_MIN, previous);
		if (unlikely(!out_at))
			return 0;
		previous = utag;
		if (unlikely((r += r_bytes_max) > in_end_safe)) {
			nr0 = r;
			goto tail;
		}
		uint_fast32_t h = hash(r - 1);
		ht[h + (1 << HT_LOG2)] = ht[h];
		ht[h] = (uint16_t)(r - 1 - in0);
	}
tail:
	if (nr0 != in_end)
		out_at = mixed_emit(out_at, out_end, nr0, in_end - nr0, 0, 0, previous);
	return out_at ? (int)(out_at - out) : 0;
}

static int mixkd_encode_fast(
	void *const state,
	const uint8_t *const in,
	uint8_t *const out,
	const uint_fast32_t in_max,
	const uint_fast32_t out_max)
{
	return encode_any((uint16_t*)state, in, in + in_max, out, out + out_max);
}

int mixkd_encode(
	void *const state,
	const void *const in,
	void *out,
	unsigned in_max,
	unsigned out_max,
	unsigned out_limit)
{
	const uint64_t io_min = min_u64(in_max, out_max);
	const uint64_t gain_max = max_u64(GAIN_BYTES_MAX, (io_min >> GAIN_BYTES_LOG2));
	/* ++use volatile pointers to prevent compiler optimizations */
	const uint8_t *volatile in_end = (const uint8_t*)in + in_max;
	const uint8_t *volatile out_end = (uint8_t*)out + out_max;
	const void *volatile state_end =
		(uint8_t*)state + encode_state_bytes_min();
	if (unlikely(state == NULL))
		return LZ4K_STATUS_FAILED;
	if (unlikely(in == NULL || out == NULL))
		return LZ4K_STATUS_FAILED;
	if (unlikely(out_max <= gain_max))
		return LZ4K_STATUS_FAILED;
	if (unlikely((const uint8_t*)in >= in_end || (uint8_t*)out >= out_end))
		return LZ4K_STATUS_FAILED;
	if (unlikely(state >= state_end))
		return LZ4K_STATUS_FAILED; /* pointer overflow */
	if (in_max > (1 << BLOCK_4KB_LOG2))
		return LZ4K_STATUS_FAILED;
	if (unlikely(!out_limit || out_limit > io_min))
		out_limit = (unsigned)io_min;
	m_set(state, 0, encode_state_bytes_min());
	*((uint8_t*)out) = 0; /* lz4kd header */
	if (unlikely(nr_encoded_bytes_max(in_max, NR_4KB_LOG2) > out_max))
		return 0;
	return mixkd_encode_fast(state, (const uint8_t*)in, (uint8_t*)out,
			in_max, out_limit);
}
