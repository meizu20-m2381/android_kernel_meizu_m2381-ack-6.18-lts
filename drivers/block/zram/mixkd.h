// SPDX-License-Identifier: GPL-2.0-only
/* Private 4 KiB format. All loads/stores are within the supplied buffers. */
#ifndef MIXED_H
#define MIXED_H
#include <linux/types.h>
#include <linux/string.h>

enum { MIXED_PAGE = 4096, MIXED_LL_ESCAPE = 63, MIXED_ML_ESCAPE = 31 };

static inline unsigned mixed_ext_bytes(unsigned v, unsigned sentinel)
{
	return v < sentinel ? 0 : 1 + (v - sentinel) / 255;
}

static inline uint8_t *mixed_put_ext(uint8_t *p, unsigned v)
{
	while (v >= 255) {
		*p++ = 255;
		v -= 255;
	}
	*p++ = v;
	return p;
}

static inline uint8_t *mixed_emit(uint8_t *p, const uint8_t *end,
				  const uint8_t *literal, unsigned ll,
				  unsigned distance, unsigned ml, unsigned previous)
{
	if (distance && ll <= 15 && ml <= 15 &&
	    (distance <= 127 || distance == previous)) {
		if ((size_t)(end - p) < 2 + ll)
			return NULL;
		unsigned tag = ((distance == previous ? 0 : distance) << 1) |
			       (ll << 8) | (ml << 12);
		p[0] = tag;
		p[1] = tag >> 8;
		memcpy(p + 2, literal, ll);
		return p + 2 + ll;
	}
	unsigned size = 3 + ll + mixed_ext_bytes(ll, MIXED_LL_ESCAPE) +
			mixed_ext_bytes(ml, MIXED_ML_ESCAPE);
	if ((size_t)(end - p) < size)
		return NULL;
	unsigned l = ll < MIXED_LL_ESCAPE ? ll : MIXED_LL_ESCAPE;
	unsigned m = ml < MIXED_ML_ESCAPE ? ml : MIXED_ML_ESCAPE;
	unsigned tag = 1 | (distance << 1) | (l << 13) | (m << 19);
	p[0] = tag;
	p[1] = tag >> 8;
	p[2] = tag >> 16;
	p += 3;
	if (ll >= MIXED_LL_ESCAPE)
		p = mixed_put_ext(p, ll - MIXED_LL_ESCAPE);
	memcpy(p, literal, ll);
	p += ll;
	if (ml >= MIXED_ML_ESCAPE)
		p = mixed_put_ext(p, ml - MIXED_ML_ESCAPE);
	return p;
}

unsigned mixkd_encode_state_bytes_min(void);
int mixkd_encode(void *state, const void *in, void *out, unsigned in_max,
		 unsigned out_max, unsigned out_limit);
int mixkd_decode(const uint8_t *src, unsigned size, uint8_t *dst);
#endif
