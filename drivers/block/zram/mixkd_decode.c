// SPDX-License-Identifier: GPL-2.0-only
#include "mixkd.h"

static inline unsigned take_ext(const uint8_t **at, const uint8_t *end, unsigned value)
{
	const uint8_t *p = *at;
	unsigned b;
	do {
		if (p == end)
			return MIXED_PAGE + 1;
		b = *p++;
		value += b;
	} while (b == 255);
	*at = p;
	return value;
}

static inline void copy_match(uint8_t *dst, unsigned distance, unsigned len,
			      unsigned room)
{
	const uint8_t *src = dst - distance;
	if (distance >= 16 && room - len >= 15) {
		uint8_t *end = dst + len;
		do {
			memcpy(dst, src, 16);
			dst += 16;
			src += 16;
		} while (dst < end);
	} else if (distance >= 8 && room - len >= 7) {
		uint8_t *end = dst + len;
		do {
			memcpy(dst, src, 8);
			dst += 8;
			src += 8;
		} while (dst < end);
	} else if (distance == 1) {
		memset(dst, *src, len);
	} else if (distance <= 7 && room - len >= 15) {
		/* Seed one period, then duplicate adjacent nonoverlapping chunks. */
		memcpy(dst, src, distance);
		unsigned chunk = distance;
		while (chunk < 8) {
			memcpy(dst + chunk, dst, chunk);
			chunk *= 2;
		}
		/* chunk is a multiple of distance; use a fixed-width copy. */
		uint8_t *end = dst + len;
		uint8_t *to = dst + chunk;
		while (to < end) {
			memcpy(to, to - chunk, 8);
			to += 8;
			if (chunk != 8 && to < end) {
				memcpy(to, to - chunk, chunk - 8);
				to += chunk - 8;
			}
		}
	} else if (distance >= len) {
		memcpy(dst, src, len);
	} else {
		uint8_t *end = dst + len;
		do {
			*dst++ = *src++;
		} while (dst < end);
	}
}

int mixkd_decode(const uint8_t *src, unsigned size, uint8_t *dst)
{
	if (!size || size >= MIXED_PAGE || *src)
		return 0;
	const uint8_t *end = src + size;
	const uint8_t *at = src + 1;
	uint8_t *out = dst;
	uint8_t *out_end = dst + MIXED_PAGE;
	unsigned previous = 0;
	while (at < end) {
		unsigned remaining = end - at;
		if (remaining < 2)
			return 0;
		unsigned tag;
		uint16_t low;
		memcpy(&low, at, sizeof(low));
		tag = low;
		unsigned long_tag = tag & 1;
		if (remaining >= 3)
			tag |= (unsigned)at[2] << 16;
		else if (long_tag)
			return 0;
		at += 2 + long_tag;
		unsigned sd = (tag >> 1) & 127;
		sd = sd ? sd : previous;
		unsigned distance = long_tag ? (tag >> 1) & 4095 : sd;
		unsigned ll = long_tag ? (tag >> 13) & 63 : (tag >> 8) & 15;
		unsigned ml = long_tag ? tag >> 19 : (low >> 12);
		if (__builtin_expect(ll == MIXED_LL_ESCAPE, 0))
			ll = take_ext(&at, end, ll);

		unsigned in_left = end - at;
		unsigned room = out_end - out;
		if (ll <= 16 && in_left >= 16 && room >= 16)
			memcpy(out, at, 16);
		else {
			if (ll > in_left || ll > room)
				return 0;
			memcpy(out, at, ll);
		}
		out += ll;
		at += ll;
		if (!distance)
			return long_tag && ll && ml == 0 && at == end && out == out_end ? MIXED_PAGE : 0;
		if (ml == MIXED_ML_ESCAPE)
			ml = take_ext(&at, end, ml);
		ml += 4;
		room -= ll;
		if (distance > (unsigned)(out - dst) || ml > room)
			return 0;
		copy_match(out, distance, ml, room);
		out += ml;
		previous = distance;
	}
	return out == out_end ? MIXED_PAGE : 0;
}
