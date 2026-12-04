/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ZRAM_BACKEND_MIXKD_H
#define ZRAM_BACKEND_MIXKD_H

#include "zcomp.h"

extern const struct zcomp_ops backend_mixkd;
size_t zram_huge_class_size(void);

#endif
