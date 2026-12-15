/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_DCVS_MAP_H
#define _QCOM_DCVS_MAP_H

#include <linux/rcupdate.h>
#include <soc/qcom/dcvs.h>

struct dcvs_pair {
	u32 src;
	u32 dst;
};

struct dcvs_table {
	struct rcu_head rcu;
	u32 nr;
	struct dcvs_pair rows[];
};

struct dcvs_map {
	struct dcvs_table __rcu *active;
	struct dcvs_table *boot;
	struct list_head overrides;
	enum dcvs_hw_type target;
	/* Secondary votes are replayed with the governor's mutex held. */
	struct mutex *update_lock;
	int (*replay)(struct dcvs_map *map, const struct dcvs_table *next);
};

static inline u32 dcvs_lookup(const struct dcvs_table *table, u32 src)
{
	const struct dcvs_pair *p = table->rows;

	while (p->src && p->src < src)
		p++;
	if (!p->src)
		p--;
	return p->dst;
}

int dcvs_map_init(struct dcvs_map *map, struct device *dev, struct device_node *np,
		  const char *prop, enum dcvs_hw_type target, bool secondary);
int dcvs_map_init_rows(struct dcvs_map *map, struct device *dev,
		       const struct dcvs_pair *rows, u32 nr,
		       enum dcvs_hw_type target);
int dcvs_map_reset(struct dcvs_map *map);
ssize_t dcvs_map_show(struct dcvs_map *map, char *buf, bool boot);
ssize_t dcvs_map_store(struct dcvs_map *map, const char *buf, size_t count);
bool dcvs_valid_target(enum dcvs_hw_type target, u32 freq);
extern struct kobj_attribute reset_maps_attr;

#endif
