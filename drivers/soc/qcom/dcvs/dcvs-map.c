// SPDX-License-Identifier: GPL-2.0-only
/* All parsing and serialization are on the sysfs side. */
#include <linux/device.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include "dcvs-map.h"

#define MAP_MAX_ROWS 64
#define CPU_HEADER "CPU freq (MHz)\tMem freq (kHz)\n"
#define BUS_HEADER "Source (kHz)\tTarget (kHz)\n"

static DEFINE_MUTEX(map_lock);
static LIST_HEAD(overrides);

static struct dcvs_table *locked_table(struct dcvs_map *map)
{
	return rcu_dereference_protected(map->active, lockdep_is_held(&map_lock));
}

static void release_map(void *data)
{
	struct dcvs_map *map = data;
	struct dcvs_table *old;

	mutex_lock(&map_lock);
	old = locked_table(map);
	list_del_init(&map->overrides);
	rcu_assign_pointer(map->active, map->boot);
	mutex_unlock(&map_lock);
	if (old != map->boot)
		kfree_rcu(old, rcu);
	synchronize_rcu();
}

int dcvs_map_init(struct dcvs_map *map, struct device *dev, struct device_node *np,
		  const char *prop, enum dcvs_hw_type target, bool secondary)
{
	struct dcvs_table *table;
	int i, n = of_property_count_u32_elems(np, prop);

	if (n <= 0 || n % 2)
		return -EINVAL;
	table = devm_kzalloc(dev, struct_size(table, rows, n / 2 + 1), GFP_KERNEL);
	if (!table)
		return -ENOMEM;
	table->nr = n / 2;
	for (i = 0; i < table->nr; i++) {
		struct dcvs_pair *p = &table->rows[i];

		if (of_property_read_u32_index(np, prop, 2 * i, &p->src) ||
		    of_property_read_u32_index(np, prop, 2 * i + 1, &p->dst))
			return -EINVAL;
		if (!secondary)
			p->src /= 1000;
		if (!p->src)
			return -EINVAL;
	}
	map->target = target;
	map->boot = table;
	INIT_LIST_HEAD(&map->overrides);
	rcu_assign_pointer(map->active, table);
	return devm_add_action_or_reset(dev, release_map, map);
}
EXPORT_SYMBOL_GPL(dcvs_map_init);

int dcvs_map_init_rows(struct dcvs_map *map, struct device *dev,
		       const struct dcvs_pair *rows, u32 nr,
		       enum dcvs_hw_type target)
{
	struct dcvs_table *table;

	if (!nr || nr > MAP_MAX_ROWS)
		return -EINVAL;
	table = devm_kzalloc(dev, struct_size(table, rows, nr + 1), GFP_KERNEL);
	if (!table)
		return -ENOMEM;
	table->nr = nr;
	memcpy(table->rows, rows, nr * sizeof(*rows));
	map->target = target;
	map->boot = table;
	INIT_LIST_HEAD(&map->overrides);
	rcu_assign_pointer(map->active, table);
	return devm_add_action_or_reset(dev, release_map, map);
}
EXPORT_SYMBOL_GPL(dcvs_map_init_rows);

ssize_t dcvs_map_show(struct dcvs_map *map, char *buf, bool boot)
{
	const struct dcvs_table *table;
	int i, len;

	rcu_read_lock();
	table = boot ? map->boot : rcu_dereference(map->active);
	len = sysfs_emit(buf, "%s", map->replay ? BUS_HEADER : CPU_HEADER);
	for (i = 0; i < table->nr && len < PAGE_SIZE - 1; i++)
		len += sysfs_emit_at(buf, len, "%14u\t%14u\n",
				     table->rows[i].src, table->rows[i].dst);
	len += sysfs_emit_at(buf, len, "\n");
	rcu_read_unlock();
	return len;
}
EXPORT_SYMBOL_GPL(dcvs_map_show);

/* Accept the readback format or whitespace-separated src:dst pairs. */
static int parse_map(struct dcvs_map *map, char *s, struct dcvs_table *table)
{
	const char *header = map->replay ? BUS_HEADER : CPU_HEADER;
	const struct dcvs_table *boot = map->boot;
	u32 prev = 0, last = 0;

	if (str_has_prefix(s, header))
		s += strlen(header);
	while (*(s = skip_spaces(s))) {
		struct dcvs_pair *p;
		char *src, *dst;

		if (table->nr == MAP_MAX_ROWS)
			return -E2BIG;
		p = &table->rows[table->nr];
		src = strsep(&s, ":\t \r\n");
		if (!s || !*s)
			return -EINVAL;
		s = skip_spaces(s);
		dst = strsep(&s, "\t \r\n");
		if (kstrtou32(src, 10, &p->src) || kstrtou32(dst, 10, &p->dst) ||
		    p->src <= prev || p->dst < last)
			return -EINVAL;
		/* Keep the original per-monitor min/max ABI. The LLCC DT
		 * requests 300000 for L3, rounded up to 307200 by DCVS.
		 */
		if (!map->replay && (p->dst < boot->rows[0].dst ||
				     p->dst > boot->rows[boot->nr - 1].dst))
			return -ERANGE;
		if (!dcvs_valid_target(map->target, p->dst) &&
		    !(map->replay && p->dst == boot->rows[0].dst))
			return -ERANGE;
		prev = p->src;
		last = p->dst;
		table->nr++;
		if (!s)
			break;
	}
	return table->nr ? 0 : -EINVAL;
}

/* Lock order: map_lock -> BWMon update_lock -> DCVS voter_lock. */
static int replace_map(struct dcvs_map *map, struct dcvs_table *next)
{
	struct dcvs_table *old = locked_table(map);
	int ret = 0;

	if (next == old)
		return 0;
	if (map->replay) {
		mutex_lock(map->update_lock);
		ret = map->replay(map, next);
		if (ret < 0)
			goto out;
	}
	rcu_assign_pointer(map->active, next);
	if (next == map->boot)
		list_del_init(&map->overrides);
	else if (old == map->boot)
		list_add(&map->overrides, &overrides);
	if (old != map->boot)
		kfree_rcu(old, rcu);
out:
	if (map->replay)
		mutex_unlock(map->update_lock);
	return ret;
}

ssize_t dcvs_map_store(struct dcvs_map *map, const char *buf, size_t count)
{
	struct dcvs_table *next = map->boot;
	int ret;

	if (!count || count >= PAGE_SIZE || memchr(buf, '\0', count))
		return -EINVAL;
	if (!sysfs_streq(buf, "default")) {
		char *copy __free(kfree) = kmemdup_nul(buf, count, GFP_KERNEL);

		if (!copy)
			return -ENOMEM;
		next = kzalloc(struct_size(next, rows, MAP_MAX_ROWS + 1), GFP_KERNEL);
		if (!next)
			return -ENOMEM;
		ret = parse_map(map, copy, next);
		if (ret) {
			kfree(next);
			return ret;
		}
	}
	mutex_lock(&map_lock);
	ret = replace_map(map, next);
	mutex_unlock(&map_lock);
	if (ret && next != map->boot)
		kfree(next);
	return ret ? ret : count;
}
EXPORT_SYMBOL_GPL(dcvs_map_store);

int dcvs_map_reset(struct dcvs_map *map)
{
	int ret;

	mutex_lock(&map_lock);
	ret = replace_map(map, map->boot);
	mutex_unlock(&map_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(dcvs_map_reset);

static ssize_t reset_maps_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	struct dcvs_map *map, *tmp;
	int err = 0, ret;

	if (memchr(buf, '\0', count) || !sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&map_lock);
	list_for_each_entry_safe(map, tmp, &overrides, overrides) {
		ret = replace_map(map, map->boot);
		if (ret)
			err = ret;
	}
	mutex_unlock(&map_lock);
	return err ? err : count;
}

struct kobj_attribute reset_maps_attr = __ATTR_WO(reset_maps);
