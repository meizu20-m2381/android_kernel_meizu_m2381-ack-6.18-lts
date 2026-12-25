/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_NODE_LOCK_H
#define _LINUX_NODE_LOCK_H

#include <linux/types.h>

struct file;

#ifdef CONFIG_NODE_LOCK
int node_lock_intercept_write(const void *key, struct file *file,
			      const char *fallback_name,
			      const char *buf, size_t len);
void node_lock_release(const void *key);
#else
static inline int node_lock_intercept_write(const void *key, struct file *file,
					    const char *fallback_name,
					    const char *buf, size_t len)
{
	return 0;
}

static inline void node_lock_release(const void *key)
{
}
#endif

#endif /* _LINUX_NODE_LOCK_H */
