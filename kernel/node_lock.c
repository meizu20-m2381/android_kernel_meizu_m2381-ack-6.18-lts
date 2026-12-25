// SPDX-License-Identifier: GPL-2.0
/*
 * Runtime write-lock mechanism for sysctl (/proc/sys) and kernfs
 * (/sys, cgroupfs) nodes.
 */

#include <linux/capability.h>
#include <linux/dcache.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/limits.h>
#include <linux/node_lock.h>
#include <linux/proc_fs.h>
#include <linux/rcupdate.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/xarray.h>

#define NODE_LOCK_CMD_LOCK	"__LOCK__"
#define NODE_LOCK_CMD_UNLOCK	"__UNLOCK__"

struct node_lock_entry {
	struct rcu_head rcu;
	char path[];
};

static DEFINE_XARRAY_FLAGS(node_lock_xa, XA_FLAGS_LOCK_IRQ);

static int node_lock_add(const void *key, struct file *file,
			 const char *fallback_name)
{
	char *path_buf = NULL;
	const char *path = fallback_name ? fallback_name : "(unknown)";
	struct node_lock_entry *entry, *old;
	size_t path_len;

	if (file) {
		path_buf = kmalloc(PATH_MAX, GFP_KERNEL);
		if (path_buf) {
			char *p = d_path(&file->f_path, path_buf, PATH_MAX);

			if (!IS_ERR(p))
				path = p;
		}
	}

	path_len = strlen(path);
	entry = kmalloc(struct_size(entry, path, path_len + 1), GFP_KERNEL);
	if (!entry) {
		kfree(path_buf);
		return -ENOMEM;
	}

	memcpy(entry->path, path, path_len + 1);
	kfree(path_buf);

	old = xa_store_irq(&node_lock_xa, (unsigned long)key, entry, GFP_KERNEL);
	if (xa_is_err(old)) {
		kfree(entry);
		return xa_err(old);
	}

	if (old)
		kfree_rcu(old, rcu);

	return 0;
}

void node_lock_release(const void *key)
{
	struct node_lock_entry *old;
	unsigned long flags;

	if (!key || likely(!xa_load(&node_lock_xa, (unsigned long)key)))
		return;

	xa_lock_irqsave(&node_lock_xa, flags);
	old = __xa_erase(&node_lock_xa, (unsigned long)key);
	xa_unlock_irqrestore(&node_lock_xa, flags);
	if (old)
		kfree_rcu(old, rcu);
}

int node_lock_intercept_write(const void *key, struct file *file,
			      const char *fallback_name,
			      const char *buf, size_t len)
{
	size_t trimmed = len;

	if (!key)
		return 0;

	if (buf && trimmed >= sizeof(NODE_LOCK_CMD_LOCK) - 1 &&
	    trimmed <= sizeof(NODE_LOCK_CMD_UNLOCK) + 1) {
		if (buf[trimmed - 1] == '\n') {
			trimmed--;
			if (trimmed > 0 && buf[trimmed - 1] == '\r')
				trimmed--;
		}

		if (trimmed == sizeof(NODE_LOCK_CMD_LOCK) - 1 &&
		    memcmp(buf, NODE_LOCK_CMD_LOCK, trimmed) == 0 &&
		    capable(CAP_SYS_ADMIN)) {
			int err = node_lock_add(key, file, fallback_name);

			return err ? err : 1;
		}

		if (trimmed == sizeof(NODE_LOCK_CMD_UNLOCK) - 1 &&
		    memcmp(buf, NODE_LOCK_CMD_UNLOCK, trimmed) == 0 &&
		    capable(CAP_SYS_ADMIN)) {
			node_lock_release(key);
			return 1;
		}
	}

	if (unlikely(xa_load(&node_lock_xa, (unsigned long)key) != NULL))
		return 1;

	return 0;
}

#ifdef CONFIG_PROC_FS
static int node_lock_proc_show(struct seq_file *m, void *v)
{
	unsigned long index;
	struct node_lock_entry *entry;

	rcu_read_lock();
	xa_for_each(&node_lock_xa, index, entry)
		seq_printf(m, "%s\n", entry->path);
	rcu_read_unlock();

	return 0;
}

static int __init node_lock_init(void)
{
	proc_create_single("node_lock", 0444, NULL, node_lock_proc_show);
	return 0;
}
late_initcall(node_lock_init);
#endif
