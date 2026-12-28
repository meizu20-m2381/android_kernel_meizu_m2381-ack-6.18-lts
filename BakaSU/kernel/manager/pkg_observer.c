// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/namei.h>
#include <linux/fsnotify_backend.h>
#include <linux/sched.h>
#ifndef MODULE
#include <linux/sched/topology.h>
#include <uapi/linux/sched/types.h>
#include <linux/ioprio.h>
#include <linux/cpumask.h>
#include <linux/kthread.h>
#endif
#include <linux/slab.h>
#include <linux/rculist.h>
#include <linux/task_work.h>
#include <linux/version.h>
#include "klog.h" // IWYU pragma: keep
#include "manager/throne_tracker.h"

#define MASK_SYSTEM (FS_CREATE | FS_MOVE | FS_EVENT_ON_CHILD)

struct watch_dir {
    const char *path;
    u32 mask;
    struct path kpath;
    struct inode *inode;
    struct fsnotify_mark *mark;
};

static struct fsnotify_group *g;

#ifndef MODULE
static struct kthread_worker *ksu_throne_worker;

static void ksu_throne_work_fn(struct kthread_work *work)
{
    track_throne(TRACK_THRONE_FORCE_SYNCHRONOUS | TRACK_THRONE_SKIP_IF_UNCHANGED);
}

static DEFINE_KTHREAD_WORK(ksu_throne_work, ksu_throne_work_fn);

static void ksu_throne_worker_init(void)
{
    struct kthread_worker *worker;
    cpumask_t little_mask;
    unsigned long min_cap = ULONG_MAX;
    unsigned long max_cap = 0;
    int cpu;

    worker = kthread_create_worker(0, "ksu_throne");
    if (IS_ERR(worker)) {
        pr_warn("failed to create ksu_throne worker (%ld), fallback to task_work\n", PTR_ERR(worker));
        return;
    }

    {
        struct sched_attr attr = {
            .size = sizeof(attr),
            .sched_policy = SCHED_BATCH,
            .sched_nice = 10,
        };
        int err = sched_setattr_nocheck(worker->task, &attr);
        if (err)
            pr_warn("ksu_throne: sched_setattr_nocheck failed (%d)\n", err);
    }
    set_task_ioprio(worker->task, IOPRIO_PRIO_VALUE(IOPRIO_CLASS_BE, 7));

    cpumask_clear(&little_mask);
    for_each_online_cpu (cpu) {
        unsigned long cap = arch_scale_cpu_capacity(cpu);
        if (cap < min_cap)
            min_cap = cap;
        if (cap > max_cap)
            max_cap = cap;
    }

    if (min_cap < max_cap) {
        for_each_online_cpu (cpu) {
            if (arch_scale_cpu_capacity(cpu) == min_cap)
                cpumask_set_cpu(cpu, &little_mask);
        }
    } else {
        for (cpu = 0; cpu <= 2; cpu++) {
            if (cpu_online(cpu))
                cpumask_set_cpu(cpu, &little_mask);
        }
    }

    if (!cpumask_empty(&little_mask)) {
        int err = set_cpus_allowed_ptr(worker->task, &little_mask);
        if (err)
            pr_warn("ksu_throne: set_cpus_allowed_ptr failed (%d)\n", err);
    }

    ksu_throne_worker = worker;
}

static void ksu_throne_worker_exit(void)
{
    if (ksu_throne_worker) {
        kthread_flush_work(&ksu_throne_work);
        kthread_destroy_worker(ksu_throne_worker);
        ksu_throne_worker = NULL;
    }
}
#else
static inline void ksu_throne_worker_init(void)
{
}

static inline void ksu_throne_worker_exit(void)
{
}
#endif

static void ksu_track_throne_tw_func(struct callback_head *cb)
{
    kfree(cb);
    // Runs after exit_fs() if the task is exiting; path lookups would oops
    if (current->flags & PF_EXITING)
        return;
    track_throne(TRACK_THRONE_FORCE_SYNCHRONOUS | TRACK_THRONE_SKIP_IF_UNCHANGED);
}

static void ksu_defer_track_throne(void)
{
    struct callback_head *cb;

#ifndef MODULE
    if (ksu_throne_worker) {
        kthread_queue_work(ksu_throne_worker, &ksu_throne_work);
        return;
    }
#endif

    if (!(current->flags & PF_KTHREAD)) {
        cb = kzalloc(sizeof(*cb), GFP_KERNEL);
        if (cb) {
            cb->func = ksu_track_throne_tw_func;
            if (!task_work_add(current, cb, TWA_RESUME))
                return;
            kfree(cb);
        }
    }
    pr_warn("defer track_throne failed, run it inline\n");
    track_throne(TRACK_THRONE_FORCE_SYNCHRONOUS | TRACK_THRONE_SKIP_IF_UNCHANGED);
}

static int ksu_handle_inode_event(struct fsnotify_mark *mark, u32 mask, struct inode *inode, struct inode *dir,
                                  const struct qstr *file_name, u32 cookie)
{
    if (!file_name)
        return 0;
    if (mask & FS_ISDIR)
        return 0;
    if (file_name->len == 13 && !memcmp(file_name->name, "packages.list", 13)) {
        pr_debug("packages.list detected: %d\n", mask);
        ksu_defer_track_throne();
    }
    return 0;
}

static void ksu_free_mark(struct fsnotify_mark *mark)
{
    kfree(mark);
}

static const struct fsnotify_ops ksu_ops = {
    .handle_inode_event = ksu_handle_inode_event,
    .free_mark = ksu_free_mark,
};

static int add_mark_on_inode(struct inode *inode, u32 mask, struct fsnotify_mark **out)
{
    struct fsnotify_mark *m;

    m = kzalloc(sizeof(*m), GFP_KERNEL);
    if (!m)
        return -ENOMEM;

    fsnotify_init_mark(m, g);
    m->mask = mask;

    if (fsnotify_add_inode_mark(m, inode, 0)) {
        fsnotify_put_mark(m);
        return -EINVAL;
    }
    *out = m;
    return 0;
}

static int watch_one_dir(struct watch_dir *wd)
{
    int ret = kern_path(wd->path, LOOKUP_FOLLOW, &wd->kpath);
    if (ret) {
        pr_info("path not ready: %s (%d)\n", wd->path, ret);
        return ret;
    }
    wd->inode = d_inode(wd->kpath.dentry);
    ihold(wd->inode);

    ret = add_mark_on_inode(wd->inode, wd->mask, &wd->mark);
    if (ret) {
        pr_err("Add mark failed for %s (%d)\n", wd->path, ret);
        path_put(&wd->kpath);
        iput(wd->inode);
        wd->inode = NULL;
        return ret;
    }
    pr_info("watching %s\n", wd->path);
    return 0;
}

static void unwatch_one_dir(struct watch_dir *wd)
{
    if (wd->mark) {
        fsnotify_destroy_mark(wd->mark, g);
        fsnotify_put_mark(wd->mark);
        wd->mark = NULL;
    }
    if (wd->inode) {
        iput(wd->inode);
        wd->inode = NULL;
    }
    if (wd->kpath.dentry) {
        path_put(&wd->kpath);
        memset(&wd->kpath, 0, sizeof(wd->kpath));
    }
}

static struct watch_dir g_watch = { .path = "/data/system", .mask = MASK_SYSTEM };

int ksu_observer_init(void)
{
    int ret = 0;

    ksu_throne_worker_init();

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 0, 0)
    g = fsnotify_alloc_group(&ksu_ops, 0);
#else
    g = fsnotify_alloc_group(&ksu_ops);
#endif
    if (IS_ERR(g)) {
        ksu_throne_worker_exit();
        return PTR_ERR(g);
    }

    ret = watch_one_dir(&g_watch);
    pr_info("%s done.\n", __func__);
    return 0;
}

void __exit ksu_observer_exit(void)
{
    unwatch_one_dir(&g_watch);
    // Wait for mark callbacks before module code is freed.
    fsnotify_destroy_group(g);
    ksu_throne_worker_exit();
    pr_info("%s: done.\n", __func__);
}
