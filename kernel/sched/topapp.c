// SPDX-License-Identifier: GPL-2.0
/*
 * Top-app hint for the scheduler.
 *
 * Android's ActivityManager moves the foreground app into the cpu cgroup
 * "top-app" (/dev/cpuctl/top-app), but that group also holds bound
 * services, the IME, SystemUI while the shade is open, etc.
 *
 * To single out the app that is actually displayed we require BOTH:
 *   - the process is in the top-app cpu cgroup, and
 *   - its oom_score_adj == FOREGROUND_APP_ADJ (0).
 * SystemUI and other persistent processes sit at negative adj, and most
 * bound services at VISIBLE_APP_ADJ (100) or higher.
 *
 * Both signals are written asynchronously by system_server/lmkd, in no
 * fixed order, so we re-evaluate on every cgroup move and every
 * oom_score_adj write. The newest qualifying process wins.
 */
#include <linux/cgroup.h>
#include <linux/pid.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sysctl.h>
#include <linux/sched/topapp.h>

#include "sched.h"

#define TOP_APP_CGROUP_NAME	"top-app"
#define TOP_APP_OOM_ADJ		0	/* ProcessList.FOREGROUND_APP_ADJ */

/* task_group of /dev/cpuctl/top-app, NULL until it is created. */
struct task_group *sched_top_app_tg __read_mostly;

/* Process that most recently entered top-app (holds a pid reference). */
static struct pid *top_app_pid;
static DEFINE_RAW_SPINLOCK(top_app_lock);
/* Serialises the selection logic (process context only). */
static DEFINE_MUTEX(top_app_mutex);

void sched_set_top_app(struct task_struct *p)
{
	struct pid *new = p ? get_pid(task_tgid(p)) : NULL;
	struct pid *old;
	unsigned long flags;

	raw_spin_lock_irqsave(&top_app_lock, flags);
	old = top_app_pid;
	WRITE_ONCE(top_app_pid, new);
	raw_spin_unlock_irqrestore(&top_app_lock, flags);

	if (old != new) {
		pr_debug("sched_topapp: top app -> %s tgid=%d\n",
			 p ? p->group_leader->comm : "(none)",
			 p ? task_tgid_nr(p) : 0);
		/*
		 * Hook your own policy here, e.g. the old set_drm_top_app(p),
		 * uclamp/boost updates, etc. From the cgroup/oom_adj paths we
		 * are in process context holding top_app_mutex (and possibly
		 * cgroup_mutex); a driver could also call this from atomic
		 * context, so keep it non-sleeping.
		 */
	}

	put_pid(old);
}
EXPORT_SYMBOL_GPL(sched_set_top_app);

/* Lockless, safe under rq->lock: pointer compare only, no dereference. */
bool sched_task_is_top_app_proc(struct task_struct *p)
{
	struct pid *top = READ_ONCE(top_app_pid);

	return top && task_tgid(p) == top;
}
EXPORT_SYMBOL_GPL(sched_task_is_top_app_proc);

struct pid *sched_get_top_app_pid(void)
{
	struct pid *pid;
	unsigned long flags;

	raw_spin_lock_irqsave(&top_app_lock, flags);
	pid = get_pid(top_app_pid);
	raw_spin_unlock_irqrestore(&top_app_lock, flags);
	return pid;
}
EXPORT_SYMBOL_GPL(sched_get_top_app_pid);

pid_t sched_top_app_tgid(void)
{
	struct pid *pid = sched_get_top_app_pid();
	pid_t nr = pid_nr(pid);

	put_pid(pid);
	return nr;
}
EXPORT_SYMBOL_GPL(sched_top_app_tgid);

/* --- called from kernel/sched/core.c cpu cgroup callbacks --- */

void sched_topapp_css_online(struct cgroup_subsys_state *css)
{
	char name[sizeof(TOP_APP_CGROUP_NAME) + 1];

	/* Only a direct child of the cpu cgroup root. */
	if (!css->parent || css->parent->parent)
		return;
	if (cgroup_name(css->cgroup, name, sizeof(name)) < 0)
		return;
	if (strcmp(name, TOP_APP_CGROUP_NAME))
		return;

	WRITE_ONCE(sched_top_app_tg, css_tg(css));
	pr_info("sched_topapp: tracking cpu cgroup /%s\n", name);
}

void sched_topapp_css_released(struct cgroup_subsys_state *css)
{
	if (READ_ONCE(sched_top_app_tg) == css_tg(css))
		WRITE_ONCE(sched_top_app_tg, NULL);
}

/* In the top-app cpu cgroup and at foreground oom_score_adj? */
static bool topapp_proc_qualifies(struct task_struct *p,
				  struct task_group *top_tg)
{
	bool in_cgroup;

	if (p->flags & PF_EXITING)
		return false;
	if (READ_ONCE(p->signal->oom_score_adj) != TOP_APP_OOM_ADJ)
		return false;

	rcu_read_lock();
	in_cgroup = css_tg(task_css(p, cpu_cgrp_id)) == top_tg;
	rcu_read_unlock();

	return in_cgroup;
}

/*
 * The current top app stopped qualifying: look for another process in
 * top-app that does. Returns a referenced task or NULL.
 */
static struct task_struct *topapp_find_candidate(struct task_group *top_tg,
						 struct task_struct *exclude)
{
	struct task_struct *t, *found = NULL;
	struct css_task_iter it;

	css_task_iter_start(&top_tg->css, CSS_TASK_ITER_PROCS, &it);
	while ((t = css_task_iter_next(&it))) {
		if (same_thread_group(t, exclude))
			continue;
		if (t->flags & PF_EXITING)
			continue;
		if (READ_ONCE(t->signal->oom_score_adj) == TOP_APP_OOM_ADJ) {
			found = get_task_struct(t);
			break;
		}
	}
	css_task_iter_end(&it);

	return found;
}

static void topapp_reevaluate(struct task_struct *p)
{
	struct task_group *top_tg = READ_ONCE(sched_top_app_tg);
	struct task_struct *cand;

	if (!top_tg)
		return;

	mutex_lock(&top_app_mutex);
	if (topapp_proc_qualifies(p, top_tg)) {
		if (!sched_task_is_top_app_proc(p))
			sched_set_top_app(p);
	} else if (sched_task_is_top_app_proc(p)) {
		cand = topapp_find_candidate(top_tg, p);
		sched_set_top_app(cand);
		if (cand)
			put_task_struct(cand);
	}
	mutex_unlock(&top_app_mutex);
}

/* cgroup_mutex is held; tasks are already in their new cgroup. */
void sched_topapp_attach(struct cgroup_taskset *tset)
{
	struct cgroup_subsys_state *css;
	struct task_struct *task;

	cgroup_taskset_for_each(task, css, tset) {
		/* Android migrates whole processes; key off the leader. */
		if (thread_group_leader(task))
			topapp_reevaluate(task);
	}
}

/* From __set_oom_adj(), after oom_adj_mutex is dropped. */
void sched_topapp_oom_adj_changed(struct task_struct *p)
{
	topapp_reevaluate(p);
}

bool is_drm_top_app(struct task_struct *p)
{
	return p && sched_task_is_top_app_proc(p);
}
EXPORT_SYMBOL_GPL(is_drm_top_app);

#ifdef CONFIG_SCHED_INTERACTION_BOOST
/* ------------------------------------------------------------------ */
/* Touch interaction ("swipe") state and app launch boost              */
/* ------------------------------------------------------------------ */

unsigned int sysctl_sched_swipe_boost = 1;
/* Aggressive boost parts only for UI/RenderThread, see should_boost_critical_task() */
unsigned int sysctl_sched_boost_split = 1;
/* Log boosted short slices and app launches */
unsigned int sysctl_sched_short_slice_debug;
/* uclamp.min = 1024 for this long after zygote forks an app, 0 = off */
unsigned int sysctl_sched_launch_boost_ms = 3000;

static int active_swipe_type = SWIPE_NONE;
static unsigned long swipe_expiry_jiffies;

void sched_set_swipe_state(int type, unsigned int duration_ms)
{
	WRITE_ONCE(swipe_expiry_jiffies, jiffies + msecs_to_jiffies(duration_ms));
	/* expiry must be visible before the type */
	smp_wmb();
	WRITE_ONCE(active_swipe_type, type);
}
EXPORT_SYMBOL_GPL(sched_set_swipe_state);

/*
 * Read-only: called from the scheduler hot paths on every CPU, so don't
 * write the shared state back on expiry (that could also wipe out a new
 * swipe that was set concurrently).
 */
int sched_get_current_swipe(void)
{
	int type = READ_ONCE(active_swipe_type);

	if (type == SWIPE_NONE)
		return SWIPE_NONE;
	smp_rmb();	/* pairs with smp_wmb() in sched_set_swipe_state() */
	if (time_after(jiffies, READ_ONCE(swipe_expiry_jiffies)))
		return SWIPE_NONE;
	return type;
}
EXPORT_SYMBOL_GPL(sched_get_current_swipe);

/*
 * Called from wake_up_new_task(). A new process (not thread) forked by
 * zygote (whose comm is "main") is an app cold launch: boost its main
 * thread for sched_launch_boost_ms.
 */
void sched_mark_launch(struct task_struct *p)
{
	unsigned int ms = READ_ONCE(sysctl_sched_launch_boost_ms);
	unsigned long end;

	if (!ms || p->pid != p->tgid ||
	    strncmp(current->comm, "main", sizeof("main"))) {
		WRITE_ONCE(p->cold_launch_boost_end, 0);
		return;
	}

	end = jiffies + msecs_to_jiffies(ms);
	WRITE_ONCE(p->cold_launch_boost_end, end ?: 1);

	if (unlikely(READ_ONCE(sysctl_sched_short_slice_debug)))
		pr_info("launch_boost: %s (%d) forked app pid %d, %u ms\n",
			current->comm, current->pid, p->pid, ms);
}

static struct ctl_table sched_boost_sysctls[] = {
	{
		.procname	= "sched_swipe_boost",
		.data		= &sysctl_sched_swipe_boost,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_douintvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "sched_boost_split",
		.data		= &sysctl_sched_boost_split,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_douintvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "sched_short_slice_debug",
		.data		= &sysctl_sched_short_slice_debug,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_douintvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "sched_launch_boost_ms",
		.data		= &sysctl_sched_launch_boost_ms,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= proc_douintvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_INT_MAX,
	},
};
#endif /* CONFIG_SCHED_INTERACTION_BOOST */

static int top_app_show(struct seq_file *m, void *v)
{
	struct pid *pid = sched_get_top_app_pid();
	struct task_struct *t;

	rcu_read_lock();
	t = pid_task(pid, PIDTYPE_TGID);
	seq_printf(m, "%d %s\n", pid_nr(pid), t ? t->comm : "-");
	rcu_read_unlock();
	put_pid(pid);
	return 0;
}

static int __init sched_topapp_init(void)
{
	proc_create_single("sched_top_app", 0444, NULL, top_app_show);
#ifdef CONFIG_SCHED_INTERACTION_BOOST
	register_sysctl_init("kernel", sched_boost_sysctls);
#endif
	return 0;
}
late_initcall(sched_topapp_init);
