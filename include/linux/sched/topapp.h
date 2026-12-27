/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SCHED_TOPAPP_H
#define _LINUX_SCHED_TOPAPP_H

#include <linux/types.h>

struct task_struct;
struct pid;

/* Touch interaction types, reported by the touchscreen driver (sweep2sleep). */
#define SWIPE_NONE	0
#define SWIPE_LIGHT	1
#define SWIPE_MIDDLE	2
#define SWIPE_STRONG	3
#define SWIPE_TAP	4

#ifdef CONFIG_SCHED_INTERACTION_BOOST
/* Mark a touch interaction of @type as active for @duration_ms. Atomic-safe. */
void sched_set_swipe_state(int type, unsigned int duration_ms);
/* Currently active interaction type, SWIPE_NONE if none or expired. */
int sched_get_current_swipe(void);
#else
static inline void sched_set_swipe_state(int type, unsigned int duration_ms) { }
static inline int sched_get_current_swipe(void) { return SWIPE_NONE; }
#endif

#ifdef CONFIG_SCHED_TOPAPP_HINT
/* True if @p (any thread) belongs to the process currently marked as top app. */
bool sched_task_is_top_app_proc(struct task_struct *p);
/* tgid of the current top app, 0 if none. */
pid_t sched_top_app_tgid(void);
/* Returns a referenced struct pid of the top app (put_pid() it), or NULL. */
struct pid *sched_get_top_app_pid(void);
/* Mark the process of @p as top app (NULL clears). Callable from drivers. */
void sched_set_top_app(struct task_struct *p);
/* Called from fs/proc after a process's oom_score_adj was written. */
void sched_topapp_oom_adj_changed(struct task_struct *p);
/* Old name from the DRM based detection; same as sched_task_is_top_app_proc(). */
bool is_drm_top_app(struct task_struct *p);
#else
static inline bool sched_task_is_top_app_proc(struct task_struct *p) { return false; }
static inline pid_t sched_top_app_tgid(void) { return 0; }
static inline struct pid *sched_get_top_app_pid(void) { return NULL; }
static inline void sched_set_top_app(struct task_struct *p) { }
static inline void sched_topapp_oom_adj_changed(struct task_struct *p) { }
static inline bool is_drm_top_app(struct task_struct *p) { return false; }
#endif

#endif /* _LINUX_SCHED_TOPAPP_H */
