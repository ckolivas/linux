// SPDX-License-Identifier: GPL-2.0
/*
 *  kernel/sched/MuQSS.c, was kernel/sched.c
 *
 *  Kernel scheduler and related syscalls
 *
 *  Copyright (C) 1991-2002  Linus Torvalds
 *
 *  1996-12-23  Modified by Dave Grothe to fix bugs in semaphores and
 *		make semaphores SMP safe
 *  1998-11-19	Implemented schedule_timeout() and related stuff
 *		by Andrea Arcangeli
 *  2002-01-04	New ultra-scalable O(1) scheduler by Ingo Molnar:
 *		hybrid priority-list and round-robin design with
 *		an array-switch method of distributing timeslices
 *		and per-CPU runqueues.  Cleanups and useful suggestions
 *		by Davide Libenzi, preemptible kernel bits by Robert Love.
 *  2003-09-03	Interactivity tuning by Con Kolivas.
 *  2004-04-02	Scheduler domains code by Nick Piggin
 *  2007-04-15  Work begun on replacing all interactivity tuning with a
 *              fair scheduling design by Con Kolivas.
 *  2007-05-05  Load balancing (smp-nice) and other improvements
 *              by Peter Williams
 *  2007-05-06  Interactivity improvements to CFS by Mike Galbraith
 *  2007-07-01  Group scheduling enhancements by Srivatsa Vaddagiri
 *  2007-11-29  RT balancing improvements by Steven Rostedt, Gregory Haskins,
 *              Thomas Gleixner, Mike Kravetz
 *  2009-08-13	Brainfuck deadline scheduling policy by Con Kolivas deletes
 *              a whole lot of those previous things.
 *  2016-10-01  Multiple Queue Skiplist Scheduler scalable evolution of BFS
 * 		scheduler by Con Kolivas.
 *  2019-08-31  LLC bits by Eduards Bezverhijs
 */
/* Out-of-line migrate_{disable,enable} for modules; see linux/sched.h. */
#define INSTANTIATE_EXPORTED_MIGRATE_DISABLE
#include <linux/sched/isolation.h>
#include <linux/sched/loadavg.h>

#include <linux/binfmts.h>
#include <linux/blk_plug.h>
#include <linux/compat.h>
#include <linux/context_tracking.h>
#include <linux/cpuset.h>
#include <linux/delayacct.h>
#include <linux/init_task.h>
#include <linux/kcov.h>
#include <linux/kprobes.h>
#include <linux/mmu_context.h>
#include <linux/module.h>
#include <linux/nmi.h>
#include <linux/prefetch.h>
#include <linux/profile.h>
#include <linux/rcupdate_wait.h>
#include <linux/sched.h>
#include <linux/scs.h>
#include <linux/security.h>
#include <linux/skip_list.h>
#include <linux/syscalls.h>
#include <linux/tick.h>
#include <linux/wait_bit.h>
#include <linux/completion.h>
#include <linux/hrtimer_rearm.h>
#include <linux/livepatch_sched.h>
#include <linux/muqss_iotime.h>
#include <linux/smp.h>

#include <asm/irq_regs.h>
#include <asm/switch_to.h>
#include <asm/tlb.h>

#include "../workqueue_internal.h"
#include "../../io_uring/io-wq.h"
#include "../smpboot.h"

#define CREATE_TRACE_POINTS
#include <linux/sched/rseq_api.h>
#include <trace/events/sched.h>
#include <trace/events/ipi.h>
#undef CREATE_TRACE_POINTS

#include "MuQSS.h"
#include "smp.h"

/* Modules probe these; core.c exports the same set under CFS. */
EXPORT_TRACEPOINT_SYMBOL_GPL(ipi_send_cpu);
EXPORT_TRACEPOINT_SYMBOL_GPL(ipi_send_cpumask);
EXPORT_TRACEPOINT_SYMBOL(sched_set_state_tp);

#define rt_prio(prio)		unlikely((prio) < MAX_RT_PRIO)
#define rt_task(p)		rt_prio((p)->prio)
#define batch_task(p)		(unlikely((p)->policy == SCHED_BATCH))
#define is_rt_policy(policy)	((policy) == SCHED_FIFO || \
					(policy) == SCHED_RR)
#define has_rt_policy(p)	unlikely(is_rt_policy((p)->policy))

#define is_idle_policy(policy)	((policy) == SCHED_IDLEPRIO)
#define idleprio_task(p)	unlikely(is_idle_policy((p)->policy))
#define task_running_idle(p)	unlikely((p)->prio == IDLE_PRIO)

#define is_iso_policy(policy)	((policy) == SCHED_ISO)
#define iso_task(p)		unlikely(is_iso_policy((p)->policy))
#define task_running_iso(p)	unlikely((p)->prio == ISO_PRIO)

#define rq_idle(rq)		((rq)->rq_prio == PRIO_LIMIT)

#define ISO_PERIOD		(5 * HZ)

/*
 * 'User priority' is the nice value converted to something we
 * can work with better when scaling various scheduler parameters,
 * it's a [ 0 ... 39 ] range.
 */
#define USER_PRIO(p)		((p)-MAX_RT_PRIO)
#define TASK_USER_PRIO(p)	USER_PRIO((p)->static_prio)
#define MAX_USER_PRIO		(USER_PRIO(MAX_PRIO))
#define STOP_PRIO		(MAX_RT_PRIO - 1)

/*
 * Some helpers for converting to/from various scales. Use shifts to get
 * approximate multiples of ten for less overhead. These are internal scales
 * only - niffies themselves are real nanoseconds, so anything converting the
 * tick into niffies must use TICK_NSEC rather than the approximations here.
 */
#define APPROX_NS_PS		(1073741824) /* Approximate ns per second */
#define JIFFY_NS		(APPROX_NS_PS / HZ)
#define NS_TO_JIFFIES(TIME)	((TIME) / JIFFY_NS)
#define HALF_JIFFY_NS		(APPROX_NS_PS / HZ / 2)
/*
 * time_slice is banked in NS_TO_US() of real nanoseconds, so half a tick in
 * those units has to come from TICK_NSEC, not from the approximate scale.
 */
#define HALF_JIFFY_US		(NS_TO_US(TICK_NSEC) / 2)
#define MS_TO_NS(TIME)		((TIME) << 20)
#define MS_TO_US(TIME)		((TIME) << 10)
#define NS_TO_MS(TIME)		((TIME) >> 20)
#define NS_TO_US(TIME)		((TIME) >> 10)
#define US_TO_NS(TIME)		((TIME) << 10)
#define TICK_APPROX_NS		((APPROX_NS_PS+HZ/2)/HZ)

#define RESCHED_US	(100) /* Reschedule if less than this many μs left */

static void print_scheduler_version(void)
{
	printk(KERN_INFO "MuQSS CPU scheduler v0.32 by Con Kolivas.\n");
}

/*
 * This is the time all tasks within the same priority round robin.
 * Value is in ms and defaults to 2ms.
 * Tunable via /proc interface.
 */
int rr_interval __read_mostly = 2;

/*
 * Tunable to choose whether to prioritise latency or throughput, simple
 * binary yes or no
 */
int sched_interactive __read_mostly = 1;

/*
 * sched_iso_cpu - sysctl which determines the cpu percentage SCHED_ISO tasks
 * are allowed to run five seconds as real time tasks. This is the total over
 * all online cpus.
 */
int sched_iso_cpu __read_mostly = 70;

/*
 * sched_yield_type - Choose what sort of yield sched_yield will perform.
 * 0: No yield.
 * 1: Yield only to better priority/deadline tasks. (default)
 * 2: Expire timeslice and recalculate deadline.
 */
int sched_yield_type __read_mostly = 1;

/*
 * The relative length of deadline for each priority(nice) level.
 */
static int prio_ratios[NICE_WIDTH] __read_mostly;


/*
 * The quota handed out to tasks of all priority levels when refilling their
 * time_slice.
 */
static inline int timeslice(void)
{
	return MS_TO_US(rr_interval);
}

DEFINE_PER_CPU_SHARED_ALIGNED(struct rq, runqueues);

#ifdef CONFIG_SMP

/* Define RQ share levels */
#define RQSHARE_NONE 0
#define RQSHARE_SMT 1
#define RQSHARE_MC 2
#define RQSHARE_MC_LLC 3
#define RQSHARE_SMP 4
#define RQSHARE_ALL 5

/* Define locality levels */
#define LOCALITY_SAME 0
#define LOCALITY_SMT 1
#define LOCALITY_MC_LLC 2
#define LOCALITY_MC 3
#define LOCALITY_SMP 4
#define LOCALITY_DISTANT 5

/*
 * This determines what level of runqueue sharing will be done and is
 * configurable at boot time with the bootparam rqshare =
 */
static int rqshare __read_mostly = CONFIG_SHARERQ; /* Default RQSHARE_MC */

static int __init set_rqshare(char *str)
{
	if (!strncmp(str, "none", 4)) {
		rqshare = RQSHARE_NONE;
		return 1;
	}
	if (!strncmp(str, "smt", 3)) {
		rqshare = RQSHARE_SMT;
		return 1;
	}
	if (!strncmp(str, "mc", 2)) {
		rqshare = RQSHARE_MC;
		return 1;
	}
	if (!strncmp(str, "llc", 3)) {
		rqshare = RQSHARE_MC_LLC;
		return 1;
	}
	if (!strncmp(str, "smp", 3)) {
		rqshare = RQSHARE_SMP;
		return 1;
	}
	if (!strncmp(str, "all", 3)) {
		rqshare = RQSHARE_ALL;
		return 1;
	}
	return 0;
}
__setup("rqshare=", set_rqshare);

/*
 * Total number of runqueues. Equals number of CPUs when there is no runqueue
 * sharing but is usually less with SMT/MC sharing of runqueues.
 */
static int total_runqueues __read_mostly = 1;

static cpumask_t cpu_idle_map ____cacheline_aligned_in_smp;

/*
 * For asym packing, by default the lower numbered cpu has higher priority.
 */
int __weak arch_asym_cpu_priority(int cpu)
{
	return -cpu;
}

#else
struct rq *uprq;
#endif /* CONFIG_SMP */

/*
 * sched_smt_active() is unconditionally available now that cpu_smt_mask() is
 * cpumask_of(cpu) for !CONFIG_SCHED_SMT, so the key must always be defined.
 */
DEFINE_STATIC_KEY_FALSE(sched_smt_present);
EXPORT_SYMBOL_GPL(sched_smt_present);

#include "stats.h"

/*
 * All common locking functions performed on rq->lock. rq->clock is local to
 * the CPU accessing it so it can be modified just with interrupts disabled
 * when we're not updating niffies.
 * Looking up task_rq must be done under rq->lock to be safe.
 */

/*
 * RQ-clock updating methods:
 */

#ifdef HAVE_SCHED_AVG_IRQ
static void update_irq_load_avg(struct rq *rq, long delta);
#else
static inline void update_irq_load_avg(struct rq *rq, long delta) {}
#endif

/* Use CONFIG_PARAVIRT as this will avoid more #ifdef in arch code. */
#ifdef CONFIG_PARAVIRT
struct static_key paravirt_steal_rq_enabled;
#endif

static void update_rq_clock_task(struct rq *rq, s64 delta)
{
/*
 * In theory, the compile should just see 0 here, and optimize out the call
 * to sched_rt_avg_update. But I don't trust it...
 */
	s64 __maybe_unused steal = 0, irq_delta = 0;
#ifdef CONFIG_IRQ_TIME_ACCOUNTING
	irq_delta = irq_time_read(cpu_of(rq)) - rq->prev_irq_time;

	/*
	 * Since irq_time is only updated on {soft,}irq_exit, we might run into
	 * this case when a previous update_rq_clock() happened inside a
	 * {soft,}irq region.
	 *
	 * When this happens, we stop ->clock_task and only update the
	 * prev_irq_time stamp to account for the part that fit, so that a next
	 * update will consume the rest. This ensures ->clock_task is
	 * monotonic.
	 *
	 * It does however cause some slight miss-attribution of {soft,}irq
	 * time, a more accurate solution would be to update the irq_time using
	 * the current rq->clock timestamp, except that would require using
	 * atomic ops.
	 */
	if (irq_delta > delta)
		irq_delta = delta;

	rq->prev_irq_time += irq_delta;
	delta -= irq_delta;
#endif
#ifdef CONFIG_PARAVIRT_TIME_ACCOUNTING
	if (static_key_false((&paravirt_steal_rq_enabled))) {
		steal = paravirt_steal_clock(cpu_of(rq));
		steal -= rq->prev_steal_time_rq;

		if (unlikely(steal > delta))
			steal = delta;

		rq->prev_steal_time_rq += steal;
		delta -= steal;
	}
#endif
	rq->clock_task += delta;

#ifdef CONFIG_HAVE_SCHED_AVG_IRQ
	if (irq_delta + steal)
		update_irq_load_avg(rq, irq_delta + steal);
#endif
}

static inline void update_rq_clock(struct rq *rq)
{
	s64 delta = sched_clock_cpu(cpu_of(rq)) - rq->clock;

	if (unlikely(delta < 0))
		return;
	rq->clock += delta;
	update_rq_clock_task(rq, delta);
}

/*
 * Niffies are a globally increasing nanosecond counter used for load updates,
 * timeslice expiry, deadlines and idle CPU selection across CPUs. Update them
 * before use, and synchronise them whenever we hold both runqueue locks.
 *
 * Niffies are the highest of two absolute values that each advance at real
 * time: this runqueue's clock, and a tick line advanced by whole jiffies so
 * that we keep counting if the rq clock stalls. Because both are absolute,
 * time contributed by the tick line, or imported by synchronise_niffies(), is
 * never counted again when the rq clock catches up - niffies simply stall
 * until it does. Accumulating the maximum of the two *deltas* instead keeps
 * every overshoot for good and drifts upwards without bound.
 */
static inline void update_clocks(struct rq *rq)
{
	long jdiff;

	update_rq_clock(rq);
	jdiff = jiffies - rq->last_jiffy;
	if (jdiff > 0) {
		rq->last_jiffy += jdiff;
		rq->jiffy_niffies += (u64)jdiff * TICK_NSEC;
	}
	if (rq->niffies < rq->jiffy_niffies)
		rq->niffies = rq->jiffy_niffies;
	if (rq->niffies < rq->clock)
		rq->niffies = rq->clock;
}

/*
 * Any time we have two runqueues locked we use that as an opportunity to
 * synchronise niffies to the highest value as idle ticks may have artificially
 * kept niffies low on one CPU and the truth can only be later.
 */
static inline void synchronise_niffies(struct rq *rq1, struct rq *rq2)
{
	if (rq1->niffies > rq2->niffies)
		rq2->niffies = rq1->niffies;
	else
		rq1->niffies = rq2->niffies;
}

/*
 * double_rq_lock - safely lock two runqueues
 *
 * Note this does not disable interrupts like task_rq_lock,
 * you need to do so manually before calling.
 */

/* For when we know rq1 != rq2 */
static inline void __double_rq_lock(struct rq *rq1, struct rq *rq2)
	__acquires(rq1->lock)
	__acquires(rq2->lock)
{
	if (rq1 < rq2) {
		raw_spin_lock(rq1->lock);
		raw_spin_lock_nested(rq2->lock, SINGLE_DEPTH_NESTING);
	} else {
		raw_spin_lock(rq2->lock);
		raw_spin_lock_nested(rq1->lock, SINGLE_DEPTH_NESTING);
	}
}

static inline void double_rq_lock(struct rq *rq1, struct rq *rq2)
	__acquires(rq1->lock)
	__acquires(rq2->lock)
{
	BUG_ON(!irqs_disabled());
	if (rq1->lock == rq2->lock) {
		raw_spin_lock(rq1->lock);
		__acquire(rq2->lock);	/* Fake it out ;) */
	} else
		__double_rq_lock(rq1, rq2);
	synchronise_niffies(rq1, rq2);
}

/*
 * double_rq_unlock - safely unlock two runqueues
 *
 * Note this does not restore interrupts like task_rq_unlock,
 * you need to do so manually after calling.
 */
static inline void double_rq_unlock(struct rq *rq1, struct rq *rq2)
	__releases(rq1->lock)
	__releases(rq2->lock)
{
	raw_spin_unlock(rq1->lock);
	if (rq1->lock != rq2->lock)
		raw_spin_unlock(rq2->lock);
	else
		__release(rq2->lock);
}

static inline void lock_all_rqs(void)
{
	int cpu;

	preempt_disable();
	for_each_possible_cpu(cpu) {
		struct rq *rq = cpu_rq(cpu);

		do_raw_spin_lock(rq->lock);
	}
}

static inline void unlock_all_rqs(void)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		struct rq *rq = cpu_rq(cpu);

		do_raw_spin_unlock(rq->lock);
	}
	preempt_enable();
}

/* Specially nest trylock an rq */
static inline bool trylock_rq(struct rq *this_rq, struct rq *rq)
{
	if (unlikely(!do_raw_spin_trylock(rq->lock)))
		return false;
	spin_acquire(&rq->lock->dep_map, SINGLE_DEPTH_NESTING, 1, _RET_IP_);
	synchronise_niffies(this_rq, rq);
	return true;
}

/* Unlock a specially nested trylocked rq */
static inline void unlock_rq(struct rq *rq)
{
	spin_release(&rq->lock->dep_map, _RET_IP_);
	do_raw_spin_unlock(rq->lock);
}

/*
 * cmpxchg based fetch_or, macro so it works for different integer types
 */
#define fetch_or(ptr, mask)						\
	({								\
		typeof(ptr) _ptr = (ptr);				\
		typeof(mask) _mask = (mask);				\
		typeof(*_ptr) _old, _val = *_ptr;			\
									\
		for (;;) {						\
			_old = cmpxchg(_ptr, _val, _val | _mask);	\
			if (_old == _val)				\
				break;					\
			_val = _old;					\
		}							\
	_old;								\
})

#if defined(CONFIG_SMP) && defined(TIF_POLLING_NRFLAG)
/*
 * Atomically set TIF_NEED_RESCHED and test for TIF_POLLING_NRFLAG,
 * this avoids any races wrt polling state changes and thereby avoids
 * spurious IPIs.
 */
static bool set_nr_and_not_polling(struct task_struct *p)
{
	struct thread_info *ti = task_thread_info(p);
	return !(fetch_or(&ti->flags, _TIF_NEED_RESCHED) & _TIF_POLLING_NRFLAG);
}

/*
 * Atomically set TIF_NEED_RESCHED if TIF_POLLING_NRFLAG is set.
 *
 * If this returns true, then the idle task promises to call
 * sched_ttwu_pending() and reschedule soon.
 */
static bool set_nr_if_polling(struct task_struct *p)
{
	struct thread_info *ti = task_thread_info(p);
	typeof(ti->flags) old, val = READ_ONCE(ti->flags);

	for (;;) {
		if (!(val & _TIF_POLLING_NRFLAG))
			return false;
		if (val & _TIF_NEED_RESCHED)
			return true;
		old = cmpxchg(&ti->flags, val, val | _TIF_NEED_RESCHED);
		if (old == val)
			break;
		val = old;
	}
	return true;
}

#else
static bool set_nr_and_not_polling(struct task_struct *p)
{
	set_tsk_need_resched(p);
	return true;
}

#ifdef CONFIG_SMP
static bool set_nr_if_polling(struct task_struct *p)
{
	return false;
}
#endif
#endif

static bool __wake_q_add(struct wake_q_head *head, struct task_struct *task)
{
	struct wake_q_node *node = &task->wake_q;

	/*
	 * Atomically grab the task, if ->wake_q is !nil already it means
	 * it's already queued (either by us or someone else) and will get the
	 * wakeup due to that.
	 *
	 * In order to ensure that a pending wakeup will observe our pending
	 * state, even in the failed case, an explicit smp_mb() must be used.
	 */
	smp_mb__before_atomic();
	if (unlikely(cmpxchg_relaxed(&node->next, NULL, WAKE_Q_TAIL)))
		return false;

	/*
	 * The head is context local, there can be no concurrency.
	 */
	*head->lastp = node;
	head->lastp = &node->next;
	return true;
}

/**
 * wake_q_add() - queue a wakeup for 'later' waking.
 * @head: the wake_q_head to add @task to
 * @task: the task to queue for 'later' wakeup
 *
 * Queue a task for later wakeup, most likely by the wake_up_q() call in the
 * same context, _HOWEVER_ this is not guaranteed, the wakeup can come
 * instantly.
 *
 * This function must be used as-if it were wake_up_process(); IOW the task
 * must be ready to be woken at this location.
 */
void wake_q_add(struct wake_q_head *head, struct task_struct *task)
{
	if (__wake_q_add(head, task))
		get_task_struct(task);
}

/**
 * wake_q_add_safe() - safely queue a wakeup for 'later' waking.
 * @head: the wake_q_head to add @task to
 * @task: the task to queue for 'later' wakeup
 *
 * Queue a task for later wakeup, most likely by the wake_up_q() call in the
 * same context, _HOWEVER_ this is not guaranteed, the wakeup can come
 * instantly.
 *
 * This function must be used as-if it were wake_up_process(); IOW the task
 * must be ready to be woken at this location.
 *
 * This function is essentially a task-safe equivalent to wake_q_add(). Callers
 * that already hold reference to @task can call the 'safe' version and trust
 * wake_q to do the right thing depending whether or not the @task is already
 * queued for wakeup.
 */
void wake_q_add_safe(struct wake_q_head *head, struct task_struct *task)
{
	if (!__wake_q_add(head, task))
		put_task_struct(task);
}

void wake_up_q(struct wake_q_head *head)
{
	struct wake_q_node *node = head->first;

	while (node != WAKE_Q_TAIL) {
		struct task_struct *task;

		task = container_of(node, struct task_struct, wake_q);
		BUG_ON(!task);
		/* Task can safely be re-inserted now */
		node = node->next;
		task->wake_q.next = NULL;

		/*
		 * wake_up_process() executes a full barrier, which pairs with
		 * the queueing in wake_q_add() so as not to miss wakeups.
		 */
		wake_up_process(task);
		put_task_struct(task);
	}
}

static inline void smp_sched_reschedule(int cpu)
{
	if (likely(cpu_online(cpu)))
		smp_send_reschedule(cpu);
}

/*
 * resched_task - mark a task 'to be rescheduled now'.
 *
 * On UP this means the setting of the need_resched flag, on SMP it
 * might also involve a cross-CPU call to trigger the scheduler on
 * the target CPU.
 */
#ifdef CONFIG_PREEMPT_DYNAMIC
static DEFINE_STATIC_KEY_FALSE(sk_dynamic_preempt_lazy);
static __always_inline bool dynamic_preempt_lazy(void)
{
	return static_branch_unlikely(&sk_dynamic_preempt_lazy);
}
#else
static __always_inline bool dynamic_preempt_lazy(void)
{
	return IS_ENABLED(CONFIG_PREEMPT_LAZY);
}
#endif

static void resched_task(struct task_struct *p)
{
	int cpu;
#ifdef CONFIG_LOCKDEP
	/* Kernel threads call this when creating workqueues while still
	 * inactive from __kthread_bind_mask, holding only the pi_lock */
	if (!(p->flags & PF_KTHREAD)) {
		struct rq *rq = task_rq(p);

		lockdep_assert_held(rq->lock);
	}
#endif
	if (test_tsk_need_resched(p))
		return;

	cpu = task_cpu(p);
	if (cpu == smp_processor_id()) {
		set_tsk_need_resched(p);
		set_preempt_need_resched();
		return;
	}

	if (set_nr_and_not_polling(p))
		smp_sched_reschedule(cpu);
	else
		trace_sched_wake_idle_without_ipi(cpu);
}

/*
 * A task that is not running or queued will not have a node set.
 * A task that is queued but not running will have a node set.
 * A task that is currently running will have ->on_cpu set but no node set.
 */
static inline bool task_queued(struct task_struct *p)
{
	return !skiplist_node_empty(&p->node);
}

static void enqueue_task(struct rq *rq, struct task_struct *p, int flags);
static inline void hrexpiry_task_waiting(struct rq *rq);
static inline void resched_if_idle(struct rq *rq);

static inline bool deadline_before(u64 deadline, u64 time)
{
	return (deadline < time);
}

/*
 * Deadline is "now" in niffies + (offset by priority). Setting the deadline
 * is the key to everything. It distributes cpu fairly amongst tasks of the
 * same nice value, it proportions cpu according to nice level, it means the
 * task that last woke up the longest ago has the earliest deadline, thus
 * ensuring that interactive tasks get low latency on wake up. The CPU
 * proportion works out to the square of the virtual deadline difference, so
 * this equation will give nice 19 3% CPU compared to nice 0.
 */
static inline u64 prio_deadline_diff(int user_prio)
{
	return (prio_ratios[user_prio] * rr_interval * (MS_TO_NS(1) / 128));
}

static inline u64 task_deadline_diff(struct task_struct *p)
{
	return prio_deadline_diff(TASK_USER_PRIO(p));
}

static inline u64 static_deadline_diff(int static_prio)
{
	return prio_deadline_diff(USER_PRIO(static_prio));
}

static inline int longest_deadline_diff(void)
{
	return prio_deadline_diff(39);
}

static inline int ms_longest_deadline_diff(void)
{
	return NS_TO_MS(longest_deadline_diff());
}

#ifdef CONFIG_MUQSS_IOTIME
/*
 * Scale an I/O time penalty by nice level, exactly as prio_deadline_diff()
 * scales rr_interval. A deadline is virtual time, already stretched by
 * prio_ratios[] before it means anything; adding raw nanoseconds of device
 * time to it mixes two different currencies. Passing the penalty through the
 * same ratio makes it commensurate with the deadline it is added to, so a
 * given amount of I/O costs a task the same share of its own allotment
 * whatever its nice level, and a niced down task is pushed back further in
 * absolute terms than a niced up one for the same device time.
 *
 * The multiply is 64 bit, as it is in prio_deadline_diff(). Wrapping it would
 * need a penalty over U64_MAX / prio_ratios[39], which is some forty days of
 * device occupancy charged to one task between two scheduling events, so it
 * is not a case worth writing code for.
 */
static inline u64 prio_penalty_diff(int user_prio, u64 penalty)
{
	return penalty * prio_ratios[user_prio] / 128;
}

/*
 * Idleprio tasks are charged at the highest nice level whatever nice value
 * they happen to carry. SCHED_IDLEPRIO is a class beneath the whole nice
 * range rather than a position within it, and a task there has said it should
 * run only when nothing else wants the CPU. Scaling by its own nice would let
 * an idleprio task sitting at nice -20 be charged the lightest rate of all
 * for keeping the disk busy, which is backwards. Their deadlines already sort
 * below everything else in enqueue_task(); this keeps what they are charged
 * for I/O consistent with that.
 */
static inline u64 task_penalty_diff(struct task_struct *p, u64 penalty)
{
	if (idleprio_task(p))
		return prio_penalty_diff(39, penalty);

	return prio_penalty_diff(TASK_USER_PRIO(p), penalty);
}
#endif

#ifdef CONFIG_MUQSS_IOTIME
/*
 * Take the block device time accumulated on this task's behalf since it was
 * last charged, and convert it to an amount of virtual deadline to push the
 * task back by. The debt is consumed as it is read, so each nanosecond of
 * device time demotes the task exactly once no matter which caller gets to it
 * first. The charge is added to the deadline, so it is a demotion, not a
 * boost: a task that keeps a device busy for everybody else stops getting
 * full CPU priority for free.
 *
 * Charged one for one, a nanosecond of deadline for each nanosecond of device
 * time consumed. That rate says device time and CPU time cost a task the
 * same, which is the premise of the feature rather than a setting within it,
 * so there is nothing to weight one against the other with.
 *
 * The charge is then scaled by nice through task_penalty_diff(), the same way
 * rr_interval is, so that it is in the same virtual currency as the deadline
 * it is added to. One for one is therefore one for one in deadline terms
 * rather than in raw nanoseconds: at nice 0 the ratio is prio_ratios[20] /
 * 128, about 6.7, exactly as an ordinary nice 0 timeslice is worth 6.7
 * rr_intervals of deadline.
 *
 * There is no ceiling. A task that keeps a device busy can be demoted
 * arbitrarily far behind, past the deadline of the lowest nice level. See
 * MuQSS-iotime-design.md.
 *
 * This has to be consumed from both time_slice_expired() and enqueue_task().
 * Expiry alone misses the streaming reader, which blocks before exhausting its
 * slice and so never refreshes its deadline. Enqueue alone is not enough
 * either: time_slice_expired() assigns the deadline absolutely, resetting the
 * task to an uncharged baseline, and two of its callers (sched_yield() and
 * yield_to()) have no enqueue behind them to reapply the charge.
 */
static inline u64 consume_iotime_penalty(struct task_struct *p)
{
	u64 debt = atomic64_xchg(&p->io_debt_ns, 0);

	if (!debt)
		return 0;

	return task_penalty_diff(p, debt);
}

/*
 * The same for CPU time spent in another thread's context on this task's
 * behalf, which today means kworkers running work items it queued.
 *
 * Charged one for one, as device time is. A nanosecond of CPU time is a
 * nanosecond of CPU time wherever it was spent, and the whole premise
 * here is that the thread it was spent in should not decide whether it counts.
 * Work a task asks for in its own context is already charged at exactly that
 * rate: update_cpu_clock_switch() and update_cpu_clock_tick() deduct it from
 * ->time_slice with no regard for which mode it was spent in, so a task that
 * burns its whole quantum inside a syscall is demoted as surely as one that
 * spun in userspace. Charging deferred work at anything other than parity
 * would say that where the kernel chose to do the work changes what it cost,
 * which is the bug this exists to fix. Forcing IRQ threading, as -ck does,
 * only moves more work into that blind spot.
 *
 * It is still scaled by nice through task_penalty_diff(), like every other
 * addition to a deadline, so that it is in the same virtual currency as the
 * deadline it lands on.
 *
 * As with iotime there is no ceiling. The runaway this invites is a different
 * shape to the I/O case and worth naming, because here CPU consumption is
 * being punished with CPU demotion: a demoted task need not stop generating
 * the work, so it can be starved while kworkers keep charging it. It is
 * bounded in practice because the debt a task can accrue is bounded by the
 * work it queued, and a task demoted enough to stop running stops queueing
 * more.
 *
 * Kept as a separate counter from io_debt_ns rather than folded into it,
 * because the two are quantities of very different size: work item runtimes
 * are microseconds where device occupancy is milliseconds, and sharing an
 * accumulator would let one vanish into the rounding of the other. Separate
 * also keeps them separable in /proc/<pid>/iotime when the question is why a
 * task was demoted.
 */
static inline u64 consume_kerntime_penalty(struct task_struct *p)
{
	u64 debt = atomic64_xchg(&p->kern_debt_ns, 0);

	if (!debt)
		return 0;

	return task_penalty_diff(p, debt);
}
#else
static inline u64 consume_iotime_penalty(struct task_struct *p)
{
	return 0;
}

static inline u64 consume_kerntime_penalty(struct task_struct *p)
{
	return 0;
}
#endif

/*
 * Everything charged against a task's deadline that did not come out of its
 * own time_slice.
 */
static inline u64 consume_task_penalty(struct task_struct *p)
{
	return consume_iotime_penalty(p) + consume_kerntime_penalty(p);
}

static inline bool rq_local(struct rq *rq);

#ifndef SCHED_CAPACITY_SCALE
#define SCHED_CAPACITY_SCALE 1024
#endif

static inline int rq_load(struct rq *rq)
{
	return rq->nr_running;
}

/*
 * Update the load average for feeding into cpu frequency governors. Use a
 * rough estimate of a rolling average with ~ time constant of 32ms.
 * 80/128 ~ 0.63. * 80 / 32768 / 128 == * 5 / 262144
 * Make sure a call to update_clocks has been made before calling this to get
 * an updated rq->niffies.
 *
 * Light loads intentionally read high: enqueue_task() raises nr_running before
 * calling this, so the idle time leading up to a wakeup is counted as busy.
 * MuQSS spreads tasks across CPUs so readily that a CPU under light load would
 * otherwise rarely look busy enough for the governor to ramp it up.
 */
static void update_load_avg(struct rq *rq, unsigned int flags)
{
	long us_interval, load;

	us_interval = NS_TO_US(rq->niffies - rq->load_update);
	if (unlikely(us_interval <= 0))
		return;

	load = rq->load_avg - (rq->load_avg * us_interval * 5 / 262144);
	if (unlikely(load < 0))
		load = 0;
	load += rq_load(rq) * SCHED_CAPACITY_SCALE * us_interval * 5 / 262144;
	rq->load_avg = load;

	rq->load_update = rq->niffies;
	update_irq_load_avg(rq, 0);
	if (likely(rq_local(rq)))
		cpufreq_trigger(rq, flags);
}

#ifdef HAVE_SCHED_AVG_IRQ
/*
 * IRQ variant of update_load_avg below. delta is actually time in nanoseconds
 * here so we scale curload to how long it's been since the last update.
 */
static void update_irq_load_avg(struct rq *rq, long delta)
{
	long us_interval, load;

	us_interval = NS_TO_US(rq->niffies - rq->irq_load_update);
	if (unlikely(us_interval <= 0))
		return;

	load = rq->irq_load_avg - (rq->irq_load_avg * us_interval * 5 / 262144);
	if (unlikely(load < 0))
		load = 0;
	load += NS_TO_US(delta) * SCHED_CAPACITY_SCALE * 5 / 262144;
	rq->irq_load_avg = load;

	rq->irq_load_update = rq->niffies;
}
#endif

static inline void update_best_key(struct rq *rq)
{
	WRITE_ONCE(rq->sl->best_key, rq->node->next[0]->key);
}

/*
 * Removing from the runqueue. Enter with rq locked. Deleting a task
 * from the skip list is done via the stored node reference in the task struct
 * and does not require a full look up. Thus it occurs in O(k) time where k
 * is the "level" of the list the task was stored at - usually 0, max 3.
 */
static void dequeue_task(struct rq *rq, struct task_struct *p, int flags)
{
	/*
	 * Everything below is accounting for @p having been on @rq, so none of
	 * it may happen if it was not: a task whose node is unlinked is on no
	 * runqueue at all and skiplist_delete() has left the list untouched.
	 *
	 * nr_running in particular is unsigned, so a single spurious decrement
	 * wraps it to ~0 and the runqueue never looks empty again. That wedges
	 * sched_cpu_wait_empty(), whose only exit is nr_running <= 1, and a CPU
	 * offline then hangs forever with the dying CPU idle. psi_dequeue()
	 * would likewise clear state that is counted somewhere else. Leaving
	 * best_key alone is right for the same reason - the list did not
	 * change.
	 *
	 * skiplist_delete() has already warned; this only keeps a lost race in
	 * the caller from becoming permanent corruption of the runqueue.
	 */
	if (unlikely(!skiplist_delete(rq->sl, &p->node)))
		return;

	update_best_key(rq);
	update_clocks(rq);

	if (!(flags & DEQUEUE_SAVE)) {
		sched_info_dequeue(rq, p);
		/* Pass full flags: DEQUEUE_SLEEP vs migration clear all state. */
		psi_dequeue(p, flags);
	}
	rq->nr_running--;
	if (rt_task(p))
		rq->rt_nr_running--;
	update_load_avg(rq, flags);
}

#ifdef CONFIG_PREEMPT_RCU
static bool rcu_read_critical(struct task_struct *p)
{
	return p->rcu_read_unlock_special.b.blocked;
}
#else /* CONFIG_PREEMPT_RCU */
#define rcu_read_critical(p) (false)
#endif /* CONFIG_PREEMPT_RCU */

/*
 * To determine if it's safe for a task of SCHED_IDLEPRIO to actually run as
 * an idle task, we ensure none of the following conditions are met.
 */
static bool idleprio_suitable(struct task_struct *p)
{
	return (!(p->sched_contributes_to_load) && !(p->flags & (PF_EXITING)) &&
		!signal_pending(p) && !rcu_read_critical(p) && !freezing(p));
}

/*
 * To determine if a task of SCHED_ISO can run in pseudo-realtime, we check
 * that the iso_refractory flag is not set.
 */
static inline bool isoprio_suitable(struct rq *rq)
{
	return !rq->iso_refractory;
}

static inline void inc_nr_running(struct rq *rq)
{
	rq->nr_running++;
	if (trace_sched_update_nr_running_tp_enabled()) {
		call_trace_sched_update_nr_running(rq, 1);
	}
}

static inline void dec_nr_running(struct rq *rq)
{
	rq->nr_running--;
	if (trace_sched_update_nr_running_tp_enabled()) {
		call_trace_sched_update_nr_running(rq, -1);
	}
}

/*
 * A running task is off the skiplist, so its share of rt_nr_running is not
 * maintained by the enqueue/dequeue pair; __schedule() hands that slot over on
 * every switch instead. When a *running* task's priority crosses the rt
 * boundary neither happens, so fix the count up here.
 */
static inline void rt_running_reprio(struct rq *rq, int oldprio, int newprio)
{
	if (!rt_prio(newprio) == !rt_prio(oldprio))
		return;

	if (rt_prio(newprio))
		rq->rt_nr_running++;
	else
		rq->rt_nr_running--;
}

/*
 * Adding to the runqueue. Enter with rq locked.
 */
static void enqueue_task(struct rq *rq, struct task_struct *p, int flags)
{
	unsigned int randseed, cflags = 0;
	u64 sl_id, penalty;

	if (!rt_task(p)) {
		/* Check it hasn't gotten rt from PI */
		if ((idleprio_task(p) && idleprio_suitable(p)) ||
		   (iso_task(p) && isoprio_suitable(rq)))
			p->prio = p->normal_prio;
		else
			p->prio = NORMAL_PRIO;
	} else
		rq->rt_nr_running++;
	/*
	 * The sl_id key passed to the skiplist generates a sorted list.
	 * Realtime and sched iso tasks run FIFO so they only need be sorted
	 * according to priority. The skiplist will put tasks of the same
	 * key inserted later in FIFO order. Tasks of sched normal, batch
	 * and idleprio are sorted according to their deadlines. Idleprio
	 * tasks are offset by an impossibly large deadline value ensuring
	 * they get sorted into last positions, but still according to their
	 * own deadlines. This creates a "landscape" of skiplists running
	 * from priority 0 realtime in first place to the lowest priority
	 * idleprio tasks last. Skiplist insertion is an O(log n) process.
	 */
	/*
	 * Charge for device time and kernel work consumed since this task was
	 * last queued. Consumed unconditionally so debt cannot accumulate
	 * while a task is realtime, but only applied below, since realtime and
	 * iso tasks sort by priority rather than by deadline and so are never
	 * demoted.
	 */
	penalty = consume_task_penalty(p);

	if (p->prio <= ISO_PRIO) {
		sl_id = p->prio;
	} else {
		p->deadline += penalty;
		sl_id = p->deadline;
		if (idleprio_task(p)) {
			if (p->prio == IDLE_PRIO)
				sl_id |= 0xF000000000000000;
			else
				sl_id += longest_deadline_diff();
		}
	}
	/*
	 * Some architectures don't have better than microsecond resolution
	 * so mask out ~microseconds as the random seed for skiplist insertion.
	 */
	update_clocks(rq);
	if (!(flags & ENQUEUE_RESTORE)) {
		sched_info_enqueue(rq, p);
		/* Full flags so ENQUEUE_MIGRATED is visible to psi_enqueue(). */
		psi_enqueue(p, flags);
	}

	randseed = (rq->niffies >> 10) & 0xFFFFFFFF;
	skiplist_insert(rq->sl, &p->node, sl_id, randseed);
	update_best_key(rq);
	if (p->in_iowait)
		cflags |= SCHED_CPUFREQ_IOWAIT;
	inc_nr_running(rq);
	update_load_avg(rq, cflags);
	hrexpiry_task_waiting(rq);
}

/*
 * Returns the relative length of deadline all compared to the shortest
 * deadline which is that of nice -20.
 */
static inline int task_prio_ratio(struct task_struct *p)
{
	return prio_ratios[TASK_USER_PRIO(p)];
}

/*
 * task_timeslice - all tasks of all priorities get the exact same timeslice
 * length. CPU distribution is handled by giving different deadlines to
 * tasks of different priorities. Use 128 as the base value for fast shifts.
 */
static inline int task_timeslice(struct task_struct *p)
{
	return (rr_interval * task_prio_ratio(p) / 128);
}

#ifdef CONFIG_SMP
/* Entered with rq locked */
static inline void resched_if_idle(struct rq *rq)
{
	if (rq_idle(rq))
		resched_task(rq->curr);
}

static inline bool rq_local(struct rq *rq)
{
	return (rq->cpu == smp_processor_id());
}
#ifdef CONFIG_SMT_NICE
static const cpumask_t *thread_cpumask(int cpu);

/* Find the best real time priority running on any SMT siblings of cpu and if
 * none are running, the static priority of the best deadline task running.
 * The lookups to the other runqueues is done lockless as the occasional wrong
 * value would be harmless. */
static int best_smt_bias(struct rq *this_rq)
{
	int other_cpu, best_bias = 0;

	for_each_cpu(other_cpu, &this_rq->thread_mask) {
		struct rq *rq = cpu_rq(other_cpu);

		if (rq_idle(rq))
			continue;
		if (unlikely(!rq->online))
			continue;
		if (!rq->rq_mm)
			continue;
		if (likely(rq->rq_smt_bias > best_bias))
			best_bias = rq->rq_smt_bias;
	}
	return best_bias;
}

static int task_prio_bias(struct task_struct *p)
{
	if (rt_task(p))
		return 1 << 30;
	else if (task_running_iso(p))
		return 1 << 29;
	else if (task_running_idle(p))
		return 0;
	return MAX_PRIO - p->static_prio;
}

static DEFINE_STATIC_KEY_FALSE(smt_nice_enabled);

/* We've already decided p can run on CPU, now test if it shouldn't for SMT
 * nice reasons. */
static bool smt_should_schedule(struct task_struct *p, struct rq *this_rq)
{
	int best_bias, task_bias;

	if (!idleprio_suitable(p))
		return true;
	best_bias = best_smt_bias(this_rq);
	/* The smt siblings are all idle or running IDLEPRIO */
	if (best_bias < 1)
		return true;
	task_bias = task_prio_bias(p);
	if (task_bias < 1)
		return false;
	if (task_bias >= best_bias)
		return true;
	/* Dither 25% cpu of normal tasks regardless of nice difference */
	if (best_bias % 4 == 1)
		return true;
	/* Sorry, you lose */
	return false;
}

static inline bool smt_schedule(struct task_struct *p, struct rq *this_rq)
{
	if (!static_branch_unlikely(&smt_nice_enabled))
		return true;
	/* Kernel threads and RT tasks always run */
	if (unlikely(!p->mm) || rt_task(p))
		return true;
	return smt_should_schedule(p, this_rq);
}
#else /* CONFIG_SMT_NICE */
#define smt_schedule(p, this_rq) (true)
#endif /* CONFIG_SMT_NICE */

static inline void atomic_set_cpu(int cpu, cpumask_t *cpumask)
{
	set_bit(cpu, (volatile unsigned long *)cpumask);
}

/*
 * The cpu_idle_map stores a bitmap of all the CPUs currently idle to
 * allow easy lookup of whether any suitable idle CPUs are available.
 * It's cheaper to maintain a binary yes/no if there are any idle CPUs on the
 * idle_cpus variable than to do a full bitmask check when we are busy. The
 * bits are set atomically but read locklessly as occasional false positive /
 * negative is harmless.
 */
static inline void set_cpuidle_map(int cpu)
{
	/*
	 * Only an active CPU may advertise itself as a wakeup target.
	 * select_best_cpu() returns resched_best_idle()'s pick directly,
	 * and that pick comes straight out of this map without consulting
	 * is_cpu_allowed(), so a CPU on its way down (online but no longer
	 * active) would keep re-arming itself here every time it idled and
	 * collect fresh wakeups that sched_cpu_wait_empty() has to chase.
	 * set_rq_offline() clears the map; this keeps it clear.
	 */
	if (likely(cpu_active(cpu)))
		atomic_set_cpu(cpu, &cpu_idle_map);
}

static inline void atomic_clear_cpu(int cpu, cpumask_t *cpumask)
{
	clear_bit(cpu, (volatile unsigned long *)cpumask);
}

static inline void clear_cpuidle_map(int cpu)
{
	atomic_clear_cpu(cpu, &cpu_idle_map);
}

static bool suitable_idle_cpus(struct task_struct *p)
{
	return (cpumask_intersects(p->cpus_ptr, &cpu_idle_map));
}

/*
 * Resched current on rq. We don't know if rq is local to this CPU nor if it
 * is locked so we do not use an intermediate variable for the task to avoid
 * having it dereferenced.
 */
static void resched_curr(struct rq *rq)
{
	int cpu;

	if (test_tsk_need_resched(rq->curr))
		return;

	rq->preempt = rq->curr;
	cpu = rq->cpu;

	/* We're doing this without holding the rq lock if it's not task_rq */

	if (cpu == smp_processor_id()) {
		set_tsk_need_resched(rq->curr);
		set_preempt_need_resched();
		return;
	}

	if (set_nr_and_not_polling(rq->curr))
		smp_sched_reschedule(cpu);
	else
		trace_sched_wake_idle_without_ipi(cpu);
}

#define CPUIDLE_NO_SIBLING      (1)
#define CPUIDLE_DIFF_THREAD     (2)
#define CPUIDLE_DIFF_CORE_LLC   (4)
#define CPUIDLE_DIFF_CORE       (8)
#define CPUIDLE_CACHE_BUSY      (16)
#define CPUIDLE_DIFF_CPU        (32)
#define CPUIDLE_THREAD_BUSY     (64)
#define CPUIDLE_DIFF_NODE       (128)

/*
 * The best idle CPU is chosen according to the CPUIDLE ranking above where the
 * lowest value would give the most suitable CPU to schedule p onto next. The
 * order works out to be the following:
 *
 * Same thread, idle or busy cache, idle or busy threads
 * Other core, same cache, idle or busy cache, idle threads.
 * Same node, other CPU, idle cache, idle threads.
 * Same node, other CPU, busy cache, idle threads.
 * Other core, same cache, busy threads.
 * Same node, other CPU, busy threads.
 * Other node, other CPU, idle cache, idle threads.
 * Other node, other CPU, busy cache, idle threads.
 * Other node, other CPU, busy threads.
 *
 * CPUIDLE_NO_SIBLING is the least significant rank so it only separates cores
 * that are otherwise equal, preferring a core with an idle SMT sibling over one
 * with no siblings at all. On hybrid CPUs that indirectly prefers P cores over
 * E cores, since only the former have siblings. A core whose sibling is busy
 * still ranks below a core with no siblings as it only offers half a core.
 * This does not treat CPUs with a single offline sibling as idle for
 * simplicity.
 */
static int best_mask_cpu(int best_cpu, struct rq *rq, cpumask_t *tmpmask)
{
	int best_ranking = CPUIDLE_DIFF_NODE | CPUIDLE_THREAD_BUSY |
		CPUIDLE_DIFF_CPU | CPUIDLE_CACHE_BUSY | CPUIDLE_DIFF_CORE |
		CPUIDLE_DIFF_CORE_LLC | CPUIDLE_DIFF_THREAD | CPUIDLE_NO_SIBLING;
	u64 best_idle_niffy = 0;
	int cpu_tmp;

	if (cpumask_test_cpu(best_cpu, tmpmask))
		goto out;

	for_each_cpu(cpu_tmp, tmpmask) {
		int ranking, locality;
		struct rq *tmp_rq;
		u64 idle_niffy;

		ranking = 0;
		tmp_rq = cpu_rq(cpu_tmp);

		locality = rq->cpu_locality[cpu_tmp];
#ifdef CONFIG_NUMA
		if (locality > LOCALITY_SMP)
			ranking |= CPUIDLE_DIFF_NODE;
		else
#endif
			if (locality > LOCALITY_MC)
				ranking |= CPUIDLE_DIFF_CPU;
#ifdef CONFIG_SCHED_MC
			else if (locality == LOCALITY_MC_LLC)
				ranking |= CPUIDLE_DIFF_CORE_LLC;
			else if (locality == LOCALITY_MC)
				ranking |= CPUIDLE_DIFF_CORE;
		if (!(tmp_rq->cache_idle(tmp_rq)))
			ranking |= CPUIDLE_CACHE_BUSY;
#endif
#ifdef CONFIG_SCHED_SMT
		if (locality == LOCALITY_SMT)
			ranking |= CPUIDLE_DIFF_THREAD;
		if (!tmp_rq->has_smt_sibling)
			ranking |= CPUIDLE_NO_SIBLING;
		else if (!cpumask_subset(&tmp_rq->thread_mask, &cpu_idle_map))
			ranking |= CPUIDLE_THREAD_BUSY;
#endif
		/* Also look for the most recently idled CPU as it will likely
		 * be still at a higher CPU frequency */
		idle_niffy = READ_ONCE(tmp_rq->idle_niffy);
		if (ranking < best_ranking ||
		    (ranking == best_ranking && idle_niffy > best_idle_niffy)) {
			best_cpu = cpu_tmp;
			best_ranking = ranking;
			best_idle_niffy = idle_niffy;
		}
	}
out:
	return best_cpu;
}

bool cpus_share_cache(int this_cpu, int that_cpu)
{
	struct rq *this_rq = cpu_rq(this_cpu);

	return (this_rq->cpu_locality[that_cpu] < LOCALITY_SMP);
}

/* As per resched_curr but only will resched idle task */
static inline void resched_idle(struct rq *rq)
{
	if (test_tsk_need_resched(rq->idle))
		return;

	rq->preempt = rq->idle;

	if (rq_local(rq)) {
		set_tsk_need_resched(rq->idle);
		set_preempt_need_resched();
		return;
	}

	/*
	 * Atomically set NEED_RESCHED and only IPI if the idle task is not
	 * polling — same protocol as resched_curr / wake_up_idle_cpu.
	 */
	if (set_nr_and_not_polling(rq->idle))
		smp_sched_reschedule(rq->cpu);
	else
		trace_sched_wake_idle_without_ipi(rq->cpu);
}

DEFINE_PER_CPU(cpumask_t, idlemask);

static struct rq *resched_best_idle(struct task_struct *p, int cpu)
{
	cpumask_t *tmpmask = &(per_cpu(idlemask, cpu));
	struct rq *rq;
	int best_cpu;

	cpumask_and(tmpmask, p->cpus_ptr, &cpu_idle_map);
	best_cpu = best_mask_cpu(cpu, task_rq(p), tmpmask);
	rq = cpu_rq(best_cpu);
	if (!smt_schedule(p, rq))
		return NULL;
	rq->preempt = p;
	resched_idle(rq);
	return rq;
}

static inline void resched_suitable_idle(struct task_struct *p)
{
	if (suitable_idle_cpus(p))
		resched_best_idle(p, task_cpu(p));
}

static inline struct rq *rq_order(struct rq *rq, int cpu)
{
	return rq->rq_order[cpu];
}
#else /* CONFIG_SMP */
static inline void set_cpuidle_map(int cpu)
{
}

static inline void clear_cpuidle_map(int cpu)
{
}

static inline bool suitable_idle_cpus(struct task_struct *p)
{
	return uprq->curr == uprq->idle;
}

static inline void resched_suitable_idle(struct task_struct *p)
{
}

static inline void resched_curr(struct rq *rq)
{
	resched_task(rq->curr);
}

static inline void resched_if_idle(struct rq *rq)
{
}

static inline bool rq_local(struct rq *rq)
{
	return true;
}

static inline struct rq *rq_order(struct rq *rq, int cpu)
{
	return rq;
}

static inline bool smt_schedule(struct task_struct *p, struct rq *rq)
{
	return true;
}

/* One CPU shares its cache with itself. */
bool cpus_share_cache(int this_cpu, int that_cpu)
{
	return true;
}
#endif /* CONFIG_SMP */

static inline int normal_prio(struct task_struct *p)
{
	if (has_rt_policy(p))
		return MAX_RT_PRIO - 1 - p->rt_priority;
	if (idleprio_task(p))
		return IDLE_PRIO;
	if (iso_task(p))
		return ISO_PRIO;
	return NORMAL_PRIO;
}

/*
 * Calculate the current priority, i.e. the priority
 * taken into account by the scheduler. This value might
 * be boosted by RT tasks as it will be RT if the task got
 * RT-boosted. If not then it returns p->normal_prio.
 */
static int effective_prio(struct task_struct *p)
{
	p->normal_prio = normal_prio(p);
	/*
	 * If we are RT tasks or we were boosted to RT priority,
	 * keep the priority unchanged. Otherwise, update priority
	 * to the normal priority:
	 */
	if (!rt_prio(p->prio))
		return p->normal_prio;
	return p->prio;
}

/*
 * activate_task - move a task to the runqueue. Enter with rq locked.
 */
static void activate_task(struct rq *rq, struct task_struct *p, int flags)
{
	resched_if_idle(rq);

	/* Sleep profiling (SLEEP_PROFILING) was removed upstream. */

	p->prio = effective_prio(p);
	enqueue_task(rq, p, flags);
	p->on_rq = TASK_ON_RQ_QUEUED;
}

/*
 * deactivate_task - If it's running, it's not on the runqueue and we can just
 * decrement the nr_running. Enter with rq locked.
 */
static inline void deactivate_task(struct task_struct *p, struct rq *rq)
{
	p->on_rq = 0;
	sched_info_dequeue(rq, p);
	/* deactivate_task is always DEQUEUE_SLEEP in muqss */
	psi_dequeue(p, DEQUEUE_SLEEP);
}

/*
 * PSI counts the state a task is in per CPU, indexed by task_cpu(), so
 * whenever task_cpu() changes for a task that still carries state, that state
 * has to be moved with it. That is TSK_RUNNING for a task being taken to
 * another runqueue, and TSK_IOWAIT for one that is still asleep. Whoever
 * clears them next does so against task_cpu(p), and if that is no longer the
 * CPU they were counted on the per-CPU counter underflows.
 *
 * TSK_ONCPU is deliberately not moved. It belongs to psi_sched_switch(), and
 * a task whose CPU is being changed here is by definition not on one.
 */
#ifdef CONFIG_PSI
static inline unsigned int psi_migrate_begin(struct task_struct *p)
{
	unsigned int migrate = p->psi_flags & ~TSK_ONCPU;

	if (migrate) {
		lockdep_assert_held(task_rq(p)->lock);
		psi_task_change(p, migrate, 0);
	}
	return migrate;
}

static inline void psi_migrate_end(struct task_struct *p, unsigned int migrate)
{
	if (migrate) {
		lockdep_assert_held(task_rq(p)->lock);
		psi_task_change(p, 0, migrate);
	}
}
#else /* !CONFIG_PSI */
static inline unsigned int psi_migrate_begin(struct task_struct *p)
{
	return 0;
}

static inline void psi_migrate_end(struct task_struct *p, unsigned int migrate)
{
}
#endif /* CONFIG_PSI */

#ifdef CONFIG_SMP
void set_task_cpu(struct task_struct *p, unsigned int new_cpu)
{
	unsigned int migrate;
	struct rq *rq;

	if (task_cpu(p) == new_cpu)
		return;

	/* Do NOT call set_task_cpu on a currently queued task as we will not
	 * be reliably holding the rq lock after changing CPU. */
	BUG_ON(task_queued(p));
	rq = task_rq(p);

#ifdef CONFIG_LOCKDEP
	/*
	 * The caller should hold either p->pi_lock or rq->lock, when changing
	 * a task's CPU. ->pi_lock for waking tasks, rq->lock for runnable tasks.
	 *
	 * Furthermore, all task_rq users should acquire both locks, see
	 * task_rq_lock().
	 */
	WARN_ON_ONCE(debug_locks && !(lockdep_is_held(&p->pi_lock) ||
				      lockdep_is_held(rq->lock)));
#endif

	trace_sched_migrate_task(p, new_cpu);
	rseq_sched_set_ids_changed(p);
	perf_event_task_migrate(p);

	/*
	 * After ->cpu is set up to a new value, task_rq_lock(p, ...) can be
	 * successfully executed on another CPU. We must ensure that updates of
	 * per-task data have been completed by this moment.
	 */
	smp_wmb();

	p->wake_cpu = new_cpu;

	if (task_running(rq, p)) {
		/*
		 * We should only be calling this on a running task if we're
		 * holding rq lock.
		 */
		lockdep_assert_held(rq->lock);

		/*
		 * We can't change the task_thread_info CPU on a running task
		 * as p will still be protected by the rq lock of the CPU it
		 * is still running on so we only set the wake_cpu for it to be
		 * lazily updated once off the CPU.
		 */
		return;
	}

	migrate = psi_migrate_begin(p);
	WRITE_ONCE(task_thread_info(p)->cpu, new_cpu);
	psi_migrate_end(p, migrate);
	/* We're no longer protecting p after this point since we're holding
	 * the wrong runqueue lock. */
}
#endif /* CONFIG_SMP */

/*
 * Move a task off the runqueue and take it to a cpu for it will
 * become the running task.
 */
static inline void take_task(struct rq *rq, int cpu, struct task_struct *p)
{
	struct rq *p_rq = task_rq(p);

	dequeue_task(p_rq, p, DEQUEUE_SAVE);
	if (p_rq != rq) {
		sched_info_dequeue(p_rq, p);
		sched_info_enqueue(rq, p);
	}
	/*
	 * DEQUEUE_SAVE left TSK_RUNNING in place, and set_task_cpu() moves it
	 * to @cpu along with the task.
	 */
	set_task_cpu(p, cpu);
}

/*
 * Returns a descheduling task to the runqueue unless it is being
 * deactivated.
 */
static inline void return_task(struct task_struct *p, struct rq *rq,
			       int cpu, bool deactivate)
{
	if (deactivate)
		deactivate_task(p, rq);
	else {
#ifdef CONFIG_SMP
		/*
		 * set_task_cpu was called on the running task that doesn't
		 * want to deactivate so it has to be enqueued to a different
		 * CPU and we need its lock. Tag it to be moved with as the
		 * lock is dropped in finish_lock_switch.
		 */
		if (unlikely(p->wake_cpu != cpu))
			WRITE_ONCE(p->on_rq, TASK_ON_RQ_MIGRATING);
		else
#endif
			enqueue_task(rq, p, ENQUEUE_RESTORE);
	}
}

/* Enter with rq lock held. We know p is on the local cpu */
static inline void __set_tsk_resched(struct task_struct *p)
{
	set_tsk_need_resched(p);
	set_preempt_need_resched();
}

/**
 * task_curr - is this task currently executing on a CPU?
 * @p: the task in question.
 *
 * Return: 1 if the task is currently executing. 0 otherwise.
 */
inline int task_curr(const struct task_struct *p)
{
	return cpu_curr(task_cpu(p)) == p;
}

static __always_inline
int __task_state_match(struct task_struct *p, unsigned int state)
{
	if (READ_ONCE(p->__state) & state)
		return 1;

	if (READ_ONCE(p->saved_state) & state)
		return -1;

	return 0;
}

static __always_inline
int task_state_match(struct task_struct *p, unsigned int state)
{
	int match;

	/*
	 * Serialize against current_save_and_set_rtlock_wait_state(),
	 * current_restore_rtlock_saved_state(), and __refrigerator().
	 */
	raw_spin_lock_irq(&p->pi_lock);
	match = __task_state_match(p, state);
	raw_spin_unlock_irq(&p->pi_lock);

	return match;
}

/*
 * wait_task_inactive - wait for a thread to unschedule.
 *
 * Wait for the thread to block in any of the states set in @match_state.
 * If it changes, i.e. @p might have woken up, then return zero.  When we
 * succeed in waiting for @p to be off its CPU, we return a positive number
 * (its total switch count).  If a second call a short while later returns
 * the same number, the caller can be sure that @p has remained unscheduled
 * the whole time.
 *
 * The caller must ensure that the task *will* unschedule sometime soon,
 * else this function might spin for a *long* time. This function can't
 * be called with interrupts off, or it may introduce deadlock with
 * smp_call_function() if an IPI is sent by the same process we are
 * waiting to become inactive.
 */
unsigned long wait_task_inactive(struct task_struct *p, unsigned int match_state)
{
	int running, queued, match;
	struct rq_flags rf;
	unsigned long ncsw;
	struct rq *rq;

	for (;;) {
		rq = task_rq(p);

		/*
		 * If the task is actively running on another CPU
		 * still, just relax and busy-wait without holding
		 * any locks.
		 *
		 * NOTE! Since we don't hold any locks, it's not
		 * even sure that "rq" stays as the right runqueue!
		 * But we don't care, since this will return false
		 * if the runqueue has changed and p is actually now
		 * running somewhere else!
		 */
		while (task_running(rq, p)) {
			if (!task_state_match(p, match_state))
				return 0;
			cpu_relax();
		}

		/*
		 * Ok, time to look more closely! We need the rq
		 * lock now, to be *sure*. If we're wrong, we'll
		 * just go back and repeat.
		 */
		rq = task_rq_lock(p, &rf);
		trace_sched_wait_task(p);
		running = task_running(rq, p);
		queued = task_on_rq_queued(p);
		ncsw = 0;
		if ((match = __task_state_match(p, match_state))) {
			/*
			 * When matching on p->saved_state, consider this task
			 * still queued so it will wait.
			 */
			if (match < 0)
				queued = 1;
			ncsw = p->nvcsw | LONG_MIN; /* sets MSB */
		}
		task_rq_unlock(rq, p, &rf);

		/*
		 * If it changed from the expected state, bail out now.
		 */
		if (unlikely(!ncsw))
			break;

		/*
		 * Was it really running after all now that we
		 * checked with the proper locks actually held?
		 *
		 * Oops. Go back and try again..
		 */
		if (unlikely(running)) {
			cpu_relax();
			continue;
		}

		/*
		 * It's not enough that it's not actively running,
		 * it must be off the runqueue _entirely_, and not
		 * preempted!
		 *
		 * So if it was still runnable (but just not actively
		 * running right now), it's preempted, and we should
		 * yield - it could be a while.
		 */
		if (unlikely(queued)) {
			ktime_t to = NSEC_PER_SEC / HZ;

			set_current_state(TASK_UNINTERRUPTIBLE);
			schedule_hrtimeout(&to, HRTIMER_MODE_REL);
			continue;
		}

		/*
		 * Ahh, all good. It wasn't running, and it wasn't
		 * runnable, which means that it will never become
		 * running in the future either. We're all done!
		 */
		break;
	}

	return ncsw;
}

/***
 * kick_process - kick a running thread to enter/exit the kernel
 * @p: the to-be-kicked thread
 *
 * Cause a process which is running on another CPU to enter
 * kernel-mode, without any delay. (to get signals handled.)
 *
 * NOTE: this function doesn't have to take the runqueue lock,
 * because all it wants to ensure is that the remote task enters
 * the kernel. If the IPI races and the task has been migrated
 * to another CPU then no harm is done and the purpose has been
 * achieved as well.
 */
#ifdef CONFIG_SMP
void kick_process(struct task_struct *p)
{
	int cpu;

	preempt_disable();
	cpu = task_cpu(p);
	if ((cpu != smp_processor_id()) && task_curr(p))
		smp_sched_reschedule(cpu);
	preempt_enable();
}
#else /* !CONFIG_SMP */
/* @p can only be running on the CPU we are already running on. */
void kick_process(struct task_struct *p)
{
}
#endif /* CONFIG_SMP */
EXPORT_SYMBOL_GPL(kick_process);

/*
 * RT tasks preempt purely on priority. SCHED_NORMAL tasks preempt on the
 * basis of earlier deadlines. SCHED_IDLEPRIO don't preempt anything else or
 * between themselves, they cooperatively multitask. An idle rq scores as
 * prio PRIO_LIMIT so it is always preempted.
 */
static inline bool
can_preempt(struct task_struct *p, int prio, u64 deadline)
{
	/* Better static priority RT task or better policy preemption */
	if (p->prio < prio)
		return true;
	if (p->prio > prio)
		return false;
	if (p->policy == SCHED_BATCH)
		return false;
	/* SCHED_NORMAL and ISO will preempt based on deadline */
	if (!deadline_before(p->deadline, deadline))
		return false;
	return true;
}

#ifdef CONFIG_SMP

/*
 * Per-CPU kthreads are allowed to run on !active && online CPUs, see
 * __set_cpus_allowed_ptr().
 */
static inline bool is_cpu_allowed(struct task_struct *p, int cpu)
{
	if (!cpumask_test_cpu(cpu, p->cpus_ptr))
		return false;

	/* migrate_disable() must be allowed to finish on an online CPU. */
	if (is_migration_disabled(p))
		return cpu_online(cpu);

	if (!(p->flags & PF_KTHREAD))
		return cpu_active(cpu);

	/* KTHREAD_IS_PER_CPU is always allowed. */
	if (kthread_is_per_cpu(p))
		return cpu_online(cpu);

	/* Regular kernel threads don't get to stay during offline. */
	if (cpu_dying(cpu))
		return false;

	/* But are allowed during online. */
	return cpu_online(cpu);
}

/*
 * Check to see if p can run on cpu, and if not, whether there are any online
 * CPUs it can run on instead. This only happens with the hotplug threads that
 * bring up the CPUs.
 */
static inline bool sched_other_cpu(struct task_struct *p, int cpu)
{
	if (unlikely(is_migration_disabled(p) && task_cpu(p) != cpu))
		return true;
	/*
	 * Defer to the single placement predicate: userspace is refused a
	 * deactivated CPU, a regular kthread is refused a dying one, while
	 * per-CPU kthreads and a migrate_disable() pin on this CPU still
	 * may run there.
	 */
	if (likely(cpumask_test_cpu(cpu, p->cpus_ptr)))
		return !is_cpu_allowed(p, cpu);
	if (p->nr_cpus_allowed == 1) {
		cpumask_t valid_mask;

		/*
		 * Nowhere left to send it, so it may as well run here. The mask
		 * has to be the same one valid_task_cpu() uses to pick the
		 * destination, or the two disagree and the task is placed on a
		 * CPU that then refuses to run it.
		 *
		 * That is what a regular kthread affine to a single dying CPU
		 * hits: the CPU is still online, so intersecting with
		 * cpu_online_mask alone leaves it non-empty and this escape
		 * hatch never fires, while is_cpu_allowed() has already refused
		 * the dying CPU itself. It ends up runnable with no CPU willing
		 * to pick it. bind_zero() would free it by overriding the
		 * affinity, but that only runs from sched_cpu_wait_empty(),
		 * several hotplug states later - and anything the CPU going
		 * down waits for in between, such as blk_mq_hctx_notify_offline()
		 * waiting on a threaded completion interrupt, deadlocks against
		 * it.
		 */
		cpumask_and(&valid_mask, p->cpus_ptr, cpu_online_mask);
		if (!kthread_is_per_cpu(p))
			cpumask_andnot(&valid_mask, &valid_mask, cpu_dying_mask);
		if (unlikely(cpumask_empty(&valid_mask)))
			return false;
	}
	return true;
}

static inline bool needs_other_cpu(struct task_struct *p, int cpu)
{
	if (unlikely(is_migration_disabled(p)))
		return task_cpu(p) != cpu;
	return !is_cpu_allowed(p, cpu);
}

/*
 * Is queued task p about to be picked up by an idle CPU? A wakeup that finds an
 * idle CPU queues the task there and sets NEED_RESCHED on the idle task, and
 * the flag is cleared again once that CPU has been through __schedule(). Should
 * it decline to run p, p is therefore available to everyone else from then on.
 */
static inline bool idle_cpu_pending(struct task_struct *p, struct rq *this_rq)
{
	struct rq *rq = task_rq(p);

	if (rq == this_rq || !rq_idle(rq) || !test_tsk_need_resched(rq->idle))
		return false;
	/* We were asked to run p as no idle CPU was suitable */
	if (p == this_rq->preempting)
		return false;
	return cpu_active(cpu_of(rq)) && smt_schedule(p, rq);
}

/*
 * Pin p->cpus_ptr to this CPU so EDT / select_best_cpu cannot steal a
 * preempted migrate_disable() task. Called under rq->lock on prev.
 */
static void migrate_disable_switch(struct rq *rq, struct task_struct *p)
{
	if (likely(!p->migration_disabled))
		return;
	if (p->cpus_ptr != &p->cpus_mask)
		return;
	p->cpus_ptr = cpumask_of(cpu_of(rq));
}

#define cpu_online_map		(*(cpumask_t *)cpu_online_mask)

static void try_preempt(struct task_struct *p, struct rq *this_rq)
{
	int i, this_entries = rq_load(this_rq);
	cpumask_t tmp;

	/*
	 * An idle CPU first: waking one costs less than bouncing a task
	 * that is already running, and it is what keeps work spread out.
	 * Only if none is available do we consider preemption, and the
	 * loop below starts at cpu_order[0] - this_rq - so @p still gets
	 * to preempt its own dest before any remote runqueue.
	 */
	if (suitable_idle_cpus(p) && resched_best_idle(p, task_cpu(p)))
		return;

	/* IDLEPRIO tasks never preempt anything but idle */
	if (p->policy == SCHED_IDLEPRIO)
		return;

	cpumask_and(&tmp, &cpu_online_map, p->cpus_ptr);

	for (i = 0; i < num_online_cpus(); i++) {
		struct rq *rq = this_rq->cpu_order[i];

		if (!cpumask_test_cpu(rq->cpu, &tmp))
			continue;

		if (!sched_interactive && rq != this_rq && rq_load(rq) <= this_entries)
			continue;
		if (smt_schedule(p, rq) && can_preempt(p, rq->rq_prio, rq->rq_deadline)) {
			/* We set rq->preempting lockless, it's a hint only */
			rq->preempting = p;
			resched_curr(rq);
			return;
		}
	}
}

static int __set_cpus_allowed_ptr(struct task_struct *p,
				  const struct cpumask *new_mask,
				 u32 flags);
#else /* CONFIG_SMP */
static inline bool needs_other_cpu(struct task_struct *p, int cpu)
{
	return false;
}

static void try_preempt(struct task_struct *p, struct rq *this_rq)
{
	if (p->policy == SCHED_IDLEPRIO)
		return;
	if (can_preempt(p, uprq->rq_prio, uprq->rq_deadline))
		resched_curr(uprq);
}

static inline int __set_cpus_allowed_ptr(struct task_struct *p,
					 const struct cpumask *new_mask,
					 u32 __always_unused flags)
{
	return set_cpus_allowed_ptr(p, new_mask);
}
#endif /* CONFIG_SMP */

static void
ttwu_stat(struct task_struct *p, int cpu, int wake_flags)
{
	struct rq *rq;

	if (!schedstat_enabled())
		return;

	rq = this_rq();

#ifdef CONFIG_SMP
	if (cpu == rq->cpu) {
		__schedstat_inc(rq->ttwu_local);
	} else {
		struct sched_domain *sd;

		rcu_read_lock();
		for_each_domain(rq->cpu, sd) {
			if (cpumask_test_cpu(cpu, sched_domain_span(sd))) {
				__schedstat_inc(sd->ttwu_wake_remote);
				break;
			}
		}
		rcu_read_unlock();
	}

#endif /* CONFIG_SMP */

	__schedstat_inc(rq->ttwu_count);
}

/*
 * Mark the task runnable and perform wakeup-preemption.
 */
static void ttwu_do_wakeup(struct rq *rq, struct task_struct *p, int wake_flags)
{
	/*
	 * WF_SYNC means the waker will leave the CPU shortly. Prefer an
	 * idle CPU and do not preempt the waker itself — it will pick the
	 * wakee up on the next schedule(). A remote dest still needs
	 * kicking, or the wakee sits until dest's next tick (or forever
	 * on a nohz_full hog).
	 */
	if ((wake_flags & WF_SYNC) && rq == this_rq())
		resched_suitable_idle(p);
	else
		try_preempt(p, rq);
	WRITE_ONCE(p->__state, TASK_RUNNING);
	trace_sched_wakeup(p);
}

static void
ttwu_do_activate(struct rq *rq, struct task_struct *p, int wake_flags)
{
	int en_flags = ENQUEUE_WAKEUP;

	lockdep_assert_held(rq->lock);

	if (p->sched_contributes_to_load)
		rq->nr_uninterruptible--;

#ifdef CONFIG_SMP
	if (wake_flags & WF_MIGRATED)
		en_flags |= ENQUEUE_MIGRATED;
	else
#endif
	if (p->in_iowait) {
		delayacct_blkio_end(p);
		atomic_dec(&task_rq(p)->nr_iowait);
	}

	activate_task(rq, p, en_flags);
	ttwu_do_wakeup(rq, p, wake_flags);
}

/*
 * Consider @p being inside a wait loop:
 *
 *   for (;;) {
 *      set_current_state(TASK_UNINTERRUPTIBLE);
 *
 *      if (CONDITION)
 *         break;
 *
 *      schedule();
 *   }
 *   __set_current_state(TASK_RUNNING);
 *
 * between set_current_state() and schedule(). In this case @p is still
 * runnable, so all that needs doing is change p->__state back to TASK_RUNNING in
 * an atomic manner.
 *
 * By taking task_rq(p)->lock we serialize against schedule(), if @p->on_rq
 * then schedule() must still happen and p->__state can be changed to
 * TASK_RUNNING. Otherwise we lost the race, schedule() has happened, and we
 * need to do a full wakeup with enqueue.
 *
 * Returns: %true when the wakeup is done,
 *          %false otherwise.
 */
static int ttwu_runnable(struct task_struct *p, int wake_flags)
{
	struct rq *rq;
	int ret = 0;

	rq = __task_rq_lock(p, NULL);
	if (likely(task_on_rq_queued(p))) {
		ttwu_do_wakeup(rq, p, wake_flags);
		ret = 1;
	}
	__task_rq_unlock(rq, p, NULL);

	return ret;
}

#ifdef CONFIG_SMP
void sched_ttwu_pending(void *arg)
{
	struct llist_node *llist = arg;
	struct rq *rq = this_rq();
	struct task_struct *p, *t;
	struct rq_flags rf;

	if (!llist)
		return;

	/*
	 * rq::ttwu_pending racy indication of out-standing wakeups.
	 * Races such that false-negatives are possible, since they
	 * are shorter lived that false-positives would be.
	 */
	WRITE_ONCE(rq->ttwu_pending, 0);

	rq_lock_irqsave(rq, &rf);

	llist_for_each_entry_safe(p, t, llist, wake_entry.llist) {
		if (WARN_ON_ONCE(p->on_cpu))
			smp_cond_load_acquire(&p->on_cpu, !VAL);

		if (WARN_ON_ONCE(task_cpu(p) != cpu_of(rq)))
			set_task_cpu(p, cpu_of(rq));

		ttwu_do_activate(rq, p, p->sched_remote_wakeup ? WF_MIGRATED : 0);
	}

	rq_unlock_irqrestore(rq, &rf);
}

/*
 * Called from smp.c: report whether the caller still needs to send the IPI,
 * having woken a polling idle task in passing.
 */
bool call_function_single_prep_ipi(int cpu)
{
	if (set_nr_if_polling(cpu_rq(cpu)->idle)) {
		trace_sched_wake_idle_without_ipi(cpu);
		return false;
	}

	return true;
}

/*
 * Queue a task on the target CPUs wake_list and wake the CPU via IPI if
 * necessary. The wakee CPU on receipt of the IPI will queue the task
 * via sched_ttwu_wakeup() for activation so the wakee incurs the cost
 * of the wakeup instead of the waker.
 */
static void __ttwu_queue_wakelist(struct task_struct *p, int cpu, int wake_flags)
{
	struct rq *rq = cpu_rq(cpu);

	/*
	 * Carry WF_MIGRATED across to the CPU that will do the enqueue. Losing
	 * it there makes ttwu_do_activate() treat an already migrated wakeup
	 * as a local one, decrementing rq->nr_iowait a second time and telling
	 * PSI to clear an iowait that psi_ttwu_dequeue() has already dropped.
	 */
	p->sched_remote_wakeup = !!(wake_flags & WF_MIGRATED);

	WRITE_ONCE(rq->ttwu_pending, 1);
	__smp_call_single_queue(cpu, &p->wake_entry.llist);
}

void wake_up_if_idle(int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;

	rcu_read_lock();

	if (!is_idle_task(rcu_dereference(rq->curr)))
		goto out;

	/*
	 * Match mainline: always go through resched_curr so TIF_NEED_RESCHED
	 * is set before any IPI.  Sending a reschedule IPI alone does nothing
	 * useful — scheduler_ipi() only folds an already-set need_resched.
	 */
	rq_lock_irqsave(rq, &rf);
	if (is_idle_task(rq->curr))
		resched_curr(rq);
	rq_unlock_irqrestore(rq, &rf);

out:
	rcu_read_unlock();
}

static inline bool ttwu_queue_cond(int cpu, int wake_flags)
{
	/*
	 * Do not complicate things with the async wake_list while the CPU is
	 * in hotplug state.
	 */
	if (!cpu_active(cpu))
		return false;

	/*
	 * If the CPU does not share cache, then queue the task on the
	 * remote rqs wakelist to avoid accessing remote data.
	 */
	if (!cpus_share_cache(smp_processor_id(), cpu))
		return true;

	/*
	 * If the task is descheduling and the only running task on the
	 * CPU then use the wakelist to offload the task activation to
	 * the soon-to-be-idle CPU as the current CPU is likely busy.
	 * nr_running is checked to avoid unnecessary task stacking.
	 */
	if ((wake_flags & WF_ON_CPU) && cpu_rq(cpu)->nr_running <= 1)
		return true;

	return false;
}

static bool ttwu_queue_wakelist(struct task_struct *p, int cpu, int wake_flags)
{
	/* CFS would require sched_feat(TTWU_QUEUE) here but that is
	 * fixed enabled */
	if (ttwu_queue_cond(cpu, wake_flags)) {
		if (WARN_ON_ONCE(cpu == smp_processor_id()))
			return false;

		sched_clock_cpu(cpu); /* Sync clocks across CPUs */
		__ttwu_queue_wakelist(p, cpu, wake_flags);
		return true;
	}

	return false;
}

static int valid_task_cpu(struct task_struct *p)
{
	cpumask_t valid_mask;

	if (unlikely(is_migration_disabled(p)))
		return task_cpu(p);

	/*
	 * Kthreads may be bound to a CPU that is not yet online (per-CPU
	 * hotplug threads created during smp_init). Placement for running
	 * must still pick an online CPU — sched_other_cpu() allows them to
	 * be selected despite the affinity mismatch until their CPU is up.
	 * Userspace tasks are restricted to the active mask as usual.
	 */
	if (p->flags & PF_KTHREAD) {
		cpumask_and(&valid_mask, p->cpus_ptr, cpu_online_mask);
		/*
		 * Only KTHREAD_IS_PER_CPU gets to stay on a CPU that is on
		 * its way down, so do not hand a regular kthread back the
		 * CPU bind_zero() just moved it off. Mirrors is_cpu_allowed().
		 */
		if (!kthread_is_per_cpu(p))
			cpumask_andnot(&valid_mask, &valid_mask, cpu_dying_mask);
	} else
		cpumask_and(&valid_mask, p->cpus_ptr, cpu_active_mask);

	if (unlikely(!cpumask_weight(&valid_mask))) {
		if ((p->flags & PF_KTHREAD) && num_online_cpus())
			return cpumask_any(cpu_online_mask);
		/*
		 * A task affine only to a CPU that is on its way down is normal
		 * and bind_zero() is about to move it, so only report those with
		 * no online CPU at all. Defer console access while holding the
		 * task's PI lock.
		 */
		if (!cpumask_intersects(p->cpus_ptr, cpu_online_mask)) {
			printk_deferred(KERN_WARNING "SCHED: No cpumask for %s/%d weight %d\n",
					p->comm, p->pid, cpumask_weight(p->cpus_ptr));
		}
		return cpumask_any(p->cpus_ptr);
	}
	return cpumask_any(&valid_mask);
}

/*
 * For a task that's just being woken up we have a valuable balancing
 * opportunity so choose the nearest cache most lightly loaded runqueue.
 * Entered with rq locked and returns with the chosen runqueue locked.
 */
static inline int select_best_cpu(struct task_struct *p)
{
	unsigned int idlest = ~0U;
	struct rq *rq = NULL;
	int i;

	if (suitable_idle_cpus(p)) {
		int cpu = task_cpu(p);

		if (unlikely(needs_other_cpu(p, cpu)))
			cpu = valid_task_cpu(p);
		rq = resched_best_idle(p, cpu);
		if (likely(rq))
			return rq->cpu;
	}

	for (i = 0; i < num_online_cpus(); i++) {
		struct rq *other_rq = task_rq(p)->cpu_order[i];
		int entries;

		if (!other_rq->online)
			continue;
		if (needs_other_cpu(p, other_rq->cpu))
			continue;
		entries = rq_load(other_rq);
		if (entries >= idlest)
			continue;
		idlest = entries;
		rq = other_rq;
	}
	if (unlikely(!rq)) {
		/*
		 * The walk found nowhere to put @p. Its affinity may contain
		 * only offline CPUs (hotplug kthreads bound before their CPU
		 * is up), or the walk may simply not have reached an allowed
		 * one: cpu_order[] is built once at boot, so once any CPU is
		 * offline the num_online_cpus() bound above stops short of its
		 * tail and never examines what is there.
		 *
		 * Staying put is only an answer if this CPU is one @p is
		 * allowed to run on. Otherwise defer to valid_task_cpu(),
		 * which intersects the mask directly and so does not depend on
		 * that ordering at all. Never place a wakeup on a CPU the task
		 * is not allowed on, whether because it is offline or because
		 * it is not in the mask; a blocked task keeps a stale
		 * task_cpu() across an affinity change, so the latter is the
		 * common case here.
		 */
		if (unlikely(needs_other_cpu(p, task_cpu(p))))
			return valid_task_cpu(p);
		return task_cpu(p);
	}
	return rq->cpu;
}
#else /* CONFIG_SMP */

static inline bool ttwu_queue_wakelist(struct task_struct *p, int cpu, int wake_flags)
{
	return false;
}

static int valid_task_cpu(struct task_struct *p)
{
	return 0;
}

static inline int select_best_cpu(struct task_struct *p)
{
	return 0;
}

static struct rq *resched_best_idle(struct task_struct *p, int cpu)
{
	return NULL;
}
#endif /* CONFIG_SMP */

static void ttwu_queue(struct task_struct *p, int cpu, int wake_flags)
{
	struct rq *rq = cpu_rq(cpu);

	if (ttwu_queue_wakelist(p, cpu, wake_flags))
		return;

	rq_lock(rq);
	update_rq_clock(rq);
	ttwu_do_activate(rq, p, wake_flags);
	rq_unlock(rq);
}

/*
 * Consider @state matched against @p, taking p->saved_state into account.
 *
 * The caller holds p::pi_lock if p != current or has preemption disabled
 * when p == current.
 *
 * The rules of saved_state:
 *
 *   The related locking code always holds p::pi_lock when updating
 *   p::saved_state, which means the code is fully serialized in both cases.
 *
 *   For PREEMPT_RT, the lock wait and lock wakeups happen via TASK_RTLOCK_WAIT.
 *   No other bits set. This allows to distinguish all wakeup scenarios.
 *
 *   For FREEZER, the wakeup happens via TASK_FROZEN. No other bits set. This
 *   allows us to prevent early wakeup of tasks before they can be run on
 *   asymmetric ISA architectures (eg ARMv9).
 */
static __always_inline
bool ttwu_state_match(struct task_struct *p, unsigned int state, int *success)
{
	int match;

	if (IS_ENABLED(CONFIG_DEBUG_PREEMPT)) {
		WARN_ON_ONCE((state & TASK_RTLOCK_WAIT) &&
			     state != TASK_RTLOCK_WAIT);
	}

	*success = !!(match = __task_state_match(p, state));

	/*
	 * Saved state preserves the task state across blocking on
	 * an RT lock or TASK_FREEZABLE tasks.  If the state matches,
	 * set p::saved_state to TASK_RUNNING, but do not wake the task
	 * because it waits for a lock wakeup or __thaw_task(). Also
	 * indicate success because from the regular waker's point of
	 * view this has succeeded.
	 *
	 * After acquiring the lock the task will restore p::__state
	 * from p::saved_state which ensures that the regular
	 * wakeup is not lost. The restore will also set
	 * p::saved_state to TASK_RUNNING so any further tests will
	 * not result in false positives vs. @success
	 */
	if (match < 0)
		p->saved_state = TASK_RUNNING;

	return match > 0;
}

/***
 * try_to_wake_up - wake up a thread
 * @p: the thread to be awakened
 * @state: the mask of task states that can be woken
 * @wake_flags: wake modifier flags (WF_*)
 *
 * Put it on the run-queue if it's not already there. The "current"
 * thread is always on the run-queue (except when the actual
 * re-schedule is in progress), and as such you're allowed to do
 * the simpler "current->__state = TASK_RUNNING" to mark yourself
 * runnable without the overhead of this.
 *
 * Return: %true if @p was woken up, %false if it was already running.
 * or @state didn't match @p's state.
 */
int try_to_wake_up(struct task_struct *p, unsigned int state, int wake_flags)
{
	unsigned long flags;
	int cpu, success = 0;

	preempt_disable();
	if (p == current) {
		/*
		 * We're waking current, this means 'p->on_rq' and 'task_cpu(p)
		 * == smp_processor_id()'. Together this means we can special
		 * case the whole 'p->on_rq && ttwu_runnable()' case below
		 * without taking any locks.
		 *
		 * In particular:
		 *  - we rely on Program-Order guarantees for all the ordering,
		 *  - we're serialized against set_special_state() by virtue of
		 *    it disabling IRQs (this allows not taking ->pi_lock).
		 */
		if (!ttwu_state_match(p, state, &success))
			goto out;

		trace_sched_waking(p);
		p->__state = TASK_RUNNING;
		trace_sched_wakeup(p);
		goto out;
	}

	/*
	 * If we are going to wake up a thread waiting for CONDITION we
	 * need to ensure that CONDITION=1 done by the caller can not be
	 * reordered with p->__state check below. This pairs with smp_store_mb()
	 * in set_current_state() that the waiting thread does.
	 */
	raw_spin_lock_irqsave(&p->pi_lock, flags);
	smp_mb__after_spinlock();
	if (!ttwu_state_match(p, state, &success))
		goto unlock;

	trace_sched_waking(p);

	/*
	 * Ensure we load p->on_rq _after_ p->__state, otherwise it would
	 * be possible to, falsely, observe p->on_rq == 0 and get stuck
	 * in smp_cond_load_acquire() below.
	 *
	 * sched_ttwu_pending()			try_to_wake_up()
	 *   STORE p->on_rq = 1			  LOAD p->__state
	 *   UNLOCK rq->lock
	 *
	 * __schedule() (switch to task 'p')
	 *   LOCK rq->lock			  smp_rmb();
	 *   smp_mb__after_spinlock();
	 *   UNLOCK rq->lock
	 *
	 * [task p]
	 *   STORE p->__state = UNINTERRUPTIBLE	  LOAD p->on_rq
	 *
	 * Pairs with the LOCK+smp_mb__after_spinlock() on rq->lock in
	 * __schedule().  See the comment for smp_mb__after_spinlock().
	 */
	smp_rmb();
	if (READ_ONCE(p->on_rq) && ttwu_runnable(p, wake_flags))
		goto unlock;

#ifdef CONFIG_SMP
	/*
	 * Ensure we load p->on_cpu _after_ p->on_rq, otherwise it would be
	 * possible to, falsely, observe p->on_cpu == 0.
	 *
	 * One must be running (->on_cpu == 1) in order to remove oneself
	 * from the runqueue.
	 *
	 * __schedule() (switch to task 'p')	try_to_wake_up()
	 *   STORE p->on_cpu = 1		  LOAD p->on_rq
	 *   UNLOCK rq->lock
	 *
	 * __schedule() (put 'p' to sleep)
	 *   LOCK rq->lock			  smp_rmb();
	 *   smp_mb__after_spinlock();
	 *   STORE p->on_rq = 0			  LOAD p->on_cpu
	 *
	 * Pairs with the LOCK+smp_mb__after_spinlock() on rq->lock in
	 * __schedule().  See the comment for smp_mb__after_spinlock().
	 *
	 * Form a control-dep-acquire with p->on_rq == 0 above, to ensure
	 * schedule()'s deactivate_task() has 'happened' and p will no longer
	 * care about it's own p->__state. See the comment in __schedule().
	 */
	smp_acquire__after_ctrl_dep();

	/*
	 * We're doing the wakeup (@success == 1), they did a dequeue (p->on_rq
	 * == 0), which means we need to do an enqueue, change p->__state to
	 * TASK_WAKING such that we can unlock p->pi_lock before doing the
	 * enqueue, such as ttwu_queue_wakelist().
	 */
	p->__state = TASK_WAKING;

	/*
	 * If the owning (remote) CPU is still in the middle of schedule() with
	 * this task as prev, considering queueing p on the remote CPUs wake_list
	 * which potentially sends an IPI instead of spinning on p->on_cpu to
	 * let the waker make forward progress. This is safe because IRQs are
	 * disabled and the IPI will deliver after on_cpu is cleared.
	 *
	 * Ensure we load task_cpu(p) after p->on_cpu:
	 *
	 * set_task_cpu(p, cpu);
	 *   STORE task_cpu(p) = @cpu
	 * __schedule() (switch to task 'p')
	 *   LOCK rq->lock
	 *   smp_mb__after_spin_lock()		smp_cond_load_acquire(&p->on_cpu)
	 *   STORE p->on_cpu = 1		LOAD task_cpu(p)
	 *
	 * to ensure we observe the correct CPU on which the task is currently
	 * scheduling.
	 */
	if (smp_load_acquire(&p->on_cpu) &&
	    ttwu_queue_wakelist(p, task_cpu(p), wake_flags | WF_ON_CPU))
		goto unlock;

	/*
	 * If the owning (remote) CPU is still in the middle of schedule() with
	 * this task as prev, wait until it's done referencing the task.
	 *
	 * Pairs with the smp_store_release() in finish_task().
	 *
	 * This ensures that tasks getting woken will be fully ordered against
	 * their previous state and preserve Program Order.
	 */
	smp_cond_load_acquire(&p->on_cpu, !VAL);

	cpu = select_best_cpu(p);
	if (task_cpu(p) != cpu) {
		if (p->in_iowait) {
			delayacct_blkio_end(p);
			atomic_dec(&task_rq(p)->nr_iowait);
		}

		wake_flags |= WF_MIGRATED;
		psi_ttwu_dequeue(p);
		set_task_cpu(p, cpu);
	}

#else
	cpu = task_cpu(p);
#endif /* CONFIG_SMP */

	ttwu_queue(p, cpu, wake_flags);
unlock:
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);
out:
	if (success)
		ttwu_stat(p, task_cpu(p), wake_flags);
	preempt_enable();

	return success;
}

static bool __task_needs_rq_lock(struct task_struct *p)
{
	unsigned int state = READ_ONCE(p->__state);

	/*
	 * Since pi->lock blocks try_to_wake_up(), we don't need rq->lock when
	 * the task is blocked. Make sure to check @state since ttwu() can drop
	 * locks at the end, see ttwu_queue_wakelist().
	 */
	if (state == TASK_RUNNING || state == TASK_WAKING)
		return true;

	/*
	 * Ensure we load p->on_rq after p->__state, otherwise it would be
	 * possible to, falsely, observe p->on_rq == 0.
	 *
	 * See try_to_wake_up() for a longer comment.
	 */
	smp_rmb();
	if (p->on_rq)
		return true;

	/*
	 * Ensure the task has finished __schedule() and will not be referenced
	 * anymore. Again, see try_to_wake_up() for a longer comment.
	 */
	smp_rmb();
	smp_cond_load_acquire(&p->on_cpu, !VAL);

	return false;
}

/**
 * task_call_func - Invoke a function on task in fixed state
 * @p: Process for which the function is to be invoked, can be @current.
 * @func: Function to invoke.
 * @arg: Argument to function.
 *
 * Fix the task in it's current state by avoiding wakeups and or rq operations
 * and call @func(@arg) on it.  This function can use task_is_runnable() and
 * task_curr() to work out what the state is, if required.  Given that @func
 * can be invoked with a runqueue lock held, it had better be quite
 * lightweight.
 *
 * Returns:
 *   Whatever @func returns
 */
int task_call_func(struct task_struct *p, task_call_f func, void *arg)
{
	struct rq_flags rf;
	int ret;

	raw_spin_lock_irqsave(&p->pi_lock, rf.flags);

	if (__task_needs_rq_lock(p)) {
		struct rq *rq = __task_rq_lock(p, &rf);

		/*
		 * At this point the task is pinned; either:
		 *  - blocked and we're holding off wakeups	 (pi->lock)
		 *  - woken, and we're holding off enqueue	 (rq->lock)
		 *  - queued, and we're holding off schedule	 (rq->lock)
		 *  - running, and we're holding off de-schedule (rq->lock)
		 *
		 * The called function (@func) can use: task_curr(), p->on_rq and
		 * p->__state to differentiate between these states.
		 */
		ret = func(p, arg);

		__task_rq_unlock(rq, p, &rf);
	} else {
		ret = func(p, arg);
	}

	raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
	return ret;
}

/**
 * wake_up_process - Wake up a specific process
 * @p: The process to be woken up.
 *
 * Attempt to wake up the nominated process and move it to the set of runnable
 * processes.
 *
 * Return: 1 if the process was woken up, 0 if it was already running.
 *
 * This function executes a full memory barrier before accessing the task state.
 */
int wake_up_process(struct task_struct *p)
{
	return try_to_wake_up(p, TASK_NORMAL, 0);
}
EXPORT_SYMBOL(wake_up_process);

int wake_up_state(struct task_struct *p, unsigned int state)
{
	return try_to_wake_up(p, state, 0);
}

static void time_slice_expired(struct task_struct *p, struct rq *rq);

/*
 * Perform scheduler related setup for a newly forked process p.
 * p is forked by current.
 */
int sched_fork(u64 __maybe_unused clone_flags, struct task_struct *p)
{
	unsigned long flags;

#ifdef CONFIG_PREEMPT_NOTIFIERS
	INIT_HLIST_HEAD(&p->preempt_notifiers);
#endif

#ifdef CONFIG_COMPACTION
	p->capture_control = NULL;
#endif

#ifdef CONFIG_SMP
	p->wake_entry.u_flags = CSD_TYPE_TTWU;
#endif
	/* A new task starts with no I/O history of its own. */
	muqss_iotime_task_init(p);

	/*
	 * We mark the process as NEW here. This guarantees that
	 * nobody will actually run it, and a signal or other external
	 * event cannot wake it up and insert it on the runqueue either.
	 */
	p->__state = TASK_NEW;

	/*
	 * The process state is set to the same value of the process executing
	 * do_fork() code. That is running. This guarantees that nobody will
	 * actually run it, and a signal or other external event cannot wake
	 * it up and insert it on the runqueue either.
	 */

	/* Should be reset in fork.c but done here for ease of MuQSS patching */
	p->on_cpu =
	p->on_rq =
	p->utime =
	p->stime =
	p->sched_time =
	p->stime_ns =
	p->utime_ns = 0;
	skiplist_node_init(&p->node);

	/*
	 * Revert to default priority/policy on fork if requested.
	 */
	if (unlikely(p->sched_reset_on_fork)) {
		if (p->policy == SCHED_FIFO || p->policy == SCHED_RR || p-> policy == SCHED_ISO) {
			/*
			 * __setscheduler() zeroes timer_slack_ns for rt tasks,
			 * so restore it when demoting back to SCHED_NORMAL,
			 * otherwise the child inherits zero slack forever.
			 */
			if (has_rt_policy(p))
				p->timer_slack_ns = p->default_timer_slack_ns;
			p->policy = SCHED_NORMAL;
			p->normal_prio = normal_prio(p);
		}

		if (PRIO_TO_NICE(p->static_prio) < 0) {
			p->static_prio = NICE_TO_PRIO(0);
			p->normal_prio = p->static_prio;
		}

		/*
		 * We don't need the reset flag anymore after the fork. It has
		 * fulfilled its duty:
		 */
		p->sched_reset_on_fork = 0;
	}

	/*
	 * Silence PROVE_RCU.
	 */
	raw_spin_lock_irqsave(&p->pi_lock, flags);
	rseq_sched_set_ids_changed(p);
	set_task_cpu(p, smp_processor_id());
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

#ifdef CONFIG_SCHED_INFO
	if (unlikely(sched_info_on()))
		memset(&p->sched_info, 0, sizeof(p->sched_info));
#endif
	init_task_preempt_count(p);

	return 0;
}

void sched_post_fork(struct task_struct *p)
{
}

#ifdef CONFIG_SCHEDSTATS

DEFINE_STATIC_KEY_FALSE(sched_schedstats);
static bool __initdata __sched_schedstats = false;

static void set_schedstats(bool enabled)
{
	if (enabled)
		static_branch_enable(&sched_schedstats);
	else
		static_branch_disable(&sched_schedstats);
}

void force_schedstat_enabled(void)
{
	if (!schedstat_enabled()) {
		pr_info("kernel profiling enabled schedstats, disable via kernel.sched_schedstats.\n");
		static_branch_enable(&sched_schedstats);
	}
}

static int __init setup_schedstats(char *str)
{
	int ret = 0;
	if (!str)
		goto out;

	/*
	 * This code is called before jump labels have been set up, so we can't
	 * change the static branch directly just yet.  Instead set a temporary
	 * variable so init_schedstats() can do it later.
	 */
	if (!strcmp(str, "enable")) {
		__sched_schedstats = true;
		ret = 1;
	} else if (!strcmp(str, "disable")) {
		__sched_schedstats = false;
		ret = 1;
	}
out:
	if (!ret)
		pr_warn("Unable to parse schedstats=\n");

	return ret;
}
__setup("schedstats=", setup_schedstats);

static void __init init_schedstats(void)
{
	set_schedstats(__sched_schedstats);
}

#ifdef CONFIG_SYSCTL
static int sysctl_schedstats(const struct ctl_table *table, int write, void *buffer,
		size_t *lenp, loff_t *ppos)
{
	struct ctl_table t;
	int err;
	int state = static_branch_likely(&sched_schedstats);

	if (write && !capable(CAP_SYS_ADMIN))
		return -EPERM;

	t = *table;
	t.data = &state;
	err = proc_dointvec_minmax(&t, write, buffer, lenp, ppos);
	if (err < 0)
		return err;
	if (write)
		set_schedstats(state);
	return err;
}
#endif /* CONFIG_SYSCTL */
#else  /* !CONFIG_SCHEDSTATS */
static inline void init_schedstats(void) {}
#endif /* CONFIG_SCHEDSTATS */

#ifdef CONFIG_SYSCTL
/*
 * MuQSS tunables used to live in kernel/sysctl.c.  Mainline moved scheduler
 * sysctls next to their implementation via register_sysctl_init(), so register
 * ours the same way.  CFS/rt/fair knobs are not present under MuQSS.
 */
static const struct ctl_table muqss_sysctls[] = {
	{
		.procname	= "rr_interval",
		.data		= &rr_interval,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ONE,
		.extra2		= SYSCTL_ONE_THOUSAND,
	},
	{
		.procname	= "interactive",
		.data		= &sched_interactive,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
	{
		.procname	= "iso_cpu",
		.data		= &sched_iso_cpu,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE_HUNDRED,
	},
	{
		.procname	= "yield_type",
		.data		= &sched_yield_type,
		.maxlen		= sizeof(int),
		.mode		= 0644,
		.proc_handler	= proc_dointvec_minmax,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_TWO,
	},
#ifdef CONFIG_SCHEDSTATS
	{
		.procname	= "sched_schedstats",
		.data		= NULL,
		.maxlen		= sizeof(unsigned int),
		.mode		= 0644,
		.proc_handler	= sysctl_schedstats,
		.extra1		= SYSCTL_ZERO,
		.extra2		= SYSCTL_ONE,
	},
#endif
};

static int __init muqss_sysctl_init(void)
{
	register_sysctl_init("kernel", muqss_sysctls);
	return 0;
}
late_initcall(muqss_sysctl_init);
#endif /* CONFIG_SYSCTL */

static void update_cpu_clock_switch(struct rq *rq, struct task_struct *p);

static void account_task_cpu(struct rq *rq, struct task_struct *p)
{
	update_clocks(rq);
	/* This isn't really a context switch but accounting is the same */
	update_cpu_clock_switch(rq, p);
	p->last_ran = rq->niffies;
}

bool sched_smp_initialized __read_mostly;

/*
 * High-resolution timeslice expiry (MuQSS counterpart of mainline hrtick).
 *
 * Reprogramming a oneshot clockevent from set_rq_task() on every context
 * switch under the rq lock races with the tick/timer softirq path on SMP
 * and starves TIMER_SOFTIRQ (RCU "timer wakeup didn't happen").  Mirror
 * mainline: HARD + LAZY_REARM setup, needs_rearm 5us threshold, and defer
 * the actual start/cancel until hrexpiry_schedule_exit() after the pick.
 *
 * The timer is only armed while tasks are waiting for a CPU, as otherwise it
 * would interrupt the running task only to give it another slice. When nothing
 * is waiting, hrexpiry_time still records when the slice ends and
 * hrexpiry_deferred is set, for hrexpiry_task_waiting() to arm the timer should
 * a task be queued on this CPU. Tasks queued on other CPUs are noticed at the
 * next tick, which reschedules a task that has used up its slice.
 */
#ifdef CONFIG_HIGH_RES_TIMERS

enum {
	HREXPIRE_SCHED_NONE		= 0,
	HREXPIRE_SCHED_DEFER		= BIT(1),
	HREXPIRE_SCHED_START		= BIT(2),
	HREXPIRE_SCHED_REARM_HRTIMER	= BIT(3),
};

static inline int hrexpiry_enabled(struct rq *rq)
{
	/*
	 * 5.12 used hrtimer_is_hres_active(); 7.1 exposes the same idea as
	 * hrtimer_resolution != LOW_RES_NSEC once highres has switched on.
	 */
	return hrtimer_resolution != LOW_RES_NSEC;
}

static inline bool hrexpiry_needs_rearm(struct hrtimer *timer, ktime_t expires)
{
	/*
	 * Queued is false when not started or the callback is running.  If
	 * already queued, only reprogram when the expiry moves substantially.
	 */
	return !hrtimer_is_queued(timer) ||
		abs(expires - hrtimer_get_expires(timer)) > 5000;
}

static void hrexpiry_cond_restart(struct rq *rq)
{
	struct hrtimer *timer = &rq->hrexpiry_timer;
	ktime_t time = rq->hrexpiry_time;

	if (hrexpiry_needs_rearm(timer, time))
		hrtimer_start(timer, time, HRTIMER_MODE_ABS_PINNED_HARD);
}

/*
 * Remote start IPI — wake_up_new_task may shorten a parent on another CPU.
 * Runs hardirq/IPI context; take the rq lock like mainline __hrtick_start.
 */
static void __hrexpiry_start(void *arg)
{
	struct rq *rq = arg;
	unsigned long flags;

	raw_spin_lock_irqsave(rq->lock, flags);
	/* The CPU may have been through __schedule() since the IPI was sent */
	if (rq->hrexpiry_deferred) {
		rq->hrexpiry_deferred = false;
		hrexpiry_cond_restart(rq);
	}
	raw_spin_unlock_irqrestore(rq->lock, flags);
}

static inline void hrexpiry_clear(struct rq *rq)
{
	if (!hrexpiry_enabled(rq))
		return;

	/*
	 * Inside __schedule() only drop a pending deferred start; the actual
	 * cancel happens once in hrexpiry_schedule_exit().
	 */
	if (rq->hrexpiry_sched) {
		rq->hrexpiry_sched &= ~HREXPIRE_SCHED_START;
		return;
	}

	rq->hrexpiry_deferred = false;
	hrtimer_try_to_cancel(&rq->hrexpiry_timer);
}

/*
 * High-resolution time_slice expiry.
 * Runs from hardirq context with interrupts disabled.
 */
static enum hrtimer_restart hrexpiry(struct hrtimer *timer)
{
	struct rq *rq = container_of(timer, struct rq, hrexpiry_timer);
	struct task_struct *p;

	/* This can happen during CPU hotplug / resume */
	if (unlikely(cpu_of(rq) != smp_processor_id()))
		goto out;

	/*
	 * Local CPU only; no rq lock.  Force a reschedule when the slice
	 * expires — __schedule() will pick the next deadline task.
	 */
	p = rq->curr;
	p->time_slice = 0;
	__set_tsk_resched(p);
out:
	return HRTIMER_NORESTART;
}

/* Program the timer for hrexpiry_time. Enter with rq locked. */
static void hrexpiry_arm(struct rq *rq)
{
	if (rq == this_rq()) {
		rq->hrexpiry_deferred = false;
		hrtimer_start(&rq->hrexpiry_timer, rq->hrexpiry_time,
			      HRTIMER_MODE_ABS_PINNED_HARD);
	} else {
		/* Cleared by __hrexpiry_start() */
		rq->hrexpiry_deferred = true;
		smp_call_function_single_async(cpu_of(rq), &rq->hrexpiry_csd);
	}
}

/*
 * Called with irqs disabled under the rq lock (set_rq_task / fork path).
 * May target a remote rq — then arm via CSD like mainline hrtick_start.
 */
static void hrexpiry_start(struct rq *rq, u64 delay)
{
	s64 delta;

	if (!hrexpiry_enabled(rq))
		return;

	/* Slices < 10us are not useful and can DoS the timer subsystem. */
	delta = max_t(s64, delay, 10000LL);

	/*
	 * Mid-schedule: note the delay and let hrexpiry_schedule_exit()
	 * program the clockevent once.
	 */
	if (rq->hrexpiry_sched) {
		rq->hrexpiry_sched |= HREXPIRE_SCHED_START;
		rq->hrexpiry_delay = delta;
		return;
	}

	rq->hrexpiry_time = ktime_add_ns(ktime_get(), delta);
	if (!hrexpiry_needs_rearm(&rq->hrexpiry_timer, rq->hrexpiry_time)) {
		rq->hrexpiry_deferred = false;
		return;
	}
	hrexpiry_arm(rq);
}

/*
 * A task has been queued on rq. Arm the timer if it was left off, unless the
 * CPU is about to go through __schedule() and decide for itself. The slice may
 * have ended already, in which case the timer fires straight away.
 */
static inline void hrexpiry_task_waiting(struct rq *rq)
{
	if (!rq->hrexpiry_deferred || rq->hrexpiry_sched)
		return;
	if (test_tsk_need_resched(rq->curr))
		return;
	hrexpiry_arm(rq);
}

/* Is anything queued that this CPU might run when the current slice ends? */
static inline bool hrexpiry_needed(struct rq *rq)
{
#ifdef CONFIG_SMP
	int i;

	for (i = 0; i < total_runqueues; i++) {
		if (READ_ONCE(rq->sl_order[i]->entries))
			return true;
	}
	return false;
#else
	return rq->sl->entries;
#endif
}

static inline void hrexpiry_schedule_enter(struct rq *rq)
{
	rq->hrexpiry_sched = HREXPIRE_SCHED_DEFER;
	if (hrtimer_test_and_clear_rearm_deferred())
		rq->hrexpiry_sched |= HREXPIRE_SCHED_REARM_HRTIMER;
}

static inline void hrexpiry_schedule_exit(struct rq *rq)
{
	bool start = rq->hrexpiry_sched & HREXPIRE_SCHED_START;

	if (start)
		rq->hrexpiry_time = ktime_add_ns(ktime_get(), rq->hrexpiry_delay);
	rq->hrexpiry_deferred = start && !hrexpiry_needed(rq);

	if (start && !rq->hrexpiry_deferred) {
		hrexpiry_cond_restart(rq);
	} else if (start || rq->curr == rq->idle || rq->curr->policy == SCHED_FIFO) {
		/*
		 * No slice timer needed.  Local CPU, IRQs off: the HARD
		 * callback cannot be running, so cancel is safe.
		 */
		if (hrtimer_is_queued(&rq->hrexpiry_timer))
			hrtimer_cancel(&rq->hrexpiry_timer);
	}

	if (rq->hrexpiry_sched & HREXPIRE_SCHED_REARM_HRTIMER)
		__hrtimer_rearm_deferred();

	rq->hrexpiry_sched = HREXPIRE_SCHED_NONE;
}

static void init_rq_hrexpiry(struct rq *rq)
{
	INIT_CSD(&rq->hrexpiry_csd, __hrexpiry_start, rq);
	rq->hrexpiry_sched = HREXPIRE_SCHED_NONE;
	hrtimer_setup(&rq->hrexpiry_timer, hrexpiry, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD | HRTIMER_MODE_LAZY_REARM);
}

#else /* !CONFIG_HIGH_RES_TIMERS */

static inline int hrexpiry_enabled(struct rq *rq)
{
	return 0;
}
static inline void hrexpiry_clear(struct rq *rq) { }
static inline void hrexpiry_start(struct rq *rq, u64 delay) { }
static inline void hrexpiry_task_waiting(struct rq *rq) { }
static inline void hrexpiry_schedule_enter(struct rq *rq) { }
static inline void hrexpiry_schedule_exit(struct rq *rq) { }
static inline void init_rq_hrexpiry(struct rq *rq) { }

#endif /* CONFIG_HIGH_RES_TIMERS */

static inline int rq_dither(struct rq *rq)
{
	if (!hrexpiry_enabled(rq))
		return HALF_JIFFY_US;
	return 0;
}

/*
 * wake_up_new_task - wake up a newly created task for the first time.
 *
 * This function will do some initial scheduler statistics housekeeping
 * that must be done for every newly created context, then puts the task
 * on the runqueue and wakes it.
 */
void wake_up_new_task(struct task_struct *p)
{
	struct task_struct *parent, *rq_curr;
	struct rq *rq, *new_rq;
	unsigned long flags;

	parent = p->parent;

	raw_spin_lock_irqsave(&p->pi_lock, flags);
	p->__state = TASK_RUNNING;
	/* Task_rq can't change yet on a new task */
	new_rq = rq = task_rq(p);
	if (unlikely(needs_other_cpu(p, task_cpu(p)))) {
		set_task_cpu(p, valid_task_cpu(p));
		new_rq = task_rq(p);
	}

	double_rq_lock(rq, new_rq);
	rq_curr = rq->curr;

	/*
	 * Make sure we do not leak PI boosting priority to the child. The
	 * forking task may have been moved or preempted since sched_fork() put
	 * the child on this runqueue, so rq_curr is not necessarily the parent:
	 * taking its priority could make a child of a SCHED_NORMAL task run
	 * with that of the stopper for good.
	 */
	p->prio = normal_prio(p);

	trace_sched_wakeup_new(p);

	/*
	 * Share the timeslice between parent and child, thus the
	 * total amount of pending timeslices in the system doesn't change,
	 * resulting in more scheduling fairness. If it's negative, it won't
	 * matter since that's the same as being 0. rq->rq_deadline is only
	 * modified within schedule() so it is always equal to
	 * current->deadline.
	 */
	account_task_cpu(rq, rq_curr);
	p->last_ran = rq_curr->last_ran;
	if (likely(rq_curr->policy != SCHED_FIFO)) {
		rq_curr->time_slice /= 2;
		if (rq_curr->time_slice < RESCHED_US) {
			/*
			 * Forking task has run out of timeslice. Reschedule it and
			 * start its child with a new time slice and deadline. The
			 * child will end up running first because its deadline will
			 * be slightly earlier.
			 */
			__set_tsk_resched(rq_curr);
			time_slice_expired(p, new_rq);
			if (suitable_idle_cpus(p))
				resched_best_idle(p, task_cpu(p));
			else if (unlikely(rq != new_rq))
				try_preempt(p, new_rq);
		} else {
			p->time_slice = rq_curr->time_slice;
			if (rq_curr == parent && rq == new_rq && !suitable_idle_cpus(p)) {
				/*
				 * The VM isn't cloned, so we're in a good position to
				 * do child-runs-first in anticipation of an exec. This
				 * usually avoids a lot of COW overhead.
				 */
				__set_tsk_resched(rq_curr);
			} else {
				/*
				 * Adjust the hrexpiry since rq_curr will keep
				 * running and its timeslice has been shortened.
				 */
				hrexpiry_start(rq, US_TO_NS(rq_curr->time_slice));
				try_preempt(p, new_rq);
			}
		}
	} else {
		time_slice_expired(p, new_rq);
		try_preempt(p, new_rq);
	}
	activate_task(new_rq, p, 0);
	double_rq_unlock(rq, new_rq);
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);
}

#ifdef CONFIG_PREEMPT_NOTIFIERS

static DEFINE_STATIC_KEY_FALSE(preempt_notifier_key);

void preempt_notifier_inc(void)
{
	static_branch_inc(&preempt_notifier_key);
}
EXPORT_SYMBOL_GPL(preempt_notifier_inc);

void preempt_notifier_dec(void)
{
	static_branch_dec(&preempt_notifier_key);
}
EXPORT_SYMBOL_GPL(preempt_notifier_dec);

/**
 * preempt_notifier_register - tell me when current is being preempted & rescheduled
 * @notifier: notifier struct to register
 */
void preempt_notifier_register(struct preempt_notifier *notifier)
{
	if (!static_branch_unlikely(&preempt_notifier_key))
		WARN(1, "registering preempt_notifier while notifiers disabled\n");

	hlist_add_head(&notifier->link, &current->preempt_notifiers);
}
EXPORT_SYMBOL_GPL(preempt_notifier_register);

/**
 * preempt_notifier_unregister - no longer interested in preemption notifications
 * @notifier: notifier struct to unregister
 *
 * This is *not* safe to call from within a preemption notifier.
 */
void preempt_notifier_unregister(struct preempt_notifier *notifier)
{
	hlist_del(&notifier->link);
}
EXPORT_SYMBOL_GPL(preempt_notifier_unregister);

static void __fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
	struct preempt_notifier *notifier;

	hlist_for_each_entry(notifier, &curr->preempt_notifiers, link)
		notifier->ops->sched_in(notifier, raw_smp_processor_id());
}

static __always_inline void fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
	if (static_branch_unlikely(&preempt_notifier_key))
		__fire_sched_in_preempt_notifiers(curr);
}

static void
__fire_sched_out_preempt_notifiers(struct task_struct *curr,
				 struct task_struct *next)
{
	struct preempt_notifier *notifier;

	hlist_for_each_entry(notifier, &curr->preempt_notifiers, link)
		notifier->ops->sched_out(notifier, next);
}

static __always_inline void
fire_sched_out_preempt_notifiers(struct task_struct *curr,
				 struct task_struct *next)
{
	if (static_branch_unlikely(&preempt_notifier_key))
		__fire_sched_out_preempt_notifiers(curr, next);
}

#else /* !CONFIG_PREEMPT_NOTIFIERS */

static inline void fire_sched_in_preempt_notifiers(struct task_struct *curr)
{
}

static inline void
fire_sched_out_preempt_notifiers(struct task_struct *curr,
				 struct task_struct *next)
{
}

#endif /* CONFIG_PREEMPT_NOTIFIERS */

static inline void prepare_task(struct task_struct *next)
{
	/*
	 * Claim the task as running, we do this before switching to it
	 * such that any running task will have this set.
	 *
	 * See the ttwu() WF_ON_CPU case and its ordering comment.
	 */
	WRITE_ONCE(next->on_cpu, 1);
}

static inline void finish_task(struct task_struct *prev)
{
	/*
	 * This must be the very last reference to @prev from this CPU. After
	 * p->on_cpu is cleared, the task can be moved to a different CPU. We
	 * must ensure this doesn't happen until the switch is completely
	 * finished.
	 *
	 * In particular, the load of prev->__state in finish_task_switch() must
	 * happen before this.
	 *
	 * Pairs with the smp_cond_load_acquire() in try_to_wake_up() and
	 * __task_needs_rq_lock().
	 */
	smp_store_release(&prev->on_cpu, 0);
}

static inline void
prepare_lock_switch(struct rq *rq, struct task_struct *next)
{
	/*
	 * Since the runqueue lock will be released by the next
	 * task (which is an invalid locking op but in the case
	 * of the scheduler it's an obvious special-case), so we
	 * do an early lockdep release here:
	 */
	spin_release(&rq->lock->dep_map, _THIS_IP_);
#ifdef CONFIG_DEBUG_SPINLOCK
	/* this is a valid case when another task releases the spinlock */
	rq->lock->owner = next;
#endif
}

static inline void finish_lock_switch(struct rq *rq, struct task_struct *prev)
{
	/*
	 * If we are tracking spinlock dependencies then we have to
	 * fix up the runqueue lock - which gets 'carried over' from
	 * prev into current:
	 */
	spin_acquire(&rq->lock->dep_map, 0, 0, _THIS_IP_);

#ifdef CONFIG_SMP
	/*
	 * If prev was marked as migrating to another CPU in return_task, drop
	 * the local runqueue lock but leave interrupts disabled and grab the
	 * remote lock we're migrating it to before enabling them.
	 */
	if (unlikely(task_on_rq_migrating(prev))) {
		unsigned int migrate;

		/*
		 * Program/cancel hrexpiry on this CPU before dropping its
		 * rq lock; after the unlock `rq` may become the remote one.
		 */
		hrexpiry_schedule_exit(rq);
		sched_info_dequeue(rq, prev);
		/* Take pi_lock before rq->lock to serialize with wakeups. */
		raw_spin_unlock(rq->lock);
		raw_spin_lock(&prev->pi_lock);
		raw_spin_lock(rq->lock);

		/*
		 * A wakeup or affinity change may have completed the handover
		 * while the locks were dropped. TASK_WAKING also covers a
		 * wakeup queued on a remote wake_list but not yet activated.
		 * Leave those tasks to their new owner.
		 */
		if (likely(task_cpu(prev) == cpu_of(rq) &&
			   task_on_rq_migrating(prev) &&
			   READ_ONCE(prev->__state) != TASK_WAKING)) {
			/*
			 * PSI state is per CPU. Clear it under the source lock,
			 * then restore it under the destination lock. Keep pi_lock
			 * held across both operations so a wakeup cannot observe
			 * the partial transfer. Only hold one rq lock at a time,
			 * since the destination need not follow the source in
			 * runqueue lock order (and may share the same lock).
			 */
			migrate = psi_migrate_begin(prev);
			WRITE_ONCE(task_thread_info(prev)->cpu, prev->wake_cpu);
			raw_spin_unlock(rq->lock);
			rq = task_rq(prev);
			raw_spin_lock(rq->lock);
			psi_migrate_end(prev, migrate);
			enqueue_task(rq, prev, 0);
			prev->on_rq = TASK_ON_RQ_QUEUED;
			/* Wake up the CPU if it's not already running */
			resched_if_idle(rq);
		}
		raw_spin_unlock(&prev->pi_lock);
		raw_spin_unlock_irq(rq->lock);
		return;
	}
#endif
	hrexpiry_schedule_exit(rq);
	raw_spin_unlock_irq(rq->lock);
}

#ifndef prepare_arch_switch
# define prepare_arch_switch(next)	do { } while (0)
#endif
#ifndef finish_arch_switch
# define finish_arch_switch(prev)	do { } while (0)
#endif
#ifndef finish_arch_post_lock_switch
# define finish_arch_post_lock_switch()	do { } while (0)
#endif

static inline void kmap_local_sched_out(void)
{
#ifdef CONFIG_KMAP_LOCAL
	if (unlikely(current->kmap_ctrl.idx))
		__kmap_local_sched_out();
#endif
}

static inline void kmap_local_sched_in(void)
{
#ifdef CONFIG_KMAP_LOCAL
	if (unlikely(current->kmap_ctrl.idx))
		__kmap_local_sched_in();
#endif
}

/**
 * prepare_task_switch - prepare to switch tasks
 * @rq: the runqueue preparing to switch
 * @next: the task we are going to switch to.
 *
 * This is called with the rq lock held and interrupts off. It must
 * be paired with a subsequent finish_task_switch after the context
 * switch.
 *
 * prepare_task_switch sets up locking and calls architecture specific
 * hooks.
 */
static inline void
prepare_task_switch(struct rq *rq, struct task_struct *prev,
		    struct task_struct *next)
{
	kcov_prepare_switch(prev);
	sched_info_switch(rq, prev, next);
	perf_event_task_sched_out(prev, next);
	/*
	 * rseq_preempt(prev) became rseq_sched_switch_event(next): rseq is now
	 * told about the task being scheduled *in*.
	 */
	rseq_sched_switch_event(next);
	fire_sched_out_preempt_notifiers(prev, next);
	kmap_local_sched_out();
	prepare_task(next);
	prepare_arch_switch(next);
}

/**
 * finish_task_switch - clean up after a task-switch
 * @rq: runqueue associated with task-switch
 * @prev: the thread we just switched away from.
 *
 * finish_task_switch must be called after the context switch, paired
 * with a prepare_task_switch call before the context switch.
 * finish_task_switch will reconcile locking set up by prepare_task_switch,
 * and do any other architecture-specific cleanup actions.
 *
 * Note that we may have delayed dropping an mm in context_switch(). If
 * so, we finish that here outside of the runqueue lock.  (Doing it
 * with the lock held can cause deadlocks; see schedule() for
 * details.)
 *
 * The context switch have flipped the stack from under us and restored the
 * local variables which were saved when this task called schedule() in the
 * past. prev == current is still correct but we need to recalculate this_rq
 * because prev may have moved to another CPU.
 */
static void finish_task_switch(struct task_struct *prev)
	__releases(rq->lock)
{
	struct rq *rq = this_rq();
	struct mm_struct *mm = rq->prev_mm;
	long prev_state;

	/*
	 * The previous task will have left us with a preempt_count of 2
	 * because it left us after:
	 *
	 *	schedule()
	 *	  preempt_disable();			// 1
	 *	  __schedule()
	 *	    raw_spin_lock_irq(rq->lock)	// 2
	 *
	 * Also, see FORK_PREEMPT_COUNT.
	 */
	if (WARN_ONCE(preempt_count() != 2*PREEMPT_DISABLE_OFFSET,
		      "corrupted preempt_count: %s/%d/0x%x\n",
		      current->comm, current->pid, preempt_count()))
		preempt_count_set(FORK_PREEMPT_COUNT);

	rq->prev_mm = NULL;

	/*
	 * A task struct has one reference for the use as "current".
	 * If a task dies, then it sets TASK_DEAD in tsk->__state and calls
	 * schedule one last time. The schedule call will never return, and
	 * the scheduled task must drop that reference.
	 *
	 * We must observe prev->__state before clearing prev->on_cpu (in
	 * finish_task), otherwise a concurrent wakeup can get prev
	 * running on another CPU and we could rave with its RUNNING -> DEAD
	 * transition, resulting in a double drop.
	 */
	prev_state = prev->__state;
	vtime_task_switch(prev);
	perf_event_task_sched_in(prev, current);
	finish_task(prev);
	finish_lock_switch(rq, prev);
	finish_arch_post_lock_switch();
	kcov_finish_switch(current);
	/*
	 * kmap_local_sched_out() is invoked with rq::lock held and
	 * interrupts disabled. There is no requirement for that, but the
	 * sched out code does not have an interrupt enabled section.
	 * Restoring the maps on sched in does not require interrupts being
	 * disabled either.
	 */
	kmap_local_sched_in();

	/*
	 * Any cached block-layer timestamp (plug->cur_ktime) is stale now,
	 * invalidate it.
	 */
	blk_plug_invalidate_ts();

	fire_sched_in_preempt_notifiers(current);
	/*
	 * When switching through a kernel thread, the loop in
	 * membarrier_{private,global}_expedited() may have observed that
	 * kernel thread and not issued an IPI. It is therefore possible to
	 * schedule between user->kernel->user threads without passing though
	 * switch_mm(). Membarrier requires a barrier after storing to
	 * rq->curr, before returning to userspace, so provide them here:
	 *
	 * - a full memory barrier for {PRIVATE,GLOBAL}_EXPEDITED, implicitly
	 *   provided by mmdrop_lazy_tlb(),
	 * - a sync_core for SYNC_CORE.
	 */
	if (mm) {
		membarrier_mm_sync_core_before_usermode(mm);
		mmdrop_lazy_tlb_sched(mm);
	}
	if (unlikely(prev_state == TASK_DEAD)) {
		/*
		 * Remove function-return probe instances associated with this
		 * task and put them back on the free list.
		 */
		kprobe_flush_task(prev);

		/*
		 * Unlink from css_set after the final switch so rmdir can
		 * complete. Must precede put_task_struct_rcu_user().
		 */
		cgroup_task_dead(prev);

		/* Task is done with its stack. */
		put_task_stack(prev);

		put_task_struct_rcu_user(prev);
	}
}

/**
 * schedule_tail - first thing a freshly forked thread must call.
 * @prev: the thread we just switched away from.
 */
asmlinkage __visible void schedule_tail(struct task_struct *prev)
{
	/*
	 * New tasks start with FORK_PREEMPT_COUNT, see there and
	 * finish_task_switch() for details.
	 *
	 * finish_task_switch() will drop rq->lock() and lower preempt_count
	 * and the preempt_enable() will end up enabling preemption (on
	 * PREEMPT_COUNT kernels).
	 */

	finish_task_switch(prev);
	preempt_enable();

	if (current->set_child_tid)
		put_user(task_pid_vnr(current), current->set_child_tid);

	calculate_sigpending();
}

/*
 * context_switch - switch to the new MM and the new thread's register state.
 */
static __always_inline void
context_switch(struct rq *rq, struct task_struct *prev,
	       struct task_struct *next)
{
	prepare_task_switch(rq, prev, next);

	/*
	 * For paravirt, this is coupled with an exit in switch_to to
	 * combine the page table reload and the switch backend into
	 * one hypercall.
	 */
	arch_start_context_switch(prev);

	/*
	 * kernel -> kernel   lazy + transfer active
	 *   user -> kernel   lazy + mmgrab_lazy_tlb() active
	 *
	 * kernel ->   user   switch + mmdrop_lazy_tlb() active
	 *   user ->   user   switch
	 */
	if (!next->mm) {                                // to kernel
		enter_lazy_tlb(prev->active_mm, next);

		next->active_mm = prev->active_mm;
		if (prev->mm)                           // from user
			mmgrab_lazy_tlb(prev->active_mm);
		else
			prev->active_mm = NULL;
	} else {                                        // to user
		membarrier_switch_mm(rq, prev->active_mm, next->mm);
		/*
		 * sys_membarrier() requires an smp_mb() between setting
		 * rq->curr / membarrier_switch_mm() and returning to userspace.
		 *
		 * The below provides this either through switch_mm(), or in
		 * case 'prev->active_mm == next->mm' through
		 * finish_task_switch()'s mmdrop_lazy_tlb().
		 */
		switch_mm_irqs_off(prev->active_mm, next->mm, next);
		lru_gen_use_mm(next->mm);

		if (!prev->mm) {                        // from kernel
			/* will mmdrop_lazy_tlb() in finish_task_switch(). */
			rq->prev_mm = prev->active_mm;
			prev->active_mm = NULL;
		}
	}
	prepare_lock_switch(rq, next);

	/* Here we just switch the register state and the stack. */
	switch_to(prev, next, prev);
	barrier();

	finish_task_switch(prev);
}

/*
 * nr_running, nr_uninterruptible and nr_context_switches:
 *
 * externally visible scheduler statistics: current number of runnable
 * threads, total number of context switches performed since bootup.
 */
unsigned int nr_running(void)
{
	unsigned long i, sum = 0;

	for_each_online_cpu(i)
		sum += cpu_rq(i)->nr_running;

	return sum;
}

static unsigned long nr_uninterruptible(void)
{
	unsigned long i, sum = 0;

	for_each_online_cpu(i)
		sum += cpu_rq(i)->nr_uninterruptible;

	return sum;
}

/*
 * Check if only the current task is running on the CPU.
 *
 * Caution: this function does not check that the caller has disabled
 * preemption, thus the result might have a time-of-check-to-time-of-use
 * race.  The caller is responsible to use it correctly, for example:
 *
 * - from a non-preemptible section (of course)
 *
 * - from a thread that is bound to a single CPU
 *
 * - in a loop with very short iterations (e.g. a polling loop)
 */
bool single_task_running(void)
{
	if (rq_load(raw_rq()) == 1)
		return true;
	else
		return false;
}
EXPORT_SYMBOL(single_task_running);

unsigned long long nr_context_switches(void)
{
	int cpu;
	unsigned long long sum = 0;

	for_each_possible_cpu(cpu)
		sum += cpu_rq(cpu)->nr_switches;

	return sum;
}

/*
 * Consumers of these two interfaces, like for example the cpufreq menu
 * governor are using nonsensical data. Boosting frequency for a CPU that has
 * IO-wait which might not even end up running the task when it does become
 * runnable.
 */

unsigned int nr_iowait_cpu(int cpu)
{
	return atomic_read(&cpu_rq(cpu)->nr_iowait);
}

/*
 * IO-wait accounting, and how it's mostly bollocks (on SMP).
 *
 * The idea behind IO-wait account is to account the idle time that we could
 * have spend running if it were not for IO. That is, if we were to improve the
 * storage performance, we'd have a proportional reduction in IO-wait time.
 *
 * This all works nicely on UP, where, when a task blocks on IO, we account
 * idle time as IO-wait, because if the storage were faster, it could've been
 * running and we'd not be idle.
 *
 * This has been extended to SMP, by doing the same for each CPU. This however
 * is broken.
 *
 * Imagine for instance the case where two tasks block on one CPU, only the one
 * CPU will have IO-wait accounted, while the other has regular idle. Even
 * though, if the storage were faster, both could've ran at the same time,
 * utilising both CPUs.
 *
 * This means, that when looking globally, the current IO-wait accounting on
 * SMP is a lower bound, by reason of under accounting.
 *
 * Worse, since the numbers are provided per CPU, they are sometimes
 * interpreted per CPU, and that is nonsensical. A blocked task isn't strictly
 * associated with any one particular CPU, it can wake to another CPU than it
 * blocked on. This means the per CPU IO-wait number is meaningless.
 *
 * Task CPU affinities can make all that even more 'interesting'.
 */

unsigned int nr_iowait(void)
{
	unsigned long cpu, sum = 0;

	for_each_possible_cpu(cpu)
		sum += nr_iowait_cpu(cpu);

	return sum;
}

static unsigned long nr_active(void)
{
	return nr_running() + nr_uninterruptible();
}

/* Variables and functions for calc_load */
static unsigned long calc_load_update;
unsigned long avenrun[3];
EXPORT_SYMBOL(avenrun);

/**
 * get_avenrun - get the load average array
 * @loads:	pointer to dest load array
 * @offset:	offset to add
 * @shift:	shift count to shift the result left
 *
 * These values are estimates at best, so no need for locking.
 */
void get_avenrun(unsigned long *loads, unsigned long offset, int shift)
{
	loads[0] = (avenrun[0] + offset) << shift;
	loads[1] = (avenrun[1] + offset) << shift;
	loads[2] = (avenrun[2] + offset) << shift;
}

/*
 * calc_load - update the avenrun load estimates every LOAD_FREQ seconds.
 */
void calc_global_load(void)
{
	long active;

	if (time_before(jiffies, READ_ONCE(calc_load_update)))
		return;
	active = nr_active() * FIXED_1;

	avenrun[0] = calc_load(avenrun[0], EXP_1, active);
	avenrun[1] = calc_load(avenrun[1], EXP_5, active);
	avenrun[2] = calc_load(avenrun[2], EXP_15, active);

	calc_load_update = jiffies + LOAD_FREQ;
}

/**
 * fixed_power_int - compute: x^n, in O(log n) time
 *
 * @x:         base of the power
 * @frac_bits: fractional bits of @x
 * @n:         power to raise @x to.
 *
 * By exploiting the relation between the definition of the natural power
 * function: x^n := x*x*...*x (x multiplied by itself for n times), and
 * the binary encoding of numbers used by computers: n := \Sum n_i * 2^i,
 * (where: n_i \elem {0, 1}, the binary vector representing n),
 * we find: x^n := x^(\Sum n_i * 2^i) := \Prod x^(n_i * 2^i), which is
 * of course trivially computable in O(log_2 n), the length of our binary
 * vector.
 */
static unsigned long
fixed_power_int(unsigned long x, unsigned int frac_bits, unsigned int n)
{
	unsigned long result = 1UL << frac_bits;

	if (n) {
		for (;;) {
			if (n & 1) {
				result *= x;
				result += 1UL << (frac_bits - 1);
				result >>= frac_bits;
			}
			n >>= 1;
			if (!n)
				break;
			x *= x;
			x += 1UL << (frac_bits - 1);
			x >>= frac_bits;
		}
	}

	return result;
}

/*
 * a1 = a0 * e + a * (1 - e)
 *
 * a2 = a1 * e + a * (1 - e)
 *    = (a0 * e + a * (1 - e)) * e + a * (1 - e)
 *    = a0 * e^2 + a * (1 - e) * (1 + e)
 *
 * a3 = a2 * e + a * (1 - e)
 *    = (a0 * e^2 + a * (1 - e) * (1 + e)) * e + a * (1 - e)
 *    = a0 * e^3 + a * (1 - e) * (1 + e + e^2)
 *
 *  ...
 *
 * an = a0 * e^n + a * (1 - e) * (1 + e + ... + e^n-1) [1]
 *    = a0 * e^n + a * (1 - e) * (1 - e^n)/(1 - e)
 *    = a0 * e^n + a * (1 - e^n)
 *
 * [1] application of the geometric series:
 *
 *              n         1 - x^(n+1)
 *     S_n := \Sum x^i = -------------
 *             i=0          1 - x
 */
unsigned long
calc_load_n(unsigned long load, unsigned long exp,
	    unsigned long active, unsigned int n)
{
	return calc_load(load, fixed_power_int(exp, FSHIFT, n), active);
}

DEFINE_PER_CPU(struct kernel_stat, kstat);
DEFINE_PER_CPU(struct kernel_cpustat, kernel_cpustat) = {
#ifdef CONFIG_NO_HZ_COMMON
	.idle_sleeptime_seq = SEQCNT_ZERO(kernel_cpustat.idle_sleeptime_seq)
#endif
};

EXPORT_PER_CPU_SYMBOL(kstat);
EXPORT_PER_CPU_SYMBOL(kernel_cpustat);

#ifdef CONFIG_PARAVIRT
static inline u64 steal_ticks(u64 steal)
{
	if (unlikely(steal > NSEC_PER_SEC))
		return div_u64(steal, TICK_NSEC);

	return __iter_div_u64_rem(steal, TICK_NSEC, &steal);
}
#endif

#ifndef nsecs_to_cputime
# define nsecs_to_cputime(__nsecs)	nsecs_to_jiffies(__nsecs)
#endif

#if defined(CONFIG_NO_HZ_COMMON) && !defined(CONFIG_HAVE_VIRT_CPU_ACCOUNTING_IDLE)
/*
 * While the tick is stopped, idle time is accounted straight into cpustat by
 * kcpustat_dyntick_stop(). The same period is part of what the idle task is
 * about to bank here, so return how much of @ns to leave out. Anything that
 * does not fit is kept for the next time the idle task is accounted.
 */
static unsigned long dyntick_idle_overlap(unsigned long ns)
{
	struct kernel_cpustat *kc = kcpustat_this_cpu;
	unsigned long overlap;

	/* A tick during dyntick-idle has to leave out the period so far. */
	if (kc->idle_dyntick) {
		u64 now = ktime_get();

		if (now > kc->idle_dyntick_entry) {
			kc->idle_tick_overlap += now - kc->idle_dyntick_entry;
			kc->idle_dyntick_entry = now;
		}
	}

	overlap = min_t(u64, kc->idle_tick_overlap, ns);
	kc->idle_tick_overlap -= overlap;
	return overlap;
}
#else
static inline unsigned long dyntick_idle_overlap(unsigned long ns)
{
	return 0;
}
#endif

/*
 * On each tick, add the number of nanoseconds to the unbanked variables and
 * once one tick's worth has accumulated, account it allowing for accurate
 * sub-tick accounting and totals. Use the TICK_APPROX_NS to match the way we
 * deduct nanoseconds.
 */
static void pc_idle_time(struct rq *rq, struct task_struct *idle, unsigned long ns)
{
	u64 *cpustat = kcpustat_this_cpu->cpustat;
	unsigned long ticks;

	ns -= dyntick_idle_overlap(ns);
	if (atomic_read(&rq->nr_iowait) > 0) {
		rq->iowait_ns += ns;
		if (rq->iowait_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->iowait_ns);
			cpustat[CPUTIME_IOWAIT] += (__force u64)TICK_APPROX_NS * ticks;
			rq->iowait_ns %= JIFFY_NS;
		}
	} else {
		rq->idle_ns += ns;
		if (rq->idle_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->idle_ns);
			cpustat[CPUTIME_IDLE] += (__force u64)TICK_APPROX_NS * ticks;
			rq->idle_ns %= JIFFY_NS;
		}
	}
	acct_update_integrals(idle);
}

static void pc_system_time(struct rq *rq, struct task_struct *p,
			   int hardirq_offset, unsigned long ns)
{
	u64 *cpustat = kcpustat_this_cpu->cpustat;
	unsigned long ticks;

	p->stime_ns += ns;
	if (p->stime_ns >= JIFFY_NS) {
		ticks = NS_TO_JIFFIES(p->stime_ns);
		p->stime_ns %= JIFFY_NS;
		p->stime += (__force u64)TICK_APPROX_NS * ticks;
		account_group_system_time(p, TICK_APPROX_NS * ticks);
	}
	p->sched_time += ns;
	account_group_exec_runtime(p, ns);

	if (hardirq_count() - hardirq_offset) {
		rq->irq_ns += ns;
		if (rq->irq_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->irq_ns);
			cpustat[CPUTIME_IRQ] += (__force u64)TICK_APPROX_NS * ticks;
			rq->irq_ns %= JIFFY_NS;
		}
	} else if (in_serving_softirq() || this_cpu_ksoftirqd() == p) {
		/*
		 * ksoftirqd time does not get accounted in cpu_softirq_time, so
		 * it has to be handled separately here. Naming it explicitly
		 * also catches it between batches, where it has reenabled bh
		 * and in_serving_softirq() no longer holds - which is where the
		 * context switch that lands us here happens.
		 */
		rq->softirq_ns += ns;
		if (rq->softirq_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->softirq_ns);
			cpustat[CPUTIME_SOFTIRQ] += (__force u64)TICK_APPROX_NS * ticks;
			rq->softirq_ns %= JIFFY_NS;
		}
	} else {
		rq->system_ns += ns;
		if (rq->system_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->system_ns);
			cpustat[CPUTIME_SYSTEM] += (__force u64)TICK_APPROX_NS * ticks;
			rq->system_ns %= JIFFY_NS;
		}
	}
	acct_update_integrals(p);
}

static void pc_user_time(struct rq *rq, struct task_struct *p, unsigned long ns)
{
	u64 *cpustat = kcpustat_this_cpu->cpustat;
	unsigned long ticks;

	p->utime_ns += ns;
	if (p->utime_ns >= JIFFY_NS) {
		ticks = NS_TO_JIFFIES(p->utime_ns);
		p->utime_ns %= JIFFY_NS;
		p->utime += (__force u64)TICK_APPROX_NS * ticks;
		account_group_user_time(p, TICK_APPROX_NS * ticks);
	}
	p->sched_time += ns;
	account_group_exec_runtime(p, ns);

	if (task_nice(p) > 0 || idleprio_task(p)) {
		rq->nice_ns += ns;
		if (rq->nice_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->nice_ns);
			cpustat[CPUTIME_NICE] += (__force u64)TICK_APPROX_NS * ticks;
			rq->nice_ns %= JIFFY_NS;
		}
	} else {
		rq->user_ns += ns;
		if (rq->user_ns >= JIFFY_NS) {
			ticks = NS_TO_JIFFIES(rq->user_ns);
			cpustat[CPUTIME_USER] += (__force u64)TICK_APPROX_NS * ticks;
			rq->user_ns %= JIFFY_NS;
		}
	}
	acct_update_integrals(p);
}

/*
 * This is called on clock ticks.
 * Bank in p->sched_time the ns elapsed since the last tick or switch.
 * CPU scheduler quota accounting is also performed here in microseconds.
 */
static void update_cpu_clock_tick(struct rq *rq, struct task_struct *p)
{
	s64 account_ns = rq->niffies - p->last_ran;
	struct task_struct *idle = rq->idle;

	/* Accurate tick timekeeping */
	if (user_mode(get_irq_regs()))
		pc_user_time(rq, p, account_ns);
	else if (p != idle || (irq_count() != HARDIRQ_OFFSET)) {
		pc_system_time(rq, p, HARDIRQ_OFFSET, account_ns);
	} else
		pc_idle_time(rq, idle, account_ns);

	/* time_slice accounting is done in usecs to avoid overflow on 32bit */
	if (p->policy != SCHED_FIFO && p != idle)
		p->time_slice -= NS_TO_US(account_ns);

	p->last_ran = rq->niffies;
}

/*
 * This is called on context switches.
 * Bank in p->sched_time the ns elapsed since the last tick or switch.
 * CPU scheduler quota accounting is also performed here in microseconds.
 */
static void update_cpu_clock_switch(struct rq *rq, struct task_struct *p)
{
	s64 account_ns = rq->niffies - p->last_ran;
	struct task_struct *idle = rq->idle;

	/*
	 * Accurate subtick timekeeping. There is no interrupt frame to sample
	 * here the way update_cpu_clock_tick() samples one: the entry code has
	 * already restored the previous value by the time irqentry_exit()
	 * reaches preempt_schedule_irq(), and a task that called schedule()
	 * itself never had a frame at all. What can be said for certain is that
	 * a task which never executes user code cannot have spent this interval
	 * in userspace, so charge all of those as system time. Without this the
	 * whole of every kernel thread's runtime that lands between two ticks
	 * is booked as user time, which is how irq threads, kworkers and
	 * ksoftirqd end up carrying utime they cannot possibly have accrued.
	 *
	 * A user task that blocks in a syscall genuinely does split its
	 * interval between the two modes, and knowing where it crossed over
	 * needs timestamped user/kernel transitions - vtime - that MuQSS
	 * deliberately does not take. Those keep the historical assumption.
	 */
	if (p == idle)
		pc_idle_time(rq, idle, account_ns);
	else if (is_user_task(p))
		pc_user_time(rq, p, account_ns);
	else
		pc_system_time(rq, p, 0, account_ns);

	/* time_slice accounting is done in usecs to avoid overflow on 32bit */
	if (p->policy != SCHED_FIFO && p != idle)
		p->time_slice -= NS_TO_US(account_ns);
}

#ifdef CONFIG_MUQSS_IOTIME
/*
 * The CPU time current has consumed so far, for measuring how long a stretch
 * of work took the thread doing it.
 *
 * ->sched_time alone is not enough. It is banked at ticks and at context
 * switches, and a kworker's switches happen at the ends of a whole batch of
 * work items, so the delta across any one of them is usually a flat zero. The
 * unbanked remainder has to be added in, and that means reading a clock:
 * sched_clock_cpu() rather than rq->niffies, which is only refreshed under
 * the rq lock and would be stale by up to a tick here.
 *
 * niffies is monotonised forward of the raw clock, so last_ran can be ahead
 * of what we read and the remainder can come out negative. Drop it in that
 * case; it is bounded by the skew between the two and the banked figure is
 * still right.
 *
 * Interrupts are off across the read so the tick cannot land between taking
 * ->sched_time and taking ->last_ran and have the interval counted in both.
 * That also pins us to this CPU, which is what makes the subtraction a
 * same-clock one.
 */
u64 muqss_task_runtime_live(void)
{
	struct task_struct *p = current;
	unsigned long flags;
	s64 remainder;
	u64 ns, ran;

	local_irq_save(flags);
	ns = p->sched_time;
	ran = p->last_ran;
	remainder = sched_clock_cpu(smp_processor_id()) - ran;
	local_irq_restore(flags);

	if (likely(remainder > 0))
		ns += remainder;

	return ns;
}
#endif

/*
 * Return any ns on the sched_clock that have not yet been accounted in
 * @p in case that task is currently running.
 *
 * Called with task_rq_lock(p) held.
 */
static inline u64 do_task_delta_exec(struct task_struct *p, struct rq *rq)
{
	u64 ns = 0;

	/*
	 * Must be ->curr _and_ ->on_rq.  If dequeued, we would
	 * project cycles that may never be accounted to this
	 * thread, breaking clock_gettime().
	 */
	if (p == rq->curr && task_on_rq_queued(p)) {
		update_clocks(rq);
		ns = rq->niffies - p->last_ran;
	}

	return ns;
}

/*
 * Return accounted runtime for the task.
 * Return separately the current's pending runtime that have not been
 * accounted yet.
 */
unsigned long long task_sched_runtime(struct task_struct *p)
{
	struct rq_flags rf;
	struct rq *rq;
	u64 ns;

#if defined(CONFIG_64BIT) && defined(CONFIG_SMP)
	/*
	 * 64-bit doesn't need locks to atomically read a 64-bit value.
	 * So we have a optimisation chance when the task's delta_exec is 0.
	 * Reading ->on_cpu is racy, but this is ok.
	 *
	 * If we race with it leaving CPU, we'll take a lock. So we're correct.
	 * If we race with it entering CPU, unaccounted time is 0. This is
	 * indistinguishable from the read occurring a few cycles earlier.
	 * If we see ->on_cpu without ->on_rq, the task is leaving, and has
	 * been accounted, so we're correct here as well.
	 */
	if (!p->on_cpu || !task_on_rq_queued(p))
		return tsk_seruntime(p);
#endif

	rq = task_rq_lock(p, &rf);
	ns = p->sched_time + do_task_delta_exec(p, rq);
	task_rq_unlock(rq, p, &rf);

	return ns;
}

/*
 * Functions to test for when SCHED_ISO tasks have used their allocated
 * quota as real time scheduling and convert them back to SCHED_NORMAL. All
 * data is modified only by the local runqueue during sched_tick with
 * interrupts disabled.
 */

/*
 * Test if SCHED_ISO tasks have run longer than their alloted period as RT
 * tasks and set the refractory flag if necessary. There is 10% hysteresis
 * for unsetting the flag. 115/128 is ~90/100 as a fast shift instead of a
 * slow division.
 */
static inline void iso_tick(struct rq *rq)
{
	rq->iso_ticks = rq->iso_ticks * (ISO_PERIOD - 1) / ISO_PERIOD;
	rq->iso_ticks += 100;
	if (rq->iso_ticks > ISO_PERIOD * sched_iso_cpu) {
		rq->iso_refractory = true;
		if (unlikely(rq->iso_ticks > ISO_PERIOD * 100))
			rq->iso_ticks = ISO_PERIOD * 100;
	}
}

/* No SCHED_ISO task was running so decrease rq->iso_ticks */
static inline void no_iso_tick(struct rq *rq, int ticks)
{
	if (rq->iso_ticks > 0 || rq->iso_refractory) {
		rq->iso_ticks = rq->iso_ticks * (ISO_PERIOD - ticks) / ISO_PERIOD;
		if (rq->iso_ticks < ISO_PERIOD * (sched_iso_cpu * 115 / 128)) {
			rq->iso_refractory = false;
			if (unlikely(rq->iso_ticks < 0))
				rq->iso_ticks = 0;
		}
	}
}

/* This manages tasks that have run out of timeslice during a sched_tick */
static void task_running_tick(struct rq *rq)
{
	struct task_struct *p = rq->curr;

	/*
	 * If a SCHED_ISO task is running we increment the iso_ticks. In
	 * order to prevent SCHED_ISO tasks from causing starvation in the
	 * presence of true RT tasks we account those as iso_ticks as well.
	 */
	if (rt_task(p) || task_running_iso(p))
		iso_tick(rq);
	else
		no_iso_tick(rq, 1);

	/* SCHED_FIFO tasks never run out of timeslice. */
	if (p->policy == SCHED_FIFO)
		return;

	if (iso_task(p)) {
		if (task_running_iso(p)) {
			if (rq->iso_refractory) {
				/*
				 * SCHED_ISO task is running as RT and limit
				 * has been hit. Force it to reschedule as
				 * SCHED_NORMAL by zeroing its time_slice
				 */
				p->time_slice = 0;
			}
		} else if (!rq->iso_refractory) {
			/* Can now run again ISO. Reschedule to pick up prio */
			goto out_resched;
		}
	}

	/*
	 * Tasks that were scheduled in the first half of a tick are not
	 * allowed to run into the 2nd half of the next tick if they will
	 * run out of time slice in the interim. Otherwise, if they have
	 * less than RESCHED_US μs of time slice left they will be rescheduled.
	 * Dither is used as a backup for when hrexpiry is disabled or high res
	 * timers not configured in.
	 */
	if (p->time_slice - rq->dither >= RESCHED_US)
		return;
out_resched:
	rq_lock(rq);
	__set_tsk_resched(p);
	rq_unlock(rq);
}

static inline void task_tick(struct rq *rq)
{
	if (!rq_idle(rq))
		task_running_tick(rq);
	else if (rq->last_jiffy > rq->last_scheduler_tick)
		no_iso_tick(rq, rq->last_jiffy - rq->last_scheduler_tick);
}

#ifdef CONFIG_NO_HZ_FULL
/*
 * We can stop the timer tick any time highres timers are active since
 * we rely entirely on highres timeouts for task expiry rescheduling.
 */
static void sched_stop_tick(struct rq *rq, int cpu)
{
	if (!hrexpiry_enabled(rq))
		return;
	if (!tick_nohz_full_enabled())
		return;
	if (!tick_nohz_full_cpu(cpu))
		return;
	tick_nohz_dep_clear_cpu(cpu, TICK_DEP_BIT_SCHED);
}

static inline void sched_start_tick(struct rq *rq, int cpu)
{
	tick_nohz_dep_set_cpu(cpu, TICK_DEP_BIT_SCHED);
}

struct tick_work {
	int			cpu;
	atomic_t		state;
	struct delayed_work	work;
};
/* Values for ->state, see diagram below. */
#define TICK_SCHED_REMOTE_OFFLINE	0
#define TICK_SCHED_REMOTE_OFFLINING	1
#define TICK_SCHED_REMOTE_RUNNING	2

/*
 * State diagram for ->state:
 *
 *
 *          TICK_SCHED_REMOTE_OFFLINE
 *                    |   ^
 *                    |   |
 *                    |   | sched_tick_remote()
 *                    |   |
 *                    |   |
 *                    +--TICK_SCHED_REMOTE_OFFLINING
 *                    |   ^
 *                    |   |
 * sched_tick_start() |   | sched_tick_stop()
 *                    |   |
 *                    V   |
 *          TICK_SCHED_REMOTE_RUNNING
 *
 *
 * Other transitions get WARN_ON_ONCE(), except that sched_tick_remote()
 * and sched_tick_start() are happy to leave the state in RUNNING.
 */

static struct tick_work __percpu *tick_work_cpu;

static void sched_tick_remote(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct tick_work *twork = container_of(dwork, struct tick_work, work);
	int cpu = twork->cpu;
	struct rq *rq = cpu_rq(cpu);
	struct task_struct *curr;
	u64 delta;
	int os;

	/*
	 * Handle the tick only if it appears the remote CPU is running in full
	 * dynticks mode. The check is racy by nature, but missing a tick or
	 * having one too much is no big deal because the scheduler tick updates
	 * statistics and checks timeslices in a time-independent way, regardless
	 * of when exactly it is running.
	 */
	if (!tick_nohz_tick_stopped_cpu(cpu))
		goto out_requeue;

	rq_lock_irq(rq);
	if (cpu_is_offline(cpu))
		goto out_unlock;

	curr = rq->curr;
	update_rq_clock(rq);

	if (!is_idle_task(curr)) {
		/*
		 * Make sure the next tick runs within a reasonable
		 * amount of time.
		 */
		delta = rq_clock_task(rq) - curr->last_ran;
		WARN_ON_ONCE(delta > (u64)NSEC_PER_SEC * 3);
	}
	/*
	 * task_tick() takes the rq lock itself when it needs to force a
	 * reschedule so we must drop it here, keeping interrupts disabled
	 * to match the context it is called in from sched_tick().
	 */
	rq_unlock(rq);
	task_tick(rq);
	local_irq_enable();
	goto out_requeue;

out_unlock:
	rq_unlock_irq(rq, NULL);

out_requeue:

	/*
	 * Run the remote tick once per second (1Hz). This arbitrary
	 * frequency is large enough to avoid overload but short enough
	 * to keep scheduler internal stats reasonably up to date.  But
	 * first update state to reflect hotplug activity if required.
	 */
	os = atomic_fetch_add_unless(&twork->state, -1, TICK_SCHED_REMOTE_RUNNING);
	WARN_ON_ONCE(os == TICK_SCHED_REMOTE_OFFLINE);
	if (os == TICK_SCHED_REMOTE_RUNNING)
		queue_delayed_work(system_unbound_wq, dwork, HZ);
}

static void sched_tick_start(int cpu)
{
	struct tick_work *twork;
	int os;

	if (housekeeping_cpu(cpu, HK_TYPE_TICK))
		return;

	WARN_ON_ONCE(!tick_work_cpu);

	twork = per_cpu_ptr(tick_work_cpu, cpu);
	os = atomic_xchg(&twork->state, TICK_SCHED_REMOTE_RUNNING);
	WARN_ON_ONCE(os == TICK_SCHED_REMOTE_RUNNING);
	if (os == TICK_SCHED_REMOTE_OFFLINE) {
		twork->cpu = cpu;
		INIT_DELAYED_WORK(&twork->work, sched_tick_remote);
		queue_delayed_work(system_unbound_wq, &twork->work, HZ);
	}
}

#ifdef CONFIG_HOTPLUG_CPU
static void sched_tick_stop(int cpu)
{
	struct tick_work *twork;
	int os;

	if (housekeeping_cpu(cpu, HK_TYPE_TICK))
		return;

	WARN_ON_ONCE(!tick_work_cpu);

	twork = per_cpu_ptr(tick_work_cpu, cpu);
	/* There cannot be competing actions, but don't rely on stop-machine. */
	os = atomic_xchg(&twork->state, TICK_SCHED_REMOTE_OFFLINING);
	WARN_ON_ONCE(os != TICK_SCHED_REMOTE_RUNNING);
	/* Don't cancel, as this would mess up the state machine. */
}
#endif /* CONFIG_HOTPLUG_CPU */

int __init sched_tick_offload_init(void)
{
	tick_work_cpu = alloc_percpu(struct tick_work);
	BUG_ON(!tick_work_cpu);
	return 0;
}

#else /* !CONFIG_NO_HZ_FULL */
static inline void sched_stop_tick(struct rq *rq, int cpu) {}
static inline void sched_start_tick(struct rq *rq, int cpu) {}
static inline void sched_tick_start(int cpu) { }
static inline void sched_tick_stop(int cpu) { }
#endif

/*
 * This function gets called by the timer code, with HZ frequency.
 * We call it with interrupts disabled.
 */
void sched_tick(void)
{
	int cpu __maybe_unused = smp_processor_id();
	struct rq *rq = cpu_rq(cpu);

	arch_scale_freq_tick();
	sched_clock_tick();
	if (IS_ENABLED(CONFIG_PSI) && IS_ENABLED(CONFIG_IRQ_TIME_ACCOUNTING)) {
		/* Charge the executing task and serialize the per-CPU PSI update. */
		rq_lock(rq);
		psi_account_irqtime(rq, rq->curr, NULL);
		rq_unlock(rq);
	}
	update_clocks(rq);
	update_load_avg(rq, 0);
	update_cpu_clock_tick(rq, rq->curr);
	task_tick(rq);
	rq->last_scheduler_tick = rq->last_jiffy;
	rq->last_tick = rq->clock;
	perf_event_task_tick();
	if (rq->curr->flags & PF_WQ_WORKER)
		wq_worker_tick(rq->curr);
	sched_stop_tick(rq, cpu);
}

#if defined(CONFIG_PREEMPTION) && (defined(CONFIG_DEBUG_PREEMPT) || \
				defined(CONFIG_TRACE_PREEMPT_TOGGLE))
/*
 * If the value passed in is equal to the current preempt count
 * then we just disabled preemption. Start timing the latency.
 */
static inline void preempt_latency_start(int val)
{
	if (preempt_count() == val) {
		unsigned long ip = get_lock_parent_ip();
#ifdef CONFIG_DEBUG_PREEMPT
		current->preempt_disable_ip = ip;
#endif
		trace_preempt_off(CALLER_ADDR0, ip);
	}
}

void preempt_count_add(int val)
{
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Underflow?
	 *
	 * Cannot detect underflow based on the current preempt_count() value
	 * if using HAS_SEPARATE_PREEMPT_RESCHED_BITS because preempt count takes all 32
	 * bits.
	 */
	if (!IS_ENABLED(CONFIG_HAS_SEPARATE_PREEMPT_RESCHED_BITS) &&
	    DEBUG_LOCKS_WARN_ON((preempt_count() < 0)))
		return;
#endif
	__preempt_count_add(val);
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Spinlock count overflowing soon?
	 */
	DEBUG_LOCKS_WARN_ON((preempt_count() & PREEMPT_MASK) >=
				PREEMPT_MASK - 10);
#endif
	preempt_latency_start(val);
}
EXPORT_SYMBOL(preempt_count_add);
NOKPROBE_SYMBOL(preempt_count_add);

/*
 * If the value passed in equals to the current preempt count
 * then we just enabled preemption. Stop timing the latency.
 */
static inline void preempt_latency_stop(int val)
{
	if (preempt_count() == val)
		trace_preempt_on(CALLER_ADDR0, get_lock_parent_ip());
}

void preempt_count_sub(int val)
{
#ifdef CONFIG_DEBUG_PREEMPT
	/*
	 * Underflow?
	 */
	unsigned int uval = val;
	unsigned int pc = preempt_count();

	if (DEBUG_LOCKS_WARN_ON(pc - uval > pc))
		return;
	/*
	 * Is the spinlock portion underflowing?
	 */
	if (DEBUG_LOCKS_WARN_ON((val < PREEMPT_MASK) &&
			!(preempt_count() & PREEMPT_MASK)))
		return;
#endif

	preempt_latency_stop(val);
	__preempt_count_sub(val);
}
EXPORT_SYMBOL(preempt_count_sub);
NOKPROBE_SYMBOL(preempt_count_sub);

#else
static inline void preempt_latency_start(int val) { }
static inline void preempt_latency_stop(int val) { }
#endif

static inline unsigned long get_preempt_disable_ip(struct task_struct *p)
{
#ifdef CONFIG_DEBUG_PREEMPT
	return p->preempt_disable_ip;
#else
	return 0;
#endif
}

/*
 * The time_slice is only refilled when it is empty and that is when we set a
 * new deadline. Make sure update_clocks has been called recently to update
 * rq->niffies.
 */
static void time_slice_expired(struct task_struct *p, struct rq *rq)
{
	p->time_slice = timeslice();
	/*
	 * This assignment is absolute, so the charge has to be folded in here
	 * rather than left to enqueue_task(), or expiry would reset the task
	 * to an uncharged baseline.
	 */
	p->deadline = rq->niffies + task_deadline_diff(p) +
		      consume_task_penalty(p);
#ifdef CONFIG_SMT_NICE
	if (!p->mm)
		p->smt_bias = 0;
	else if (rt_task(p))
		p->smt_bias = 1 << 30;
	else if (task_running_iso(p))
		p->smt_bias = 1 << 29;
	else if (idleprio_task(p)) {
		if (task_running_idle(p))
			p->smt_bias = 0;
		else
			p->smt_bias = 1;
	} else if (--p->smt_bias < 1)
		p->smt_bias = MAX_PRIO - p->static_prio;
#endif
}

/*
 * Timeslices below RESCHED_US are considered as good as expired as there's no
 * point rescheduling when there's so little time left. SCHED_BATCH tasks
 * have been flagged be not latency sensitive and likely to be fully CPU
 * bound so every time they're rescheduled they have their time_slice
 * refilled, but get a new later deadline to have little effect on
 * SCHED_NORMAL tasks.

 */
static inline void check_deadline(struct task_struct *p, struct rq *rq)
{
	if (p->time_slice < RESCHED_US || batch_task(p))
		time_slice_expired(p, rq);
}

/*
 * Task selection with skiplists is a simple matter of picking off the first
 * task in the sorted list, an O(1) operation. The lookup is amortised O(1)
 * being bound to the number of processors.
 *
 * Runqueues are selectively locked based on their unlocked data and then
 * unlocked if not needed. At most 3 locks will be held at any time and are
 * released as soon as they're no longer needed. All balancing between CPUs
 * is thus done here in an extremely simple first come best fit manner.
 *
 * This iterates over runqueues in cache locality order. In interactive mode
 * it iterates over all CPUs and finds the task with the best key/deadline.
 * In non-interactive mode it will only take a task if it's from the current
 * runqueue or a runqueue with more tasks than the current one with a better
 * key/deadline.
 *
 * If this CPU is busy, meaning the task it was running can carry on, tasks that
 * an idle CPU is about to pick up are left for it. Taking one would only preempt
 * our own task, leaving the idle CPU to pull that instead.
 */
#ifdef CONFIG_SMP
static inline struct task_struct
*earliest_deadline_task(struct rq *rq, int cpu, struct task_struct *idle,
			bool busy)
{
	struct rq *locked = NULL, *chosen = NULL;
	struct task_struct *edt = idle;
	int i, best_entries = 0;
	u64 best_key = ~0ULL;

	for (i = 0; i < total_runqueues; i++) {
		skiplist *sl = rq->sl_order[i];
		struct rq *other_rq = NULL;
		skiplist_node *next;
		int entries;

		entries = READ_ONCE(sl->entries);
		/*
		 * Check for queued entres lockless first. The local runqueue
		 * is locked so entries will always be accurate.
		 */
		if (!sched_interactive) {
			/*
			 * Don't reschedule balance across nodes unless the CPU
			 * is idle. Non-interactive needs the rq: cpu is read
			 * before the entries filter.
			 */
			other_rq = rq_order(rq, i);
			if (edt != idle && rq->cpu_locality[other_rq->cpu] > LOCALITY_SMP)
				break;
			if (entries <= best_entries)
				continue;
		} else if (!entries)
			continue;

		/* if (i) implies other_rq != rq */
		if (i) {
			/* Check for best id queued lockless first */
			if (READ_ONCE(sl->best_key) >= best_key)
				continue;

			other_rq = rq_order(rq, i);
			if (unlikely(!trylock_rq(rq, other_rq)))
				continue;

			/* Need to reevaluate entries after locking */
			entries = sl->entries;
			if (unlikely(!entries)) {
				unlock_rq(other_rq);
				continue;
			}
		}

		next = sl->header;
		/*
		 * In interactive mode we check beyond the best entry on other
		 * runqueues if we can't get the best for smt or affinity
		 * reasons.
		 */
		while ((next = next->next[0]) != sl->header) {
			struct task_struct *p;
			u64 key = next->key;

			/* Reevaluate key after locking */
			if (key >= best_key)
				break;

			p = container_of(next, struct task_struct, node);
			if (!smt_schedule(p, rq)) {
				if (i && !sched_interactive)
					break;
				continue;
			}

			if (sched_other_cpu(p, cpu)) {
				if (sched_interactive || !i)
					continue;
				break;
			}

			if (busy && idle_cpu_pending(p, rq)) {
				if (sched_interactive || !i)
					continue;
				break;
			}
			/* Make sure affinity is ok */
			if (i) {
				/* From this point on p is the best so far */
				if (locked)
					unlock_rq(locked);
				chosen = locked = other_rq;
			}
			best_entries = entries;
			best_key = key;
			edt = p;
			break;
		}
		/* rq->preempting is a hint only as the state may have changed
		 * since it was set with the resched call but if we have met
		 * the condition we can break out here. */
		if (edt == rq->preempting)
			break;
		if (i && other_rq != chosen)
			unlock_rq(other_rq);
	}

	if (likely(edt != idle))
		take_task(rq, cpu, edt);

	if (locked)
		unlock_rq(locked);

	rq->preempting = NULL;

	return edt;
}
#else /* CONFIG_SMP */
static inline struct task_struct
*earliest_deadline_task(struct rq *rq, int cpu, struct task_struct *idle,
			bool busy)
{
	struct task_struct *edt;

	if (unlikely(!rq->sl->entries))
		return idle;
	edt = container_of(rq->node->next[0], struct task_struct, node);
	take_task(rq, cpu, edt);
	return edt;
}
#endif /* CONFIG_SMP */

/*
 * Print scheduling while atomic bug:
 */
static noinline void __schedule_bug(struct task_struct *prev)
{
	/* Save this before calling printk(), since that will clobber it */
	unsigned long preempt_disable_ip = get_preempt_disable_ip(current);

	if (oops_in_progress)
		return;

	printk(KERN_ERR "BUG: scheduling while atomic: %s/%d/0x%08x\n",
		prev->comm, prev->pid, preempt_count());

	debug_show_held_locks(prev);
	print_modules();
	if (irqs_disabled())
		print_irqtrace_events(prev);
	if (IS_ENABLED(CONFIG_DEBUG_PREEMPT)
	    && in_atomic_preempt_off()) {
		pr_err("Preemption disabled at:");
		print_ip_sym(KERN_ERR, preempt_disable_ip);
	}
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}

/*
 * Various schedule()-time debugging checks and statistics:
 */
static inline void schedule_debug(struct task_struct *prev, bool preempt)
{
#ifdef CONFIG_SCHED_STACK_END_CHECK
	if (task_stack_end_corrupted(prev))
		panic("corrupted stack end detected inside scheduler\n");

	if (task_scs_end_corrupted(prev))
		panic("corrupted shadow stack detected inside scheduler\n");
#endif

#ifdef CONFIG_DEBUG_ATOMIC_SLEEP
	if (!preempt && prev->__state && prev->non_block_count) {
		printk(KERN_ERR "BUG: scheduling in a non-blocking section: %s/%d/%i\n",
			prev->comm, prev->pid, prev->non_block_count);
		dump_stack();
		add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
	}
#endif

	if (unlikely(in_atomic_preempt_off())) {
		__schedule_bug(prev);
		preempt_count_set(PREEMPT_DISABLED);
	}
	rcu_sleep_check();
	SCHED_WARN_ON(ct_state() == CT_STATE_USER);

	profile_hit(SCHED_PROFILING, __builtin_return_address(0));

	schedstat_inc(this_rq()->sched_count);
}

/*
 * The currently running task's information is all stored in rq local data
 * which is only modified by the local CPU.
 */
static inline void set_rq_task(struct rq *rq, struct task_struct *p)
{
	if (p == rq->idle || p->policy == SCHED_FIFO)
		hrexpiry_clear(rq);
	else
		hrexpiry_start(rq, US_TO_NS(p->time_slice));
	if (rq->clock - rq->last_tick > HALF_JIFFY_NS)
		rq->dither = 0;
	else
		rq->dither = rq_dither(rq);

	rq->rq_deadline = p->deadline;
	rq->rq_prio = p->prio;
#ifdef CONFIG_SMT_NICE
	rq->rq_mm = p->mm;
	rq->rq_smt_bias = p->smt_bias;
#endif
}

#ifdef CONFIG_SMT_NICE
static void check_no_siblings(struct rq __maybe_unused *this_rq) {}
static void wake_no_siblings(struct rq __maybe_unused *this_rq) {}
static void (*check_siblings)(struct rq *this_rq) = &check_no_siblings;
static void (*wake_siblings)(struct rq *this_rq) = &wake_no_siblings;

/*
 * SMT topology masks retain offline siblings. Both sibling passes must only
 * reschedule active CPUs, otherwise they can set NEED_RESCHED on an idle task
 * that is entering the CPU-dead path. __schedule() calls these with interrupts
 * disabled, so sched_cpu_deactivate()'s synchronize_rcu() drains any pass that
 * saw the CPU active before it proceeds with offlining.
 *
 * Decide whether siblings should continue running or be descheduled.
 */
static void check_smt_siblings(struct rq *this_rq)
{
	int other_cpu;

	for_each_cpu_and(other_cpu, &this_rq->thread_mask, cpu_active_mask) {
		struct task_struct *p;
		struct rq *rq;

		rq = cpu_rq(other_cpu);
		if (rq_idle(rq))
			continue;
		p = rq->curr;
		if (!smt_schedule(p, this_rq))
			resched_curr(rq);
	}
}

static void wake_smt_siblings(struct rq *this_rq)
{
	int other_cpu;

	for_each_cpu_and(other_cpu, &this_rq->thread_mask, cpu_active_mask) {
		struct rq *rq;

		rq = cpu_rq(other_cpu);
		if (rq_idle(rq))
			resched_idle(rq);
	}
}
#else
static void check_siblings(struct rq __maybe_unused *this_rq) {}
static void wake_siblings(struct rq __maybe_unused *this_rq) {}
#endif

/*
 * schedule() is the main scheduler function.
 *
 * The main means of driving the scheduler and thus entering this function are:
 *
 *   1. Explicit blocking: mutex, semaphore, waitqueue, etc.
 *
 *   2. TIF_NEED_RESCHED flag is checked on interrupt and userspace return
 *      paths. For example, see arch/x86/entry_64.S.
 *
 *      To drive preemption between tasks, the scheduler sets the flag in timer
 *      interrupt handler sched_tick().
 *
 *   3. Wakeups don't really cause entry into schedule(). They add a
 *      task to the run-queue and that's it.
 *
 *      Now, if the new task added to the run-queue preempts the current
 *      task, then the wakeup sets TIF_NEED_RESCHED and schedule() gets
 *      called on the nearest possible occasion:
 *
 *       - If the kernel is preemptible (CONFIG_PREEMPTION=y):
 *
 *         - in syscall or exception context, at the next outmost
 *           preempt_enable(). (this might be as soon as the wake_up()'s
 *           spin_unlock()!)
 *
 *         - in IRQ context, return from interrupt-handler to
 *           preemptible context
 *
 *       - If the kernel is not preemptible (CONFIG_PREEMPTION is not set)
 *         then at the next:
 *
 *          - cond_resched() call
 *          - explicit schedule() call
 *          - return from syscall or exception to user-space
 *          - return from interrupt-handler to user-space
 *
 * WARNING: must be called with preemption disabled!
 */
#define SM_IDLE			(-1)
#define SM_NONE			0
#define SM_PREEMPT		1
#define SM_RTLOCK_WAIT		2

static void __sched notrace __schedule(int sched_mode)
{
	struct task_struct *prev, *next, *idle;
	unsigned long *switch_count;
	unsigned long prev_state;
	bool deactivate = false;
	struct rq *rq;
	u64 niffies;
	int cpu;
	/*
	 * On PREEMPT_RT, SM_RTLOCK_WAIT is noted as a preemption by
	 * schedule_debug() and RCU. Task-state changes still treat
	 * only SM_PREEMPT as preemption so a sleeping lock wait can
	 * deactivate.
	 */
	bool preempt = sched_mode > SM_NONE;

	cpu = smp_processor_id();
	rq = cpu_rq(cpu);
	prev = rq->curr;
	idle = rq->idle;

	schedule_debug(prev, preempt);

	klp_sched_try_switch(prev);

	local_irq_disable();
	rcu_note_context_switch(preempt);

	/*
	 * Make sure that signal_pending_state()->signal_pending() below
	 * can't be reordered with __set_current_state(TASK_INTERRUPTIBLE)
	 * done by the caller to avoid the race with signal_wake_up():
	 *
	 * __set_current_state(@state)		signal_wake_up()
	 * schedule()				  set_tsk_thread_flag(p, TIF_SIGPENDING)
	 *					  wake_up_state(p, state)
	 *   LOCK rq->lock			    LOCK p->pi_state
	 *   smp_mb__after_spinlock()		    smp_mb__after_spinlock()
	 *     if (signal_pending_state())	    if (p->__state & @state)
	 *
	 * Also, the membarrier system call requires a full memory barrier
	 * after coming from user-space, before storing to rq->curr.
	 */
	rq_lock(rq);
	smp_mb__after_spinlock();
#ifdef CONFIG_SMP
	if (rq->preempt) {
		/*
		 * Make sure resched_curr hasn't triggered a preemption
		 * locklessly on a task that has since scheduled away. Spurious
		 * wakeup of idle is okay though.
		 */
		if (unlikely(sched_mode == SM_PREEMPT && prev != idle &&
			     !test_tsk_need_resched(prev))) {
			rq->preempt = NULL;
			clear_preempt_need_resched();
			rq_unlock_irq(rq, NULL);
			return;
		}
		rq->preempt = NULL;
	}
	migrate_disable_switch(rq, prev);
#endif

	/*
	 * Defer hrexpiry start/cancel until we leave __schedule so we do not
	 * thrash the oneshot clockevent under the rq lock (mainline hrtick).
	 */
	hrexpiry_schedule_enter(rq);

	switch_count = &prev->nivcsw;

	/* Task state changes only consider SM_PREEMPT as preemption */
	preempt = sched_mode == SM_PREEMPT;

	/*
	 * We must load prev->__state once (task_struct::state is volatile), such
	 * that:
	 *
	 *  - we form a control dependency vs deactivate_task() below.
	 *  - ptrace_{,un}freeze_traced() can change ->state underneath us.
	 */
	prev_state = prev->__state;
	if (!preempt && prev_state) {
		if (signal_pending_state(prev_state, prev)) {
			prev->__state = TASK_RUNNING;
		} else {
			prev->sched_contributes_to_load =
				(prev_state & TASK_UNINTERRUPTIBLE) &&
				!(prev_state & TASK_NOLOAD) &&
				!(prev_state & TASK_FROZEN);

			if (prev->sched_contributes_to_load)
				rq->nr_uninterruptible++;

			/*
			 * __schedule()			ttwu()
			 *   prev_state = prev->__state;    if (p->on_rq && ...)
			 *   if (prev_state)		    goto out;
			 *     p->on_rq = 0;		  smp_acquire__after_ctrl_dep();
			 *				  p->__state = TASK_WAKING
			 *
			 * Where __schedule() and ttwu() have matching control dependencies.
			 *
			 * After this, schedule() must not care about p->__state any more.
			 */
			deactivate = true;

			if (prev->in_iowait) {
				atomic_inc(&rq->nr_iowait);
				delayacct_blkio_start();
			}
		}
		switch_count = &prev->nvcsw;
	}

	/*
	 * Store the niffy value here for use by the next task's last_ran
	 * below to avoid losing niffies due to update_clocks being called
	 * again after this point.
	 */
	update_clocks(rq);
	niffies = rq->niffies;
	update_cpu_clock_switch(rq, prev);

	clear_tsk_need_resched(prev);
	clear_preempt_need_resched();

	if (idle != prev) {
		check_deadline(prev, rq);
		return_task(prev, rq, cpu, deactivate);
	}

	next = earliest_deadline_task(rq, cpu, idle, prev != idle && !deactivate);
	if (likely(next->prio != PRIO_LIMIT))
		clear_cpuidle_map(cpu);
	else {
#ifdef CONFIG_SMP
		if (prev != idle) {
			update_clocks(rq);
			WRITE_ONCE(rq->idle_niffy, rq->niffies);
		}
#endif
		set_cpuidle_map(cpu);
		update_load_avg(rq, 0);
	}

	set_rq_task(rq, next);
	next->last_ran = niffies;

	if (likely(prev != next)) {
		/*
		 * Don't reschedule an idle task or deactivated tasks
		 */
		if (prev == idle)
			inc_nr_running(rq);
		else if (!deactivate)
			resched_suitable_idle(prev);
		/*
		 * The task on the CPU is not on the skiplist, so it holds a
		 * count of its own on top of the queued ones. nr_running only
		 * changes when that slot is created or destroyed - i.e. on the
		 * idle transitions above and below - but rt_nr_running also
		 * depends on *which* task holds it, so hand it over on every
		 * switch. Leaving that to the idle transitions leaked a count
		 * on every rt -> non-rt switch and underflowed on the reverse.
		 */
		if (prev != idle && rt_task(prev))
			rq->rt_nr_running--;
		if (next != idle && rt_task(next))
			rq->rt_nr_running++;
		if (unlikely(next == idle)) {
			dec_nr_running(rq);
			wake_siblings(rq);
		} else
			check_siblings(rq);
		rq->nr_switches++;
		/*
		 * RCU users of rcu_dereference(rq->curr) may not see
		 * changes to task_struct made by pick_next_task().
		 */
		RCU_INIT_POINTER(rq->curr, next);
		/*
		 * The membarrier system call requires each architecture
		 * to have a full memory barrier after updating
		 * rq->curr, before returning to user-space.
		 *
		 * Here are the schemes providing that barrier on the
		 * various architectures:
		 * - mm ? switch_mm() : mmdrop() for x86, s390, sparc, PowerPC.
		 *   switch_mm() rely on membarrier_arch_switch_mm() on PowerPC.
		 * - finish_lock_switch() for weakly-ordered
		 *   architectures where spin_unlock is a full barrier,
		 * - switch_to() for arm64 (weakly-ordered, spin_unlock
		 *   is a RELEASE barrier),
		 */
		++*switch_count;

		psi_account_irqtime(rq, prev, next);
		psi_sched_switch(prev, next, !task_on_rq_queued(prev));

		trace_sched_switch(preempt, prev, next, prev->__state);
		context_switch(rq, prev, next); /* unlocks the rq via finish_lock_switch */
	} else {
		check_siblings(rq);
		hrexpiry_schedule_exit(rq);
		rq_unlock(rq);
		local_irq_enable();
	}
}

void __noreturn do_task_dead(void)
{
	/* Causes final put_task_struct in finish_task_switch(). */
	set_special_state(TASK_DEAD);

	/* Tell freezer to ignore us: */
	current->flags |= PF_NOFREEZE;
	__schedule(SM_NONE);
	BUG();

	/* Avoid "noreturn function does return" - but don't continue if BUG() is a NOP: */
	for (;;)
		cpu_relax();
}

static inline void sched_submit_work(struct task_struct *tsk)
{
	unsigned int task_flags;

	if (!tsk->__state)
		return;

	task_flags = tsk->flags;
	/*
	 * If a worker went to sleep, notify and ask workqueue whether
	 * it wants to wake up a task to maintain concurrency.
	 * As this function is called inside the schedule() context,
	 * we disable preemption to avoid it calling schedule() again
	 * in the possible wakeup of a kworker and because wq_worker_sleeping()
	 * requires it.
	 */
	if (task_flags & (PF_WQ_WORKER | PF_IO_WORKER)) {
		preempt_disable();
		if (task_flags & PF_WQ_WORKER)
			wq_worker_sleeping(tsk);
		else
			io_wq_worker_sleeping(tsk);
		preempt_enable_no_resched();
	}

	if (tsk->pi_blocked_on)
		return;

	/*
	 * If we are going to sleep and we have plugged IO queued,
	 * make sure to submit it to avoid deadlocks.
	 */
	blk_flush_plug(tsk->plug, true);
}

static inline void sched_update_worker(struct task_struct *tsk)
{
	if (tsk->flags & (PF_WQ_WORKER | PF_IO_WORKER)) {
		if (tsk->flags & PF_WQ_WORKER)
			wq_worker_running(tsk);
		else
			io_wq_worker_running(tsk);
	}
}

static __always_inline void __schedule_loop(int sched_mode)
{
	do {
		preempt_disable();
		__schedule(sched_mode);
		sched_preempt_enable_no_resched();
	} while (need_resched());
}

asmlinkage __visible void __sched schedule(void)
{
	struct task_struct *tsk = current;

#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(!tsk->sched_rt_mutex);
#endif
	sched_submit_work(tsk);
	__schedule_loop(SM_NONE);
	sched_update_worker(tsk);
}

EXPORT_SYMBOL(schedule);

/*
 * synchronize_rcu_tasks() makes sure that no task is stuck in preempted
 * state (have scheduled out non-voluntarily) by making sure that all
 * tasks have either left the run queue or have gone into user space.
 * As idle tasks do not do either, they must not ever be preempted
 * (schedule out non-voluntarily).
 *
 * schedule_idle() is similar to schedule_preempt_disable() except that it
 * never enables preemption because it does not call sched_submit_work().
 */
void __sched schedule_idle(void)
{
	/*
	 * As this skips calling sched_submit_work(), which the idle task does
	 * regardless because that function is a nop when the task is in a
	 * TASK_RUNNING state, make sure this isn't used someplace that the
	 * current task can be in any other state. Note, idle is always in the
	 * TASK_RUNNING state.
	 */
	WARN_ON_ONCE(current->__state);
	do {
		__schedule(SM_IDLE);
	} while (need_resched());
}

#if defined(CONFIG_CONTEXT_TRACKING) && !defined(CONFIG_HAVE_CONTEXT_TRACKING_OFFSTACK)
asmlinkage __visible void __sched schedule_user(void)
{
	/*
	 * If we come here after a random call to set_need_resched(),
	 * or we have been woken up remotely but the IPI has not yet arrived,
	 * we haven't yet exited the RCU idle mode. Do it here manually until
	 * we find a better solution.
	 *
	 * NB: There are buggy callers of this function.  Ideally we
	 * should warn if prev_state != IN_USER, but that will trigger
	 * too frequently to make sense yet.
	 */
	enum ctx_state prev_state = exception_enter();
	schedule();
	exception_exit(prev_state);
}
#endif

/**
 * schedule_preempt_disabled - called with preemption disabled
 *
 * Returns with preemption disabled. Note: preempt_count must be 1
 */
void __sched schedule_preempt_disabled(void)
{
	sched_preempt_enable_no_resched();
	schedule();
	preempt_disable();
}

#ifdef CONFIG_PREEMPT_RT
void __sched notrace schedule_rtlock(void)
{
	__schedule_loop(SM_RTLOCK_WAIT);
}
NOKPROBE_SYMBOL(schedule_rtlock);
#endif

static void __sched notrace preempt_schedule_common(void)
{
	do {
		/*
		 * Because the function tracer can trace preempt_count_sub()
		 * and it also uses preempt_enable/disable_notrace(), if
		 * NEED_RESCHED is set, the preempt_enable_notrace() called
		 * by the function tracer will call this function again and
		 * cause infinite recursion.
		 *
		 * Preemption must be disabled here before the function
		 * tracer can trace. Break up preempt_disable() into two
		 * calls. One to disable preemption without fear of being
		 * traced. The other to still record the preemption latency,
		 * which can also be traced by the function tracer.
		 */
		preempt_disable_notrace();
		preempt_latency_start(1);
		__schedule(SM_PREEMPT);
		preempt_latency_stop(1);
		preempt_enable_no_resched_notrace();

		/*
		 * Check again in case we missed a preemption opportunity
		 * between schedule and now.
		 */
	} while (need_resched());
}

#ifdef CONFIG_PREEMPTION
/*
 * This is the entry point to schedule() from in-kernel preemption
 * off of preempt_enable.
 */
asmlinkage __visible void __sched notrace preempt_schedule(void)
{
	/*
	 * If there is a non-zero preempt_count or interrupts are disabled,
	 * we do not want to preempt the current task. Just return..
	 */
	if (likely(!preemptible()))
		return;

	preempt_schedule_common();
}
NOKPROBE_SYMBOL(preempt_schedule);
EXPORT_SYMBOL(preempt_schedule);

#ifdef CONFIG_PREEMPT_DYNAMIC
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
#  ifndef preempt_schedule_dynamic_enabled
#   define preempt_schedule_dynamic_enabled	preempt_schedule
#   define preempt_schedule_dynamic_disabled	NULL
#  endif
DEFINE_STATIC_CALL(preempt_schedule, preempt_schedule_dynamic_enabled);
EXPORT_STATIC_CALL_TRAMP(preempt_schedule);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_TRUE(sk_dynamic_preempt_schedule);
void __sched notrace dynamic_preempt_schedule(void)
{
	if (!static_branch_unlikely(&sk_dynamic_preempt_schedule))
		return;
	preempt_schedule();
}
NOKPROBE_SYMBOL(dynamic_preempt_schedule);
EXPORT_SYMBOL(dynamic_preempt_schedule);
# endif
#endif


/**
 * preempt_schedule_notrace - preempt_schedule called by tracing
 *
 * The tracing infrastructure uses preempt_enable_notrace to prevent
 * recursion and tracing preempt enabling caused by the tracing
 * infrastructure itself. But as tracing can happen in areas coming
 * from userspace or just about to enter userspace, a preempt enable
 * can occur before user_exit() is called. This will cause the scheduler
 * to be called when the system is still in usermode.
 *
 * To prevent this, the preempt_enable_notrace will use this function
 * instead of preempt_schedule() to exit user context if needed before
 * calling the scheduler.
 */
asmlinkage __visible void __sched notrace preempt_schedule_notrace(void)
{
	enum ctx_state prev_ctx;

	if (likely(!preemptible()))
		return;

	do {
		/*
		 * Because the function tracer can trace preempt_count_sub()
		 * and it also uses preempt_enable/disable_notrace(), if
		 * NEED_RESCHED is set, the preempt_enable_notrace() called
		 * by the function tracer will call this function again and
		 * cause infinite recursion.
		 *
		 * Preemption must be disabled here before the function
		 * tracer can trace. Break up preempt_disable() into two
		 * calls. One to disable preemption without fear of being
		 * traced. The other to still record the preemption latency,
		 * which can also be traced by the function tracer.
		 */
		preempt_disable_notrace();
		preempt_latency_start(1);
		/*
		 * Needs preempt disabled in case user_exit() is traced
		 * and the tracer calls preempt_enable_notrace() causing
		 * an infinite recursion.
		 */
		prev_ctx = exception_enter();
		__schedule(SM_PREEMPT);
		exception_exit(prev_ctx);

		preempt_latency_stop(1);
		preempt_enable_no_resched_notrace();
	} while (need_resched());
}
EXPORT_SYMBOL_GPL(preempt_schedule_notrace);

#ifdef CONFIG_PREEMPT_DYNAMIC
# if defined(CONFIG_HAVE_PREEMPT_DYNAMIC_CALL)
#  ifndef preempt_schedule_notrace_dynamic_enabled
#   define preempt_schedule_notrace_dynamic_enabled	preempt_schedule_notrace
#   define preempt_schedule_notrace_dynamic_disabled	NULL
#  endif
DEFINE_STATIC_CALL(preempt_schedule_notrace, preempt_schedule_notrace_dynamic_enabled);
EXPORT_STATIC_CALL_TRAMP(preempt_schedule_notrace);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_TRUE(sk_dynamic_preempt_schedule_notrace);
void __sched notrace dynamic_preempt_schedule_notrace(void)
{
	if (!static_branch_unlikely(&sk_dynamic_preempt_schedule_notrace))
		return;
	preempt_schedule_notrace();
}
NOKPROBE_SYMBOL(dynamic_preempt_schedule_notrace);
EXPORT_SYMBOL(dynamic_preempt_schedule_notrace);
# endif
#endif

#endif /* CONFIG_PREEMPTION */

#ifdef CONFIG_PREEMPT_DYNAMIC
/*
 * These aliases sit beside __cond_resched() in core.c, which MuQSS.c defines
 * much further down; declare them here so sched_dynamic_update() can see them.
 */
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
#  define cond_resched_dynamic_enabled		__cond_resched
#  define cond_resched_dynamic_disabled		((void *)&__static_call_return0)
#  define might_resched_dynamic_enabled		__cond_resched
#  define might_resched_dynamic_disabled	((void *)&__static_call_return0)
# endif
#endif

#ifdef CONFIG_PREEMPT_DYNAMIC

# ifdef CONFIG_GENERIC_IRQ_ENTRY
#  include <linux/irq-entry-common.h>
# endif

/*
 * SC:cond_resched
 * SC:might_resched
 * SC:preempt_schedule
 * SC:preempt_schedule_notrace
 * SC:irqentry_exit_cond_resched
 *
 *
 * NONE:
 *   cond_resched               <- __cond_resched
 *   might_resched              <- RET0
 *   preempt_schedule           <- NOP
 *   preempt_schedule_notrace   <- NOP
 *   irqentry_exit_cond_resched <- NOP
 *   dynamic_preempt_lazy       <- false
 *
 * VOLUNTARY:
 *   cond_resched               <- __cond_resched
 *   might_resched              <- __cond_resched
 *   preempt_schedule           <- NOP
 *   preempt_schedule_notrace   <- NOP
 *   irqentry_exit_cond_resched <- NOP
 *   dynamic_preempt_lazy       <- false
 *
 * FULL:
 *   cond_resched               <- RET0
 *   might_resched              <- RET0
 *   preempt_schedule           <- preempt_schedule
 *   preempt_schedule_notrace   <- preempt_schedule_notrace
 *   irqentry_exit_cond_resched <- irqentry_exit_cond_resched
 *   dynamic_preempt_lazy       <- false
 *
 * LAZY:
 *   cond_resched               <- RET0
 *   might_resched              <- RET0
 *   preempt_schedule           <- preempt_schedule
 *   preempt_schedule_notrace   <- preempt_schedule_notrace
 *   irqentry_exit_cond_resched <- irqentry_exit_cond_resched
 *   dynamic_preempt_lazy       <- true
 */

enum {
	preempt_dynamic_undefined = -1,
	preempt_dynamic_none,
	preempt_dynamic_voluntary,
	preempt_dynamic_full,
	preempt_dynamic_lazy,
};

int preempt_dynamic_mode = preempt_dynamic_undefined;

int sched_dynamic_mode(const char *str)
{
# if !(defined(CONFIG_PREEMPT_RT) || defined(CONFIG_ARCH_HAS_PREEMPT_LAZY))
	if (!strcmp(str, "none"))
		return preempt_dynamic_none;

	if (!strcmp(str, "voluntary"))
		return preempt_dynamic_voluntary;
# endif

	if (!strcmp(str, "full"))
		return preempt_dynamic_full;

# ifdef CONFIG_ARCH_HAS_PREEMPT_LAZY
	if (!strcmp(str, "lazy"))
		return preempt_dynamic_lazy;
# endif

	return -EINVAL;
}

# define preempt_dynamic_key_enable(f)	static_key_enable(&sk_dynamic_##f.key)
# define preempt_dynamic_key_disable(f)	static_key_disable(&sk_dynamic_##f.key)

# if defined(CONFIG_HAVE_PREEMPT_DYNAMIC_CALL)
#  define preempt_dynamic_enable(f)	static_call_update(f, f##_dynamic_enabled)
#  define preempt_dynamic_disable(f)	static_call_update(f, f##_dynamic_disabled)
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
#  define preempt_dynamic_enable(f)	preempt_dynamic_key_enable(f)
#  define preempt_dynamic_disable(f)	preempt_dynamic_key_disable(f)
# else
#  error "Unsupported PREEMPT_DYNAMIC mechanism"
# endif

static DEFINE_MUTEX(sched_dynamic_mutex);

static void __sched_dynamic_update(int mode)
{
	/*
	 * Avoid {NONE,VOLUNTARY} -> FULL transitions from ever ending up in
	 * the ZERO state, which is invalid.
	 */
	preempt_dynamic_enable(cond_resched);
	preempt_dynamic_enable(might_resched);
	preempt_dynamic_enable(preempt_schedule);
	preempt_dynamic_enable(preempt_schedule_notrace);
	preempt_dynamic_enable(irqentry_exit_cond_resched);
	preempt_dynamic_key_disable(preempt_lazy);

	switch (mode) {
	case preempt_dynamic_none:
		preempt_dynamic_enable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_disable(preempt_schedule);
		preempt_dynamic_disable(preempt_schedule_notrace);
		preempt_dynamic_disable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: none\n");
		break;

	case preempt_dynamic_voluntary:
		preempt_dynamic_enable(cond_resched);
		preempt_dynamic_enable(might_resched);
		preempt_dynamic_disable(preempt_schedule);
		preempt_dynamic_disable(preempt_schedule_notrace);
		preempt_dynamic_disable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: voluntary\n");
		break;

	case preempt_dynamic_full:
		preempt_dynamic_disable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_enable(preempt_schedule);
		preempt_dynamic_enable(preempt_schedule_notrace);
		preempt_dynamic_enable(irqentry_exit_cond_resched);
		preempt_dynamic_key_disable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: full\n");
		break;

	case preempt_dynamic_lazy:
		preempt_dynamic_disable(cond_resched);
		preempt_dynamic_disable(might_resched);
		preempt_dynamic_enable(preempt_schedule);
		preempt_dynamic_enable(preempt_schedule_notrace);
		preempt_dynamic_enable(irqentry_exit_cond_resched);
		preempt_dynamic_key_enable(preempt_lazy);
		if (mode != preempt_dynamic_mode)
			pr_info("Dynamic Preempt: lazy\n");
		break;
	}

	WRITE_ONCE(preempt_dynamic_mode, mode);
}

void sched_dynamic_update(int mode)
{
	mutex_lock(&sched_dynamic_mutex);
	__sched_dynamic_update(mode);
	mutex_unlock(&sched_dynamic_mutex);
}

static int __init setup_preempt_mode(char *str)
{
	int mode = sched_dynamic_mode(str);
	if (mode < 0) {
		pr_warn("Dynamic Preempt: unsupported mode: %s\n", str);
		return 0;
	}

	sched_dynamic_update(mode);
	return 1;
}
__setup("preempt=", setup_preempt_mode);

static void __init preempt_dynamic_init(void)
{
	if (preempt_dynamic_mode == preempt_dynamic_undefined) {
		if (IS_ENABLED(CONFIG_PREEMPT_NONE)) {
			sched_dynamic_update(preempt_dynamic_none);
		} else if (IS_ENABLED(CONFIG_PREEMPT_VOLUNTARY)) {
			sched_dynamic_update(preempt_dynamic_voluntary);
		} else if (IS_ENABLED(CONFIG_PREEMPT_LAZY)) {
			sched_dynamic_update(preempt_dynamic_lazy);
		} else {
			/* Default static call setting, nothing to do */
			WARN_ON_ONCE(!IS_ENABLED(CONFIG_PREEMPT));
			preempt_dynamic_mode = preempt_dynamic_full;
			pr_info("Dynamic Preempt: full\n");
		}
	}
}

# define PREEMPT_MODEL_ACCESSOR(mode)					\
	bool preempt_model_##mode(void)					\
	{								\
		int mode = READ_ONCE(preempt_dynamic_mode);		\
		WARN_ON_ONCE(mode == preempt_dynamic_undefined);	\
		return mode == preempt_dynamic_##mode;			\
	}								\
	EXPORT_SYMBOL_GPL(preempt_model_##mode)

PREEMPT_MODEL_ACCESSOR(none);
PREEMPT_MODEL_ACCESSOR(voluntary);
PREEMPT_MODEL_ACCESSOR(full);
PREEMPT_MODEL_ACCESSOR(lazy);

#else /* !CONFIG_PREEMPT_DYNAMIC: */

#define preempt_dynamic_mode -1

static inline void preempt_dynamic_init(void) { }

#endif /* CONFIG_PREEMPT_DYNAMIC */

const char *preempt_modes[] = {
	"none", "voluntary", "full", "lazy", NULL,
};
/*
 * This is the entry point to schedule() from kernel preemption
 * off of irq context.
 * Note, that this is called and return with irqs disabled. This will
 * protect us against recursive calling from irq.
 */
asmlinkage __visible void __sched preempt_schedule_irq(void)
{
	enum ctx_state prev_state;

	/* Catch callers which need to be fixed */
	BUG_ON(preempt_count() || !irqs_disabled());

	prev_state = exception_enter();

	do {
		preempt_disable();
		local_irq_enable();
		__schedule(SM_PREEMPT);
		local_irq_disable();
		sched_preempt_enable_no_resched();
	} while (need_resched());

	exception_exit(prev_state);
}

int default_wake_function(wait_queue_entry_t *curr, unsigned mode, int wake_flags,
			  void *key)
{
	WARN_ON_ONCE(IS_ENABLED(CONFIG_SCHED_DEBUG) && wake_flags & ~WF_SYNC);
	return try_to_wake_up(curr->private, mode, wake_flags);
}
EXPORT_SYMBOL(default_wake_function);

#ifdef CONFIG_RT_MUTEXES

static inline int __rt_effective_prio(struct task_struct *pi_task, int prio)
{
	if (pi_task)
		prio = min(prio, pi_task->prio);

	return prio;
}

static inline int rt_effective_prio(struct task_struct *p, int prio)
{
	struct task_struct *pi_task = rt_mutex_get_top_task(p);

	return __rt_effective_prio(pi_task, prio);
}

/*
 * rt_mutex_setprio - set the current priority of a task
 * @p: task to boost
 * @pi_task: donor task
 *
 * This function changes the 'effective' priority of a task. It does
 * not touch ->normal_prio like __setscheduler().
 *
 * Used by the rt_mutex code to implement priority inheritance
 * logic. Call site only calls if the priority of the task changed.
 */
void rt_mutex_setprio(struct task_struct *p, struct task_struct *pi_task)
{
	int prio, oldprio;
	struct rq *rq;

	/* XXX used to be waiter->prio, not waiter->task->prio */
	prio = __rt_effective_prio(pi_task, p->normal_prio);

	/*
	 * If nothing changed; bail early.
	 */
	if (p->pi_top_task == pi_task && prio == p->prio)
		return;

	rq = __task_rq_lock(p, NULL);
	update_rq_clock(rq);
	/*
	 * Set under pi_lock && rq->lock, such that the value can be used under
	 * either lock.
	 *
	 * Note that there is loads of tricky to make this pointer cache work
	 * right. rt_mutex_slowunlock()+rt_mutex_postunlock() work together to
	 * ensure a task is de-boosted (pi_task is set to NULL) before the
	 * task is allowed to run again (and can exit). This ensures the pointer
	 * points to a blocked task -- which guarantees the task is present.
	 */
	p->pi_top_task = pi_task;

	/*
	 * For FIFO/RR we only need to set prio, if that matches we're done.
	 */
	if (prio == p->prio)
		goto out_unlock;

	/*
	 * Idle task boosting is a nono in general. There is one
	 * exception, when PREEMPT_RT and NOHZ is active:
	 *
	 * The idle task calls get_next_timer_interrupt() and holds
	 * the timer wheel base->lock on the CPU and another CPU wants
	 * to access the timer (probably to cancel it). We can safely
	 * ignore the boosting request, as the idle CPU runs this code
	 * with interrupts disabled and will complete the lock
	 * protected section without being interrupted. So there is no
	 * real need to boost.
	 */
	if (unlikely(p == rq->idle)) {
		WARN_ON(p != rq->curr);
		WARN_ON(p->pi_blocked_on);
		goto out_unlock;
	}

	trace_sched_pi_setprio(p, pi_task);
	oldprio = p->prio;
	p->prio = prio;
	if (task_running(rq, p)){
		rt_running_reprio(rq, oldprio, prio);
		if (prio > oldprio)
			resched_task(p);
	} else if (task_queued(p)) {
		dequeue_task(rq, p, DEQUEUE_SAVE);
		enqueue_task(rq, p, ENQUEUE_RESTORE);
		if (prio < oldprio)
			try_preempt(p, rq);
	}
out_unlock:
	/* Avoid rq from going away on us: */
	preempt_disable();
	__task_rq_unlock(rq, p, NULL);

	preempt_enable();
}
#else
static inline int rt_effective_prio(struct task_struct *p, int prio)
{
	return prio;
}
#endif

/*
 * Adjust the deadline for when the priority is to change, before it's
 * changed.
 */
static inline void adjust_deadline(struct task_struct *p, int new_prio)
{
	p->deadline += static_deadline_diff(new_prio) - task_deadline_diff(p);
}

void set_user_nice(struct task_struct *p, long nice)
{
	int new_static, old_static;
	struct rq_flags rf;
	struct rq *rq;

	if (task_nice(p) == nice || nice < MIN_NICE || nice > MAX_NICE)
		return;
	new_static = NICE_TO_PRIO(nice);
	/*
	 * We have to be careful, if called from sys_setpriority(),
	 * the task might be in the middle of scheduling on another CPU.
	 */
	rq = task_rq_lock(p, &rf);
	update_rq_clock(rq);

	/*
	 * The RT priorities are set via sched_setscheduler(), but we still
	 * allow the 'normal' nice value to be set - but as expected
	 * it won't have any effect on scheduling until the task is
	 * not SCHED_NORMAL/SCHED_BATCH:
	 */
	if (has_rt_policy(p)) {
		p->static_prio = new_static;
		goto out_unlock;
	}

	adjust_deadline(p, new_static);
	old_static = p->static_prio;
	p->static_prio = new_static;
	p->prio = effective_prio(p);

	if (task_queued(p)) {
		dequeue_task(rq, p, DEQUEUE_SAVE);
		enqueue_task(rq, p, ENQUEUE_RESTORE);
		if (new_static < old_static)
			try_preempt(p, rq);
	} else if (task_running(rq, p)) {
		set_rq_task(rq, p);
		if (old_static < new_static)
			resched_task(p);
	}
out_unlock:
	task_rq_unlock(rq, p, &rf);
}
EXPORT_SYMBOL(set_user_nice);

/*
 * can_nice - check if a task can reduce its nice value
 * @p: task
 * @nice: nice value
 */
int can_nice(const struct task_struct *p, const int nice)
{
	/* Convert nice value [19,-20] to rlimit style value [1,40] */
	int nice_rlim = nice_to_rlimit(nice);

	return (nice_rlim <= task_rlimit(p, RLIMIT_NICE) ||
		capable(CAP_SYS_NICE));
}

#ifdef __ARCH_WANT_SYS_NICE

/*
 * sys_nice - change the priority of the current process.
 * @increment: priority increment
 *
 * sys_setpriority is a more generic, but much slower function that
 * does similar things.
 */
SYSCALL_DEFINE1(nice, int, increment)
{
	long nice, retval;

	/*
	 * Setpriority might change our priority at the same moment.
	 * We don't have to worry. Conceptually one call occurs first
	 * and we have a single winner.
	 */

	increment = clamp(increment, -NICE_WIDTH, NICE_WIDTH);
	nice = task_nice(current) + increment;

	nice = clamp_val(nice, MIN_NICE, MAX_NICE);
	if (increment < 0 && !can_nice(current, nice))
		return -EPERM;

	retval = security_task_setnice(current, nice);
	if (retval)
		return retval;

	set_user_nice(current, nice);
	return 0;
}

#endif

/**
 * task_prio - return the priority value of a given task.
 * @p: the task in question.
 *
 * Return: The priority value as seen by users in /proc.
 *
 * sched policy         return value   kernel prio    user prio/nice
 *
 * normal, batch,          [1 ... 41]     101                 0/[-20 ... 19]
 * idle                   [42 ... 81]     102                 0/[-20 ... 19]
 * iso                     [0 ... 41]     100                 0/[-20 ... 19]
 * fifo, rr             [-2 ... -100]     [98 ... 0]          [1 ... 99]
 */
int task_prio(const struct task_struct *p)
{
	int delta, prio = p->prio - MAX_RT_PRIO;

	/* rt tasks and iso tasks */
	if (prio <= 0)
		goto out;

	/* Convert to ms to avoid overflows */
	delta = NS_TO_MS(p->deadline - task_rq(p)->niffies);
	if (unlikely(delta < 0))
		delta = 0;
	delta = delta * 40 / ms_longest_deadline_diff();
	if (delta <= 80)
		prio += delta;
	if (idleprio_task(p))
		prio += 40;
out:
	return prio;
}

#ifdef CONFIG_SMP
static inline bool rt_rq_is_runnable(struct rq *rt_rq)
{
	return rt_rq->rt_nr_running;
}

/*
 * This function computes an effective utilization for the given CPU, to be
 * used for frequency selection given the linear relation: f = u * f_max.
 *
 * The scheduler tracks the following metrics:
 *
 *   cpu_util_{cfs,rt,dl,irq}()
 *   cpu_bw_dl()
 *
 * Where the cfs,rt and dl util numbers are tracked with the same metric and
 * synchronized windows and are thus directly comparable.
 *
 * The cfs,rt,dl utilization are the running times measured with rq->clock_task
 * which excludes things like IRQ and steal-time. These latter are then accrued
 * in the irq utilization.
 *
 * The DL bandwidth number otoh is not a measured metric but a value computed
 * based on the task model parameters and gives the minimal utilization
 * required to meet deadlines.
 */
unsigned long effective_cpu_util(int cpu, unsigned long util_cfs,
				 unsigned long *min, unsigned long *max)
{
	unsigned long util, irq, scale;
	struct rq *rq = cpu_rq(cpu);

	scale = arch_scale_cpu_capacity(cpu);

	/*
	 * Early check to see if IRQ/steal time saturates the CPU, can be
	 * because of inaccuracies in how we track these.
	 */
	irq = cpu_util_irq(rq);
	if (unlikely(irq >= scale)) {
		if (min)
			*min = scale;
		if (max)
			*max = scale;
		return scale;
	}

	/*
	 * MuQSS has no utilisation clamping and no deadline bandwidth, so the
	 * usable range is simply the whole capacity. A runnable realtime task
	 * asks for the maximum.
	 */
	if (min)
		*min = rt_rq_is_runnable(rq) ? scale : 0;
	if (max)
		*max = scale;

	util = util_cfs + cpu_util_rt(rq);
	util = scale_irq_capacity(util, irq, scale);

	return min_t(unsigned long, scale, util);
}

/*
 * Available idle CPU capacity, used by the energy model. MuQSS does not
 * implement energy aware scheduling, but the interface is still called.
 */
unsigned long sched_cpu_util(int cpu)
{
	unsigned long min, max;

	return effective_cpu_util(cpu, cpu_util_cfs(cpu_rq(cpu)), &min, &max);
}
#endif /* CONFIG_SMP */

/**
 * idle_cpu - is a given CPU idle currently?
 * @cpu: the processor in question.
 *
 * Return: 1 if the CPU is currently idle. 0 otherwise.
 */
int idle_cpu(int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	if (rq->curr != rq->idle)
		return 0;

	if (rq->nr_running)
		return 0;

#ifdef CONFIG_SMP
	if (rq->ttwu_pending)
		return 0;
#endif

	return 1;
}

/**
 * available_idle_cpu - is a given CPU idle for enqueuing work.
 * @cpu: the CPU in question.
 *
 * Return: 1 if the CPU is currently idle. 0 otherwise.
 */
bool available_idle_cpu(int cpu)
{
	if (!idle_cpu(cpu))
		return 0;

	if (vcpu_is_preempted(cpu))
		return 0;

	return 1;
}

/**
 * idle_task - return the idle task for a given CPU.
 * @cpu: the processor in question.
 *
 * Return: The idle task for the CPU @cpu.
 */
struct task_struct *idle_task(int cpu)
{
	return cpu_rq(cpu)->idle;
}

/**
 * find_process_by_pid - find a process with a matching PID value.
 * @pid: the pid in question.
 *
 * The task of @pid, if found. %NULL otherwise.
 */
static inline struct task_struct *find_process_by_pid(pid_t pid)
{
	return pid ? find_task_by_vpid(pid) : current;
}

/* Actually do priority change: must hold rq lock. */
static void __setscheduler(struct task_struct *p, struct rq *rq, int policy,
			   int prio, const struct sched_attr *attr,
			   bool keep_boost)
{
	int oldrtprio, oldprio;

	/*
	 * If params can't change scheduling class changes aren't allowed
	 * either.
	 */
	if (attr->sched_flags & SCHED_FLAG_KEEP_PARAMS)
		return;

	p->policy = policy;
	oldrtprio = p->rt_priority;
	p->rt_priority = prio;

	/* rt-policy tasks do not have a timerslack */
	if (has_rt_policy(p)) {
		p->timer_slack_ns = 0;
	} else if (p->timer_slack_ns == 0) {
		/* when switching back to non-rt policy, restore timerslack */
		p->timer_slack_ns = p->default_timer_slack_ns;
	}

	p->normal_prio = normal_prio(p);
	oldprio = p->prio;
	/*
	 * Keep a potential priority boosting if called from
	 * sched_setscheduler().
	 */
	p->prio = normal_prio(p);
	if (keep_boost)
		p->prio = rt_effective_prio(p, p->prio);

	if (task_running(rq, p)) {
		rt_running_reprio(rq, oldprio, p->prio);
		set_rq_task(rq, p);
		resched_task(p);
	} else if (task_queued(p)) {
		dequeue_task(rq, p, DEQUEUE_SAVE);
		enqueue_task(rq, p, ENQUEUE_RESTORE);
		if (p->prio < oldprio || p->rt_priority > oldrtprio)
			try_preempt(p, rq);
	}
}

/*
 * Check the target process has a UID that matches the current process's
 */
static bool check_same_owner(struct task_struct *p)
{
	const struct cred *cred = current_cred(), *pcred;
	bool match;

	rcu_read_lock();
	pcred = __task_cred(p);
	match = (uid_eq(cred->euid, pcred->euid) ||
		 uid_eq(cred->euid, pcred->uid));
	rcu_read_unlock();
	return match;
}

static int __sched_setscheduler(struct task_struct *p,
				const struct sched_attr *attr,
				bool user, bool pi)
{
	int retval, policy = attr->sched_policy, oldpolicy = -1, priority = attr->sched_priority;
	unsigned long rlim_rtprio = 0;
	struct rq_flags rf;
	int reset_on_fork;
	struct rq *rq;

	/* The pi code expects interrupts enabled */
	BUG_ON(pi && in_interrupt());

	if (is_rt_policy(policy) && !capable(CAP_SYS_NICE)) {
		unsigned long lflags;

		if (!lock_task_sighand(p, &lflags))
			return -ESRCH;
		rlim_rtprio = task_rlimit(p, RLIMIT_RTPRIO);
		unlock_task_sighand(p, &lflags);
		if (rlim_rtprio)
			goto recheck;
		/*
		 * If the caller requested an RT policy without having the
		 * necessary rights, we downgrade the policy to SCHED_ISO.
		 * We also set the parameter to zero to pass the checks.
		 */
		policy = SCHED_ISO;
		priority = 0;
	}
recheck:
	/* Double check policy once rq lock held */
	if (policy < 0) {
		reset_on_fork = p->sched_reset_on_fork;
		policy = oldpolicy = p->policy;
	} else {
		reset_on_fork = !!(policy & SCHED_RESET_ON_FORK);
		policy &= ~SCHED_RESET_ON_FORK;

		if (!SCHED_RANGE(policy))
			return -EINVAL;
	}

	if (attr->sched_flags & ~(SCHED_FLAG_ALL | SCHED_FLAG_SUGOV))
		return -EINVAL;

	/*
	 * Valid priorities for SCHED_FIFO and SCHED_RR are
	 * 1..MAX_RT_PRIO-1, valid priority for SCHED_NORMAL and
	 * SCHED_BATCH is 0.
	 */
	if (priority > MAX_RT_PRIO-1)
		return -EINVAL;
	if (is_rt_policy(policy) != (priority != 0))
		return -EINVAL;

	/*
	 * Allow unprivileged RT tasks to decrease priority:
	 */
	if (user && !capable(CAP_SYS_NICE)) {
		if (is_rt_policy(policy)) {
			unsigned long rlim_rtprio =
					task_rlimit(p, RLIMIT_RTPRIO);

			/* Can't set/change the rt policy */
			if (policy != p->policy && !rlim_rtprio)
				return -EPERM;

			/* Can't increase priority */
			if (priority > p->rt_priority &&
			    priority > rlim_rtprio)
				return -EPERM;
		} else {
			switch (p->policy) {
				/*
				 * Can only downgrade policies but not back to
				 * SCHED_NORMAL
				 */
				case SCHED_ISO:
					if (policy == SCHED_ISO)
						goto out;
					if (policy != SCHED_NORMAL)
						return -EPERM;
					break;
				case SCHED_BATCH:
					if (policy == SCHED_BATCH)
						goto out;
					if (policy != SCHED_IDLEPRIO)
						return -EPERM;
					break;
				case SCHED_IDLEPRIO:
					if (policy == SCHED_IDLEPRIO)
						goto out;
					return -EPERM;
				default:
					break;
			}
		}

		/* Can't change other user's priorities */
		if (!check_same_owner(p))
			return -EPERM;

		/* Normal users shall not reset the sched_reset_on_fork flag: */
		if (p->sched_reset_on_fork && !reset_on_fork)
			return -EPERM;
	}

	if (user) {
		retval = security_task_setscheduler(p);
		if (retval)
			return retval;
	}

	/*
	 * Mainline takes the cpuset mutex here for SCHED_DEADLINE only, which
	 * MuQSS does not have. It must not be taken for anything else: kthread()
	 * calls this just before parking a new thread, and the late wakeup that
	 * blocking on a mutex can leave behind would start the thread before its
	 * creator has bound it.
	 *
	 * Make sure no PI-waiters arrive (or leave) while we are
	 * changing the priority of the task:
	 *
	 * To be able to change p->policy safely, the runqueue lock must be
	 * held.
	 */
	rq = task_rq_lock(p, &rf);
	update_rq_clock(rq);

	/*
	 * Changing the policy of the stop threads its a very bad idea:
	 */
	if (p == rq->stop) {
		retval = -EINVAL;
		goto unlock;
	}

	/*
	 * If not changing anything there's no need to proceed further,
	 * but store a possible modification of reset_on_fork.
	 */
	if (unlikely(policy == p->policy && (!is_rt_policy(policy) ||
	    priority == p->rt_priority))) {
		p->sched_reset_on_fork = reset_on_fork;
		retval = 0;
		goto unlock;
	}

	/* Re-check policy now with rq lock held */
	if (unlikely(oldpolicy != -1 && oldpolicy != p->policy)) {
		policy = oldpolicy = -1;
		task_rq_unlock(rq, p, &rf);
		goto recheck;
	}
	p->sched_reset_on_fork = reset_on_fork;

	__setscheduler(p, rq, policy, priority, attr, pi);

	/* Avoid rq from going away on us: */
	preempt_disable();
	task_rq_unlock(rq, p, &rf);

	if (pi)
		rt_mutex_adjust_pi(p);
	preempt_enable();
out:
	return 0;

unlock:
	task_rq_unlock(rq, p, &rf);
	return retval;
}

static int _sched_setscheduler(struct task_struct *p, int policy,
			       const struct sched_param *param, bool check)
{
	struct sched_attr attr = {
		.sched_policy   = policy,
		.sched_priority = param->sched_priority,
		.sched_nice	= PRIO_TO_NICE(p->static_prio),
	};

	return __sched_setscheduler(p, &attr, check, true);
}
/**
 * sched_setscheduler - change the scheduling policy and/or RT priority of a thread.
 * @p: the task in question.
 * @policy: new policy.
 * @param: structure containing the new RT priority.
 *
 * Use sched_set_fifo(), read its comment.
 *
 * Return: 0 on success. An error code otherwise.
 *
 * NOTE that the task may be already dead.
 */
int sched_setscheduler(struct task_struct *p, int policy,
		       const struct sched_param *param)
{
	return _sched_setscheduler(p, policy, param, true);
}


int sched_setattr(struct task_struct *p, const struct sched_attr *attr)
{
	return __sched_setscheduler(p, attr, true, true);
}

int sched_setattr_nocheck(struct task_struct *p, const struct sched_attr *attr)
{
	return __sched_setscheduler(p, attr, false, true);
}

/**
 * sched_setscheduler_nocheck - change the scheduling policy and/or RT priority of a thread from kernelspace.
 * @p: the task in question.
 * @policy: new policy.
 * @param: structure containing the new RT priority.
 *
 * Just like sched_setscheduler, only don't bother checking if the
 * current context has permission.  For example, this is needed in
 * stop_machine(): we create temporary high priority worker threads,
 * but our caller might not have that capability.
 *
 * Return: 0 on success. An error code otherwise.
 */
int sched_setscheduler_nocheck(struct task_struct *p, int policy,
			       const struct sched_param *param)
{
	return _sched_setscheduler(p, policy, param, false);
}

/*
 * SCHED_FIFO is a broken scheduler model; that is, it is fundamentally
 * incapable of resource management, which is the one thing an OS really should
 * be doing.
 *
 * This is of course the reason it is limited to privileged users only.
 *
 * Worse still; it is fundamentally impossible to compose static priority
 * workloads. You cannot take two correctly working static prio workloads
 * and smash them together and still expect them to work.
 *
 * For this reason 'all' FIFO tasks the kernel creates are basically at:
 *
 *   MAX_RT_PRIO / 2
 *
 * The administrator _MUST_ configure the system, the kernel simply doesn't
 * know enough information to make a sensible choice.
 */
void sched_set_fifo(struct task_struct *p)
{
	struct sched_param sp = { .sched_priority = MAX_RT_PRIO / 2 };
	WARN_ON_ONCE(sched_setscheduler_nocheck(p, SCHED_FIFO, &sp) != 0);
}
EXPORT_SYMBOL_GPL(sched_set_fifo);

/*
 * For when you don't much care about FIFO, but want to be above SCHED_NORMAL.
 */
void sched_set_fifo_low(struct task_struct *p)
{
	struct sched_param sp = { .sched_priority = 1 };
	WARN_ON_ONCE(sched_setscheduler_nocheck(p, SCHED_FIFO, &sp) != 0);
}
EXPORT_SYMBOL_GPL(sched_set_fifo_low);

void sched_set_normal(struct task_struct *p, int nice)
{
	struct sched_attr attr = {
		.sched_policy = SCHED_NORMAL,
		.sched_nice = nice,
	};
	WARN_ON_ONCE(sched_setattr_nocheck(p, &attr) != 0);
}
EXPORT_SYMBOL_GPL(sched_set_normal);

static int
do_sched_setscheduler(pid_t pid, int policy, struct sched_param __user *param)
{
	struct sched_param lparam;
	struct task_struct *p;
	int retval;

	if (!param || pid < 0)
		return -EINVAL;
	if (copy_from_user(&lparam, param, sizeof(struct sched_param)))
		return -EFAULT;

	rcu_read_lock();
	retval = -ESRCH;
	p = find_process_by_pid(pid);
	if (likely(p))
		get_task_struct(p);
	rcu_read_unlock();

	if (likely(p)) {
		retval = sched_setscheduler(p, policy, &lparam);
		put_task_struct(p);
	}

	return retval;
}

/*
 * Mimics kernel/events/core.c perf_copy_attr().
 */
static int sched_copy_attr(struct sched_attr __user *uattr,
			   struct sched_attr *attr)
{
	u32 size;
	int ret;

	/* Zero the full structure, so that a short copy will be nice: */
	memset(attr, 0, sizeof(*attr));

	ret = get_user(size, &uattr->size);
	if (ret)
		return ret;

	/* ABI compatibility quirk: */
	if (!size)
		size = SCHED_ATTR_SIZE_VER0;

	if (size < SCHED_ATTR_SIZE_VER0 || size > PAGE_SIZE)
		goto err_size;

	ret = copy_struct_from_user(attr, sizeof(*attr), uattr, size);
	if (ret) {
		if (ret == -E2BIG)
			goto err_size;
		return ret;
	}

	/*
	 * XXX: Do we want to be lenient like existing syscalls; or do we want
	 * to be strict and return an error on out-of-bounds values?
	 */
	attr->sched_nice = clamp(attr->sched_nice, -20, 19);

	/* sched/core.c uses zero here but we already know ret is zero */
	return 0;

err_size:
	put_user(sizeof(*attr), &uattr->size);
	return -E2BIG;
}

/*
 * sched_setparam() passes in -1 for its policy, to let the functions
 * it calls know not to change it.
 */
#define SETPARAM_POLICY	-1

/**
 * sys_sched_setscheduler - set/change the scheduler policy and RT priority
 * @pid: the pid in question.
 * @policy: new policy.
 * @param: structure containing the new RT priority.
 *
 * Return: 0 on success. An error code otherwise.
 */
SYSCALL_DEFINE3(sched_setscheduler, pid_t, pid, int, policy, struct sched_param __user *, param)
{
	if (policy < 0)
		return -EINVAL;

	return do_sched_setscheduler(pid, policy, param);
}

/**
 * sys_sched_setparam - set/change the RT priority of a thread
 * @pid: the pid in question.
 * @param: structure containing the new RT priority.
 *
 * Return: 0 on success. An error code otherwise.
 */
SYSCALL_DEFINE2(sched_setparam, pid_t, pid, struct sched_param __user *, param)
{
	return do_sched_setscheduler(pid, SETPARAM_POLICY, param);
}

/**
 * sys_sched_setattr - same as above, but with extended sched_attr
 * @pid: the pid in question.
 * @uattr: structure containing the extended parameters.
 */
SYSCALL_DEFINE3(sched_setattr, pid_t, pid, struct sched_attr __user *, uattr,
			       unsigned int, flags)
{
	struct sched_attr attr;
	struct task_struct *p;
	int retval;

	if (!uattr || pid < 0 || flags)
		return -EINVAL;

	retval = sched_copy_attr(uattr, &attr);
	if (retval)
		return retval;

	if ((int)attr.sched_policy < 0)
		return -EINVAL;
	if (attr.sched_flags & SCHED_FLAG_KEEP_POLICY)
		attr.sched_policy = SETPARAM_POLICY;

	rcu_read_lock();
	retval = -ESRCH;
	p = find_process_by_pid(pid);
	if (likely(p))
		get_task_struct(p);
	rcu_read_unlock();

	if (likely(p)) {
		retval = sched_setattr(p, &attr);
		put_task_struct(p);
	}

	return retval;
}

/**
 * sys_sched_getscheduler - get the policy (scheduling class) of a thread
 * @pid: the pid in question.
 *
 * Return: On success, the policy of the thread. Otherwise, a negative error
 * code.
 */
SYSCALL_DEFINE1(sched_getscheduler, pid_t, pid)
{
	struct task_struct *p;
	int retval = -EINVAL;

	if (pid < 0)
		goto out_nounlock;

	retval = -ESRCH;
	rcu_read_lock();
	p = find_process_by_pid(pid);
	if (p) {
		retval = security_task_getscheduler(p);
		if (!retval)
			retval = p->policy;
	}
	rcu_read_unlock();

out_nounlock:
	return retval;
}

/**
 * sys_sched_getscheduler - get the RT priority of a thread
 * @pid: the pid in question.
 * @param: structure containing the RT priority.
 *
 * Return: On success, 0 and the RT priority is in @param. Otherwise, an error
 * code.
 */
SYSCALL_DEFINE2(sched_getparam, pid_t, pid, struct sched_param __user *, param)
{
	struct sched_param lp = { .sched_priority = 0 };
	struct task_struct *p;
	int retval = -EINVAL;

	if (!param || pid < 0)
		goto out_nounlock;

	rcu_read_lock();
	p = find_process_by_pid(pid);
	retval = -ESRCH;
	if (!p)
		goto out_unlock;

	retval = security_task_getscheduler(p);
	if (retval)
		goto out_unlock;

	if (has_rt_policy(p))
		lp.sched_priority = p->rt_priority;
	rcu_read_unlock();

	/*
	 * This one might sleep, we cannot do it with a spinlock held ...
	 */
	retval = copy_to_user(param, &lp, sizeof(*param)) ? -EFAULT : 0;

out_nounlock:
	return retval;

out_unlock:
	rcu_read_unlock();
	return retval;
}

/*
 * Copy the kernel size attribute structure (which might be larger
 * than what user-space knows about) to user-space.
 *
 * Note that all cases are valid: user-space buffer can be larger or
 * smaller than the kernel-space buffer. The usual case is that both
 * have the same size.
 */
static int
sched_attr_copy_to_user(struct sched_attr __user *uattr,
			struct sched_attr *kattr,
			unsigned int usize)
{
	unsigned int ksize = sizeof(*kattr);

	if (!access_ok(uattr, usize))
		return -EFAULT;

	/*
	 * sched_getattr() ABI forwards and backwards compatibility:
	 *
	 * If usize == ksize then we just copy everything to user-space and all is good.
	 *
	 * If usize < ksize then we only copy as much as user-space has space for,
	 * this keeps ABI compatibility as well. We skip the rest.
	 *
	 * If usize > ksize then user-space is using a newer version of the ABI,
	 * which part the kernel doesn't know about. Just ignore it - tooling can
	 * detect the kernel's knowledge of attributes from the attr->size value
	 * which is set to ksize in this case.
	 */
	kattr->size = min(usize, ksize);

	if (copy_to_user(uattr, kattr, kattr->size))
		return -EFAULT;

	return 0;
}

/**
 * sys_sched_getattr - similar to sched_getparam, but with sched_attr
 * @pid: the pid in question.
 * @uattr: structure containing the extended parameters.
 * @usize: sizeof(attr) for fwd/bwd comp.
 * @flags: for future extension.
 */
SYSCALL_DEFINE4(sched_getattr, pid_t, pid, struct sched_attr __user *, uattr,
		unsigned int, usize, unsigned int, flags)
{
	struct sched_attr kattr = { };
	struct task_struct *p;
	int retval;

	if (!uattr || pid < 0 || usize > PAGE_SIZE ||
	    usize < SCHED_ATTR_SIZE_VER0 || flags)
		return -EINVAL;

	rcu_read_lock();
	p = find_process_by_pid(pid);
	retval = -ESRCH;
	if (!p)
		goto out_unlock;

	retval = security_task_getscheduler(p);
	if (retval)
		goto out_unlock;

	kattr.sched_policy = p->policy;
	if (rt_task(p))
		kattr.sched_priority = p->rt_priority;
	else
		kattr.sched_nice = task_nice(p);

	rcu_read_unlock();

	return sched_attr_copy_to_user(uattr, &kattr, usize);

out_unlock:
	rcu_read_unlock();
	return retval;
}

long sched_setaffinity(pid_t pid, const struct cpumask *in_mask)
{
	cpumask_var_t cpus_allowed, new_mask;
	struct task_struct *p;
	int retval;

	rcu_read_lock();

	p = find_process_by_pid(pid);
	if (!p) {
		rcu_read_unlock();
		return -ESRCH;
	}

	/* Prevent p going away */
	get_task_struct(p);
	rcu_read_unlock();

	if (p->flags & PF_NO_SETAFFINITY) {
		retval = -EINVAL;
		goto out_put_task;
	}
	if (!alloc_cpumask_var(&cpus_allowed, GFP_KERNEL)) {
		retval = -ENOMEM;
		goto out_put_task;
	}
	if (!alloc_cpumask_var(&new_mask, GFP_KERNEL)) {
		retval = -ENOMEM;
		goto out_free_cpus_allowed;
	}
	retval = -EPERM;
	if (!check_same_owner(p)) {
		rcu_read_lock();
		if (!ns_capable(__task_cred(p)->user_ns, CAP_SYS_NICE)) {
			rcu_read_unlock();
			goto out_unlock;
		}
		rcu_read_unlock();
	}

	retval = security_task_setscheduler(p);
	if (retval)
		goto out_unlock;

	cpuset_cpus_allowed(p, cpus_allowed);
	cpumask_and(new_mask, in_mask, cpus_allowed);
again:
	retval = __set_cpus_allowed_ptr(p, new_mask, SCA_CHECK | SCA_USER);

	if (!retval) {
		cpuset_cpus_allowed(p, cpus_allowed);
		if (!cpumask_subset(new_mask, cpus_allowed)) {
			/*
			 * We must have raced with a concurrent cpuset
			 * update. Just reset the cpus_allowed to the
			 * cpuset's cpus_allowed
			 */
			cpumask_copy(new_mask, cpus_allowed);
			goto again;
		}
	}
out_unlock:
	free_cpumask_var(new_mask);
out_free_cpus_allowed:
	free_cpumask_var(cpus_allowed);
out_put_task:
	put_task_struct(p);
	return retval;
}

static int get_user_cpu_mask(unsigned long __user *user_mask_ptr, unsigned len,
			     cpumask_t *new_mask)
{
	if (len < cpumask_size())
		cpumask_clear(new_mask);
	else if (len > cpumask_size())
		len = cpumask_size();

	return copy_from_user(new_mask, user_mask_ptr, len) ? -EFAULT : 0;
}


/**
 * sys_sched_setaffinity - set the CPU affinity of a process
 * @pid: pid of the process
 * @len: length in bytes of the bitmask pointed to by user_mask_ptr
 * @user_mask_ptr: user-space pointer to the new CPU mask
 *
 * Return: 0 on success. An error code otherwise.
 */
SYSCALL_DEFINE3(sched_setaffinity, pid_t, pid, unsigned int, len,
		unsigned long __user *, user_mask_ptr)
{
	cpumask_var_t new_mask;
	int retval;

	if (!alloc_cpumask_var(&new_mask, GFP_KERNEL))
		return -ENOMEM;

	retval = get_user_cpu_mask(user_mask_ptr, len, new_mask);
	if (retval == 0)
		retval = sched_setaffinity(pid, new_mask);
	free_cpumask_var(new_mask);
	return retval;
}

long sched_getaffinity(pid_t pid, cpumask_t *mask)
{
	struct task_struct *p;
	unsigned long flags;
	int retval;

	cpus_read_lock();
	rcu_read_lock();

	retval = -ESRCH;
	p = find_process_by_pid(pid);
	if (!p)
		goto out_unlock;

	retval = security_task_getscheduler(p);
	if (retval)
		goto out_unlock;

	raw_spin_lock_irqsave(&p->pi_lock, flags);
	cpumask_and(mask, &p->cpus_mask, cpu_active_mask);
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

out_unlock:
	rcu_read_unlock();
	cpus_read_unlock();

	return retval;
}

/**
 * sys_sched_getaffinity - get the CPU affinity of a process
 * @pid: pid of the process
 * @len: length in bytes of the bitmask pointed to by user_mask_ptr
 * @user_mask_ptr: user-space pointer to hold the current CPU mask
 *
 * Return: 0 on success. An error code otherwise.
 */
SYSCALL_DEFINE3(sched_getaffinity, pid_t, pid, unsigned int, len,
		unsigned long __user *, user_mask_ptr)
{
	int ret;
	cpumask_var_t mask;

	if ((len * BITS_PER_BYTE) < nr_cpu_ids)
		return -EINVAL;
	if (len & (sizeof(unsigned long)-1))
		return -EINVAL;

	if (!alloc_cpumask_var(&mask, GFP_KERNEL))
		return -ENOMEM;

	ret = sched_getaffinity(pid, mask);
	if (ret == 0) {
		unsigned int retlen = min(len, cpumask_size());

		if (copy_to_user(user_mask_ptr, mask, retlen))
			ret = -EFAULT;
		else
			ret = retlen;
	}
	free_cpumask_var(mask);

	return ret;
}

static void do_sched_yield(void)
{
	struct rq_flags rf;
	struct rq *rq;

	if (!sched_yield_type)
		return;

	rq = this_rq_lock_irq(&rf);

	if (sched_yield_type > 1)
		time_slice_expired(current, rq);
	schedstat_inc(rq->yld_count);

	preempt_disable();
	rq_unlock_irq(rq, &rf);
	sched_preempt_enable_no_resched();

	schedule();
}

/**
 * sys_sched_yield - yield the current processor to other threads.
 *
 * This function yields the current CPU to other tasks. If there are no
 * other threads running on this CPU then this function will return.
 *
 * Return: 0.
 */
SYSCALL_DEFINE0(sched_yield)
{
	do_sched_yield();
	return 0;
}

#if !defined(CONFIG_PREEMPTION) || defined(CONFIG_PREEMPT_DYNAMIC)
int __sched __cond_resched(void)
{
	if (should_resched(0)) {
		preempt_schedule_common();
		return 1;
	}
#ifndef CONFIG_PREEMPT_RCU
	rcu_all_qs();
#endif
	return 0;
}
EXPORT_SYMBOL(__cond_resched);
#endif

#ifdef CONFIG_PREEMPT_DYNAMIC
# ifdef CONFIG_HAVE_PREEMPT_DYNAMIC_CALL
DEFINE_STATIC_CALL_RET0(cond_resched, __cond_resched);
EXPORT_STATIC_CALL_TRAMP(cond_resched);

DEFINE_STATIC_CALL_RET0(might_resched, __cond_resched);
EXPORT_STATIC_CALL_TRAMP(might_resched);
# elif defined(CONFIG_HAVE_PREEMPT_DYNAMIC_KEY)
static DEFINE_STATIC_KEY_FALSE(sk_dynamic_cond_resched);
int __sched dynamic_cond_resched(void)
{
	if (!static_branch_unlikely(&sk_dynamic_cond_resched))
		return 0;
	return __cond_resched();
}
EXPORT_SYMBOL(dynamic_cond_resched);

static DEFINE_STATIC_KEY_FALSE(sk_dynamic_might_resched);
int __sched dynamic_might_resched(void)
{
	if (!static_branch_unlikely(&sk_dynamic_might_resched))
		return 0;
	return __cond_resched();
}
EXPORT_SYMBOL(dynamic_might_resched);
# endif
#endif /* CONFIG_PREEMPT_DYNAMIC */

/*
 * __cond_resched_lock() - if a reschedule is pending, drop the given lock,
 * call schedule, and on return reacquire the lock.
 *
 * This works OK both with and without CONFIG_PREEMPTION.  We do strange low-level
 * operations here to prevent schedule() from being called twice (once via
 * spin_unlock(), once by hand).
 */
int __cond_resched_lock(spinlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held(lock);

	if (spin_needbreak(lock) || resched) {
		spin_unlock(lock);
		if (resched)
			preempt_schedule_common();
		else
			cpu_relax();
		ret = 1;
		spin_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_lock);

int __cond_resched_rwlock_read(rwlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held_read(lock);

	if (rwlock_needbreak(lock) || resched) {
		read_unlock(lock);
		if (resched)
			preempt_schedule_common();
		else
			cpu_relax();
		ret = 1;
		read_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_rwlock_read);

int __cond_resched_rwlock_write(rwlock_t *lock)
{
	int resched = should_resched(PREEMPT_LOCK_OFFSET);
	int ret = 0;

	lockdep_assert_held_write(lock);

	if (rwlock_needbreak(lock) || resched) {
		write_unlock(lock);
		if (resched)
			preempt_schedule_common();
		else
			cpu_relax();
		ret = 1;
		write_lock(lock);
	}
	return ret;
}
EXPORT_SYMBOL(__cond_resched_rwlock_write);

/**
 * yield - yield the current processor to other threads.
 *
 * Do not ever use this function, there's a 99% chance you're doing it wrong.
 *
 * The scheduler is at all times free to pick the calling task as the most
 * eligible task to run, if removing the yield() call from your code breaks
 * it, it's already broken.
 *
 * Typical broken usage is:
 *
 * while (!event)
 *	yield();
 *
 * where one assumes that yield() will let 'the other' process run that will
 * make event true. If the current task is a SCHED_FIFO task that will never
 * happen. Never use yield() as a progress guarantee!!
 *
 * If you want to use yield() to wait for something, use wait_event().
 * If you want to use yield() to be 'nice' for others, use cond_resched().
 * If you still want to use yield(), do not!
 */
void __sched yield(void)
{
	set_current_state(TASK_RUNNING);
	do_sched_yield();
}
EXPORT_SYMBOL(yield);

/**
 * yield_to - yield the current processor to another thread in
 * your thread group, or accelerate that thread toward the
 * processor it's on.
 * @p: target task
 * @preempt: whether task preemption is allowed or not
 *
 * It's the caller's job to ensure that the target task struct
 * can't go away on us before we can do any checks.
 *
 * Return:
 *	true (>0) if we indeed boosted the target task.
 *	false (0) if we failed to boost the target.
 *	-ESRCH if there's no task to yield to.
 */
int __sched yield_to(struct task_struct *p, bool preempt)
{
	struct task_struct *rq_p;
	struct rq *rq, *p_rq;
	unsigned long flags;
	int yielded = 0;

	local_irq_save(flags);
	rq = this_rq();

again:
	p_rq = task_rq(p);
	/*
	 * If we're the only runnable task on the rq and target rq also
	 * has only one task, there's absolutely no point in yielding.
	 */
	if (task_running(p_rq, p) || p->__state) {
		yielded = -ESRCH;
		goto out_irq;
	}

	double_rq_lock(rq, p_rq);
	if (unlikely(task_rq(p) != p_rq)) {
		double_rq_unlock(rq, p_rq);
		goto again;
	}

	yielded = 1;
	schedstat_inc(rq->yld_count);
	rq_p = rq->curr;
	if (p->deadline > rq_p->deadline)
		p->deadline = rq_p->deadline;
	p->time_slice += rq_p->time_slice;
	if (p->time_slice > timeslice())
		p->time_slice = timeslice();
	time_slice_expired(rq_p, rq);
	if (preempt && rq != p_rq)
		resched_task(p_rq->curr);
	double_rq_unlock(rq, p_rq);
out_irq:
	local_irq_restore(flags);

	if (yielded > 0)
		schedule();
	return yielded;
}
EXPORT_SYMBOL_GPL(yield_to);

int io_schedule_prepare(void)
{
	int old_iowait = current->in_iowait;

	current->in_iowait = 1;
	blk_flush_plug(current->plug, true);

	return old_iowait;
}

void io_schedule_finish(int token)
{
	current->in_iowait = token;
}

/*
 * This task is about to go to sleep on IO.  Increment rq->nr_iowait so
 * that process accounting knows that this is a task in IO wait state.
 *
 * But don't do that if it is a deliberate, throttling IO wait (this task
 * has set its backing_dev_info: the queue against which it should throttle)
 */

long __sched io_schedule_timeout(long timeout)
{
	int token;
	long ret;

	token = io_schedule_prepare();
	ret = schedule_timeout(timeout);
	io_schedule_finish(token);

	return ret;
}
EXPORT_SYMBOL(io_schedule_timeout);

void __sched io_schedule(void)
{
	int token;

	token = io_schedule_prepare();
	schedule();
	io_schedule_finish(token);
}
EXPORT_SYMBOL(io_schedule);

/**
 * sys_sched_get_priority_max - return maximum RT priority.
 * @policy: scheduling class.
 *
 * Return: On success, this syscall returns the maximum
 * rt_priority that can be used by a given scheduling class.
 * On failure, a negative error code is returned.
 */
SYSCALL_DEFINE1(sched_get_priority_max, int, policy)
{
	int ret = -EINVAL;

	switch (policy) {
	case SCHED_FIFO:
	case SCHED_RR:
		ret = MAX_RT_PRIO-1;
		break;
	case SCHED_NORMAL:
	case SCHED_BATCH:
	case SCHED_ISO:
	case SCHED_IDLEPRIO:
		ret = 0;
		break;
	}
	return ret;
}

/**
 * sys_sched_get_priority_min - return minimum RT priority.
 * @policy: scheduling class.
 *
 * Return: On success, this syscall returns the minimum
 * rt_priority that can be used by a given scheduling class.
 * On failure, a negative error code is returned.
 */
SYSCALL_DEFINE1(sched_get_priority_min, int, policy)
{
	int ret = -EINVAL;

	switch (policy) {
	case SCHED_FIFO:
	case SCHED_RR:
		ret = 1;
		break;
	case SCHED_NORMAL:
	case SCHED_BATCH:
	case SCHED_ISO:
	case SCHED_IDLEPRIO:
		ret = 0;
		break;
	}
	return ret;
}

static int sched_rr_get_interval(pid_t pid, struct timespec64 *t)
{
	struct task_struct *p;
	unsigned int time_slice;
	struct rq_flags rf;
	struct rq *rq;
	int retval;

	if (pid < 0)
		return -EINVAL;

	retval = -ESRCH;
	rcu_read_lock();
	p = find_process_by_pid(pid);
	if (!p)
		goto out_unlock;

	retval = security_task_getscheduler(p);
	if (retval)
		goto out_unlock;

	rq = task_rq_lock(p, &rf);
	time_slice = p->policy == SCHED_FIFO ? 0 : MS_TO_NS(task_timeslice(p));
	task_rq_unlock(rq, p, &rf);

	rcu_read_unlock();
	*t = ns_to_timespec64(time_slice);
	return 0;

out_unlock:
	rcu_read_unlock();
	return retval;
}

/**
 * sys_sched_rr_get_interval - return the default timeslice of a process.
 * @pid: pid of the process.
 * @interval: userspace pointer to the timeslice value.
 *
 * this syscall writes the default timeslice value of a given process
 * into the user-space timespec buffer. A value of '0' means infinity.
 *
 * Return: On success, 0 and the timeslice is in @interval. Otherwise,
 * an error code.
 */
SYSCALL_DEFINE2(sched_rr_get_interval, pid_t, pid,
		struct __kernel_timespec __user *, interval)
{
	struct timespec64 t;
	int retval = sched_rr_get_interval(pid, &t);

	if (retval == 0)
		retval = put_timespec64(&t, interval);

	return retval;
}

#ifdef CONFIG_COMPAT_32BIT_TIME
SYSCALL_DEFINE2(sched_rr_get_interval_time32, pid_t, pid,
		struct old_timespec32 __user *, interval)
{
	struct timespec64 t;
	int retval = sched_rr_get_interval(pid, &t);

	if (retval == 0)
		retval = put_old_timespec32(&t, interval);
	return retval;
}
#endif

void sched_show_task(struct task_struct *p)
{
	unsigned long free = 0;
	int ppid;

	if (!try_get_task_stack(p))
		return;

	printk(KERN_INFO "%-15.15s %c", p->comm, task_state_to_char(p));

	if (p->__state == TASK_RUNNING)
		printk(KERN_CONT "  running task    ");
#ifdef CONFIG_DEBUG_STACK_USAGE
	free = stack_not_used(p);
#endif
	ppid = 0;
	rcu_read_lock();
	if (pid_alive(p))
		ppid = task_pid_nr(rcu_dereference(p->real_parent));
	rcu_read_unlock();
	pr_cont(" stack:%5lu pid:%5d ppid:%6d flags:0x%08lx\n",
		free, task_pid_nr(p), ppid,
		(unsigned long)task_thread_info(p)->flags);

	print_worker_info(KERN_INFO, p);
	print_stop_info(KERN_INFO, p);
	show_stack(p, NULL, KERN_INFO);
	put_task_stack(p);
}
EXPORT_SYMBOL_GPL(sched_show_task);

static inline bool
state_filter_match(unsigned long state_filter, struct task_struct *p)
{
	/* no filter, everything matches */
	if (!state_filter)
		return true;

	/* filter, but doesn't match */
	if (!(p->__state & state_filter))
		return false;

	/*
	 * When looking for TASK_UNINTERRUPTIBLE skip TASK_IDLE (allows
	 * TASK_KILLABLE).
	 */
	if (state_filter == TASK_UNINTERRUPTIBLE && p->__state == TASK_IDLE)
		return false;

	return true;
}

void show_state_filter(unsigned int state_filter)
{
	struct task_struct *g, *p;

	rcu_read_lock();
	for_each_process_thread(g, p) {
		/*
		 * reset the NMI-timeout, listing all files on a slow
		 * console might take a lot of time:
		 * Also, reset softlockup watchdogs on all CPUs, because
		 * another CPU might be blocked waiting for us to process
		 * an IPI.
		 */
		touch_nmi_watchdog();
		touch_all_softlockup_watchdogs();
		if (state_filter_match(state_filter, p))
			sched_show_task(p);
	}

	rcu_read_unlock();
	/*
	 * Only show locks if all tasks are dumped:
	 */
	if (!state_filter)
		debug_show_all_locks();
}

void dump_cpu_task(int cpu)
{
	pr_info("Task dump for CPU %d:\n", cpu);
	sched_show_task(cpu_curr(cpu));
}

#ifdef CONFIG_SMP
void set_cpus_allowed_common(struct task_struct *p, struct affinity_context *ctx)
{
	if (ctx->flags & (SCA_MIGRATE_ENABLE | SCA_MIGRATE_DISABLE)) {
		p->cpus_ptr = ctx->new_mask;
		return;
	}

	cpumask_copy(&p->cpus_mask, ctx->new_mask);
	p->nr_cpus_allowed = cpumask_weight(ctx->new_mask);
}

void
__do_set_cpus_allowed(struct task_struct *p, struct affinity_context *ctx)
{
	struct rq *rq = task_rq(p);

	lockdep_assert_held(&p->pi_lock);

	/*
	 * Keep cpus_mask and nr_cpus_allowed in lockstep. sched_other_cpu()
	 * relies on nr_cpus_allowed == 1 to allow hotplug kthreads bound to
	 * offline CPUs to still be picked on an online runqueue.
	 */
	set_cpus_allowed_common(p, ctx);

	if (task_queued(p)) {
		/*
		 * Because __kthread_bind() calls this on blocked tasks without
		 * holding rq->lock.
		 */
		lockdep_assert_held(rq->lock);
	}
}

static struct rq *move_queued_task(struct rq *rq, struct rq_flags *rf,
				   struct task_struct *p, int new_cpu);

/*
 * Calling do_set_cpus_allowed from outside the scheduler code should not be
 * called on a running or queued task. We should be holding pi_lock.
 */
void do_set_cpus_allowed(struct task_struct *p, struct affinity_context *ctx)
{
	__do_set_cpus_allowed(p, ctx);

	/*
	 * A mask forced by cpuset or kthread_bind is a change of what the
	 * task wants, so an override bind_zero() had to make must not be
	 * restored over the top of it later. What was saved is left in place
	 * rather than freed, which here would be under pi_lock.
	 */
	if (ctx->flags & SCA_USER)
		p->zerobound = false;

	if (needs_other_cpu(p, task_cpu(p))) {
		struct rq *rq;

		rq = __task_rq_lock(p, NULL);
		/*
		 * A blocked task is on no runqueue, so task_cpu() only says
		 * which rq lock protects it and which CPU PSI counts its state
		 * on. It is left exactly as it is.
		 *
		 * Moving it would leave the TSK_IOWAIT it is carrying counted
		 * on the CPU it came from, and the wakeup would then clear it
		 * on a CPU that never counted it and underflow that counter.
		 * Nor may the destination be recorded in wake_cpu: that is not
		 * a hint, it is the bit that arms the lazy migration handshake.
		 * return_task() reads wake_cpu != task_cpu() as "set_task_cpu()
		 * moved this running task, hand it over in
		 * finish_lock_switch()", so stamping it here arms a migration
		 * no one arranged. Widening the mask again before the task
		 * wakes is enough to leave it armed, since ttwu only calls
		 * set_task_cpu() - the one place that resyncs wake_cpu - when
		 * it picks a different CPU, and a wakeup back onto task_cpu()
		 * therefore keeps the stale value until the next deschedule
		 * migrates the task out from under the switch.
		 *
		 * Nothing needs either. select_best_cpu() honours the new mask
		 * when the task wakes and set_task_cpu() takes the PSI state
		 * with it, which is why affine_move_task() leaves a blocked
		 * task alone here as well.
		 */
		if (task_running(rq, p)) {
			/*
			 * A running task is not on any skiplist, so
			 * set_task_cpu() only tags wake_cpu for it; resched_task()
			 * gets it off the CPU so finish_lock_switch() can
			 * complete the move.
			 */
			set_task_cpu(p, valid_task_cpu(p));
			resched_task(p);
		} else if (task_queued(p)) {
			/*
			 * A queued task's skiplist node is linked into this
			 * rq's list, so its CPU must not be rewritten
			 * underneath it: task_rq(p) would then name a runqueue
			 * the node is not in, and the next dequeue_task() would
			 * try to unlink it from there and trip
			 * skiplist_delete()'s "m < 0" while leaving the node
			 * linked in the list it really is on. Unlink it first,
			 * exactly as every other migration of a queued task
			 * does.
			 */
			rq = move_queued_task(rq, NULL, p, valid_task_cpu(p));
		}
		__task_rq_unlock(rq, p, NULL);
	}
}

/* migrate_disable()/migrate_enable() are inline in <linux/sched.h> now. */
#endif

/**
 * init_idle - set up an idle thread for a given CPU
 * @idle: task in question
 * @cpu: cpu the idle task belongs to
 *
 * NOTE: this function does not set the idle thread's NEED_RESCHED
 * flag, to make booting more robust.
 */
void init_idle(struct task_struct *idle, int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	unsigned long flags;

	raw_spin_lock_irqsave(&idle->pi_lock, flags);
	raw_spin_lock(rq->lock);
	idle->last_ran = rq->niffies;
	time_slice_expired(idle, rq);
	idle->__state = TASK_RUNNING;
	/* Setting prio to illegal value shouldn't matter when never queued */
	idle->prio = PRIO_LIMIT;
	idle->flags |= PF_IDLE;

	scs_task_reset(idle);
	kasan_unpoison_task_stack(idle);

#ifdef CONFIG_SMP
	/*
	 * It's possible that init_idle() gets called multiple times on a task,
	 * in that case do_set_cpus_allowed() will not do the right thing.
	 *
	 * And since this is boot we can forgo the serialisation.
	 */
	{
		struct affinity_context ac = { .new_mask = cpumask_of(cpu) };

		set_cpus_allowed_common(idle, &ac);
	}
#ifdef CONFIG_SMT_NICE
	idle->smt_bias = 0;
#endif
#endif
	set_rq_task(rq, idle);

	/* Silence PROVE_RCU */
	rcu_read_lock();
	set_task_cpu(idle, cpu);
	rcu_read_unlock();

	rq->idle = idle;
	rcu_assign_pointer(rq->curr, idle);
	idle->on_rq = TASK_ON_RQ_QUEUED;
	raw_spin_unlock(rq->lock);
	raw_spin_unlock_irqrestore(&idle->pi_lock, flags);

	/* Set the preempt count _outside_ the spinlocks! */
	init_idle_preempt_count(idle, cpu);

	ftrace_graph_init_idle_task(idle, cpu);
	vtime_init_idle(idle, cpu);
#ifdef CONFIG_SMP
	sprintf(idle->comm, "%s/%d", INIT_TASK_COMM, cpu);
#endif
}

int cpuset_cpumask_can_shrink(const struct cpumask __maybe_unused *cur,
			      const struct cpumask __maybe_unused *trial)
{
	return 1;
}

int task_can_attach(struct task_struct *p)
{
	int ret = 0;

	/*
	 * Kthreads which disallow setaffinity shouldn't be moved
	 * to a new cpuset; we don't want to change their CPU
	 * affinity and isolating such threads by their set of
	 * allowed nodes is unnecessary.  Thus, cpusets are not
	 * applicable for such threads.  This prevents checking for
	 * success of set_cpus_allowed_ptr() on all attached tasks
	 * before cpus_mask may be changed.
	 */
	if (p->flags & PF_NO_SETAFFINITY)
		ret = -EINVAL;

	return ret;
}

void resched_cpu(int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;

	rq_lock_irqsave(rq, &rf);
	if (cpu_online(cpu) || cpu == smp_processor_id())
		resched_curr(rq);
	rq_unlock_irqrestore(rq, &rf);
}

#ifdef CONFIG_SMP
#ifdef CONFIG_NO_HZ_COMMON
void nohz_balance_enter_idle(int cpu) {}

/*
 * In the semi idle case, use the nearest busy CPU for migrating timers
 * from an idle CPU.  This is good for power-savings.
 *
 * We don't do similar optimization for completely idle system, as
 * selecting an idle CPU will add more delays to the timers than intended
 * (as that CPU's timer base may not be uptodate wrt jiffies etc).
 */
int get_nohz_timer_target(void)
{
	int i, cpu = smp_processor_id(), default_cpu = -1;
	struct sched_domain *sd;

	if (housekeeping_cpu(cpu, HK_TYPE_TIMER)) {
		if (!idle_cpu(cpu))
			return cpu;
		default_cpu = cpu;
	}

	rcu_read_lock();
	for_each_domain(cpu, sd) {
		for_each_cpu_and(i, sched_domain_span(sd),
			housekeeping_cpumask(HK_TYPE_TIMER)) {
			if (cpu == i)
				continue;

			if (!idle_cpu(i)) {
				cpu = i;
				goto unlock;
			}
		}
	}

	if (default_cpu == -1)
		default_cpu = housekeeping_any_cpu(HK_TYPE_TIMER);
	cpu = default_cpu;
unlock:
	rcu_read_unlock();
	return cpu;
}

/*
 * When add_timer_on() enqueues a timer into the timer wheel of an
 * idle CPU then this timer might expire before the next timer event
 * which is scheduled to wake up that CPU. In case of a completely
 * idle system the next event might even be infinite time into the
 * future. wake_up_idle_cpu() ensures that the CPU is woken up and
 * leaves the inner idle loop so the newly added timer is taken into
 * account when the CPU goes back to idle and evaluates the timer
 * wheel for the next timer event.
 */
static void wake_up_idle_cpu(int cpu)
{
	if (cpu == smp_processor_id())
		return;

	if (set_nr_and_not_polling(cpu_rq(cpu)->idle))
		smp_sched_reschedule(cpu);
	else
		trace_sched_wake_idle_without_ipi(cpu);
}

static bool wake_up_full_nohz_cpu(int cpu)
{
	/*
	 * We just need the target to call irq_exit() and re-evaluate
	 * the next tick. The nohz full kick at least implies that.
	 * If needed we can still optimize that later with an
	 * empty IRQ.
	 */
	if (cpu_is_offline(cpu))
		return true;  /* Don't try to wake offline CPUs. */
	if (tick_nohz_full_cpu(cpu)) {
		if (cpu != smp_processor_id() ||
		    tick_nohz_tick_stopped())
			tick_nohz_full_kick_cpu(cpu);
		return true;
	}

	return false;
}

/*
 * Wake up the specified CPU.  If the CPU is going offline, it is the
 * caller's responsibility to deal with the lost wakeup, for example,
 * by hooking into the CPU_DEAD notifier like timers and hrtimers do.
 */
void wake_up_nohz_cpu(int cpu)
{
	if (!wake_up_full_nohz_cpu(cpu))
		wake_up_idle_cpu(cpu);
}
#endif /* CONFIG_NO_HZ_COMMON */

/*
 * This is how migration works:
 *
 * 1) we invoke migration_cpu_stop() on the target CPU using
 *    stop_one_cpu().
 * 2) stopper starts to run (implicitly forcing the migrated thread
 *    off the CPU)
 * 3) it checks whether the migrated task is still in the wrong runqueue.
 * 4) if it's in the wrong runqueue then the migration thread removes
 *    it and puts it into the right queue.
 * 5) stopper completes and stop_one_cpu() returns and the migration
 *    is done.
 */

/*
 * move_queued_task - move a queued task to new rq.
 *
 * Returns (locked) new rq. Old rq's lock is released. Running tasks
 * are not on the skiplist, so callers must use task_queued().
 */
static struct rq *move_queued_task(struct rq *rq,
				   struct rq_flags __always_unused *rf,
				   struct task_struct *p, int new_cpu)
{
	lockdep_assert_held(rq->lock);

	dequeue_task(rq, p, 0);
	set_task_cpu(p, new_cpu);
	rq_unlock(rq);

	rq = cpu_rq(new_cpu);

	rq_lock(rq);
	WARN_ON_ONCE(task_cpu(p) != new_cpu);
	enqueue_task(rq, p, ENQUEUE_MIGRATED);
	try_preempt(p, rq);

	return rq;
}

struct set_affinity_pending;

struct migration_arg {
	struct task_struct		*task;
	int				dest_cpu;
	struct set_affinity_pending	*pending;
};

/*
 * @refs: number of wait_for_completion()
 * @stop_pending: is @stop_work in use
 */
struct set_affinity_pending {
	refcount_t		refs;
	unsigned int		stop_pending;
	struct completion	done;
	struct cpu_stop_work	stop_work;
	struct migration_arg	arg;
};

/*
 * The CPU chosen for @p can go down between being picked and the stopper
 * getting to run. Leaving @p where it is would complete the affinity change
 * with the task outside its own mask, which a later migrate_enable() trips
 * over, so find another CPU. Only if there is none left in the mask is the
 * mask itself overridden, in which case unbind_zero() puts back what userspace
 * asked for once one of its CPUs returns.
 */
static int migration_fallback_cpu(struct task_struct *p)
{
	const struct cpumask *possible_mask = task_cpu_possible_mask(p);
	const struct cpumask *valid_mask = cpu_active_mask;
	struct affinity_context ac = { .flags = SCA_USER };
	bool zerobound = p->zerobound;
	int cpu;

	for_each_cpu_and(cpu, p->cpus_ptr, cpu_online_mask) {
		if (is_cpu_allowed(p, cpu))
			return cpu;
	}

	if (!zerobound && p->user_cpus_ptr) {
		cpumask_copy(p->user_cpus_ptr, &p->cpus_mask);
		zerobound = true;
	}
	if (!cpumask_intersects(possible_mask, valid_mask))
		possible_mask = cpu_possible_mask;
	ac.new_mask = possible_mask;
	__do_set_cpus_allowed(p, &ac);
	p->zerobound = zerobound;

	return cpumask_any_and(possible_mask, valid_mask);
}

static int migration_cpu_stop(void *data)
{
	struct migration_arg *arg = data;
	struct set_affinity_pending *pending = arg->pending;
	struct task_struct *p = arg->task;
	struct rq *rq = this_rq();
	bool complete = false;
	struct rq_flags rf;

	/*
	 * The original target CPU might have gone down and we might
	 * be on another CPU but it doesn't matter.
	 */
	local_irq_save(rf.flags);
	/*
	 * Flush pending wakeups so we do not miss enforcing cpus_ptr,
	 * see set_cpus_allowed_ptr()'s TASK_WAKING test.
	 */
	flush_smp_call_function_queue();

	raw_spin_lock(&p->pi_lock);
	rq_lock(rq);

	/*
	 * If we were passed a pending, then ->stop_pending was set, thus
	 * p->migration_pending must have remained stable.
	 */
	WARN_ON_ONCE(pending && pending != p->migration_pending);

	/*
	 * If task_rq(p) != rq, it cannot be migrated here, because we're
	 * holding rq->lock. If p is not queued it cannot get enqueued
	 * because we're holding p->pi_lock.
	 */
	if (task_rq(p) == rq) {
		if (is_migration_disabled(p))
			goto out;

		if (pending) {
			p->migration_pending = NULL;
			complete = true;

			if (cpumask_test_cpu(task_cpu(p), &p->cpus_mask))
				goto out;
		}

		/*
		 * Mainline updates the rq clock before moving the task here.
		 * MuQSS has no need to: dequeue_task() and enqueue_task() each
		 * call update_clocks() on the runqueue they touch, so niffies,
		 * which deadlines are based on, is current on both sides of
		 * the migration. Adding one here would only be redundant.
		 */
		if (task_queued(p)) {
			int cpu = arg->dest_cpu;

			if (!is_cpu_allowed(p, cpu))
				cpu = migration_fallback_cpu(p);
			rq = move_queued_task(rq, &rf, p, cpu);
		} else
			p->wake_cpu = arg->dest_cpu;
	} else if (pending) {
		/*
		 * The task moved before the stopper got to run. We're
		 * holding ->pi_lock, so the allowed mask is stable - if
		 * it got somewhere allowed, we're done.
		 */
		if (cpumask_test_cpu(task_cpu(p), p->cpus_ptr)) {
			p->migration_pending = NULL;
			complete = true;
			goto out;
		}

		/*
		 * When migrate_enable() hits a rq mis-match we can't
		 * reliably determine is_migration_disabled() and so
		 * have to chase after it.
		 */
		WARN_ON_ONCE(!pending->stop_pending);
		preempt_disable();
		rq_unlock(rq);
		raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);
		stop_one_cpu_nowait(task_cpu(p), migration_cpu_stop,
				    &pending->arg, &pending->stop_work);
		preempt_enable();
		return 0;
	}
out:
	if (pending)
		pending->stop_pending = false;
	rq_unlock(rq);
	raw_spin_unlock_irqrestore(&p->pi_lock, rf.flags);

	if (complete)
		complete_all(&pending->done);

	return 0;
}

/*
 * When given a valid mask, __set_cpus_allowed_ptr() must block until
 * the designated task is enqueued on an allowed CPU. A running task
 * is kicked off with the CPU stopper. A migrate_disable() region on
 * the target delays that move until the outermost migrate_enable();
 * concurrent waiters share one set_affinity_pending.
 */
static int affine_move_task(struct rq *rq, struct task_struct *p,
			    struct rq_flags *rf, int dest_cpu, unsigned int flags)
{
	struct set_affinity_pending my_pending = { }, *pending = NULL;
	bool stop_pending, complete = false;

	/* Can the task run on the task's current CPU? If so, we're done */
	if (cpumask_test_cpu(task_cpu(p), &p->cpus_mask)) {
		/*
		 * If there are pending waiters, but no pending stop_work,
		 * then complete now.
		 */
		pending = p->migration_pending;
		if (pending && !pending->stop_pending) {
			p->migration_pending = NULL;
			complete = true;
		}

		task_rq_unlock(rq, p, rf);

		if (complete)
			complete_all(&pending->done);

		return 0;
	}

	if (!(flags & SCA_MIGRATE_ENABLE)) {
		/* serialized by p->pi_lock */
		if (!p->migration_pending) {
			refcount_set(&my_pending.refs, 1);
			init_completion(&my_pending.done);
			my_pending.arg = (struct migration_arg) {
				.task = p,
				.dest_cpu = dest_cpu,
				.pending = &my_pending,
			};

			p->migration_pending = &my_pending;
		} else {
			pending = p->migration_pending;
			refcount_inc(&pending->refs);
			/*
			 * Affinity has changed, but we've already installed a
			 * pending. migration_cpu_stop() *must* see this, else
			 * we risk completing despite a task on a disallowed
			 * CPU. Serialized by p->pi_lock.
			 */
			pending->arg.dest_cpu = dest_cpu;
		}
	}
	pending = p->migration_pending;
	/*
	 * !MIGRATE_ENABLE installs a pending if there wasn't one.
	 * MIGRATE_ENABLE only gets here because the current CPU no
	 * longer matches, so a concurrent set_cpus_allowed_ptr()
	 * should still be pending completion.
	 */
	if (WARN_ON_ONCE(!pending)) {
		task_rq_unlock(rq, p, rf);
		return -EINVAL;
	}

	if (task_running(rq, p) || READ_ONCE(p->__state) == TASK_WAKING) {
		/*
		 * MIGRATE_ENABLE gets here because 'p == current'. For
		 * anything else we cannot do is_migration_disabled();
		 * punt and have the stopper handle it race-free.
		 */
		stop_pending = pending->stop_pending;
		if (!stop_pending)
			pending->stop_pending = true;

		preempt_disable();
		task_rq_unlock(rq, p, rf);
		if (!stop_pending) {
			stop_one_cpu_nowait(cpu_of(rq), migration_cpu_stop,
					    &pending->arg, &pending->stop_work);
		}
		preempt_enable();

		if (flags & SCA_MIGRATE_ENABLE)
			return 0;
	} else {
		if (!is_migration_disabled(p)) {
			if (task_queued(p))
				rq = move_queued_task(rq, rf, p, dest_cpu);

			if (!pending->stop_pending) {
				p->migration_pending = NULL;
				complete = true;
			}
		}
		task_rq_unlock(rq, p, rf);

		if (complete)
			complete_all(&pending->done);
	}

	wait_for_completion(&pending->done);

	if (refcount_dec_and_test(&pending->refs))
		wake_up_var(&pending->refs); /* No UaF, just an address */

	/*
	 * Block the original owner of &pending until all subsequent
	 * callers have seen the completion and decremented the refcount
	 */
	wait_var_event(&my_pending.refs, !refcount_read(&my_pending.refs));

	WARN_ON_ONCE(my_pending.stop_pending);

	return 0;
}

/*
 * Record @new_mask as the affinity userspace asked for, handing back the
 * allocation it displaced for the caller to free once the locks are
 * dropped. An explicit request also supersedes any override bind_zero()
 * had to force, since this mask is the one that is wanted now.
 */
static cpumask_t *set_user_cpus_ptr(struct task_struct *p,
				    const struct cpumask *new_mask,
				    cpumask_t *user_mask)
{
	lockdep_assert_held(&p->pi_lock);

	if (user_mask) {
		cpumask_copy(user_mask, new_mask);
		swap(p->user_cpus_ptr, user_mask);
	}
	p->zerobound = false;

	return user_mask;
}

/*
 * Change a given task's CPU affinity. Migrate the thread to a
 * proper CPU and schedule it away if the CPU it's executing on
 * is removed from the allowed bitmask.
 *
 * NOTE: the caller must have a valid reference to the task, the
 * task must not exit() & deallocate itself prematurely. The
 * call is not atomic; no spinlocks may be held.
 */
static int __set_cpus_allowed_ptr(struct task_struct *p,
				  const struct cpumask *new_mask,
				  u32 flags)
{
	const struct cpumask *cpu_valid_mask = cpu_active_mask;
	cpumask_t *user_mask = NULL;
	unsigned int dest_cpu;
	struct rq_flags rf;
	struct rq *rq;
	int ret = 0;

	/*
	 * user_cpus_ptr keeps what userspace asked for so that
	 * relax_compatible_cpus_allowed_ptr() and unbind_zero() have
	 * something to put back. Only sched_setaffinity() passes SCA_USER
	 * and it is always sleepable, so make room before taking any lock;
	 * failing here only costs the task that restore, not the syscall.
	 */
	if (flags & SCA_USER)
		user_mask = kmalloc(cpumask_size(), GFP_KERNEL);

	rq = task_rq_lock(p, &rf);
	update_rq_clock(rq);

	if ((p->flags & PF_KTHREAD) || is_migration_disabled(p)) {
		/*
		 * Kernel threads are allowed on online && !active CPUs. On the
		 * way down is_cpu_allowed() refuses them unless
		 * KTHREAD_IS_PER_CPU, and bind_zero() pushes off any that got
		 * there at the last minute.
		 *
		 * migrate_disabled() tasks must not fail the dest pick
		 * on SCA_MIGRATE_ENABLE or we skip set_cpus_allowed_common()
		 * and never reset p->cpus_ptr.
		 */
		cpu_valid_mask = cpu_online_mask;
	}

	/*
	 * Must re-check here, to close a race against __kthread_bind(),
	 * sched_setaffinity() is not guaranteed to observe the flag.
	 */
	if ((flags & SCA_CHECK) && (p->flags & PF_NO_SETAFFINITY)) {
		ret = -EINVAL;
		goto out;
	}

	if (!(flags & SCA_MIGRATE_ENABLE)) {
		if (cpumask_equal(&p->cpus_mask, new_mask)) {
			/*
			 * Nothing to change, but asking for exactly the mask
			 * bind_zero() forced is still userspace choosing it,
			 * and takes over from the restore. An internal caller
			 * changing nothing must not cost the task that.
			 */
			if (flags & SCA_USER)
				user_mask = set_user_cpus_ptr(p, new_mask,
							      user_mask);
			goto out;
		}

		if (WARN_ON_ONCE(p == current &&
				 is_migration_disabled(p) &&
				 !cpumask_test_cpu(task_cpu(p), new_mask))) {
			ret = -EBUSY;
			goto out;
		}
	}

	/*
	 * Picking a ~random cpu helps in cases where we are changing affinity
	 * for groups of tasks (ie. cpuset), so that load balancing is not
	 * immediately required to distribute the tasks within their new mask.
	 */
	dest_cpu = cpumask_any_and_distribute(cpu_valid_mask, new_mask);
	if (dest_cpu >= nr_cpu_ids) {
		ret = -EINVAL;
		goto out;
	}

	{
		struct affinity_context ac = {
			.new_mask = new_mask,
			.flags = flags,
		};

		__do_set_cpus_allowed(p, &ac);
	}

	/*
	 * migrate_enable() only reinstates cpus_mask, so it is not a change
	 * of what the task wants and must not disturb what is saved.
	 */
	if (!(flags & SCA_MIGRATE_ENABLE))
		user_mask = set_user_cpus_ptr(p, new_mask, user_mask);

	ret = affine_move_task(rq, p, &rf, dest_cpu, flags);
	kfree(user_mask);

	return ret;

out:
	task_rq_unlock(rq, p, &rf);
	kfree(user_mask);

	return ret;
}

int set_cpus_allowed_ptr(struct task_struct *p, const struct cpumask *new_mask)
{
	return __set_cpus_allowed_ptr(p, new_mask, 0);
}
EXPORT_SYMBOL_GPL(set_cpus_allowed_ptr);

#ifdef CONFIG_HOTPLUG_CPU
/*
 * Skip affinity rewrite for tasks whose mask is managed elsewhere: the
 * hotplug/stopper threads, idle, and kthreads that forbid setaffinity
 * (including KTHREAD_IS_PER_CPU, rebound on unpark).
 */
static bool bind_zero_skip_affinity(struct task_struct *p, struct rq *rq)
{
	return p == current || is_idle_task(p) || p == rq->stop ||
	       (p->flags & PF_NO_SETAFFINITY) || kthread_is_per_cpu(p);
}

/*
 * Move @p off @src_cpu under pi+rq lock, and only override its affinity
 * if losing @src_cpu would leave it with no active CPU at all.
 *
 * Like mainline, the common case does not touch cpus_mask: an offline or
 * deactivated CPU is already refused by is_cpu_allowed(), sched_other_cpu(),
 * needs_other_cpu() and valid_task_cpu(), so the mask needs no editing and
 * the task keeps the affinity userspace asked for across a hotplug cycle.
 * Narrowing here would be permanent, as unbind_zero() only restores tasks
 * that were forced.
 *
 * The desperate case still has to put the task somewhere: substitute an
 * active fallback (usually CPU0) for @src_cpu and record that with
 * zerobound, stashing the mask being replaced in user_cpus_ptr so
 * unbind_zero() can put back exactly what userspace asked for once
 * @src_cpu returns.
 *
 * migrate_disable() tasks keep their pin (cpus_ptr) and are left for
 * wait_empty to wait out; only cpus_mask is updated so migrate_enable()
 * will affine_move them.
 */
static int bind_zero_one(struct task_struct *p, int src_cpu)
{
	cpumask_t *user_mask, new_mask;
	struct rq_flags rf;
	struct rq *rq;
	int dest, bound = 0;

	/*
	 * The override below cannot allocate under the runqueue lock, so
	 * speculatively provide it room for the old mask here. Almost every
	 * task takes the fast path and hands this straight back.
	 */
	user_mask = kmalloc(cpumask_size(), GFP_ATOMIC);

	rq = task_rq_lock(p, &rf);

	if (!bind_zero_skip_affinity(p, rq) &&
	    cpumask_test_cpu(src_cpu, &p->cpus_mask)) {
		cpumask_copy(&new_mask, &p->cpus_mask);
		cpumask_clear_cpu(src_cpu, &new_mask);
		if (!cpumask_intersects(&new_mask, cpu_active_mask)) {
			dest = cpumask_any(cpu_active_mask);
			if (dest >= nr_cpu_ids)
				dest = cpumask_any(cpu_online_mask);
			if (dest < nr_cpu_ids) {
				struct affinity_context ac = {
					.new_mask = &new_mask
				};

				/*
				 * Only the first override saves; a second one
				 * would only be replacing an already forced
				 * mask with another. What is being displaced
				 * is what has to come back, so it takes over
				 * any mask sched_setaffinity() left here -
				 * reusing its allocation - rather than let a
				 * request cpusets have since narrowed be
				 * restored wider than the cpuset allows.
				 */
				if (!p->zerobound) {
					if (p->user_cpus_ptr) {
						cpumask_copy(p->user_cpus_ptr,
							     &p->cpus_mask);
					} else if (user_mask) {
						cpumask_copy(user_mask,
							     &p->cpus_mask);
						p->user_cpus_ptr = user_mask;
						user_mask = NULL;
					}
				}
				cpumask_set_cpu(dest, &new_mask);
				p->zerobound = true;
				__do_set_cpus_allowed(p, &ac);
				bound = 1;
			}
		}
	}

	if (task_cpu(p) == src_cpu && p != current &&
	    !is_idle_task(p) && p != rq->stop &&
	    !is_migration_disabled(p)) {
		dest = valid_task_cpu(p);
		if (dest != src_cpu) {
			/*
			 * Only a queued task has to be moved. A blocked one is
			 * on no runqueue, so it does not hold @src_cpu up, and
			 * its destination must not be stamped into wake_cpu:
			 * that arms return_task()'s migration handshake, which
			 * would then fire on a task nobody is migrating. Its
			 * wakeup picks an allowed CPU by itself.
			 */
			if (task_queued(p))
				rq = move_queued_task(rq, &rf, p, dest);
		}
	}

	task_rq_unlock(rq, p, &rf);
	kfree(user_mask);
	return bound;
}

/*
 * Called from sched_cpu_wait_empty() (sleepable) on the outgoing CPU.
 * Walk every task and move anyone still queued here. Affinity is only
 * overridden for the few tasks @src_cpu leaving would otherwise strand,
 * so on a normal offline this reports nothing.
 */
static void bind_zero(int src_cpu)
{
	struct task_struct *g, *p;
	int bound = 0;

	if (src_cpu == 0)
		return;

	rcu_read_lock();
	for_each_process_thread(g, p) {
		if (task_cpu(p) != src_cpu &&
		    !cpumask_test_cpu(src_cpu, p->cpus_ptr) &&
		    !cpumask_test_cpu(src_cpu, &p->cpus_mask))
			continue;
		bound += bind_zero_one(p, src_cpu);
	}
	rcu_read_unlock();

	if (bound) {
		printk(KERN_INFO "MuQSS overrode affinity for %d processes left with no active cpu by offlining cpu %d\n",
		       bound, src_cpu);
	}
}

/*
 * Undo the affinity override bind_zero() had to force onto tasks that
 * @src_cpu leaving would have stranded. Hold pi+rq so cpus_mask /
 * nr_cpus_allowed stay in lockstep. Unbound kthreads are eligible — only
 * per-CPU / PF_NO_SETAFFINITY threads were skipped on the way out.
 *
 * Restoring the saved mask can take the CPU the task is on right now away
 * from it, so kick it off exactly like do_set_cpus_allowed() does.
 */
static void unbind_zero(int src_cpu)
{
	int restored = 0, unbound = 0;
	struct task_struct *g, *p;

	if (src_cpu == 0)
		return;

	rcu_read_lock();
	for_each_process_thread(g, p) {
		struct rq_flags rf;
		struct rq *rq;

		if (!p->zerobound)
			continue;

		rq = task_rq_lock(p, &rf);
		if (!p->zerobound) {
			task_rq_unlock(rq, p, &rf);
			continue;
		}

		if (likely(p->user_cpus_ptr)) {
			/*
			 * Wait for one of the CPUs the task actually wanted,
			 * or restoring would strand it all over again. The
			 * saved mask stays put once copied back: it is still
			 * what the task wants, and what a later override or
			 * relax_compatible_cpus_allowed_ptr() restores.
			 */
			if (cpumask_test_cpu(src_cpu, p->user_cpus_ptr)) {
				struct affinity_context ac = {
					.new_mask = p->user_cpus_ptr
				};

				__do_set_cpus_allowed(p, &ac);
				p->zerobound = false;
				restored++;
			}
		} else if (!cpumask_test_cpu(src_cpu, &p->cpus_mask)) {
			/*
			 * bind_zero() had no room to save the old mask, so
			 * hand @src_cpu back and stop there rather than
			 * accumulate every CPU that ever comes online.
			 */
			cpumask_set_cpu(src_cpu, &p->cpus_mask);
			p->nr_cpus_allowed = cpumask_weight(&p->cpus_mask);
			p->zerobound = false;
			unbound++;
		}

		if (!p->zerobound && needs_other_cpu(p, task_cpu(p))) {
			int dest = valid_task_cpu(p);

			/*
			 * As in bind_zero_one(), a blocked task is left alone
			 * rather than having @dest stamped into its wake_cpu,
			 * which would arm return_task()'s migration handshake
			 * for a migration that is not happening.
			 */
			if (task_queued(p))
				rq = move_queued_task(rq, &rf, p, dest);
			else if (task_running(rq, p)) {
				set_task_cpu(p, dest);
				resched_task(p);
			}
		}

		task_rq_unlock(rq, p, &rf);
	}
	rcu_read_unlock();

	if (restored) {
		printk(KERN_INFO "MuQSS restored the original affinity of %d processes by onlining cpu %d\n",
		       restored, src_cpu);
	}
	if (unbound) {
		printk(KERN_INFO "MuQSS added affinity for %d processes to cpu %d\n",
		       unbound, src_cpu);
	}
}

/*
 * idle_task_exit() is an empty inline in <linux/sched/hotplug.h> now; the
 * outgoing CPU switches back to init_mm from sched_cpu_wait_empty() instead.
 */
#else /* CONFIG_HOTPLUG_CPU */
static void unbind_zero(int src_cpu) {}
#endif /* CONFIG_HOTPLUG_CPU */

void sched_set_stop_task(int cpu, struct task_struct *stop)
{
	struct sched_param stop_param = { .sched_priority = STOP_PRIO };
	struct sched_param start_param = { .sched_priority = 0 };
	struct task_struct *old_stop = cpu_rq(cpu)->stop;

	if (stop) {
		/*
		 * Make it appear like a SCHED_FIFO task, its something
		 * userspace knows about and won't get confused about.
		 *
		 * Also, it will make PI more or less work without too
		 * much confusion -- but then, stop work should not
		 * rely on PI working anyway.
		 */
		sched_setscheduler_nocheck(stop, SCHED_FIFO, &stop_param);
	}

	cpu_rq(cpu)->stop = stop;

	if (old_stop) {
		/*
		 * Reset it back to a normal scheduling policy so that
		 * it can die in pieces.
		 */
		sched_setscheduler_nocheck(old_stop, SCHED_NORMAL, &start_param);
	}
}

#if defined(CONFIG_SCHED_DEBUG) && defined(CONFIG_SYSCTL)

static struct ctl_table sd_ctl_dir[] = {
	{
		.procname	= "sched_domain",
		.mode		= 0555,
	},
	{}
};

static struct ctl_table sd_ctl_root[] = {
	{
		.procname	= "kernel",
		.mode		= 0555,
		.child		= sd_ctl_dir,
	},
	{}
};

static struct ctl_table *sd_alloc_ctl_entry(int n)
{
	struct ctl_table *entry =
		kcalloc(n, sizeof(struct ctl_table), GFP_KERNEL);

	return entry;
}

static void sd_free_ctl_entry(struct ctl_table **tablep)
{
	struct ctl_table *entry;

	/*
	 * In the intermediate directories, both the child directory and
	 * procname are dynamically allocated and could fail but the mode
	 * will always be set. In the lowest directory the names are
	 * static strings and all have proc handlers.
	 */
	for (entry = *tablep; entry->mode; entry++) {
		if (entry->child)
			sd_free_ctl_entry(&entry->child);
		if (entry->proc_handler == NULL)
			kfree(entry->procname);
	}

	kfree(*tablep);
	*tablep = NULL;
}

static void
set_table_entry(struct ctl_table *entry,
		const char *procname, void *data, int maxlen,
		umode_t mode, proc_handler *proc_handler)
{
	entry->procname = procname;
	entry->data = data;
	entry->maxlen = maxlen;
	entry->mode = mode;
	entry->proc_handler = proc_handler;
}

static struct ctl_table *
sd_alloc_ctl_domain_table(struct sched_domain *sd)
{
	struct ctl_table *table = sd_alloc_ctl_entry(9);

	if (table == NULL)
		return NULL;

	set_table_entry(&table[0], "min_interval",	  &sd->min_interval,	    sizeof(long), 0644, proc_doulongvec_minmax);
	set_table_entry(&table[1], "max_interval",	  &sd->max_interval,	    sizeof(long), 0644, proc_doulongvec_minmax);
	set_table_entry(&table[2], "busy_factor",	  &sd->busy_factor,	    sizeof(int),  0644, proc_dointvec_minmax);
	set_table_entry(&table[3], "imbalance_pct",	  &sd->imbalance_pct,	    sizeof(int),  0644, proc_dointvec_minmax);
	set_table_entry(&table[4], "cache_nice_tries",	  &sd->cache_nice_tries,    sizeof(int),  0644, proc_dointvec_minmax);
	set_table_entry(&table[5], "flags",		  &sd->flags,		    sizeof(int),  0644, proc_dointvec_minmax);
	set_table_entry(&table[6], "max_newidle_lb_cost", &sd->max_newidle_lb_cost, sizeof(long), 0644, proc_doulongvec_minmax);
	set_table_entry(&table[7], "name",		  sd->name,	       CORENAME_MAX_SIZE, 0444, proc_dostring);
	/* &table[8] is terminator */

	return table;
}

static struct ctl_table *sd_alloc_ctl_cpu_table(int cpu)
{
	struct ctl_table *entry, *table;
	struct sched_domain *sd;
	int domain_num = 0, i;
	char buf[32];

	for_each_domain(cpu, sd)
		domain_num++;
	entry = table = sd_alloc_ctl_entry(domain_num + 1);
	if (table == NULL)
		return NULL;

	i = 0;
	for_each_domain(cpu, sd) {
		snprintf(buf, 32, "domain%d", i);
		entry->procname = kstrdup(buf, GFP_KERNEL);
		entry->mode = 0555;
		entry->child = sd_alloc_ctl_domain_table(sd);
		entry++;
		i++;
	}
	return table;
}

static cpumask_var_t sd_sysctl_cpus;
static struct ctl_table_header *sd_sysctl_header;

void register_sched_domain_sysctl(void)
{
	static struct ctl_table *cpu_entries;
	static struct ctl_table **cpu_idx;
	char buf[32];
	int i;

	if (!cpu_entries) {
		cpu_entries = sd_alloc_ctl_entry(num_possible_cpus() + 1);
		if (!cpu_entries)
			return;

		WARN_ON(sd_ctl_dir[0].child);
		sd_ctl_dir[0].child = cpu_entries;
	}

	if (!cpu_idx) {
		struct ctl_table *e = cpu_entries;

		cpu_idx = kcalloc(nr_cpu_ids, sizeof(struct ctl_table*), GFP_KERNEL);
		if (!cpu_idx)
			return;

		/* deal with sparse possible map */
		for_each_possible_cpu(i) {
			cpu_idx[i] = e;
			e++;
		}
	}

	if (!cpumask_available(sd_sysctl_cpus)) {
		if (!alloc_cpumask_var(&sd_sysctl_cpus, GFP_KERNEL))
			return;

		/* init to possible to not have holes in @cpu_entries */
		cpumask_copy(sd_sysctl_cpus, cpu_possible_mask);
	}

	for_each_cpu(i, sd_sysctl_cpus) {
		struct ctl_table *e = cpu_idx[i];

		if (e->child)
			sd_free_ctl_entry(&e->child);

		if (!e->procname) {
			snprintf(buf, 32, "cpu%d", i);
			e->procname = kstrdup(buf, GFP_KERNEL);
		}
		e->mode = 0555;
		e->child = sd_alloc_ctl_cpu_table(i);

		__cpumask_clear_cpu(i, sd_sysctl_cpus);
	}

	WARN_ON(sd_sysctl_header);
	sd_sysctl_header = register_sysctl_table(sd_ctl_root);
}

void dirty_sched_domain_sysctl(int cpu)
{
	if (cpumask_available(sd_sysctl_cpus))
		__cpumask_set_cpu(cpu, sd_sysctl_cpus);
}

/* may be called multiple times per register */
void unregister_sched_domain_sysctl(void)
{
	unregister_sysctl_table(sd_sysctl_header);
	sd_sysctl_header = NULL;
}
#endif /* CONFIG_SYSCTL */

void set_rq_online(struct rq *rq)
{
	if (!rq->online) {
		cpumask_set_cpu(cpu_of(rq), rq->rd->online);
		rq->online = true;
	}
}

void set_rq_offline(struct rq *rq)
{
	if (rq->online) {
		int cpu = cpu_of(rq);

		cpumask_clear_cpu(cpu, rq->rd->online);
		rq->online = false;
		clear_cpuidle_map(cpu);
	}
}

/*
 * used to mark begin/end of suspend/resume:
 */
static int num_cpus_frozen;

/*
 * Update cpusets according to cpu_active mask.  If cpusets are
 * disabled, cpuset_update_active_cpus() becomes a simple wrapper
 * around partition_sched_domains().
 *
 * If we come here as part of a suspend/resume, don't touch cpusets because we
 * want to restore it back to its original state upon resume anyway.
 */
static void cpuset_cpu_active(void)
{
	if (cpuhp_tasks_frozen) {
		/*
		 * num_cpus_frozen tracks how many CPUs are involved in suspend
		 * resume sequence. As long as this is not the last online
		 * operation in the resume sequence, just build a single sched
		 * domain, ignoring cpusets.
		 */
		partition_sched_domains(1, NULL, NULL);
		if (--num_cpus_frozen)
			return;
		/*
		 * This is the last CPU online operation. So fall through and
		 * restore the original sched domains by considering the
		 * cpuset configurations.
		 */
		cpuset_force_rebuild();
	}

	cpuset_update_active_cpus();
}

static int cpuset_cpu_inactive(unsigned int cpu)
{
	if (!cpuhp_tasks_frozen) {
		cpuset_update_active_cpus();
	} else {
		num_cpus_frozen++;
		partition_sched_domains(1, NULL, NULL);
	}
	return 0;
}

int sched_cpu_activate(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;

	/*
	 * When going up, increment the number of cores with SMT present.
	 * cpu_smt_mask() is cpumask_of(cpu) when !CONFIG_SCHED_SMT, so this
	 * never fires there.
	 */
	if (cpumask_weight(cpu_smt_mask(cpu)) == 2)
		static_branch_inc_cpuslocked(&sched_smt_present);

	set_cpu_active(cpu, true);

	if (sched_smp_initialized) {
		sched_domains_numa_masks_set(cpu);
		cpuset_cpu_active();
	}

	/*
	 * Put the rq online, if not already. This happens:
	 *
	 * 1) In the early boot process, because we build the real domains
	 *    after all CPUs have been brought up.
	 *
	 * 2) At runtime, if cpuset_cpu_active() fails to rebuild the
	 *    domains.
	 */
	rq_lock_irqsave(rq, &rf);
	if (rq->rd) {
		BUG_ON(!cpumask_test_cpu(cpu, rq->rd->span));
		set_rq_online(rq);
	}
	rq_unlock_irqrestore(rq, &rf);
	/*
	 * unbind_zero() takes each task's pi+rq lock; do not nest that
	 * under this CPU's rq lock.
	 */
	unbind_zero(cpu);

	return 0;
}

int sched_cpu_deactivate(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;
	int ret;

	set_cpu_active(cpu, false);
	/*
	 * We've cleared cpu_active_mask, wait for all preempt-disabled and RCU
	 * users of this state to go away such that all new such users will
	 * observe it.
	 *
	 * Do sync before park smpboot threads to take care the rcu boost case.
	 */
	synchronize_rcu();

	sched_domains_free_llc_id(cpu);

	rq_lock_irqsave(rq, &rf);
	if (rq->rd) {
		update_rq_clock(rq);
		BUG_ON(!cpumask_test_cpu(cpu, rq->rd->span));
		set_rq_offline(rq);
	}
	rq_unlock_irqrestore(rq, &rf);

	/*
	 * When going down, decrement the number of cores with SMT present.
	 */
	if (cpumask_weight(cpu_smt_mask(cpu)) == 2)
		static_branch_dec_cpuslocked(&sched_smt_present);

	if (!sched_smp_initialized)
		return 0;

	ret = cpuset_cpu_inactive(cpu);
	if (ret) {
		set_cpu_active(cpu, true);
		return ret;
	}
	sched_domains_numa_masks_clear(cpu);
	return 0;
}

int sched_cpu_starting(unsigned int cpu)
{
	sched_tick_start(cpu);
	return 0;
}

#ifdef CONFIG_HOTPLUG_CPU
/*
 * Invoked on the outgoing CPU in context of the CPU hotplug thread after
 * ensuring that there are no user space tasks left on the CPU.
 *
 * If there is a lazy mm in use on the hotplug thread, drop it and switch to
 * init_mm.  finish_cpu() on the control CPU drops the init_mm reference and
 * WARNs if we left anything else behind.  5.12 did this from idle_task_exit();
 * mainline now does it here from sched_cpu_wait_empty().
 */
static void __sched_force_init_mm(void)
{
	struct mm_struct *mm = current->active_mm;

	if (mm == &init_mm)
		return;

	mmgrab_lazy_tlb(&init_mm);
	current->active_mm = &init_mm;
	switch_mm_irqs_off(mm, &init_mm, current);
	finish_arch_post_lock_switch();
	mmdrop_lazy_tlb(mm);
}

static void sched_force_init_mm(void)
{
	unsigned long flags;

	local_irq_save(flags);
	__sched_force_init_mm();
	local_irq_restore(flags);
}

static void dump_rq_tasks(struct rq *rq, const char *loglvl)
{
	struct task_struct *g, *p;
	int cpu = cpu_of(rq);

	lockdep_assert_rq_held(rq);

	printk("%sCPU%d tasks (nr_running=%u nr_pinned=%u):\n",
	       loglvl, cpu, rq->nr_running, rq->nr_pinned);
	rcu_read_lock();
	for_each_process_thread(g, p) {
		if (task_cpu(p) != cpu)
			continue;
		printk("%s\tpid: %d, name: %s, queued: %d, on_rq: %d\n",
		       loglvl, p->pid, p->comm, task_queued(p), p->on_rq);
	}
	rcu_read_unlock();
}

/*
 * Invoked on the outgoing CPU after per-CPU kthreads have been parked.
 * bind_zero() takes affinity off this CPU and moves anyone still queued
 * here. Then wait until only this hotplug thread remains and every
 * migrate_disable() pin has dropped, so finish_cpu() cannot see a user mm.
 */
int sched_cpu_wait_empty(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);

	WARN_ON_ONCE(cpu != smp_processor_id());

	for (;;) {
		bind_zero(cpu);
		if (READ_ONCE(rq->nr_running) <= 1 && !READ_ONCE(rq->nr_pinned))
			break;
		schedule_timeout_uninterruptible(1);
	}

	sched_force_init_mm();
	return 0;
}

int sched_cpu_dying(unsigned int cpu)
{
	struct rq *rq = cpu_rq(cpu);
	struct rq_flags rf;

	/* Handle pending wakeups; tasks were already moved in wait_empty. */
	sched_tick_stop(cpu);

	rq_lock_irqsave(rq, &rf);
	if (rq->rd) {
		BUG_ON(!cpumask_test_cpu(cpu, rq->rd->span));
		set_rq_offline(rq);
	}
	if (rq->nr_running > 1 || rq->nr_pinned) {
		WARN(true, "Dying CPU not properly vacated!");
		dump_rq_tasks(rq, KERN_WARNING);
	}
	rq_unlock_irqrestore(rq, &rf);

	sched_start_tick(rq, cpu);
	hrexpiry_clear(rq);
	/*
	 * Belt-and-suspenders: wait_empty already switched to init_mm,
	 * but a preempting migrate_disable() task could have left a
	 * lazy user mm on current. Drop it again now that this is the
	 * last thing to run before idle takes over.
	 */
	local_irq_disable();
	__sched_force_init_mm();
	local_irq_enable();

	return 0;
}
#endif

#ifdef CONFIG_SCHED_MC
/*
 * Cheaper version of cache_cpu_idle() when MC support is compiled in but
 * CPUs have no siblings.
 */
static bool sole_cpu_idle(struct rq *rq)
{
	return rq_idle(rq);
}
#endif
#ifdef CONFIG_SCHED_SMT
static const cpumask_t *thread_cpumask(int cpu)
{
	return topology_sibling_cpumask(cpu);
}
#endif
#ifdef CONFIG_SCHED_MC
static const cpumask_t *core_cpumask(int cpu)
{
	return topology_core_cpumask(cpu);
}
/* All this CPU's shared cache siblings are idle */
static bool cache_cpu_idle(struct rq *rq)
{
	return cpumask_subset(&rq->core_mask, &cpu_idle_map);
}
/* MC siblings CPU mask which share the same LLC */
static const cpumask_t *llc_core_cpumask(int cpu)
{
#ifdef CONFIG_X86
	return per_cpu(cpu_llc_shared_map, cpu);
#else
	return topology_core_cpumask(cpu);
#endif
}
#endif

enum sched_domain_level {
	SD_LV_NONE = 0,
	SD_LV_SIBLING,
	SD_LV_MC,
	SD_LV_BOOK,
	SD_LV_CPU,
	SD_LV_NODE,
	SD_LV_ALLNODES,
	SD_LV_MAX
};

#ifdef CONFIG_SMT_NICE
/*
 * Recorded by select_leaders() and consumed by sched_init_smp() once the
 * runqueue locks have been dropped. See the comment where it is set.
 */
static bool __initdata smt_nice_needed;
#endif

/*
 * Set up the relative cache distance of each online cpu from each
 * other in a simple array for quick lookup. Locality is determined
 * by the closest sched_domain that CPUs are separated by. CPUs with
 * shared cache in SMT and MC are treated as local. Separate CPUs
 * (within the same package or physically) within the same node are
 * treated as not local. CPUs not even in the same domain (different
 * nodes) are treated as very distant.
 *
 * Called with interrupts disabled and every runqueue lock held, so nothing
 * here may sleep or wait on another CPU.
 */
static void __init select_leaders(void)
{
	struct rq *rq, *other_rq, *leader;
	struct sched_domain *sd;
	int cpu, other_cpu;
#ifdef CONFIG_SCHED_SMT
	bool smt_threads = false;
#endif

	for (cpu = 0; cpu < num_online_cpus(); cpu++) {
		rq = cpu_rq(cpu);
		leader = NULL;
		/* First check if this cpu is in the same node */
		for_each_domain(cpu, sd) {
			if (sd->level > SD_LV_MC)
				continue;
			if (rqshare != RQSHARE_ALL)
				leader = NULL;
			/* Set locality to local node if not already found lower */
			for_each_cpu(other_cpu, sched_domain_span(sd)) {
				if (rqshare >= RQSHARE_SMP) {
					other_rq = cpu_rq(other_cpu);

					/* Set the smp_leader to the first CPU */
					if (!leader)
						leader = rq;
					if (!other_rq->smp_leader)
						other_rq->smp_leader = leader;
				}
				if (rq->cpu_locality[other_cpu] > LOCALITY_SMP)
					rq->cpu_locality[other_cpu] = LOCALITY_SMP;
			}
		}

		/*
		 * Each runqueue has its own function in case it doesn't have
		 * siblings of its own allowing mixed topologies.
		 */
#ifdef CONFIG_SCHED_MC
		leader = NULL;
		if (cpumask_weight(core_cpumask(cpu)) > 1) {
			cpumask_copy(&rq->core_mask, llc_core_cpumask(cpu));
			cpumask_clear_cpu(cpu, &rq->core_mask);
			for_each_cpu(other_cpu, core_cpumask(cpu)) {
				if (rqshare == RQSHARE_MC ||
					(rqshare == RQSHARE_MC_LLC && cpumask_test_cpu(other_cpu, llc_core_cpumask(cpu)))) {
					other_rq = cpu_rq(other_cpu);

					/* Set the mc_leader to the first CPU */
					if (!leader)
						leader = rq;
					if (!other_rq->mc_leader)
						other_rq->mc_leader = leader;
				}
				if (rq->cpu_locality[other_cpu] > LOCALITY_MC) {
					/* this is to get LLC into play even in case LLC sharing is not used */
					if (cpumask_test_cpu(other_cpu, llc_core_cpumask(cpu)))
						rq->cpu_locality[other_cpu] = LOCALITY_MC_LLC;
					else
						rq->cpu_locality[other_cpu] = LOCALITY_MC;
				}
			}
			rq->cache_idle = cache_cpu_idle;
		}
#endif
#ifdef CONFIG_SCHED_SMT
		leader = NULL;
		if (cpumask_weight(thread_cpumask(cpu)) > 1) {
			cpumask_copy(&rq->thread_mask, thread_cpumask(cpu));
			cpumask_clear_cpu(cpu, &rq->thread_mask);
			for_each_cpu(other_cpu, thread_cpumask(cpu)) {
				if (rqshare == RQSHARE_SMT) {
					other_rq = cpu_rq(other_cpu);

					/* Set the smt_leader to the first CPU */
					if (!leader)
						leader = rq;
					if (!other_rq->smt_leader)
						other_rq->smt_leader = leader;
				}
				if (rq->cpu_locality[other_cpu] > LOCALITY_SMT)
					rq->cpu_locality[other_cpu] = LOCALITY_SMT;
			}
			rq->has_smt_sibling = true;
			smt_threads = true;
		}
#endif
	}

#ifdef CONFIG_SMT_NICE
	/*
	 * Only record it here; sched_init_smp() turns SMT nice on once it has
	 * dropped the runqueue locks and re-enabled interrupts.
	 *
	 * static_branch_enable() must not be called from this context. It
	 * takes cpus_read_lock() and jump_label_mutex, either of which can
	 * sleep - and scheduling from here would try to take a runqueue lock
	 * this CPU already holds - and it then patches the jump site with
	 * text_poke_bp(), which waits for every other CPU to answer a sync
	 * IPI. Any CPU spinning on one of the runqueue locks held here has
	 * interrupts disabled and can never answer, so the wait never ends and
	 * the machine is gone with nothing on the console.
	 */
	smt_nice_needed = smt_threads;
#endif

	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		for_each_online_cpu(other_cpu) {
			printk(KERN_DEBUG "MuQSS locality CPU %d to %d: %d\n", cpu, other_cpu, rq->cpu_locality[other_cpu]);
		}
	}
}

/*
 * Fold @rq into @leader while all runqueue locks are already held by
 * lock_all_rqs().  Secondary CPUs may already have tasks queued by the time
 * sched_init_smp() runs (hotplug kthreads, RCU, early kworkers), so the
 * skiplist must be drained onto the leader before its storage is freed.
 *
 * Lock handoff: rq_lock() is a plain raw_spin_lock(rq->lock) with no re-check,
 * so a CPU that had already read the follower's lock pointer would acquire the
 * old lock after we drop it and then walk the leader's skiplist without the
 * leader's lock.  share_rqs() therefore runs from stop_machine(), where no
 * other CPU can be inside or waiting on any rq lock, which is what makes
 * repointing rq->lock and freeing the old one safe.
 */
static void __init share_and_free_rq(struct rq *leader, struct rq *rq)
{
	raw_spinlock_t *old_lock = rq->lock;
	skiplist_node *old_node = rq->node;
	skiplist *old_sl = rq->sl;

	/*
	 * Move every queued task onto the leader skiplist.  nr_running is
	 * accounted against the rq the task belongs to (task_rq(p), which is
	 * unchanged here) rather than the rq owning the skiplist, so hand the
	 * counts straight back or the follower underflows on the next dequeue
	 * and the leader keeps a phantom entry forever.
	 */
	while (rq->sl->entries > 0) {
		struct task_struct *p = container_of(rq->node->next[0],
						     struct task_struct, node);

		dequeue_task(rq, p, DEQUEUE_SAVE);
		enqueue_task(leader, p, ENQUEUE_RESTORE);
		leader->nr_running--;
		rq->nr_running++;
		if (rt_task(p)) {
			leader->rt_nr_running--;
			rq->rt_nr_running++;
		}
	}

	/*
	 * A non-idle curr is not on the skiplist but still accounts for one
	 * nr_running.  Leave that count on @rq; only the shared skiplist and
	 * lock are merged.
	 */
	WARN_ON_ONCE(rq->sl->entries != 0);

	/* Point the follower at the leader's skiplist and lock. */
	rq->node = leader->node;
	rq->sl = leader->sl;
	rq->lock = leader->lock;
	rq->is_leader = false;

	/*
	 * Drop the follower's private lock, taken by lock_all_rqs().  Only the
	 * leader lock remains held for @rq, and nothing can be waiting on the
	 * old one, so free it.
	 */
	do_raw_spin_unlock(old_lock);

	kfree(old_node);
	skiplist_free(old_sl);
	kfree(old_lock);
}

/*
 * Called with every runqueue lock held via lock_all_rqs() and IRQs off.
 * Must not take locks again.  After this, only leader rqs own a unique lock;
 * unlock_all_rqs() is replaced by unlock_leader_rqs().
 */
static void __init share_rqs(void)
{
	struct rq *rq, *leader;
	int cpu;

	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		leader = rq->smp_leader;

		if (leader && rq != leader) {
			printk(KERN_INFO "MuQSS sharing SMP runqueue from CPU %d to CPU %d\n",
			       leader->cpu, rq->cpu);
			share_and_free_rq(leader, rq);
		}
	}

#ifdef CONFIG_SCHED_MC
	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		leader = rq->mc_leader;

		if (leader && rq != leader) {
			printk(KERN_INFO "MuQSS sharing MC runqueue from CPU %d to CPU %d\n",
			       leader->cpu, rq->cpu);
			share_and_free_rq(leader, rq);
		}
	}
#endif /* CONFIG_SCHED_MC */

#ifdef CONFIG_SCHED_SMT
	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		leader = rq->smt_leader;

		if (leader && rq != leader) {
			printk(KERN_INFO "MuQSS sharing SMT runqueue from CPU %d to CPU %d\n",
			       leader->cpu, rq->cpu);
			share_and_free_rq(leader, rq);
		}
	}
#endif /* CONFIG_SCHED_SMT */
}

/* Unlock each unique runqueue lock once after share_rqs(). */
static inline void unlock_leader_rqs(void)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		struct rq *rq = cpu_rq(cpu);

		if (rq->is_leader)
			do_raw_spin_unlock(rq->lock);
	}
	preempt_enable();
}

/*
 * Fold the runqueues from stop_machine() context.  Every other CPU is parked
 * in the stopper with interrupts disabled, so none of them is inside an rq
 * lock or spinning on one while share_and_free_rq() repoints a follower's
 * rq->lock at its leader and frees the old lock.  Any single CPU can run this.
 */
static int __init share_rqs_stopper(void *unused)
{
	lock_all_rqs();
	share_rqs();
	unlock_leader_rqs();

	return 0;
}

static void __init set_rq_order(struct rq *rq, int idx, struct rq *other)
{
	rq->rq_order[idx] = other;
	rq->sl_order[idx] = other->sl;
}

static void __init setup_rq_orders(void)
{
	int *selected_cpus, *ordered_cpus;
	struct rq *rq, *other_rq;
	int cpu, other_cpu, i;

	selected_cpus = kmalloc(sizeof(int) * NR_CPUS, GFP_ATOMIC);
	ordered_cpus = kmalloc(sizeof(int) * NR_CPUS, GFP_ATOMIC);

	total_runqueues = 0;
	for_each_online_cpu(cpu) {
		int locality, total_rqs = 0, total_cpus = 0;

		rq = cpu_rq(cpu);
		if (rq->is_leader)
			total_runqueues++;

		for (locality = LOCALITY_SAME; locality <= LOCALITY_DISTANT; locality++) {
			int selected_cpu_cnt, selected_cpu_idx, test_cpu_idx, cpu_idx, best_locality, test_cpu;
			int ordered_cpus_idx;

			ordered_cpus_idx = -1;
			selected_cpu_cnt = 0;

			for_each_online_cpu(test_cpu) {
				if (cpu < num_online_cpus() / 2)
					other_cpu = cpu + test_cpu;
				else
					other_cpu = cpu - test_cpu;
				if (other_cpu < 0)
					other_cpu += num_online_cpus();
				else
					other_cpu %= num_online_cpus();
				/* gather CPUs of the same locality */
				if (rq->cpu_locality[other_cpu] == locality) {
					selected_cpus[selected_cpu_cnt] = other_cpu;
					selected_cpu_cnt++;
				}
			}

			/* reserve first CPU as starting point */
			if (selected_cpu_cnt > 0) {
				ordered_cpus_idx++;
				ordered_cpus[ordered_cpus_idx] = selected_cpus[ordered_cpus_idx];
				selected_cpus[ordered_cpus_idx] = -1;
			}

			/* take each CPU and sort it within the same locality based on each inter-CPU localities */
			for (test_cpu_idx = 1; test_cpu_idx < selected_cpu_cnt; test_cpu_idx++) {
				/* starting point with worst locality and current CPU */
				best_locality = LOCALITY_DISTANT;
				selected_cpu_idx = test_cpu_idx;

				/* try to find the best locality within group */
				for (cpu_idx = 1; cpu_idx < selected_cpu_cnt; cpu_idx++) {
					/* if CPU has not been used and locality is better */
					if (selected_cpus[cpu_idx] > -1) {
						other_rq = cpu_rq(ordered_cpus[ordered_cpus_idx]);
						if (best_locality > other_rq->cpu_locality[selected_cpus[cpu_idx]]) {
							/* assign best locality and best CPU idx in array */
							best_locality = other_rq->cpu_locality[selected_cpus[cpu_idx]];
							selected_cpu_idx = cpu_idx;
						}
					}
				}

				/* add our next best CPU to ordered list */
				ordered_cpus_idx++;
				ordered_cpus[ordered_cpus_idx] = selected_cpus[selected_cpu_idx];
				/* mark this CPU as used */
				selected_cpus[selected_cpu_idx] =  -1;
			}

			/* set up RQ and CPU orders */
			for (test_cpu = 0; test_cpu <= ordered_cpus_idx; test_cpu++) {
				other_rq = cpu_rq(ordered_cpus[test_cpu]);
				/* set up cpu orders */
				rq->cpu_order[total_cpus++] = other_rq;
				if (other_rq->is_leader) {
					/* set up RQ orders */
					set_rq_order(rq, total_rqs++, other_rq);
				}
			}
		}
	}

	kfree(selected_cpus);
	kfree(ordered_cpus);

#ifdef CONFIG_X86
	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		for (i = 0; i < total_runqueues; i++) {
			printk(KERN_DEBUG "MuQSS CPU %d llc %d RQ order %d RQ %d llc %d\n", cpu, per_cpu_llc_id(cpu), i,
			       rq->rq_order[i]->cpu, per_cpu_llc_id(rq->rq_order[i]->cpu));
		}
	}

	for_each_online_cpu(cpu) {
		rq = cpu_rq(cpu);
		for (i = 0; i < num_online_cpus(); i++) {
			printk(KERN_DEBUG "MuQSS CPU %d llc %d CPU order %d RQ %d llc %d\n", cpu, per_cpu_llc_id(cpu), i,
			       rq->cpu_order[i]->cpu, per_cpu_llc_id(rq->cpu_order[i]->cpu));
		}
	}
#endif
}

void __init sched_init_smp(void)
{
	sched_init_numa(NUMA_NO_NODE);

	/*
	 * There's no userspace yet to cause hotplug operations; hence all the
	 * cpu masks are stable and all blatant races in the below code cannot
	 * happen.
	 */
	mutex_lock(&sched_domains_mutex);
	sched_init_domains(cpu_active_mask);
	mutex_unlock(&sched_domains_mutex);

	/* Move init over to a non-isolated CPU */
	if (set_cpus_allowed_ptr(current, housekeeping_cpumask(HK_TYPE_DOMAIN)) < 0)
		BUG();

	/*
	 * Take the sleeping lock before disabling interrupts - the 5.12 order
	 * trips "sleeping function called from invalid context" under
	 * CONFIG_DEBUG_ATOMIC_SLEEP.  select_leaders() walks the domain tree,
	 * which is what the mutex is for.
	 */
	mutex_lock(&sched_domains_mutex);
	local_irq_disable();
	lock_all_rqs();

	printk(KERN_INFO "MuQSS possible/present/online CPUs: %d/%d/%d\n",
		num_possible_cpus(), num_present_cpus(), num_online_cpus());

	select_leaders();

	unlock_all_rqs();
	local_irq_enable();
	mutex_unlock(&sched_domains_mutex);

#ifdef CONFIG_SMT_NICE
	/*
	 * Safe to patch the jump site only now that the runqueue locks are
	 * dropped and interrupts are back on; see select_leaders(). Until
	 * this point smt_schedule() just returns true and check_siblings()/
	 * wake_siblings() are the no-op variants, which is correct behaviour,
	 * merely without SMT nice.
	 */
	if (smt_nice_needed) {
		check_siblings = &check_smt_siblings;
		wake_siblings = &wake_smt_siblings;
		static_branch_enable(&smt_nice_enabled);
	}
#endif

	/*
	 * Only now fold the runqueues together, and do it from stop_machine():
	 * 7.1 has the secondary CPUs running by this point, so a follower's rq
	 * lock can be held - or waited on - by another CPU exactly while it is
	 * handed over to the leader and freed.  Quiescing everybody closes that
	 * window without putting a re-check in the rq_lock() fast path.  Note
	 * stop_machine() takes cpus_read_lock(), so it must not nest inside
	 * sched_domains_mutex.
	 */
	stop_machine(share_rqs_stopper, NULL, cpumask_of(raw_smp_processor_id()));

	setup_rq_orders();

	switch (rqshare) {
		case RQSHARE_ALL:
			/* This should only ever read 1 */
			printk(KERN_INFO "MuQSS runqueue share type ALL total runqueues: %d\n",
			       total_runqueues);
			break;
		case RQSHARE_SMP:
			printk(KERN_INFO "MuQSS runqueue share type SMP total runqueues: %d\n",
			       total_runqueues);
			break;
		case RQSHARE_MC:
			printk(KERN_INFO "MuQSS runqueue share type MC total runqueues: %d\n",
			       total_runqueues);
			break;
		case RQSHARE_MC_LLC:
			printk(KERN_INFO "MuQSS runqueue share type LLC total runqueues: %d\n",
			       total_runqueues);
			break;
		case RQSHARE_SMT:
			printk(KERN_INFO "MuQSS runqueue share type SMT total runqueues: %d\n",
			       total_runqueues);
			break;
		case RQSHARE_NONE:
			printk(KERN_INFO "MuQSS runqueue share type NONE total runqueues: %d\n",
			       total_runqueues);
			break;
	}

	sched_smp_initialized = true;
}
#else /* !CONFIG_SMP */
void __init sched_init_smp(void)
{
	sched_smp_initialized = true;
}

/*
 * 7.1 dropped the !CONFIG_SMP inline stubs these used to have in
 * <linux/sched.h>, so the scheduler has to provide them on UP too. There is
 * only ever cpu 0 to run on, so affinity is either trivially satisfied or
 * impossible.
 */
int set_cpus_allowed_ptr(struct task_struct *p, const struct cpumask *new_mask)
{
	if (!cpumask_test_cpu(0, new_mask))
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_GPL(set_cpus_allowed_ptr);

void set_cpus_allowed_force(struct task_struct *p, const struct cpumask *new_mask)
{
	cpumask_copy(&p->cpus_mask, new_mask);
	p->nr_cpus_allowed = cpumask_weight(new_mask);
}

#ifdef CONFIG_NO_HZ_COMMON
void nohz_balance_enter_idle(int cpu) {}

/*
 * The only CPU is the one already running this, so it is by definition not
 * idle and needs no kick.
 */
void wake_up_nohz_cpu(int cpu)
{
}
#endif /* CONFIG_NO_HZ_COMMON */

/*
 * topology.c is not built on UP, but <linux/sched/topology.h> declares this
 * unconditionally and amd-pstate calls it. There are no sched domains to
 * update.
 */
void sched_update_asym_prefer_cpu(int cpu, int old_prio, int new_prio)
{
}
#endif /* CONFIG_SMP */

int in_sched_functions(unsigned long addr)
{
	return in_lock_functions(addr) ||
		(addr >= (unsigned long)__sched_text_start
		&& addr < (unsigned long)__sched_text_end);
}

#ifdef CONFIG_CGROUP_SCHED
/*
 * Default CFS bandwidth period (100ms).  Used only for accept-and-ignore
 * readback of cpu.max / cfs_period_us — MuQSS does not enforce quotas.
 */
#define MUQSS_CGROUP_PERIOD_DFL_US	100000ULL

/* task group related information */
struct task_group {
	struct cgroup_subsys_state css;

	struct rcu_head rcu;
	struct list_head list;

	struct task_group *parent;
	struct list_head siblings;
	struct list_head children;

	/*
	 * cpu controller knobs stored for ABI/readback only.  Writes are
	 * validated then ignored for scheduling — MuQSS has no group fairness
	 * or bandwidth enforcement.  Keeps systemd/docker/podman happy.
	 */
	unsigned long weight;	/* cgroup weight [CGROUP_WEIGHT_MIN, MAX] */
	s64 idle;
	u64 period_us;
	s64 quota_us;		/* -1 == unlimited ("max") */
	u64 burst_us;
};

/*
 * Default task group.
 * Every task in system belongs to this group at bootup.
 */
struct task_group root_task_group;
LIST_HEAD(task_groups);

/* Cacheline aligned slab cache for task_group */
static struct kmem_cache *task_group_cache __read_mostly;

static void init_tg_cgroup_defaults(struct task_group *tg)
{
	tg->weight = CGROUP_WEIGHT_DFL;
	tg->idle = 0;
	tg->period_us = MUQSS_CGROUP_PERIOD_DFL_US;
	tg->quota_us = -1;
	tg->burst_us = 0;
}
#endif /* CONFIG_CGROUP_SCHED */

void __init sched_init(void)
{
#ifdef CONFIG_SMP
	int cpu_ids;
#endif
	int i;
	struct rq *rq;

	wait_bit_init();

	prio_ratios[0] = 128;
	for (i = 1 ; i < NICE_WIDTH ; i++)
		prio_ratios[i] = prio_ratios[i - 1] * 11 / 10;

	skiplist_node_init(&init_task.node);

#ifdef CONFIG_SMP
	init_defrootdomain();
	cpumask_clear(&cpu_idle_map);
#else
	uprq = &per_cpu(runqueues, 0);
#endif

#ifdef CONFIG_CGROUP_SCHED
	task_group_cache = KMEM_CACHE(task_group, 0);

	list_add(&root_task_group.list, &task_groups);
	INIT_LIST_HEAD(&root_task_group.children);
	INIT_LIST_HEAD(&root_task_group.siblings);
	init_tg_cgroup_defaults(&root_task_group);
#endif /* CONFIG_CGROUP_SCHED */
	skiplist_cache_init();
	for_each_possible_cpu(i) {
		rq = cpu_rq(i);
		rq->node = kmalloc(sizeof(skiplist_node), GFP_ATOMIC);
		skiplist_init(rq->node);
		rq->sl = new_skiplist(rq->node);
		rq->lock = kmalloc(sizeof(raw_spinlock_t), GFP_ATOMIC);
		raw_spin_lock_init(rq->lock);
		rq->nr_running = 0;
		rq->nr_uninterruptible = 0;
		rq->nr_switches = 0;
		rq->clock = rq->niffies = rq->jiffy_niffies = 0;
		rq->last_jiffy = jiffies;
		rq->user_ns = rq->nice_ns = rq->softirq_ns = rq->system_ns =
			      rq->iowait_ns = rq->idle_ns = 0;
		rq->dither = 0;
		set_rq_task(rq, &init_task);
		rq->iso_ticks = 0;
		rq->iso_refractory = false;
#ifdef CONFIG_SMP
		rq->is_leader = true;
		rq->smp_leader = NULL;
#ifdef CONFIG_SCHED_MC
		rq->mc_leader = NULL;
#endif
#ifdef CONFIG_SCHED_SMT
		rq->smt_leader = NULL;
#endif
		rq->sd = NULL;
		rq->rd = NULL;
		rq->online = false;
		rq->cpu = i;
		rq_attach_root(rq, &def_root_domain);
#endif /* CONFIG_SMP */
		init_rq_hrexpiry(rq);
		atomic_set(&rq->nr_iowait, 0);
	}

#ifdef CONFIG_SMP
	cpu_ids = i;
	/*
	 * Set the base locality for cpu cache distance calculation to
	 * "distant" (3). Make sure the distance from a CPU to itself is 0.
	 */
	for_each_possible_cpu(i) {
		int j;

		rq = cpu_rq(i);
#ifdef CONFIG_SCHED_MC
		rq->cache_idle = sole_cpu_idle;
#endif
		rq->cpu_locality = kmalloc(cpu_ids * sizeof(int *), GFP_ATOMIC);
		for_each_possible_cpu(j) {
			if (i == j)
				rq->cpu_locality[j] = LOCALITY_SAME;
			else
				rq->cpu_locality[j] = LOCALITY_DISTANT;
		}
		/* sl_order is O(possible_cpus²) pointers, same as rq_order. */
		rq->rq_order = kmalloc(cpu_ids * sizeof(struct rq *), GFP_ATOMIC);
		rq->sl_order = kmalloc(cpu_ids * sizeof(skiplist *), GFP_ATOMIC);
		rq->cpu_order = kmalloc(cpu_ids * sizeof(struct rq *), GFP_ATOMIC);
		set_rq_order(rq, 0, rq);
		rq->cpu_order[0] = rq;
		for (j = 1; j < cpu_ids; j++) {
			set_rq_order(rq, j, cpu_rq(j));
			rq->cpu_order[j] = cpu_rq(j);
		}
	}
#endif

	/*
	 * The boot idle thread does lazy MMU switching as well:
	 */
	mmgrab_lazy_tlb(&init_mm);
	enter_lazy_tlb(&init_mm, current);

	/*
	 * Make us the idle thread. Technically, schedule() should not be
	 * called from this thread, however somewhere below it might be,
	 * but because we are the idle thread, we just pick up running again
	 * when this runqueue becomes "idle".
	 */
	init_idle(current, smp_processor_id());

#ifdef CONFIG_SMP
	idle_thread_set_boot_cpu();
#endif /* SMP */

	init_schedstats();

	psi_init();

	preempt_dynamic_init();

	print_scheduler_version();
}

#ifdef CONFIG_DEBUG_ATOMIC_SLEEP
static inline int preempt_count_equals(int preempt_offset)
{
	int nested = preempt_count() + rcu_preempt_depth();

	return (nested == preempt_offset);
}

void __might_sleep(const char *file, int line)
{
	unsigned int state = get_current_state();
	/*
	 * Blocking primitives will set (and therefore destroy) current->__state,
	 * since we will exit with TASK_RUNNING make sure we enter with it,
	 * otherwise we will destroy state.
	 */
	WARN_ONCE(state != TASK_RUNNING && current->task_state_change,
			"do not call blocking ops when !TASK_RUNNING; "
			"state=%x set at [<%p>] %pS\n", state,
			(void *)current->task_state_change,
			(void *)current->task_state_change);

	__might_resched(file, line, 0);
}
EXPORT_SYMBOL(__might_sleep);

void __cant_migrate(const char *file, int line)
{
	static unsigned long prev_jiffy;

	if (irqs_disabled())
		return;

	if (is_migration_disabled(current))
		return;

	if (!IS_ENABLED(CONFIG_PREEMPT_COUNT))
		return;

	if (preempt_count())
		return;

	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	pr_err("BUG: assuming non migratable context at %s:%d\n", file, line);
	pr_err("in_atomic(): %d, irqs_disabled(): %d, migration_disabled() %u pid: %d, name: %s\n",
	       in_atomic(), irqs_disabled(), is_migration_disabled(current),
	       current->pid, current->comm);

	debug_show_held_locks(current);
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL_GPL(__cant_migrate);

void __cant_sleep(const char *file, int line)
{
	static unsigned long prev_jiffy;

	if (irqs_disabled())
		return;

	if (!IS_ENABLED(CONFIG_PREEMPT_COUNT))
		return;

	if (preempt_count())
		return;

	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	printk(KERN_ERR "BUG: assuming atomic context at %s:%d\n", file, line);
	printk(KERN_ERR "in_atomic(): %d, irqs_disabled(): %d, pid: %d, name: %s\n",
			in_atomic(), irqs_disabled(),
			current->pid, current->comm);

	debug_show_held_locks(current);
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL_GPL(__cant_sleep);

void __might_resched(const char *file, int line, unsigned int offsets)
{
	/* Ratelimiting timestamp: */
	static unsigned long prev_jiffy;

	unsigned long preempt_disable_ip;

	/* WARN_ON_ONCE() by default, no rate limit required: */
	rcu_sleep_check();

	if ((preempt_count_equals(offsets) && !irqs_disabled() &&
	     !is_idle_task(current) && !current->non_block_count) ||
	    system_state == SYSTEM_BOOTING || system_state > SYSTEM_RUNNING ||
	    oops_in_progress)
		return;

	if (time_before(jiffies, prev_jiffy + HZ) && prev_jiffy)
		return;
	prev_jiffy = jiffies;

	/* Save this before calling printk(), since that will clobber it: */
	preempt_disable_ip = get_preempt_disable_ip(current);

	printk(KERN_ERR
		"BUG: sleeping function called from invalid context at %s:%d\n",
			file, line);
	printk(KERN_ERR
		"in_atomic(): %d, irqs_disabled(): %d, non_block: %d, pid: %d, name: %s\n",
			in_atomic(), irqs_disabled(), current->non_block_count,
			current->pid, current->comm);

	if (task_stack_end_corrupted(current))
		printk(KERN_EMERG "Thread overran stack, or stack corrupted\n");

	debug_show_held_locks(current);
	if (irqs_disabled())
		print_irqtrace_events(current);
	if (IS_ENABLED(CONFIG_DEBUG_PREEMPT)
	    && !preempt_count_equals(offsets)) {
		pr_err("Preemption disabled at:");
		print_ip_sym(KERN_ERR, preempt_disable_ip);
	}
	dump_stack();
	add_taint(TAINT_WARN, LOCKDEP_STILL_OK);
}
EXPORT_SYMBOL(__might_resched);
#endif

#ifdef CONFIG_MAGIC_SYSRQ
static inline void normalise_rt_tasks(void)
{
	struct sched_attr attr = {};
	struct task_struct *g, *p;
	struct rq_flags rf;
	struct rq *rq;

	read_lock(&tasklist_lock);
	for_each_process_thread(g, p) {
		/*
		 * Only normalize user tasks:
		 */
		if (p->flags & PF_KTHREAD)
			continue;

		if (!rt_task(p) && !iso_task(p))
			continue;

		rq = task_rq_lock(p, &rf);
		__setscheduler(p, rq, SCHED_NORMAL, 0, &attr, false);
		task_rq_unlock(rq, p, &rf);
	}
	read_unlock(&tasklist_lock);
}

void normalize_rt_tasks(void)
{
	normalise_rt_tasks();
}
#endif /* CONFIG_MAGIC_SYSRQ */

#if defined(CONFIG_IA64) || defined(CONFIG_KGDB_KDB)
/*
 * These functions are only useful for the IA64 MCA handling, or kdb.
 *
 * They can only be called when the whole system has been
 * stopped - every CPU needs to be quiescent, and no scheduling
 * activity can take place. Using them for anything else would
 * be a serious bug, and as a result, they aren't even visible
 * under any other configuration.
 */

/**
 * curr_task - return the current task for a given CPU.
 * @cpu: the processor in question.
 *
 * ONLY VALID WHEN THE WHOLE SYSTEM IS STOPPED!
 *
 * Return: The current task for @cpu.
 */
struct task_struct *curr_task(int cpu)
{
	return cpu_curr(cpu);
}

#endif /* defined(CONFIG_IA64) || defined(CONFIG_KGDB_KDB) */

#ifdef CONFIG_IA64
/**
 * ia64_set_curr_task - set the current task for a given CPU.
 * @cpu: the processor in question.
 * @p: the task pointer to set.
 *
 * Description: This function must only be used when non-maskable interrupts
 * are serviced on a separate stack.  It allows the architecture to switch the
 * notion of the current task on a CPU in a non-blocking manner.  This function
 * must be called with all CPU's synchronised, and interrupts disabled, the
 * and caller must save the original value of the current task (see
 * curr_task() above) and restore that value before reenabling interrupts and
 * re-starting the system.
 *
 * ONLY VALID WHEN THE WHOLE SYSTEM IS STOPPED!
 */
void ia64_set_curr_task(int cpu, struct task_struct *p)
{
	cpu_curr(cpu) = p;
}

#endif

#ifdef CONFIG_SCHED_DEBUG
__read_mostly bool sched_debug_enabled;

void proc_sched_show_task(struct task_struct *p, struct pid_namespace *ns,
			  struct seq_file *m)
{
	seq_printf(m, "%s (%d, #threads: %d)\n", p->comm, task_pid_nr_ns(p, ns),
		   get_nr_threads(p));
}

void proc_sched_set_task(struct task_struct *p)
{}
#endif

#ifdef CONFIG_CGROUP_SCHED
static void sched_free_group(struct task_group *tg)
{
	kmem_cache_free(task_group_cache, tg);
}

/* allocate runqueue etc for a new task group */
struct task_group *sched_create_group(struct task_group *parent)
{
	struct task_group *tg;

	tg = kmem_cache_alloc(task_group_cache, GFP_KERNEL | __GFP_ZERO);
	if (!tg)
		return ERR_PTR(-ENOMEM);

	init_tg_cgroup_defaults(tg);
	return tg;
}

void sched_online_group(struct task_group *tg, struct task_group *parent)
{
}

/* rcu callback to free various structures associated with a task group */
static void sched_free_group_rcu(struct rcu_head *rhp)
{
	/* Now it should be safe to free those cfs_rqs */
	sched_free_group(container_of(rhp, struct task_group, rcu));
}

void sched_destroy_group(struct task_group *tg)
{
	/* Wait for possible concurrent references to cfs_rqs complete */
	call_rcu(&tg->rcu, sched_free_group_rcu);
}

void sched_release_group(struct task_group *tg)
{
}

static inline struct task_group *css_tg(struct cgroup_subsys_state *css)
{
	return css ? container_of(css, struct task_group, css) : NULL;
}

static struct cgroup_subsys_state *
cpu_cgroup_css_alloc(struct cgroup_subsys_state *parent_css)
{
	struct task_group *parent = css_tg(parent_css);
	struct task_group *tg;

	if (!parent) {
		/* This is early initialization for the top cgroup */
		return &root_task_group.css;
	}

	tg = sched_create_group(parent);
	if (IS_ERR(tg))
		return ERR_PTR(-ENOMEM);
	return &tg->css;
}

/* Expose task group only after completing cgroup initialization */
static int cpu_cgroup_css_online(struct cgroup_subsys_state *css)
{
	struct task_group *tg = css_tg(css);
	struct task_group *parent = css_tg(css->parent);

	if (parent)
		sched_online_group(tg, parent);
	return 0;
}

static void cpu_cgroup_css_released(struct cgroup_subsys_state *css)
{
	struct task_group *tg = css_tg(css);

	sched_release_group(tg);
}

static void cpu_cgroup_css_free(struct cgroup_subsys_state *css)
{
	struct task_group *tg = css_tg(css);

	/*
	 * Relies on the RCU grace period between css_released() and this.
	 */
	sched_free_group(tg);
}

static void cpu_cgroup_fork(struct task_struct *task)
{
}

static int cpu_cgroup_can_attach(struct cgroup_taskset *tset)
{
	return 0;
}

static void cpu_cgroup_attach(struct cgroup_taskset *tset)
{
}

/*
 * Accept-and-ignore cpu controller files.
 *
 * Mainline wires these to CFS shares/bandwidth.  MuQSS has neither, but
 * container runtimes and systemd write CPUWeight=/CPUQuota=/--cpus and
 * fail if the files are missing.  Validate ranges, store for readback,
 * and leave scheduling unaffected.
 *
 * nice↔weight table matches CFS (sched_prio_to_weight) so weight.nice
 * round-trips to the same values userspace expects.
 */
static const int muqss_prio_to_weight[40] = {
 /* -20 */     88761,     71755,     56483,     46273,     36291,
 /* -15 */     29154,     23254,     18705,     14949,     11916,
 /* -10 */      9548,      7620,      6100,      4904,      3906,
 /*  -5 */      3121,      2501,      1991,      1586,      1277,
 /*   0 */      1024,       820,       655,       526,       423,
 /*   5 */       335,       272,       215,       172,       137,
 /*  10 */       110,        87,        70,        56,        45,
 /*  15 */        36,        29,        23,        18,        15,
};

static unsigned long muqss_weight_from_cgroup(unsigned long cgrp_weight)
{
	return DIV_ROUND_CLOSEST_ULL(cgrp_weight * 1024, CGROUP_WEIGHT_DFL);
}

static unsigned long muqss_weight_to_cgroup(unsigned long weight)
{
	return clamp_t(unsigned long,
		       DIV_ROUND_CLOSEST_ULL(weight * CGROUP_WEIGHT_DFL, 1024),
		       CGROUP_WEIGHT_MIN, CGROUP_WEIGHT_MAX);
}

static u64 cpu_weight_read_u64(struct cgroup_subsys_state *css,
			       struct cftype *cft)
{
	return css_tg(css)->weight;
}

static int cpu_weight_write_u64(struct cgroup_subsys_state *css,
				struct cftype *cft, u64 cgrp_weight)
{
	if (cgrp_weight < CGROUP_WEIGHT_MIN || cgrp_weight > CGROUP_WEIGHT_MAX)
		return -ERANGE;

	css_tg(css)->weight = cgrp_weight;
	return 0;
}

static s64 cpu_weight_nice_read_s64(struct cgroup_subsys_state *css,
				    struct cftype *cft)
{
	unsigned long weight = muqss_weight_from_cgroup(css_tg(css)->weight);
	int last_delta = INT_MAX;
	int prio, delta;

	for (prio = 0; prio < ARRAY_SIZE(muqss_prio_to_weight); prio++) {
		delta = abs(muqss_prio_to_weight[prio] - (int)weight);
		if (delta >= last_delta)
			break;
		last_delta = delta;
	}

	return PRIO_TO_NICE(prio - 1 + MAX_RT_PRIO);
}

static int cpu_weight_nice_write_s64(struct cgroup_subsys_state *css,
				     struct cftype *cft, s64 nice)
{
	int idx;

	if (nice < MIN_NICE || nice > MAX_NICE)
		return -ERANGE;

	idx = NICE_TO_PRIO(nice) - MAX_RT_PRIO;
	idx = array_index_nospec(idx, ARRAY_SIZE(muqss_prio_to_weight));
	css_tg(css)->weight =
		muqss_weight_to_cgroup(muqss_prio_to_weight[idx]);
	return 0;
}

static s64 cpu_idle_read_s64(struct cgroup_subsys_state *css,
			     struct cftype *cft)
{
	return css_tg(css)->idle;
}

static int cpu_idle_write_s64(struct cgroup_subsys_state *css,
			      struct cftype *cft, s64 idle)
{
	if (idle != 0 && idle != 1)
		return -EINVAL;

	css_tg(css)->idle = idle;
	return 0;
}

static void cpu_period_quota_print(struct seq_file *sf, long period, long quota)
{
	if (quota < 0)
		seq_puts(sf, "max");
	else
		seq_printf(sf, "%ld", quota);

	seq_printf(sf, " %ld\n", period);
}

static int cpu_period_quota_parse(char *buf, u64 *period_us_p, u64 *quota_us_p)
{
	char tok[21];	/* U64_MAX */

	if (sscanf(buf, "%20s %llu", tok, period_us_p) < 1)
		return -EINVAL;

	if (sscanf(tok, "%llu", quota_us_p) < 1) {
		if (!strcmp(tok, "max"))
			*quota_us_p = U64_MAX;
		else
			return -EINVAL;
	}

	return 0;
}

static int cpu_max_show(struct seq_file *sf, void *v)
{
	struct task_group *tg = css_tg(seq_css(sf));
	s64 quota = tg->quota_us;

	cpu_period_quota_print(sf, tg->period_us, quota);
	return 0;
}

static ssize_t cpu_max_write(struct kernfs_open_file *of,
			     char *buf, size_t nbytes, loff_t off)
{
	struct task_group *tg = css_tg(of_css(of));
	u64 period_us = tg->period_us, quota_us;
	int ret;

	ret = cpu_period_quota_parse(buf, &period_us, &quota_us);
	if (ret)
		return ret;

	if (!period_us || period_us > USEC_PER_SEC)
		return -EINVAL;

	tg->period_us = period_us;
	tg->quota_us = (quota_us == U64_MAX) ? -1 : (s64)quota_us;
	return nbytes;
}

static u64 cpu_burst_read_u64(struct cgroup_subsys_state *css,
			      struct cftype *cft)
{
	return css_tg(css)->burst_us;
}

static int cpu_burst_write_u64(struct cgroup_subsys_state *css,
			       struct cftype *cft, u64 burst_us)
{
	struct task_group *tg = css_tg(css);

	/* Burst must not exceed a finite quota when one is set. */
	if (tg->quota_us >= 0 && burst_us > (u64)tg->quota_us)
		return -EINVAL;

	tg->burst_us = burst_us;
	return 0;
}

/* Legacy v1 interfaces */
static u64 cpu_shares_read_u64(struct cgroup_subsys_state *css,
			       struct cftype *cft)
{
	return muqss_weight_from_cgroup(css_tg(css)->weight);
}

static int cpu_shares_write_u64(struct cgroup_subsys_state *css,
				struct cftype *cft, u64 share)
{
	if (share < 2 || share > 262144)
		return -ERANGE;

	css_tg(css)->weight = muqss_weight_to_cgroup(share);
	return 0;
}

static u64 cpu_period_read_u64(struct cgroup_subsys_state *css,
			       struct cftype *cft)
{
	return css_tg(css)->period_us;
}

static int cpu_period_write_u64(struct cgroup_subsys_state *css,
				struct cftype *cft, u64 period_us)
{
	if (!period_us || period_us > USEC_PER_SEC)
		return -EINVAL;

	css_tg(css)->period_us = period_us;
	return 0;
}

static s64 cpu_quota_read_s64(struct cgroup_subsys_state *css,
			      struct cftype *cft)
{
	return css_tg(css)->quota_us;
}

static int cpu_quota_write_s64(struct cgroup_subsys_state *css,
			       struct cftype *cft, s64 quota_us)
{
	if (quota_us < -1 || quota_us > (s64)USEC_PER_SEC * 1024)
		return -EINVAL;

	css_tg(css)->quota_us = quota_us;
	return 0;
}

static struct cftype cpu_legacy_files[] = {
	{
		.name = "shares",
		.read_u64 = cpu_shares_read_u64,
		.write_u64 = cpu_shares_write_u64,
	},
	{
		.name = "idle",
		.read_s64 = cpu_idle_read_s64,
		.write_s64 = cpu_idle_write_s64,
	},
	{
		.name = "cfs_period_us",
		.read_u64 = cpu_period_read_u64,
		.write_u64 = cpu_period_write_u64,
	},
	{
		.name = "cfs_quota_us",
		.read_s64 = cpu_quota_read_s64,
		.write_s64 = cpu_quota_write_s64,
	},
	{
		.name = "cfs_burst_us",
		.read_u64 = cpu_burst_read_u64,
		.write_u64 = cpu_burst_write_u64,
	},
	{ }	/* Terminate */
};

static struct cftype cpu_files[] = {
	{
		.name = "weight",
		.flags = CFTYPE_NOT_ON_ROOT,
		.read_u64 = cpu_weight_read_u64,
		.write_u64 = cpu_weight_write_u64,
	},
	{
		.name = "weight.nice",
		.flags = CFTYPE_NOT_ON_ROOT,
		.read_s64 = cpu_weight_nice_read_s64,
		.write_s64 = cpu_weight_nice_write_s64,
	},
	{
		.name = "idle",
		.flags = CFTYPE_NOT_ON_ROOT,
		.read_s64 = cpu_idle_read_s64,
		.write_s64 = cpu_idle_write_s64,
	},
	{
		.name = "max",
		.flags = CFTYPE_NOT_ON_ROOT,
		.seq_show = cpu_max_show,
		.write = cpu_max_write,
	},
	{
		.name = "max.burst",
		.flags = CFTYPE_NOT_ON_ROOT,
		.read_u64 = cpu_burst_read_u64,
		.write_u64 = cpu_burst_write_u64,
	},
	{ }	/* terminate */
};

static int cpu_extra_stat_show(struct seq_file *sf,
			       struct cgroup_subsys_state *css)
{
	return 0;
}

struct cgroup_subsys cpu_cgrp_subsys = {
	.css_alloc	= cpu_cgroup_css_alloc,
	.css_online	= cpu_cgroup_css_online,
	.css_released	= cpu_cgroup_css_released,
	.css_free	= cpu_cgroup_css_free,
	.css_extra_stat_show = cpu_extra_stat_show,
	.fork		= cpu_cgroup_fork,
	.can_attach	= cpu_cgroup_can_attach,
	.attach		= cpu_cgroup_attach,
	.legacy_cftypes	= cpu_legacy_files,
	.dfl_cftypes	= cpu_files,
	.early_init	= true,
	.threaded	= true,
};
#endif	/* CONFIG_CGROUP_SCHED */

void call_trace_sched_update_nr_running(struct rq *rq, int count)
{
        trace_sched_update_nr_running_tp(rq, count);
}

/* CFS Compat */
#ifdef CONFIG_RCU_TORTURE_TEST
int sysctl_sched_rt_runtime;
#endif

/*
 * Compatibility layer for core.c interfaces added after 5.12.
 *
 * These are all consumed by code outside the scheduler. Where the feature
 * behind them does not exist under MuQSS (deadline bandwidth, sched_ext,
 * mm_cid, the CFS runqueue debugfs) the implementation is deliberately inert
 * rather than absent, so mainline callers need no #ifdef.
 */

/*
 * Tracepoint helpers behind set_current_state()/set_need_resched(). Callers
 * MUST guard these with a tracepoint_enabled() check, which is why they use
 * the unguarded trace_call__<tp>() form.
 */
void __trace_set_current_state(int state_value)
{
	trace_call__sched_set_state_tp(current, state_value);
}
EXPORT_SYMBOL(__trace_set_current_state);

void __trace_set_need_resched(struct task_struct *curr, int tif)
{
	trace_call__sched_set_need_resched_tp(curr, smp_processor_id(), tif);
}
EXPORT_SYMBOL_GPL(__trace_set_need_resched);

unsigned long long nr_context_switches_cpu(int cpu)
{
	return cpu_rq(cpu)->nr_switches;
}

/*
 * External (non-sched/) callers cannot see task_on_rq_queued(); wrap it.
 * Used by tick-sched nohz full path among others.
 */
bool sched_task_on_rq(struct task_struct *p)
{
	return task_on_rq_queued(p);
}

unsigned long get_wchan(struct task_struct *p)
{
	unsigned long ip = 0;
	unsigned int state;

	if (!p || p == current)
		return 0;

	/* Only get wchan if task is blocked and we can keep it that way. */
	raw_spin_lock_irq(&p->pi_lock);
	state = READ_ONCE(p->__state);
	smp_rmb(); /* see try_to_wake_up() */
	if (state != TASK_RUNNING && state != TASK_WAKING && !p->on_rq)
		ip = __get_wchan(p);
	raw_spin_unlock_irq(&p->pi_lock);

	return ip;
}

/*
 * Fork path. MuQSS does no cgroup bandwidth accounting and has no sched_ext
 * to cancel, so these only need to exist.
 */
int sched_cgroup_fork(struct task_struct *p, struct kernel_clone_args *kargs)
{
	return 0;
}

void sched_cancel_fork(struct task_struct *p)
{
}

/*
 * rt_mutex helpers. MuQSS has no proxy execution; pre/post still run the
 * worker submit/update pair so blocking on an rt_mutex flushes plugged IO.
 * rt_mutex_schedule() must not re-enter schedule() or submit_work runs twice.
 */
#ifdef CONFIG_RT_MUTEXES
#define fetch_and_set(x, v) ({ int _x = (x); (x) = (v); _x; })
#endif

void rt_mutex_pre_schedule(void)
{
#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(!fetch_and_set(current->sched_rt_mutex, 1));
#endif
	sched_submit_work(current);
}

/* Futex callers cannot have worker state or plugged IO to submit. */
void rt_mutex_futex_pre_schedule(void)
{
	lockdep_assert(!(current->flags & (PF_WQ_WORKER | PF_IO_WORKER)));
	lockdep_assert(!current->plug);
#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(!fetch_and_set(current->sched_rt_mutex, 1));
#endif
}

void rt_mutex_schedule(void)
{
#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(current->sched_rt_mutex);
#endif
	__schedule_loop(SM_NONE);
}

void rt_mutex_post_schedule(void)
{
	sched_update_worker(current);
#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(fetch_and_set(current->sched_rt_mutex, 0));
#endif
}

void rt_mutex_futex_post_schedule(void)
{
#ifdef CONFIG_RT_MUTEXES
	lockdep_assert(fetch_and_set(current->sched_rt_mutex, 0));
#endif
}

int dl_task_check_affinity(struct task_struct *p __always_unused,
			   const struct cpumask *mask __always_unused)
{
	/* MuQSS has no deadline bandwidth admission. */
	return 0;
}

#ifdef CONFIG_SMP
/* Callers must hold p->pi_lock across the read and its use. */
static const struct cpumask *task_user_cpus(struct task_struct *p)
{
	lockdep_assert_held(&p->pi_lock);

	if (!p->user_cpus_ptr)
		return cpu_possible_mask;
	return p->user_cpus_ptr;
}

/*
 * Copy out the intersection of the task's user-requested mask and @mask.
 * pi_lock keeps user_cpus_ptr alive for the copy: everything that frees it
 * clears the pointer under task_rq_lock(), which nests pi_lock, and only
 * frees once that has been dropped.
 */
static bool user_cpus_and(struct task_struct *p, struct cpumask *dst,
			  const struct cpumask *mask)
{
	unsigned long flags;
	bool ret;

	raw_spin_lock_irqsave(&p->pi_lock, flags);
	ret = cpumask_and(dst, task_user_cpus(p), mask);
	raw_spin_unlock_irqrestore(&p->pi_lock, flags);

	return ret;
}

/*
 * Intersect the task's user-requested mask with @subset_mask and apply it.
 * Empty intersection leaves affinity unchanged.
 */
static int restrict_cpus_allowed_ptr(struct task_struct *p,
				     struct cpumask *new_mask,
				     const struct cpumask *subset_mask)
{
	if (!user_cpus_and(p, new_mask, subset_mask))
		return -EINVAL;

	return __set_cpus_allowed_ptr(p, new_mask, 0);
}
#endif

/*
 * Restrict @p to CPUs it can actually run on (task_cpu_possible_mask()).
 * ARM64 32-bit execve uses this when 64-bit-only CPUs exist.
 */
void force_compatible_cpus_allowed_ptr(struct task_struct *p)
{
	const struct cpumask *override_mask = task_cpu_possible_mask(p);
#ifdef CONFIG_SMP
	cpumask_var_t new_mask;

	alloc_cpumask_var(&new_mask, GFP_KERNEL);

	/*
	 * migration_cpu_stop() can silently choose a different CPU if the dest
	 * CPU is offlined concurrently, so hold the hotplug lock across the
	 * move.
	 */
	cpus_read_lock();
	if (!cpumask_available(new_mask))
		goto out_set_mask;

	if (!restrict_cpus_allowed_ptr(p, new_mask, override_mask))
		goto out_free_mask;

	cpuset_cpus_allowed(p, new_mask);
	override_mask = new_mask;

out_set_mask:
	if (printk_ratelimit()) {
		printk_deferred("Overriding affinity for process %d (%s) to CPUs %*pbl\n",
				task_pid_nr(p), p->comm,
				cpumask_pr_args(override_mask));
	}

	WARN_ON(set_cpus_allowed_ptr(p, override_mask));
out_free_mask:
	cpus_read_unlock();
	free_cpumask_var(new_mask);
#else
	WARN_ON(set_cpus_allowed_ptr(p, override_mask));
#endif
}

/*
 * Restore the affinity previously restricted by
 * force_compatible_cpus_allowed_ptr(). Caller serialises the pair.
 */
void relax_compatible_cpus_allowed_ptr(struct task_struct *p)
{
#ifdef CONFIG_SMP
	cpumask_var_t cpus_allowed, new_mask;
	int ret = -ENOMEM;

	if (!alloc_cpumask_var(&cpus_allowed, GFP_KERNEL))
		goto warn;
	if (!alloc_cpumask_var(&new_mask, GFP_KERNEL))
		goto out_free_cpus_allowed;

	cpuset_cpus_allowed(p, cpus_allowed);
	user_cpus_and(p, new_mask, cpus_allowed);
	ret = __set_cpus_allowed_ptr(p, new_mask, SCA_CHECK);

	free_cpumask_var(new_mask);
out_free_cpus_allowed:
	free_cpumask_var(cpus_allowed);
warn:
	WARN_ON_ONCE(ret);
#else
	WARN_ON(set_cpus_allowed_ptr(p, cpu_possible_mask));
#endif
}

const char *preempt_model_str(void)
{
	if (IS_ENABLED(CONFIG_PREEMPT_RT))
		return "PREEMPT_RT";
	if (preempt_model_full())
		return "PREEMPT";
	if (preempt_model_voluntary())
		return "VOLUNTARY";
	return "NONE";
}

#ifdef CONFIG_SMP
bool cpus_equal_capacity(int this_cpu, int that_cpu)
{
	if (!sched_asym_cpucap_active())
		return true;

	if (this_cpu == that_cpu)
		return true;

	return arch_scale_cpu_capacity(this_cpu) == arch_scale_cpu_capacity(that_cpu);
}

void set_cpus_allowed_force(struct task_struct *p, const struct cpumask *new_mask)
{
	struct affinity_context ac = {
		.new_mask  = new_mask,
		.user_mask = NULL,
		.flags     = SCA_USER,
	};

	do_set_cpus_allowed(p, &ac);
}

void ___migrate_enable(void)
{
	__set_cpus_allowed_ptr(current, &current->cpus_mask,
			       SCA_MIGRATE_ENABLE);
}
#else /* !CONFIG_SMP */
/*
 * Nothing ever repoints cpus_ptr away from cpus_mask on UP, so
 * __migrate_enable() never reaches here - it just has to link.
 */
void ___migrate_enable(void)
{
}
#endif /* CONFIG_SMP */
EXPORT_SYMBOL_GPL(___migrate_enable);

/*
 * user_cpus_ptr records the affinity a task asked for so that it can be
 * restored after a temporary restriction: sched_setaffinity() stores it, and
 * bind_zero() stores the mask it displaces from a task that would otherwise
 * have been stranded by a CPU going down. Either way the child inherits both
 * the restriction (zerobound, copied by dup_task_struct()) and the mask that
 * has to be put back for it.
 */
int dup_user_cpus_ptr(struct task_struct *dst, struct task_struct *src,
		      int node)
{
	cpumask_t *user_mask;
	unsigned long flags;

	dst->user_cpus_ptr = NULL;

	/*
	 * Racing here is harmless: losing it just means the child forgoes a
	 * restore it would have got for free, and taking the pi_lock on every
	 * fork to close it is not worth that.
	 */
	if (data_race(!src->user_cpus_ptr))
		return 0;

	user_mask = kmalloc_node(cpumask_size(), GFP_KERNEL, node);
	if (!user_mask)
		return -ENOMEM;

	raw_spin_lock_irqsave(&src->pi_lock, flags);
	if (src->user_cpus_ptr) {
		swap(dst->user_cpus_ptr, user_mask);
		cpumask_copy(dst->user_cpus_ptr, src->user_cpus_ptr);
	}
	raw_spin_unlock_irqrestore(&src->pi_lock, flags);

	kfree(user_mask);

	return 0;
}

void release_user_cpus_ptr(struct task_struct *p)
{
	kfree(p->user_cpus_ptr);
	p->user_cpus_ptr = NULL;
}

/*
 * Modules cannot see the runqueues layout, so export out-of-line wrappers
 * (INSTANTIATE_EXPORTED_MIGRATE_DISABLE makes the inlines become externs).
 */
void migrate_disable(void)
{
	__migrate_disable();
}
EXPORT_SYMBOL_GPL(migrate_disable);

void migrate_enable(void)
{
	__migrate_enable();
}
EXPORT_SYMBOL_GPL(migrate_enable);

/*
 * MuQSS picks the CPU for a task at schedule() time rather than at exec, so
 * there is nothing useful to do here.
 */
void sched_exec(void)
{
}

/*
 * Deadline bandwidth accounting. There is no deadline class, so no bandwidth
 * is ever reserved and cpuset has nothing to move between root domains.
 */
u64 dl_cookie;

int dl_bw_alloc(int cpu, u64 dl_bw)
{
	return 0;
}

void dl_bw_free(int cpu, u64 dl_bw)
{
}

void sched_set_fifo_secondary(struct task_struct *p)
{
	struct sched_param sp = { .sched_priority = MAX_RT_PRIO / 2 - 1 };

	WARN_ON_ONCE(sched_setscheduler_nocheck(p, SCHED_FIFO, &sp) != 0);
}
EXPORT_SYMBOL_GPL(sched_set_fifo_secondary);

/*
 * Scheduler debugfs. debug.c is CFS/EEVDF runqueue introspection and is not
 * built under MuQSS; /proc/<pid>/sched reports nothing.
 */
bool sched_debug_verbose;

#ifdef CONFIG_SMP
/* Only topology.c calls these, and it is not built on UP. */
void update_sched_domain_debugfs(void)
{
}

void dirty_sched_domain_sysctl(int cpu)
{
}
#endif /* CONFIG_SMP */

void proc_sched_show_task(struct task_struct *p, struct pid_namespace *ns,
			  struct seq_file *m)
{
}

void proc_sched_set_task(struct task_struct *p)
{
}
