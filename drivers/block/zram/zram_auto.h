/* SPDX-License-Identifier: GPL-2.0 */
#ifndef ZRAM_AUTO_H
#define ZRAM_AUTO_H

#ifdef CONFIG_ZRAM_AUTO_RECOMP
#include <linux/freezer.h>
#include <linux/sched/cputime.h>
#include <linux/sched/stat.h>
#include <linux/tick.h>

static unsigned long zram_auto_delay(struct zram_auto *a)
{
	unsigned int shift = READ_ONCE(a->dry_passes) / 3;
	unsigned long delay = READ_ONCE(a->interval_secs) << shift;

	return min(delay, 86400UL);
}

#ifdef CONFIG_MACH_MT6768
#include <linux/fb.h>
#include <linux/suspend.h>

extern unsigned int apthermolmt_get_cpu_power_limit(void);
extern unsigned int apthermolmt_get_gpu_power_limit(void);

/* Fail closed until a successful primary display power-down. */
static bool zram_screen_off;

/*
 * A deferrable timer counts awake time. Give cold pages a chance before
 * suspend even if repeated screen-on skips backed off the normal timer.
 * Never block display blanking behind device removal or swap maintenance.
 */
static void zram_auto_screen_idle(bool resume)
{
	struct zram *zram;
	int id;

	if (!mutex_trylock(&zram_index_mutex))
		return;
	idr_for_each_entry(&zram_index_idr, zram, id) {
		struct zram_auto *a = &zram->auto_recomp;

		if (!down_read_trylock(&zram->init_lock))
			continue;
		if (a->enabled && a->wq && atomic_long_read(&a->pending)) {
			unsigned long delay = min(5U, a->interval_secs) * HZ;
			u32 elapsed = ktime_get_boottime_seconds() -
				      READ_ONCE(a->queued_secs);

			if (!resume)
				mod_delayed_work(a->wq, &a->work, delay);
			else if (elapsed >= zram_auto_delay(a) &&
				 timer_pending(&a->work.timer))
				mod_delayed_work(a->wq, &a->work, 1);
		}
		up_read(&zram->init_lock);
	}
	mutex_unlock(&zram_index_mutex);
}

/* Catch up at most one overdue batch on a natural screen-off wake. */
static int zram_auto_resume(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	if (event == PM_POST_SUSPEND && READ_ONCE(zram_screen_off))
		zram_auto_screen_idle(true);
	return NOTIFY_OK;
}

static struct notifier_block zram_pm_notifier = {
	.notifier_call = zram_auto_resume,
};

static int zram_display_event(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct fb_event *ev = data;

	if ((event == FB_EARLY_EVENT_BLANK || event == FB_EVENT_BLANK) &&
	    ev && ev->info && !ev->info->node && ev->data) {
		bool off = event == FB_EVENT_BLANK &&
			   *(int *)ev->data == FB_BLANK_POWERDOWN;

		WRITE_ONCE(zram_screen_off, off);
		if (off)
			zram_auto_screen_idle(false);
	}
	return NOTIFY_OK;
}

static struct notifier_block zram_fb_notifier = {
	.notifier_call = zram_display_event,
};
#endif

static void zram_auto_worker(struct work_struct *work);

/* Called from I/O, the worker or a serialized control operation. */
static void zram_auto_queue(struct zram_auto *a)
{
	unsigned long flags;

	spin_lock_irqsave(&a->lock, flags);
	if (a->enabled && a->wq && atomic_long_read(&a->pending) &&
	    queue_delayed_work(a->wq, &a->work, zram_auto_delay(a) * HZ))
		WRITE_ONCE(a->queued_secs, (u32)ktime_get_boottime_seconds());
	spin_unlock_irqrestore(&a->lock, flags);
}

/*
 * The top half of flags is unused on 64-bit machines. Store seconds
 * since boot including suspend, independently of userspace ZRAM_IDLE.
 * All timestamp and candidate state transitions hold the slot lock.
 */
static void zram_auto_touch(struct zram *zram, u32 index)
{
	unsigned long *flags = &zram->table[index].flags;

	BUILD_BUG_ON(__NR_ZRAM_PAGEFLAGS > 32);
	*flags = lower_32_bits(*flags) |
		 ((unsigned long)ktime_get_boottime_seconds() << 32);
}

static void zram_auto_track(struct zram *zram, u32 index)
{
	struct zram_auto *a = &zram->auto_recomp;

	if (!a->wq)
		return;
	zram_auto_touch(zram, index);
	if (zram_test_flag(zram, index, ZRAM_AUTO_PENDING))
		return;
	zram_set_flag(zram, index, ZRAM_AUTO_PENDING);
	if (a->candidates)
		set_bit(index, a->candidates);
	if (atomic_long_inc_return(&a->pending) == 1)
		zram_auto_queue(a);
}

static void zram_auto_forget(struct zram *zram, u32 index)
{
	if (!zram_test_flag(zram, index, ZRAM_AUTO_PENDING))
		return;
	if (zram->auto_recomp.candidates)
		clear_bit(index, zram->auto_recomp.candidates);
	zram_clear_flag(zram, index, ZRAM_AUTO_PENDING);
	zram->table[index].flags &= U32_MAX;
	atomic_long_dec(&zram->auto_recomp.pending);
}

static bool zram_auto_cold(struct zram *zram, u32 index)
{
	u32 stamp = upper_32_bits(zram->table[index].flags);

#ifdef CONFIG_ZRAM_WRITEBACK
	/* Preserve userspace idle candidates for an actual backing device. */
	if (zram->backing_dev && zram_test_flag(zram, index, ZRAM_IDLE))
		return false;
#endif
	/* Round up the observation period and recheck after compression. */
	return zram_test_flag(zram, index, ZRAM_AUTO_PENDING) &&
	       (u32)(ktime_get_boottime_seconds() - stamp) >
	       zram->auto_recomp.idle_secs;
}

static void zram_auto_init(struct zram *zram)
{
	struct zram_auto *a = &zram->auto_recomp;

	spin_lock_init(&a->lock);
	INIT_DEFERRABLE_WORK(&a->work, zram_auto_worker);
	a->enabled = true;
	a->idle_secs = 300;
	a->interval_secs = 60;
	a->max_pages = 64;
	a->effective_batch = 8;
	a->budget_ms = 10;
	a->cpu_us = 2000;
}

/*
 * Control and lifetime operations are serialized by init_lock for write.
 * The worker may only trylock it, so draining here cannot wait for it.
 */
static void zram_auto_enable(struct zram_auto *a, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&a->lock, flags);
	a->enabled = enable;
	a->full_passes = 0;
	WRITE_ONCE(a->dry_passes, 0);
	WRITE_ONCE(a->effective_batch, min(a->max_pages, 8U));
	spin_unlock_irqrestore(&a->lock, flags);
	if (enable)
		zram_auto_queue(a);
	else
		cancel_delayed_work_sync(&a->work);
}

static void zram_auto_prepare(struct zram *zram, unsigned long slots)
{
	struct zram_auto *a = &zram->auto_recomp;
	struct workqueue_attrs *attrs;

	if (!zram->secondary || strcmp(zram->compressor, "lz4"))
		goto unavailable;

	a->wq = alloc_workqueue("zram-recomp", WQ_FREEZABLE | WQ_UNBOUND, 1);
	if (!a->wq)
		goto unavailable;
	attrs = alloc_workqueue_attrs(GFP_KERNEL);
	if (attrs) {
		int ret;

		attrs->nice = MAX_NICE;
		ret = apply_workqueue_attrs(a->wq, attrs);
		free_workqueue_attrs(attrs);
		if (!ret) {
			/* Optional index. Slot flags remain authoritative. */
			a->candidates = kvcalloc(BITS_TO_LONGS(slots),
						 sizeof(unsigned long),
						 GFP_KERNEL | __GFP_NOWARN);
			return;
		}
	}
	destroy_workqueue(a->wq);
	a->wq = NULL;
unavailable:
	a->enabled = false;
}

static void zram_auto_destroy(struct zram *zram)
{
	struct zram_auto *a = &zram->auto_recomp;

	zram_auto_enable(a, false);
	if (a->wq)
		destroy_workqueue(a->wq);
	a->wq = NULL;
	kvfree(a->candidates);
	a->candidates = NULL;
	a->cursor = 0;
	a->last_time = 0;
	a->enabled = true;
}

/* Serialized with tunables and teardown by init_lock. */
static void zram_auto_adjust(struct zram_auto *a, unsigned int attempts,
			     unsigned int successes,
			     bool limited, bool examined)
{
	unsigned int batch = a->effective_batch;
	unsigned int required = batch;

	if (successes)
		WRITE_ONCE(a->dry_passes, 0);
	else if (examined || limited)
		WRITE_ONCE(a->dry_passes, min(6U, a->dry_passes + 1));

	/*
	 * Recover towards the initial batch even with mixed compressibility.
	 * Require two full passes with at least half the pages saved. Beyond
	 * the initial batch keep the stricter all-success growth rule.
	 */
	if (batch < 8)
		required = DIV_ROUND_UP(batch, 2);
	if (limited || attempts < batch || successes < required ||
	    atomic_long_read(&a->pending) < 2 * batch) {
		a->full_passes = 0;
		/*
		 * A busy wake with no work sampled says nothing about the
		 * cost of compressing a page. Back off the timer and trim
		 * large batches, but let only real work cut below eight.
		 */
		if (limited && (examined || attempts))
			batch = max(1U, batch / 2);
		else if (limited || a->dry_passes >= 3)
			batch = max(min(batch, 8U), batch / 2);
	} else if (++a->full_passes >= 2) {
		a->full_passes = 0;
		batch = min(batch < 8 ? 8U : 64U, batch * 2);
	}
	WRITE_ONCE(a->effective_batch, min(batch, a->max_pages));
}

static bool zram_auto_busy(struct zram_auto *a)
{
#ifdef CONFIG_MACH_MT6768
	if (!READ_ONCE(zram_screen_off)) {
		atomic64_inc(&a->skip_screen);
		return true;
	}
	if (apthermolmt_get_cpu_power_limit() != INT_MAX ||
	    apthermolmt_get_gpu_power_limit() != INT_MAX) {
		atomic64_inc(&a->skip_thermal);
		return true;
	}
#endif
#ifdef CONFIG_FREEZER
	if (READ_ONCE(pm_freezing) || READ_ONCE(pm_nosig_freezing))
		goto busy;
#endif
	/* The workqueue thread itself is counted in nr_running(). */
	if (system_state != SYSTEM_RUNNING ||
	       nr_running() > 1 + max_t(unsigned int, 1, num_online_cpus() / 4))
		goto busy;
	if (si_mem_available() < max_t(long, totalram_pages / 10,
					  SZ_32M >> PAGE_SHIFT)) {
		atomic64_inc(&a->skip_memory);
		return true;
	}
	return false;
busy:
	atomic64_inc(&a->skip_busy);
	return true;
}

static bool zram_auto_loaded(struct zram_auto *a)
{
	unsigned int cpu, cpus = 0;
	u64 idle = 0, now = ktime_to_us(ktime_get());
	bool busy;

	for_each_online_cpu(cpu) {
		u64 us = get_cpu_idle_time_us(cpu, NULL);

		if (us == -1ULL)
			return true;
		idle += us;
		cpus++;
	}

	/* Require two valid samples and at least 70% idle CPU time. */
	busy = !a->last_time || cpus != a->last_cpus || idle < a->last_idle ||
	       (idle - a->last_idle) * 10 < (now - a->last_time) * cpus * 7;
	a->last_idle = idle;
	a->last_time = now;
	a->last_cpus = cpus;
	return busy;
}
#else
static inline void zram_auto_forget(struct zram *zram, u32 index) { }
static inline void zram_auto_track(struct zram *zram, u32 index) { }
static inline void zram_auto_init(struct zram *zram) { }
static inline void zram_auto_destroy(struct zram *zram) { }
static inline void zram_auto_prepare(struct zram *zram, unsigned long slots) { }
static inline bool zram_auto_cold(struct zram *zram, u32 index) { return false; }
#endif
#endif
