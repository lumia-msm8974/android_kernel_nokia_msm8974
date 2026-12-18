/*
 * Phones booted by the Windows Phone firmware (Nokia Lumia 1520 "bandit",
 * Nokia Lumia 930 "martini").
 *
 * Copyright (c) 2026, Lorenzo Giannoccaro.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * The Lumia TrustZone does not implement the SCM services that Android
 * MSM8974 kernels use for:
 *  - the CPU cold/warm boot address (scm_set_boot_addr): the call resets
 *    the SoC before any output, so secondary CPUs and power collapse are
 *    unavailable;
 *  - deep idle states that enter power collapse through TrustZone.
 * PAS/PIL authentication works (the ADSP boots on this firmware).
 *
 * Findings on real hardware by the mainline bring-up of the Lumia 1520
 * (KorelisLabs, lumia-1520-mainline, docs/trustzone-quirks.md).
 *
 * Detection: DT root compatible "nokia,bandit" or "nokia,martini", or
 * "msm_tz_restricted=<0|1>" on the command line to force it either way.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/device.h>
#include <linux/moduleparam.h>
#include <linux/pm_wakeup.h>
#include <linux/suspend.h>
#include <linux/timer.h>
#include <linux/sched.h>
#include <linux/freezer.h>
#include <linux/notifier.h>
#include <linux/rtc.h>
#include <linux/alarmtimer.h>
#include <linux/string.h>
#include <asm/smp.h>
#include <mach/tz-restricted.h>

static int tz_restricted_param = -1;

/* Boards booted by the Windows Phone firmware */
static const char * const tz_restricted_boards[] = {
	"nokia,bandit",
	"nokia,martini",
};

static int __init msm_tz_restricted_setup(char *str)
{
	get_option(&str, &tz_restricted_param);
	return 0;
}
early_param("msm_tz_restricted", msm_tz_restricted_setup);

bool msm_tz_restricted(void)
{
	int i;

	if (tz_restricted_param >= 0)
		return tz_restricted_param;
	for (i = 0; i < ARRAY_SIZE(tz_restricted_boards); i++)
		if (of_machine_is_compatible(tz_restricted_boards[i]))
			return true;
	return false;
}

bool __init msm_tz_restricted_early(void)
{
	int i;

	if (tz_restricted_param >= 0)
		return tz_restricted_param;
	for (i = 0; i < ARRAY_SIZE(tz_restricted_boards); i++)
		if (of_flat_dt_is_compatible(of_get_flat_dt_root(),
					     tz_restricted_boards[i]))
			return true;
	return false;
}

/*
 * System suspend hung the Lumia 1520 (2/11/2026): a few seconds after the
 * last wakeup source went away (screen off, charger unplugged) userspace
 * stayed frozen and the phone never came back. At that time a secondary core
 * could not go offline at all, so every suspend failed in
 * disable_nonboot_cpus(), and CPU0 had no power collapse. Until suspend has
 * been proven on the phones, a wakeup source is held from boot so that
 * Android never starts one.
 *
 * What a suspend does now (EXPERIMENTAL, untested on a 1520):
 *  - cores 1-3 go offline through the firmware power collapse that idle
 *    uses (lumia-tzpc.c), when tz_restricted.cpu_down allows it;
 *  - CPU0 enters the deepest mode whose suspend_enabled attribute is set
 *    (/sys/module/msm_pm/modes/cpu0/): WFI by default, the same firmware
 *    collapse once standalone_power_collapse/suspend_enabled is 1, and then,
 *    with lumia_tzpc.l2=4, the L2 goes off and the RPM gets the sleep set.
 *
 * Tests need no wakeup source released: writing mem to /sys/power/state
 * suspends at once, and /sys/power/pm_test (CONFIG_PM_DEBUG) stops the
 * sequence after the freezer, the devices, the platform, the processors or
 * the core. Only when all of that works:
 *   echo 1 > /sys/module/tz_restricted/parameters/allow_suspend
 */
static struct wakeup_source tz_nosuspend_ws;
static bool tz_nosuspend_held;

static int allow_suspend_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (ret || !tz_nosuspend_held)
		return ret;
	if (*(bool *)kp->arg)
		__pm_relax(&tz_nosuspend_ws);
	else
		__pm_stay_awake(&tz_nosuspend_ws);
	return 0;
}

static struct kernel_param_ops allow_suspend_ops = {
	.set = allow_suspend_set,
	.get = param_get_bool,
};

static bool allow_suspend;
module_param_cb(allow_suspend, &allow_suspend_ops, &allow_suspend, 0644);

static int __init tz_restricted_nosuspend_init(void)
{
	if (!msm_tz_restricted())
		return 0;
	wakeup_source_init(&tz_nosuspend_ws, "tz_restricted_nosuspend");
	tz_nosuspend_held = true;
	if (!allow_suspend)
		__pm_stay_awake(&tz_nosuspend_ws);
	pr_info("tz_restricted: system suspend %s\n",
		allow_suspend ? "allowed" : "blocked (it hangs on this firmware)");
	return 0;
}
late_initcall(tz_restricted_nosuspend_init);

/*
 * CPU hotplug. A secondary core released from the UEFI parking mailbox
 * cannot be parked again, but lumia-tzpc.c can power collapse it through the
 * firmware and it comes back through its mailbox. System suspend needs this:
 * it takes every non-boot CPU down.
 *   0: refuse
 *   1: only for system suspend (default)
 *   2: also at run time (/sys/devices/system/cpu/cpuN/online), for tests
 * A core outside lumia_tzpc.cpus, or any core with lumia_tzpc.enable=0, is
 * refused whatever the value.
 */
static int cpu_down_mode = 1;
module_param_named(cpu_down, cpu_down_mode, int, 0644);
/* Between PM_SUSPEND_PREPARE and PM_POST_SUSPEND */
static bool tz_suspending;

bool msm_tz_restricted_cpu_down_ok(unsigned int cpu, bool tasks_frozen)
{
	/* Never on the way to a power off or a restart */
	if (system_state != SYSTEM_RUNNING)
		return false;
	if (!lumia_tzpc_cpu_allowed(cpu))
		return false;
	switch (cpu_down_mode) {
	case 2:
		return true;
	case 1:
		return tasks_frozen && tz_suspending;
	default:
		return false;
	}
}

/*
 * Suspend watchdog: if a suspend/resume cycle has not finished after
 * suspend_wd_secs (time spent asleep does not count, jiffies stop), dump
 * the suspending task, the blocked tasks that are not frozen and every CPU,
 * then panic, so the phone reboots by itself instead of hanging. The
 * firmware clears RAM on every reset: the dump is only seen in a log that
 * is streamed while it happens. It cannot fire while CPU0 is stuck with
 * interrupts off (the APSS watchdog is off on these phones). 0 disables it.
 */
static unsigned int suspend_wd_secs = 60;
module_param(suspend_wd_secs, uint, 0644);

static struct timer_list suspend_wd;
static struct task_struct *suspend_task;

static void suspend_wd_fire(unsigned long data)
{
	struct task_struct *g, *p;

	pr_emerg("tz_restricted: suspend not finished after %u s\n",
		 suspend_wd_secs);
	if (suspend_task) {
		pr_emerg("suspending task:\n");
		sched_show_task(suspend_task);
	}
	pr_emerg("blocked tasks that are not frozen:\n");
	rcu_read_lock();
	do_each_thread(g, p) {
		if (p->state == TASK_UNINTERRUPTIBLE && !frozen(p))
			sched_show_task(p);
	} while_each_thread(g, p);
	rcu_read_unlock();
	pr_emerg("all CPUs:\n");
	smp_send_all_cpu_backtrace();
	panic("tz_restricted: system suspend hang");
}

/*
 * suspend_wake_secs: optional RTC alarm armed for every suspend, so that a
 * test suspend ends by itself (Android normally sets its own RTC alarms
 * through the alarmtimer). 0 disables it.
 */
static unsigned int suspend_wake_secs;
module_param(suspend_wake_secs, uint, 0644);
static struct rtc_timer wake_rtc_timer;
static struct rtc_device *wake_rtc;
static bool wake_rtc_armed;
static struct wakeup_source tz_wake_ws;
/* Times the fallback alarm fired, i.e. ended a suspend or interrupted one */
static unsigned int suspend_wake_fired;
module_param(suspend_wake_fired, uint, 0444);

static void tz_wake_rtc_fired(void *unused)
{
	suspend_wake_fired++;
	/* aborts a suspend in progress, or keeps userspace awake after one */
	__pm_wakeup_event(&tz_wake_ws, 500);
}

static void tz_wake_rtc_arm(void)
{
	struct rtc_time tm;
	ktime_t expires;

	if (!suspend_wake_secs)
		return;
	if (!wake_rtc)
		wake_rtc = alarmtimer_get_rtcdev();
	if (!wake_rtc || rtc_read_time(wake_rtc, &tm)) {
		pr_warn("tz_restricted: no RTC for the fallback wake\n");
		return;
	}
	expires = ktime_add(rtc_tm_to_ktime(tm),
			    ktime_set(suspend_wake_secs, 0));
	if (!rtc_timer_start(wake_rtc, &wake_rtc_timer, expires,
			     ktime_set(0, 0)))
		wake_rtc_armed = true;
	else
		pr_warn("tz_restricted: fallback wake not armed\n");
}

static void tz_wake_rtc_cancel(void)
{
	if (!wake_rtc_armed)
		return;
	rtc_timer_cancel(wake_rtc, &wake_rtc_timer);
	wake_rtc_armed = false;
}

/*
 * suspend_skip: comma separated device names (as in /sys/devices, "name*"
 * matches a prefix) whose system sleep callbacks do not run. Their parents
 * stay awake too. Used to find, by elimination, a driver whose
 * suspend/resume breaks the phone, and to keep it out afterwards.
 */
static char suspend_skip[256];
module_param_string(suspend_skip, suspend_skip, sizeof(suspend_skip), 0644);
static bool tz_suspend_ready;

static bool tz_skip_match(const char *name)
{
	const char *p = suspend_skip;
	size_t len, nlen = strlen(name);

	while (*p) {
		len = strcspn(p, ", \n");
		if (len && p[len - 1] == '*') {
			if (!strncmp(p, name, len - 1))
				return true;
		} else if (len && len == nlen && !strncmp(p, name, len)) {
			return true;
		}
		p += len;
		p += strspn(p, ", \n");
	}
	return false;
}

bool dpm_skip_device(struct device *dev)
{
	const char *name;

	if (!tz_suspend_ready || !suspend_skip[0])
		return false;
	name = dev_name(dev);
	if (!name || !tz_skip_match(name))
		return false;
	pr_info("tz_restricted: %s stays out of suspend\n", name);
	return true;
}

/* Suspends that reached PM_SUSPEND_PREPARE / PM_POST_SUSPEND */
static unsigned int suspend_started, suspend_finished;
module_param(suspend_started, uint, 0444);
module_param(suspend_finished, uint, 0444);

static int tz_suspend_notify(struct notifier_block *nb, unsigned long event,
			     void *unused)
{
	switch (event) {
	case PM_SUSPEND_PREPARE:
		tz_suspending = true;
		suspend_started++;
		pr_info("tz_restricted: suspend %u (cpu_down=%d wake=%us skip=%s)\n",
			suspend_started, cpu_down_mode, suspend_wake_secs,
			suspend_skip[0] ? suspend_skip : "-");
		if (suspend_wd_secs) {
			get_task_struct(current);
			suspend_task = current;
			mod_timer(&suspend_wd,
				  jiffies + suspend_wd_secs * HZ);
		}
		tz_wake_rtc_arm();
		break;
	case PM_POST_SUSPEND:
		tz_suspending = false;
		tz_wake_rtc_cancel();
		del_timer_sync(&suspend_wd);
		if (suspend_task) {
			put_task_struct(suspend_task);
			suspend_task = NULL;
		}
		suspend_finished++;
		pr_info("tz_restricted: suspend %u finished\n",
			suspend_finished);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block tz_suspend_nb = {
	.notifier_call = tz_suspend_notify,
};

static int __init tz_restricted_suspend_init(void)
{
	if (!msm_tz_restricted())
		return 0;
	wakeup_source_init(&tz_wake_ws, "tz_restricted_wake");
	rtc_timer_init(&wake_rtc_timer, tz_wake_rtc_fired, NULL);
	setup_timer(&suspend_wd, suspend_wd_fire, 0);
	register_pm_notifier(&tz_suspend_nb);
	tz_suspend_ready = true;
	return 0;
}
late_initcall(tz_restricted_suspend_init);
