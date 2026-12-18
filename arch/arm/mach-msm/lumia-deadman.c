/*
 * Bring-up aid for the Lumia MSM8974 phones: restart into the bootloader a
 * fixed time after boot, whatever user space does.
 *
 * A boot that hangs with a dead adb can otherwise only be ended with the
 * keys. With lumia_deadman.seconds=N on the kernel command line the phone
 * restarts into the bootloader (fastboot in lk1st) N seconds after the kernel
 * started. Off by default.
 *
 *   seconds     restart this many seconds from now (0 = never); a write
 *               starts the time again, so user space can move or cancel it
 *   dump_first  print the tasks in uninterruptible sleep (what SysRq-w
 *               prints) this many seconds from now (0 = never)
 *   dump_every  and then again every so many seconds (0 = only once)
 *
 * The restart is first tried as a normal kernel restart from a workqueue. If
 * the phone is still up 20 s later (a driver shutdown that hangs), a timer
 * restarts the machine directly.
 */

#define pr_fmt(fmt) "lumia_deadman: " fmt

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/reboot.h>
#include <linux/irqflags.h>
#include <linux/fs.h>

static bool deadman_ready;	/* timers may be used (set by the initcall) */
static unsigned int seconds;
static unsigned int dump_first;
static unsigned int dump_every;

static void deadman_restart_fn(struct work_struct *work)
{
	pr_emerg("restarting into the bootloader\n");
	kernel_restart("bootloader");
}
static DECLARE_DELAYED_WORK(deadman_restart_work, deadman_restart_fn);

static void deadman_force_fn(unsigned long data)
{
	pr_emerg("the restart did not finish, forcing it\n");
	local_irq_disable();
	machine_restart("bootloader");
}
static DEFINE_TIMER(deadman_force_timer, deadman_force_fn, 0, 0);

static void deadman_fire_fn(unsigned long data)
{
	pr_emerg("time is up\n");
	show_state_filter(TASK_UNINTERRUPTIBLE);
	emergency_sync();
	mod_timer(&deadman_force_timer, jiffies + 20 * HZ);
	schedule_delayed_work(&deadman_restart_work, 3 * HZ);
}
static DEFINE_TIMER(deadman_fire_timer, deadman_fire_fn, 0, 0);

static void deadman_dump_fn(unsigned long data);
static DEFINE_TIMER(deadman_dump_timer, deadman_dump_fn, 0, 0);

static void deadman_dump_fn(unsigned long data)
{
	pr_info("tasks in uninterruptible sleep:\n");
	show_state_filter(TASK_UNINTERRUPTIBLE);
	pr_info("end of the tasks\n");
	if (dump_every)
		mod_timer(&deadman_dump_timer,
			  jiffies + (unsigned long)dump_every * HZ);
}

static void deadman_arm(void)
{
	del_timer(&deadman_force_timer);
	cancel_delayed_work(&deadman_restart_work);
	if (seconds)
		mod_timer(&deadman_fire_timer,
			  jiffies + (unsigned long)seconds * HZ);
	else
		del_timer(&deadman_fire_timer);
}

static void deadman_arm_dump(void)
{
	if (dump_first)
		mod_timer(&deadman_dump_timer,
			  jiffies + (unsigned long)dump_first * HZ);
	else
		del_timer(&deadman_dump_timer);
}

/* the command line is parsed before timers work: only keep the value then */
static int deadman_seconds_set(const char *val, const struct kernel_param *kp)
{
	int rc = param_set_uint(val, kp);

	if (!rc && deadman_ready) {
		deadman_arm();
		pr_info("restart in %u s\n", seconds);
	}
	return rc;
}

static int deadman_dump_set(const char *val, const struct kernel_param *kp)
{
	int rc = param_set_uint(val, kp);

	if (!rc && deadman_ready)
		deadman_arm_dump();
	return rc;
}

static struct kernel_param_ops deadman_seconds_ops = {
	.set = deadman_seconds_set,
	.get = param_get_uint,
};

static struct kernel_param_ops deadman_dump_ops = {
	.set = deadman_dump_set,
	.get = param_get_uint,
};

module_param_cb(seconds, &deadman_seconds_ops, &seconds, 0644);
module_param_cb(dump_first, &deadman_dump_ops, &dump_first, 0644);
module_param_named(dump_every, dump_every, uint, 0644);

static int __init deadman_init(void)
{
	deadman_ready = true;
	deadman_arm();
	deadman_arm_dump();
	if (seconds)
		pr_warn("the phone restarts into the bootloader in %u s\n",
			seconds);
	return 0;
}
core_initcall(deadman_init);
