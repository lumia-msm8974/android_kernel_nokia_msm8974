/*
 * Lumia 930 / 1520: CPU power collapse through the Windows Phone firmware.
 *
 * Copyright (c) 2026, Lorenzo Giannoccaro.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * EXPERIMENTAL. Everything here is off unless lumia_tzpc.enable=1 (and the
 * core is in lumia_tzpc.cpus). See SUSPEND-TZ-WINDOWS-RE.md for the
 * analysis this is based on.
 *
 * What Windows does (qcpep8974.sys) and what the TrustZone expects:
 *  - the SCM atomic call TERMINATE_PC (service 1, command 2, flags in the
 *    third register) is the same one the Android kernel makes: the Windows
 *    TrustZone does the final WFI in monitor mode after the SPM (SAW2) has
 *    been armed by the OS with the standalone power collapse sequence;
 *  - nobody calls SET_BOOT_ADDR: the UEFI already registered, for every
 *    core, a warm boot address in the TrustZone, the park loop that sits in
 *    the core's mailbox page (0x300000 + (cpu + 1) * 0x1000, offset 0x800);
 *  - the park loop compares mailbox +0 with the core id, and when they are
 *    equal and +8 is not zero it jumps there in ARM state, MMU and caches
 *    off, r0 = mailbox, after clearing +8/+12. So the OS tells the firmware
 *    where to resume by publishing the entry in the mailbox before the SCM
 *    call: entry at +8, core id at +0 last.
 *
 * Here the entry is lumia_pm_boot_entry (idle-v7.S): it puts the mailbox id
 * back to idle (0xffffffff, the value the SMP bring-up expects) and joins
 * the usual msm_pm_boot_entry, which jumps to msm_pm_boot_vector[cpu]
 * (cpu_resume).
 *
 * The L2 stays on unless lumia_tzpc.l2=2 is given on the kernel command
 * line. Then lpm_levels may pick its L2 GDHS system level once all the
 * online cores are in standalone power collapse: it arms the L2 SAW2 with
 * the GDHS sequence (the same bytes as Windows) and the last core passes
 * the GDHS flag (3) to TERMINATE_PC. GDHS keeps the L2 contents, so
 * nothing is flushed.
 *
 * lumia_tzpc.l2=4 also allows the lpm_levels system level with the L2 off:
 * the last core flushes the L2, passes flag 1 (as the Windows PEP does),
 * and lpm_levels sends the RPM sleep set and programs the MPM, so that the
 * RPM may shut XO down. As on Windows (SAW2 v2.1 tables of the PEP), the
 * cores stay in standalone power collapse: only the L2 SAW2 does the RPM
 * handshake. The full power collapse of a core (its SAW2 "pc" sequence
 * with the RPM handshake, byte 07) hung the phone at once (15/11), so it
 * is never used here. The RPM tells whether it
 * happened in /sys/kernel/debug/rpm_master_stats (APSS numshutdowns) and
 * rpm_stats (xosd, vmin).
 *
 * CPU hotplug (system suspend takes cores 1-3 offline) uses the same
 * collapse: the offline core publishes its mailbox and makes the same
 * TERMINATE_PC call with the L2 left on, but msm_pm_boot_vector[cpu] is
 * msm_secondary_startup instead of cpu_resume, so the SGI of
 * boot_secondary() brings it back through the firmware, the mailbox and the
 * holding pen as a starting core. Nothing else changes for an offline core:
 * its clocks and its Krait regulator stay as in an idle collapse (the
 * cpufreq and krait-regulator hotplug notifiers do nothing on this
 * firmware). hp_entered / hp_resumed count these, hp_kill_timeout the times
 * platform_cpu_kill() did not see the core collapse within 100 ms; such a
 * core is listed in hp_unseen until it is online again, and meanwhile
 * lpm_levels uses no system level (L2 on, no RPM sleep set).
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/io.h>
#include <linux/atomic.h>
#include <linux/percpu.h>
#include <asm/cacheflush.h>
#include <asm/smp_plat.h>
#include <mach/tz-restricted.h>
#include "idle.h"
#include "pm.h"
#include "spm.h"
#include "lumia-tzpc.h"

static bool tzpc_enable;
module_param_named(enable, tzpc_enable, bool, 0644);
MODULE_PARM_DESC(enable, "allow the power collapse of the cores in cpus");

/* Bit n = Linux CPU n may collapse. Default: none. Start with 0x8 (CPU3). */
static unsigned int tzpc_cpus;
module_param_named(cpus, tzpc_cpus, uint, 0644);

static atomic_t tzpc_entered = ATOMIC_INIT(0);
static atomic_t tzpc_resumed = ATOMIC_INIT(0);
static atomic_t tzpc_fallthru = ATOMIC_INIT(0);
static atomic_t tzpc_nobox = ATOMIC_INIT(0);
module_param_named(entered, tzpc_entered.counter, int, 0444);
module_param_named(resumed, tzpc_resumed.counter, int, 0444);
module_param_named(fallthru, tzpc_fallthru.counter, int, 0444);
module_param_named(nobox, tzpc_nobox.counter, int, 0444);

/* Offline cores (CPU hotplug, system suspend) */
static atomic_t tzpc_hp_entered = ATOMIC_INIT(0);
static atomic_t tzpc_hp_resumed = ATOMIC_INIT(0);
static atomic_t tzpc_hp_kill_timeout = ATOMIC_INIT(0);
module_param_named(hp_entered, tzpc_hp_entered.counter, int, 0444);
module_param_named(hp_resumed, tzpc_hp_resumed.counter, int, 0444);
module_param_named(hp_kill_timeout, tzpc_hp_kill_timeout.counter, int, 0444);
/* Set while an offline core has its mailbox published for a collapse */
static DEFINE_PER_CPU(bool, tzpc_hp_pending);
/*
 * Bit n = CPU n went offline but platform_cpu_kill() did not see it
 * collapsed: it may still run (in its retry loop). Until it is back online
 * lpm_levels keeps the L2 on and sends no RPM sleep set.
 */
static unsigned long tzpc_hp_unseen;
module_param_named(hp_unseen, tzpc_hp_unseen, ulong, 0444);

bool lumia_tzpc_offline_unseen(void)
{
	return tzpc_hp_unseen != 0;
}

/*
 * Krait CP15 state Windows saves around a power collapse (qcpep8974.sys,
 * .pwrclps+0xfc): CPMR (c15,c0,5) and five more registers of unknown
 * meaning. They are read before the collapse and compared after it; only
 * CPMR (hardware clock gating, ETM clock, WFE fixup: Android sets it up
 * at run time) is written back. The other five are only reported in
 * lumia_tzpc.c15diff (bit n = register n changed).
 */
static unsigned int tzpc_c15diff;
module_param_named(c15diff, tzpc_c15diff, uint, 0444);
static bool tzpc_c15 = true;
module_param_named(c15, tzpc_c15, bool, 0644);
struct tzpc_c15_regs { u32 v[6]; };
static DEFINE_PER_CPU(struct tzpc_c15_regs, tzpc_c15_saved);

static void tzpc_c15_read(u32 *v)
{
	asm volatile("mrc p15, 7, %0, c15, c0, 5" : "=r" (v[0]));
	asm volatile("mrc p15, 7, %0, c15, c2, 7" : "=r" (v[1]));
	asm volatile("mrc p15, 7, %0, c15, c3, 1" : "=r" (v[2]));
	asm volatile("mrc p15, 7, %0, c15, c3, 2" : "=r" (v[3]));
	asm volatile("mrc p15, 7, %0, c15, c3, 0" : "=r" (v[4]));
	asm volatile("mrc p15, 7, %0, c15, c2, 6" : "=r" (v[5]));
}

bool lumia_tzpc_cpu_allowed(unsigned int cpu)
{
	return tzpc_enable && cpu < 4 && (tzpc_cpus & BIT(cpu)) &&
		lumia_park_mailbox(cpu);
}

/*
 * Deepest L2 low power mode lpm_levels may use, as MSM_SPM_L2_MODE_*.
 * Boot time only (it decides how lpm_levels counts the cores in sync):
 * 0 = none (default), 2 = GDHS, 4 = also L2 power collapse with the RPM
 * sleep set (XO shutdown).
 */
static unsigned int tzpc_l2;
module_param_named(l2, tzpc_l2, uint, 0444);
static atomic_t tzpc_l2_entered = ATOMIC_INIT(0);
module_param_named(l2_entered, tzpc_l2_entered.counter, int, 0444);
static atomic_t tzpc_l2_off = ATOMIC_INIT(0);
module_param_named(l2_off, tzpc_l2_off.counter, int, 0444);

int lumia_tzpc_l2_max(void)
{
	if (!msm_tz_restricted() || tzpc_l2 < MSM_SPM_L2_MODE_GDHS)
		return -1;
	if (tzpc_l2 >= MSM_SPM_L2_MODE_POWER_COLLAPSE)
		return MSM_SPM_L2_MODE_POWER_COLLAPSE;
	return MSM_SPM_L2_MODE_GDHS;
}

bool lumia_tzpc_mode_allowed(unsigned int cpu, int mode)
{
	if (!lumia_tzpc_cpu_allowed(cpu))
		return false;
	return mode == MSM_PM_SLEEP_MODE_POWER_COLLAPSE_STANDALONE;
}

/*
 * SCM flag for TERMINATE_PC. want is what lpm_levels asked for the last
 * core (msm_pm_get_l2_flush_flag()); anything but an allowed GDHS becomes
 * MSM_SCM_L2_ON (low nibble 0, the L2 stays on).
 */
unsigned int lumia_tzpc_l2_flag(unsigned int want)
{
	if (!tzpc_enable)
		return MSM_SCM_L2_ON;
	if (want == MSM_SCM_L2_GDHS &&
	    lumia_tzpc_l2_max() >= MSM_SPM_L2_MODE_GDHS) {
		atomic_inc(&tzpc_l2_entered);
		return MSM_SCM_L2_GDHS;
	}
	if (want == MSM_SCM_L2_OFF &&
	    lumia_tzpc_l2_max() >= MSM_SPM_L2_MODE_POWER_COLLAPSE) {
		atomic_inc(&tzpc_l2_off);
		return MSM_SCM_L2_OFF;
	}
	return MSM_SCM_L2_ON;
}

void lumia_tzpc_before_pc(unsigned int cpu, unsigned long entry)
{
	void __iomem *box;

	if (!tzpc_enable || !msm_tz_restricted())
		return;

	box = lumia_park_mailbox(cpu);
	if (!box) {
		atomic_inc(&tzpc_nobox);
		return;
	}

	if (tzpc_c15)
		tzpc_c15_read(this_cpu_ptr(&tzpc_c15_saved)->v);

	/* Where lumia_pm_boot_entry sends the core (physical address) */
	msm_pm_boot_vector[cpu] = entry;
	dmac_clean_range((void *)&msm_pm_boot_vector[cpu],
			 (void *)(&msm_pm_boot_vector[cpu] + 1));

	/*
	 * Publish the resume entry, the core id last (same order as the SMP
	 * bring-up). The mailbox must be idle: if not, leave it alone, the
	 * collapse then comes back at once through the SCM fall-through.
	 */
	if (readl_relaxed(box) != 0xffffffff || readl_relaxed(box + 8)) {
		atomic_inc(&tzpc_nobox);
		return;
	}
	writel_relaxed(0, box + 12);
	writel_relaxed(virt_to_phys((void *)lumia_pm_boot_entry), box + 8);
	wmb();
	writel_relaxed(cpu_logical_map(cpu), box);
	dsb();
	atomic_inc(&tzpc_entered);
	if (!cpu_online(cpu)) {
		/* CPU hotplug: comes back in lumia_tzpc_secondary_init() */
		per_cpu(tzpc_hp_pending, cpu) = true;
		atomic_inc(&tzpc_hp_entered);
	}
}

void lumia_tzpc_after_pc(unsigned int cpu)
{
	void __iomem *box;

	if (!tzpc_enable || !msm_tz_restricted())
		return;

	box = lumia_park_mailbox(cpu);
	if (!box)
		return;

	if (readl_relaxed(box) == cpu_logical_map(cpu)) {
		/*
		 * Still published: the core did not collapse (the SCM call
		 * returned). Put the mailbox back to idle.
		 */
		writel_relaxed(0, box + 8);
		writel_relaxed(0, box + 12);
		wmb();
		writel_relaxed(0xffffffff, box);
		dsb();
		atomic_inc(&tzpc_fallthru);
		per_cpu(tzpc_hp_pending, cpu) = false;
	} else {
		atomic_inc(&tzpc_resumed);
		if (tzpc_c15) {
			u32 now[6], *old = this_cpu_ptr(&tzpc_c15_saved)->v;
			int i;

			tzpc_c15_read(now);
			for (i = 0; i < 6; i++)
				if (now[i] != old[i])
					tzpc_c15diff |= BIT(i);
			if (now[0] != old[0]) {
				asm volatile("mcr p15, 7, %0, c15, c0, 5"
					     : : "r" (old[0]));
				isb();
			}
		}
	}
}

/*
 * A secondary core is starting again (msm_platform_secondary_init(), warm
 * boots only). When it went offline through a collapse, give it back the
 * CPMR it had: an idle collapse restores it in lumia_tzpc_after_pc(), which
 * a core that restarts in msm_secondary_startup never reaches.
 */
void lumia_tzpc_secondary_init(unsigned int cpu)
{
	if (!msm_tz_restricted())
		return;

	clear_bit(cpu, &tzpc_hp_unseen);
	/* Not set when the core came back without a collapse (fall-through) */
	if (!per_cpu(tzpc_hp_pending, cpu))
		return;

	per_cpu(tzpc_hp_pending, cpu) = false;
	atomic_inc(&tzpc_hp_resumed);
	if (tzpc_c15) {
		u32 now[6], *old = per_cpu(tzpc_c15_saved, cpu).v;

		tzpc_c15_read(now);
		if (now[0] != old[0]) {
			tzpc_c15diff |= BIT(0);
			asm volatile("mcr p15, 7, %0, c15, c0, 5"
				     : : "r" (old[0]));
			isb();
		}
	}
}

void lumia_tzpc_kill_timeout(unsigned int cpu)
{
	set_bit(cpu, &tzpc_hp_unseen);
	atomic_inc(&tzpc_hp_kill_timeout);
	pr_warn("lumia_tzpc: CPU%u offline but not seen collapsed after 100 ms\n",
		cpu);
}

#ifdef CONFIG_DEBUG_FS
#include <linux/debugfs.h>
#include <linux/seq_file.h>

/*
 * /sys/kernel/debug/lumia_tzpc_mailbox: read-only dump of the UEFI parking
 * mailbox of every core: the first four words and the park loop at +0x800,
 * which must start with "mov sl, pc" (e1a0a00f) before power collapse is tried.
 */
static int tzpc_mailbox_show(struct seq_file *m, void *unused)
{
	unsigned int cpu, i;

	for (cpu = 0; cpu < 4; cpu++) {
		void __iomem *box = lumia_park_mailbox(cpu);

		if (!box) {
			seq_printf(m, "cpu%u: no mailbox\n", cpu);
			continue;
		}
		seq_printf(m, "cpu%u: +0 %08x +4 %08x +8 %08x +c %08x\n", cpu,
			   readl_relaxed(box), readl_relaxed(box + 4),
			   readl_relaxed(box + 8), readl_relaxed(box + 12));
		seq_printf(m, "cpu%u: +800", cpu);
		for (i = 0; i < 0x74; i += 4)
			seq_printf(m, " %08x", readl_relaxed(box + 0x800 + i));
		seq_puts(m, "\n");
	}
	return 0;
}

static int tzpc_mailbox_open(struct inode *inode, struct file *file)
{
	return single_open(file, tzpc_mailbox_show, NULL);
}

static const struct file_operations tzpc_mailbox_fops = {
	.open		= tzpc_mailbox_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int __init tzpc_debugfs_init(void)
{
	if (msm_tz_restricted())
		debugfs_create_file("lumia_tzpc_mailbox", 0400, NULL, NULL,
				    &tzpc_mailbox_fops);
	return 0;
}
late_initcall(tzpc_debugfs_init);
#endif
