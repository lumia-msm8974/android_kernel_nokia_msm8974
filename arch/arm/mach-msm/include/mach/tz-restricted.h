/*
 * Copyright (c) 2026, Lorenzo Giannoccaro.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 */

#ifndef __MACH_TZ_RESTRICTED_H
#define __MACH_TZ_RESTRICTED_H

#include <linux/types.h>

#ifdef CONFIG_MACH_NOKIA_LUMIA8974
/* True on firmware whose TrustZone lacks the Android SCM services */
bool msm_tz_restricted(void);
/* Same check usable from ->reserve(), before the DT is unflattened */
bool msm_tz_restricted_early(void);
/*
 * Experimental CPU power collapse through the Windows Phone firmware
 * (lumia-tzpc.c). All off unless the lumia_tzpc.enable parameter is set.
 */
bool lumia_tzpc_cpu_allowed(unsigned int cpu);
/* Standalone PC always, full PC (RPM handshake) only with lumia_tzpc.l2=4 */
bool lumia_tzpc_mode_allowed(unsigned int cpu, int mode);
unsigned int lumia_tzpc_l2_flag(unsigned int want);
/* Deepest L2 SPM mode (MSM_SPM_L2_MODE_*) allowed at boot, -1 for none */
int lumia_tzpc_l2_max(void);
/*
 * May a secondary CPU go offline? Only through the power collapse of
 * lumia-tzpc.c, and only when the tz_restricted.cpu_down policy allows it.
 * @tasks_frozen: the request comes from system suspend.
 */
bool msm_tz_restricted_cpu_down_ok(unsigned int cpu, bool tasks_frozen);
/* A secondary CPU that went offline through lumia-tzpc.c is starting again */
void lumia_tzpc_secondary_init(unsigned int cpu);
/* platform_cpu_kill() gave up waiting for the power collapse of an offline CPU */
void lumia_tzpc_kill_timeout(unsigned int cpu);
/* True while such a CPU is still offline: it may be running */
bool lumia_tzpc_offline_unseen(void);
#else
static inline bool msm_tz_restricted(void) { return false; }
static inline bool msm_tz_restricted_early(void) { return false; }
static inline bool lumia_tzpc_cpu_allowed(unsigned int cpu) { return false; }
static inline bool lumia_tzpc_mode_allowed(unsigned int cpu, int mode) { return false; }
static inline unsigned int lumia_tzpc_l2_flag(unsigned int want) { return 0; }
static inline int lumia_tzpc_l2_max(void) { return -1; }
static inline bool msm_tz_restricted_cpu_down_ok(unsigned int cpu,
						 bool tasks_frozen)
{
	return true;
}
static inline void lumia_tzpc_secondary_init(unsigned int cpu) { }
static inline void lumia_tzpc_kill_timeout(unsigned int cpu) { }
static inline bool lumia_tzpc_offline_unseen(void) { return false; }
#endif

#endif
