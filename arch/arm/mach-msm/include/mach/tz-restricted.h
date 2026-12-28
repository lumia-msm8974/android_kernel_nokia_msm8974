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
/* The last core and the other three (lumia-tzpc.c) */
enum lumia_halt {
	LUMIA_HALT_ALL,		/* the others are down: go on */
	LUMIA_HALT_NOT_LAST,	/* one woke up: go down as a common core */
	LUMIA_HALT_GIVE_UP,	/* do not go down this time */
};
bool lumia_tzpc_wait(void);
enum lumia_halt lumia_tzpc_wait_halted(bool (*last)(unsigned int turn),
				       unsigned int turn);
#else
static inline bool msm_tz_restricted(void) { return false; }
static inline bool msm_tz_restricted_early(void) { return false; }
static inline bool lumia_tzpc_cpu_allowed(unsigned int cpu) { return false; }
static inline bool lumia_tzpc_mode_allowed(unsigned int cpu, int mode) { return false; }
static inline unsigned int lumia_tzpc_l2_flag(unsigned int want) { return 0; }
static inline int lumia_tzpc_l2_max(void) { return -1; }
enum lumia_halt { LUMIA_HALT_ALL, LUMIA_HALT_NOT_LAST, LUMIA_HALT_GIVE_UP };
static inline bool lumia_tzpc_wait(void) { return false; }
static inline enum lumia_halt lumia_tzpc_wait_halted(
		bool (*last)(unsigned int turn), unsigned int turn)
{
	return LUMIA_HALT_ALL;
}
#endif

#endif
