/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Local G3D DVFS table for Exynos9830 Mali-G77.
 *
 * Ported from the base files Leonardo (Leod2c11 kernel) shared with the
 * RAGNAROK group.  The design is his; the comments here record why it works,
 * because it is subtle and it is the opposite of the approach this tree used
 * before (patching the bootloader ECT and the FVMap in APM SRAM).
 *
 * Nothing in the ECT or the FVMap is touched.  The stock G3D levels stay
 * exactly as the firmware published them.  Instead:
 *
 *   - This header carries a complete local level table (frequency + the
 *     voltage *reported* for each level) that is served to the Mali driver
 *     in place of the ACPM/ASV one.
 *   - When an overclocked rate is requested, cal-if first asks ACPM for
 *     G3D_LOCAL_OC_BASE_CLOCK_KHZ -- a real ECT level -- so the firmware sets
 *     a real voltage for the rail, then the kernel reprograms PLL_G3D
 *     underneath it to the higher rate.
 *
 * G3D_LOCAL_*_VOLT_MARGIN_UV is a PERCENT despite the name inherited from the
 * original files.  It is handed to ACPM as MARGIN_REQ, the same IPC Samsung's
 * own /sys/kernel/power/percent_margin/g3d_margin_percent uses, and that
 * interface validates the range as -100..100.
 *
 * Two consequences worth keeping in mind:
 *
 *   1. The OC levels run at the *base* level's voltage plus
 *      G3D_LOCAL_*_VOLT_MARGIN_UV.  With the margin at 0 this is a pure
 *      frequency push at constant voltage, so GPU headroom here is decided by
 *      silicon, not by volts.  Adding voltage does not buy stability; it only
 *      adds current, and on this board that ends at the PMIC's SMPL reset.
 *
 *   2. The voltages in g3d_local_volt_table are only handed to the Mali
 *      driver for its power model.  They never reach the regulator, so the
 *      OC rows need not be consistent with the stock rows below them.
 *
 * Every OC rate is an exact multiple of 6500 kHz, i.e. P=4 S=0 on PLL_G3D
 * (fref 6.5 MHz), matching the branch the stock levels use.
 */
#ifndef __SOC_SAMSUNG_G3D_LOCAL_DVFS_H__
#define __SOC_SAMSUNG_G3D_LOCAL_DVFS_H__

#include <linux/types.h>

#define G3D_LOCAL_ACPM_IDX		10
#define G3D_LOCAL_MAX_CLOCK_KHZ		1196000
#define G3D_LOCAL_MIN_CLOCK_KHZ		156000
#define G3D_LOCAL_BOOT_CLOCK_KHZ	260000

/*
 * The ACPM/voltage reference for every OC rate.  897000 is a genuine ECT
 * level that the stock device tree never exposed -- which is also why the
 * old "stock top is 832000" assumption in exynos9830-oc.c was wrong.
 */
#define G3D_LOCAL_OC_BASE_CLOCK_KHZ	897000

#define G3D_LOCAL_1196_CLOCK_KHZ	1196000		/* P=4 M=184 S=0 */
#define G3D_LOCAL_1196_PLL_HZ		1196000000UL
#define G3D_LOCAL_1196_VOLT_UV		868750
#define G3D_LOCAL_1196_VOLT_MARGIN_UV	7

#define G3D_LOCAL_1144_CLOCK_KHZ	1144000		/* P=4 M=176 S=0 */
#define G3D_LOCAL_1144_PLL_HZ		1144000000UL
#define G3D_LOCAL_1144_VOLT_UV		850000
#define G3D_LOCAL_1144_VOLT_MARGIN_UV	4

#define G3D_LOCAL_1050_CLOCK_KHZ	1050000		/* P=13 M=525 S=0 */
#define G3D_LOCAL_1050_PLL_HZ		1050000000UL
#define G3D_LOCAL_1050_VOLT_UV		825000
#define G3D_LOCAL_1050_VOLT_MARGIN_UV	0

#define G3D_LOCAL_990_CLOCK_KHZ		990000		/* P=13 M=495 S=0 */
#define G3D_LOCAL_990_PLL_HZ		990000000UL
#define G3D_LOCAL_990_VOLT_UV		806250
#define G3D_LOCAL_990_VOLT_MARGIN_UV	0

#define G3D_LOCAL_950_CLOCK_KHZ		950000		/* P=13 M=475 S=0 */
#define G3D_LOCAL_950_PLL_HZ		950000000UL
#define G3D_LOCAL_950_VOLT_UV		793750
#define G3D_LOCAL_950_VOLT_MARGIN_UV	0

#define G3D_LOCAL_975_CLOCK_KHZ		975000		/* P=4 M=150 S=0 */
#define G3D_LOCAL_975_PLL_HZ		975000000UL
#define G3D_LOCAL_975_VOLT_UV		793750
#define G3D_LOCAL_975_VOLT_MARGIN_UV	0

#define G3D_LOCAL_949_CLOCK_KHZ		949000		/* P=4 M=146 S=0 */
#define G3D_LOCAL_949_PLL_HZ		949000000UL
#define G3D_LOCAL_949_VOLT_UV		781250
#define G3D_LOCAL_949_VOLT_MARGIN_UV	0

#define G3D_LOCAL_936_CLOCK_KHZ		936000		/* P=4 M=144 S=0 */
#define G3D_LOCAL_936_PLL_HZ		936000000UL
#define G3D_LOCAL_936_VOLT_UV		762500
#define G3D_LOCAL_936_VOLT_MARGIN_UV	0

#define G3D_LOCAL_897_VOLT_UV		737500

static const unsigned int g3d_local_freq_table[] = {
	1196000,	/* ECT lv0, renamed; ACPM programs P=4 M=184 */
	884000,		/* ECT lv1, renamed below 897 so ACPM picks lv0 */
	800000,
	702000,
	572000,
	455000,
	377000,
	260000,
	156000,
};
static const unsigned int g3d_local_volt_table[] = {
	868750,
	800000,
	887500,
	850000,
	812500,
	787500,
	762500,
	737500,
	700000,
};
static inline bool g3d_local_is_g3d_id(unsigned int cal_id)
{
	return (cal_id & 0xFFFF) == G3D_LOCAL_ACPM_IDX;
}

/*
 * ACPM-native mode: the kernel must NOT program PLL_G3D.  ACPM owns that PLL
 * and reprograms it on its own DVFS and idle transitions, which is the likely
 * reason the kernel-programs-the-PLL path left the GPU near its floor.  The
 * overclock lives in the renamed ECT levels instead, so no rate is
 * special-cased here and cal-if takes its ordinary ACPM path for all of them.
 */
static inline bool g3d_local_is_oc_freq(unsigned long khz)
{
	return false;
}

static inline unsigned long g3d_local_get_pll_hz(unsigned long khz)
{
	switch (khz) {
	case G3D_LOCAL_1196_CLOCK_KHZ:
		return G3D_LOCAL_1196_PLL_HZ;
	case G3D_LOCAL_1144_CLOCK_KHZ:
		return G3D_LOCAL_1144_PLL_HZ;
	case G3D_LOCAL_1050_CLOCK_KHZ:
		return G3D_LOCAL_1050_PLL_HZ;
	case G3D_LOCAL_990_CLOCK_KHZ:
		return G3D_LOCAL_990_PLL_HZ;
	case G3D_LOCAL_950_CLOCK_KHZ:
		return G3D_LOCAL_950_PLL_HZ;
	case G3D_LOCAL_936_CLOCK_KHZ:
		return G3D_LOCAL_936_PLL_HZ;
	default:
		return 0;
	}
}

static inline int g3d_local_get_margin_uv(unsigned long khz)
{
	switch (khz) {
	case G3D_LOCAL_1196_CLOCK_KHZ:
		return G3D_LOCAL_1196_VOLT_MARGIN_UV;
	case G3D_LOCAL_1144_CLOCK_KHZ:
		return G3D_LOCAL_1144_VOLT_MARGIN_UV;
	case G3D_LOCAL_1050_CLOCK_KHZ:
		return G3D_LOCAL_1050_VOLT_MARGIN_UV;
	case G3D_LOCAL_990_CLOCK_KHZ:
		return G3D_LOCAL_990_VOLT_MARGIN_UV;
	case G3D_LOCAL_950_CLOCK_KHZ:
		return G3D_LOCAL_950_VOLT_MARGIN_UV;
	case G3D_LOCAL_936_CLOCK_KHZ:
		return G3D_LOCAL_936_VOLT_MARGIN_UV;
	default:
		return 0;
	}
}

static inline int g3d_local_get_level_num(void)
{
	return sizeof(g3d_local_freq_table) / sizeof(g3d_local_freq_table[0]);
}

static inline unsigned int g3d_local_get_freq(int idx)
{
	return g3d_local_freq_table[idx];
}

static inline unsigned int g3d_local_get_volt(int idx)
{
	return g3d_local_volt_table[idx];
}

#endif /* __SOC_SAMSUNG_G3D_LOCAL_DVFS_H__ */
