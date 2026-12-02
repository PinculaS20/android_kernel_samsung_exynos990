/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 990 (exynos9830) DVFS table override / overclock interface.
 *
 * Every DVFS domain on this SoC is an ACPM vclk: the kernel does not program
 * the clock, it hands a frequency to firmware which looks it up in the FVMap
 * it holds in APM SRAM and programs the PLL and the rail itself.  There is
 * therefore no frequency table in the kernel source to edit, and raising a
 * ceiling in the device tree on its own achieves nothing.
 *
 * This interface overrides the two tables the firmware and the kernel actually
 * read:
 *
 *   1. the ECT "DVFS" block, parsed at boot into every ACPM vclk's LUT --
 *      exynos9830_oc_ect_dvfs_override(), called from ect_parser.c
 *   2. the FVMap in APM SRAM: per-level rate, voltage and packed PLL dividers --
 *      exynos9830_oc_fvmap_override(), called from cal-if/fvmap.c
 *
 * It only ever *replaces* levels in place.  It never inserts one, because the
 * FVMap is a set of parallel arrays indexed by level (rate_volt[], the
 * per-member dvfs_table rows and pll_header.pms[]) and growing one without the
 * others desynchronises every level below it.  See
 * Documentation/exynos9830-oc/01-prior-experiments.md, section 3.
 *
 * Voltages are not hard-coded.  They are extrapolated at boot from the top
 * segment of the chip's own ASV-binned F/V curve, so a good bin gets less
 * voltage and a bad bin more, and Samsung's own margin is preserved.
 */
#ifndef __SOC_SAMSUNG_EXYNOS9830_OC_H__
#define __SOC_SAMSUNG_EXYNOS9830_OC_H__

#include <linux/types.h>

#define E9830_OC_VOLT_STEP_UV		6250U

/* Most top levels this interface will replace in one domain.  Levels are only
 * ever replaced, never added, so this is bounded by the domain's own level
 * count as well. */
#define E9830_OC_MAX_LEVELS		8U

/* Pack/unpack a PLL_CON3 image: S bits 2:0, P bits 13:8, M bits 25:16.
 * From drivers/soc/samsung/cal-if/exynos9830/cmucal-sfr.c:3043-3047. */
#define E9830_OC_PMS(p, m, s)	((((m) & 0x3ff) << 16) | \
				 (((p) & 0x3f) << 8) | ((s) & 0x7))
#define E9830_OC_PMS_M(w)	(((w) >> 16) & 0x3ff)
#define E9830_OC_PMS_P(w)	(((w) >> 8) & 0x3f)
#define E9830_OC_PMS_S(w)	((w) & 0x7)

/* FIN for every PLL on this SoC: cal-if/ra.h:42 FIN_HZ_26M. */
#define E9830_OC_FIN_HZ		26000000UL

/* ACPM DVFS index of CPUCL2 (see acpm_dvfs_exynos9830.h: MIF is 0, G3D is 10). */
#define E9830_OC_ACPM_CPUCL2	4u

/*
 * Non-zero means: @rate_khz is the CPUCL2 overclock, and ACPM must be asked
 * for the returned (lower) rate instead, because it refuses the real one by
 * name.  The dividers for the level it does grant are the overclock's, so the
 * PLL still ends up where we want it while cpufreq keeps the real number.
 */
unsigned int exynos9830_oc_cpucl2_acpm_rate(unsigned long rate_khz);

struct ect_dvfs_domain;

#if IS_ENABLED(CONFIG_EXYNOS9830_OC)

/*
 * Rewrite one freshly parsed ECT DVFS domain in place.  The ECT is mapped
 * PAGE_KERNEL (ect_parser.c ect_init_map_io()), so the edit is visible to every
 * consumer that reads the block later -- cal-if's vclk LUTs, the EMS energy
 * table and exynos-devfreq alike.  Safe to call for any domain; it returns
 * immediately for ones it does not own.
 */
void exynos9830_oc_ect_dvfs_override(struct ect_dvfs_domain *domain);

/*
 * Ask for the replacement of FVMap domain @name's top level.
 *
 * @dvfs_type is the domain's FVMap dvfs_type, remembered so a later runtime
 * voltage write can address it through fvmap_patch().  @rate and @volt are the
 * live stock table, highest frequency first -- the order both
 * fvmap_copy_from_sram() and patch_fvmap() assume.
 *
 * Returns the number of top levels the caller should write, filling
 * out_rate[i] / out_volt[i] for i in [0, n) into both the cached and the SRAM
 * copy, and out_pms[i] (where non-zero) into that level's slot of the domain's
 * pll_header.pms[] array in SRAM.  Returns 0 if there is nothing to do.
 *
 * Only ever the top levels, and never a new one: rate_volt[], the per-member
 * dvfs_table rows and pll_header.pms[] are parallel arrays indexed by level, so
 * growing one alone desynchronises every level below it.
 */
int exynos9830_oc_fvmap_plan(const char *name, unsigned int dvfs_type,
			     const unsigned int *rate, const unsigned int *volt,
			     unsigned int num_of_lv,
			     unsigned int *out_rate, unsigned int *out_volt,
			     unsigned int *out_pms, unsigned int capacity);

/*
 * Put the overclocked ceiling back after vclk_get_asv_info() has overwritten
 * max_freq from the ECT ASV block.  Called from vclk_bind().  boot_freq and
 * resume_freq are left alone on purpose.
 */
void exynos9830_oc_vclk_fixup(const char *name, unsigned int *max_freq);

/*
 * G3D is the one domain whose PLL the kernel can program: PLL_G3D is a real
 * cmucal node with a real spec (cal-if/exynos9830/cmucal-node.c:127), unlike
 * the CPU clusters, which have no PLL_CPUCL2 node at all.
 *
 * Non-zero means "@domain_name is G3D, @rate_khz is the overclock level, and
 * the kernel should program PLL_G3D to this many Hz after asking the firmware
 * for exynos9830_oc_g3d_base_khz()".  Zero means take the normal path.
 *
 * @domain_name is passed in rather than looked up so that this interface does
 * not need cal-if's private cmucal headers.
 */
unsigned long exynos9830_oc_g3d_pll_hz(const char *domain_name,
				       unsigned long rate_khz);

/*
 * The OPP the firmware is asked for while the kernel owns the G3D clock.  It is
 * always a rate that exists in the FVMap, because that is what makes the
 * firmware apply the voltage this interface patched in.
 */
unsigned long exynos9830_oc_g3d_base_khz(void);

/* Top frequency this interface will report for G3D in kHz, 0 when off. */
unsigned int exynos9830_oc_g3d_max_freq(void);

#else  /* !CONFIG_EXYNOS9830_OC */

static inline void exynos9830_oc_ect_dvfs_override(struct ect_dvfs_domain *d) { }
static inline int exynos9830_oc_fvmap_plan(const char *name,
					   unsigned int dvfs_type,
					   const unsigned int *rate,
					   const unsigned int *volt,
					   unsigned int num_of_lv,
					   unsigned int *out_rate,
					   unsigned int *out_volt,
					   unsigned int *out_pms,
					   unsigned int capacity)
{ return 0; }
static inline void exynos9830_oc_vclk_fixup(const char *name,
					    unsigned int *max_freq) { }
static inline unsigned long exynos9830_oc_g3d_pll_hz(const char *domain_name,
						     unsigned long rate_khz)
{ return 0; }
static inline unsigned long exynos9830_oc_g3d_base_khz(void) { return 0; }
static inline unsigned int exynos9830_oc_g3d_max_freq(void) { return 0; }

#endif /* CONFIG_EXYNOS9830_OC */

#endif /* __SOC_SAMSUNG_EXYNOS9830_OC_H__ */
