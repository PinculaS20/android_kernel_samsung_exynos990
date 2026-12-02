// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 990 (exynos9830) DVFS table override / overclock.
 *
 * Copyright (c) 2026
 *
 * See Documentation/exynos9830-oc/ for how DVFS works on this SoC, what the
 * previous attempts got wrong, and where every divider in here comes from.
 *
 * The short version: all three CPU clusters and the GPU are ACPM vclks.  The
 * kernel hands a frequency in kHz to firmware on the APM core, which looks it
 * up in the FVMap it holds in APM SRAM and programs the PLL and the PMIC rail
 * itself.  So an overclock is not a code change to a clock driver -- it is an
 * edit to two tables that arrive from the bootloader:
 *
 *   ECT "DVFS" block   -> the OPP list every consumer builds from
 *   FVMap in APM SRAM  -> per-level voltage, and per-level packed PLL dividers
 *
 * This file owns the policy for both and nothing else.  The writes themselves
 * live where the layout is known: ect_parser.c for the ECT, cal-if/fvmap.c for
 * the FVMap.
 */

#define pr_fmt(fmt)	"exynos9830-oc: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/io.h>

#include <soc/samsung/ect_parser.h>
#include <soc/samsung/cal-if.h>
#include <soc/samsung/exynos9830-oc.h>

/* ------------------------------------------------------------------------ */
/* Policy                                                                    */
/* ------------------------------------------------------------------------ */

/*
 * CPUCL2 -- the two Mongoose M5 prime cores, stock top OPP 2730000 kHz.
 *
 * 3360000 kHz is not reachable on this SoC: fout = 26MHz * M / (P<<S), so
 * 3360000 needs 13 | (P<<S), and pll_0717x's fref_min of 4 MHz caps P at 6.
 * 3360500 kHz is reachable and is 0.015% away, at P=4 M=517 S=0 -- the same P
 * and S as stock 2730000 (P=4 M=420 S=0), so only the M field changes.
 *
 * The level is *labelled* 3360000 because every OPP label on this part is
 * already nominal (gpu_max_clock is 800000 against a top table row of 832000),
 * and because a firmware that computes its own dividers from the label lands on
 * 3360500 by the same search.  See 02-pll-and-reachable-rates.md.
 */
/*
 * Daily default: 3341000 kHz, P=4 M=514 S=0, exactly on the 6.5 MHz grid so the
 * label is the real clock.  Recommended by Chanz22 as 3342 MHz; 3342000 itself is
 * unreachable for the same reason 3360000 is (3342/26 = 1671/13).  It sits just
 * under the 3.36 GHz build that scored 1257 single-core on the test device, and
 * well below the ~4.2 GHz point where SMPL_WARN droop made higher OPPs score worse.
 */
#define CPUCL2_OC_FREQ_KHZ_DEFAULT	3016000u
#define CPUCL2_OC_PMS_DEFAULT		E9830_OC_PMS(4, 464, 0)	/* 3016 MHz */

/*
 * The name the top CPUCL2 level is published under, which is NOT its real
 * rate.
 *
 * Reported from the field (XDA, SM-G986B) and consistent with this tree:
 * ACPM validates a CPUCL2 level by its *name* and grants it only up to about
 * 3016000 kHz.  Ask for a level named 3341000 and the firmware declines and
 * silently runs lv1 -- M=327 P=3, 2834 MHz -- while every kernel-side readback
 * still says 3341000, because the kernel has no PLL_CPUCL2 node at all (grep
 * cmucal: PLL_G3D exists, PLL_CPUCL2 does not) and therefore never programs
 * nor reads that PLL.
 *
 * So publish the level under a name the firmware accepts and leave the
 * dividers alone.  ACPM gates on the name; the PMS word is what it programs.
 * The voltage is still extrapolated for the REAL rate, not the name.
 *
 * Set to 0 to publish the real rate and restore the old behaviour.
 */
#define CPUCL2_ACPM_LABEL_KHZ_DEFAULT	0u
#define CPUCL2_STOCK_TOP_KHZ		3016000u

/*
 * G3D -- Mali-G77 MP11, stock top table row 832000 kHz (gpu_max_clock 800000).
 *
 * 1144000 kHz at P=4 M=176 S=0 keeps fref at 6.5 MHz -- the same divider branch
 * every stock G3D level uses -- and is +9% over the 1050000 that was measured
 * good on device, +37.5% over the stock 832000 table top.
 *
 * The previous default was 1050000 at P=13 M=525 S=0, which is exact but off
 * the 6.5 MHz grid and runs fref at 2.0 MHz, the bottom of pll_0718x's range.
 * fvco_max for this PLL is 1200 MHz and S=0 puts the VCO at the output, so
 * 1200000 kHz is a hard ceiling with no divider trick past it.
 */
#define G3D_OC_FREQ_KHZ_DEFAULT		1196000u
#define G3D_OC_PLL_HZ_DEFAULT		1196000000ul
#define G3D_OC_PMS_DEFAULT		E9830_OC_PMS(4, 184, 0)		/* 0x00b80400 */
#define G3D_STOCK_TOP_KHZ		897000u
#define G3D_PLL_FOUT_MAX_KHZ		1200000u

/*
 * Voltage.  Nothing here is hard-coded, because the stock voltages live in the
 * ECT/FVMap and are ASV-binned per chip -- a number baked in at compile time
 * would be wrong on most devices and dangerous on some.
 *
 * Instead the top segment of the chip's own F/V curve is extrapolated:
 *
 *     slope = (V[0] - V[1]) / (f[0] - f[1])        from the live FVMap
 *     V_oc  = V[0] + slope * (f_oc - f[0]) + trim
 *
 * rounded up to E9830_OC_VOLT_STEP_UV and clamped to *_volt_max_uv.  A good bin
 * gets less voltage and a bad bin more, and Samsung's own margin is preserved.
 *
 * *_volt_max_uv is the one number in this file that is a judgement rather than
 * a derivation.  It is deliberately conservative.  Raising it is the knob to
 * reach for if the overclock is unstable; see 03-implementation.md for the
 * tuning procedure, and understand that raising it indefinitely is how silicon
 * gets destroyed.
 */
/* Raised from 1062500 so the +50 mV trim below is not silently eaten by the
 * clamp; the extrapolation and the log still report what was actually applied. */
/*
 * CPUCL0 -- four Cortex-A55.  The ECT tops at 2106000 on this device (measured:
 * policy0 reported cpuinfo_max_freq 2106000 against a device-tree max-freq of
 * 2002000, because arg_cpu_max_c1 overrides the DT).  arg_cpu_max_c1 is already
 * 2316000, so 2275000 fits inside the ceiling this tree already sanctions and
 * acme needs no change.  P=4 M=350 S=0, exact on the 6.5 MHz grid.
 */
#define CPUCL0_OC_FREQ_KHZ_DEFAULT	5278000u
#define CPUCL0_OC_PMS_DEFAULT		E9830_OC_PMS(4, 812, 0)	/* 0x032c0400 */
#define CPUCL0_STOCK_TOP_KHZ		2106000u
#define CPUCL0_VOLT_MAX_UV_DEFAULT	1050000u

/*
 * CPUCL1 -- two Cortex-A76.  Device tree says 2600000 and arg_cpu_max_c2 is
 * already 2730000, so the top lands exactly on the ceiling this tree ships.
 * P=4 M=420 S=0, the same divider set stock CPUCL2 used for 2730000.
 */
#define CPUCL1_OC_FREQ_KHZ_DEFAULT	2730000u
#define CPUCL1_OC_PMS_DEFAULT		E9830_OC_PMS(4, 420, 0)	/* 0x01a40400 */
#define CPUCL1_STOCK_TOP_KHZ		2600000u
#define CPUCL1_VOLT_MAX_UV_DEFAULT	1075000u

#define CPUCL2_VOLT_MAX_UV_DEFAULT	1100000u
/* Raised for 1144000: the stock curve's extrapolation wants more than the old
 * 968750 ceiling at this rate, and a clamp there would be an undervolt. */
#define G3D_VOLT_MAX_UV_DEFAULT		868750u

/* Fallback slope if the live curve cannot be differentiated (one level, or a
 * non-monotonic table).  Expressed in nV per kHz to stay in integers:
 * 250 nV/kHz == 250 uV per MHz. */
#define FALLBACK_SLOPE_NV_PER_KHZ	250u

/* Ceiling on the derived slope, same units.  5000 nV/kHz is 5 mV per MHz, far
 * steeper than any real F/V curve; its purpose is to stop a degenerate pair of
 * adjacent levels (tiny df, large dv) from overflowing the multiply below. */
#define MAX_SLOPE_NV_PER_KHZ		5000u

/* ------------------------------------------------------------------------ */
/* Tunables.  All boot-time (cmdline / module params) except the voltages,     */
/* which are also writable at runtime through sysfs.                          */
/* ------------------------------------------------------------------------ */

/* Off: 2275000 was unstable on the test device.  The tables below stay so a
 * gentler step (2210000, P=4 M=340) can be tried with cpucl0_oc=1. */
static bool cpucl0_oc = false;
static unsigned int cpucl0_freq_khz = CPUCL0_OC_FREQ_KHZ_DEFAULT;
static unsigned int cpucl0_pms = CPUCL0_OC_PMS_DEFAULT;
static unsigned int cpucl0_levels = 1;
static unsigned int cpucl0_step_khz;
/* Smaller margin than CPUCL2's: this cluster is newly overclocked and unproven,
 * so the trim is there to absorb curve error, not to buy frequency. */
static int cpucl0_volt_trim_uv = 25000;
static unsigned int cpucl0_volt_max_uv = CPUCL0_VOLT_MAX_UV_DEFAULT;

/* Off: 2730000 was unstable on the test device.  2665000 (P=4 M=410) is the
 * next step down if this is revisited. */
static bool cpucl1_oc = false;
static unsigned int cpucl1_freq_khz = CPUCL1_OC_FREQ_KHZ_DEFAULT;
static unsigned int cpucl1_pms = CPUCL1_OC_PMS_DEFAULT;
static unsigned int cpucl1_levels = 1;
static unsigned int cpucl1_step_khz;
static int cpucl1_volt_trim_uv = 25000;
static unsigned int cpucl1_volt_max_uv = CPUCL1_VOLT_MAX_UV_DEFAULT;

static bool cpucl2_oc = true;
static unsigned int cpucl2_freq_khz = CPUCL2_OC_FREQ_KHZ_DEFAULT;
static unsigned int cpucl2_pms = CPUCL2_OC_PMS_DEFAULT;
static unsigned int cpucl2_acpm_label_khz = CPUCL2_ACPM_LABEL_KHZ_DEFAULT;
static unsigned int cpucl2_levels = 1;
static unsigned int cpucl2_step_khz;
/* +50 mV over the extrapolated curve, per Chanz22's recommendation for 3342 MHz:
 * stability margin rather than more clock. */
static int cpucl2_volt_trim_uv = 50000;
static unsigned int cpucl2_volt_max_uv = CPUCL2_VOLT_MAX_UV_DEFAULT;

static bool g3d_oc = true;	/* ACPM-native: renamed ECT lv0/lv1 */
static unsigned int g3d_freq_khz = G3D_OC_FREQ_KHZ_DEFAULT;
static unsigned long g3d_pll_hz = G3D_OC_PLL_HZ_DEFAULT;
static unsigned int g3d_pms = G3D_OC_PMS_DEFAULT;
static unsigned int g3d_levels = 2;
static unsigned int g3d_step_khz = 312000;	/* 1196000 -> 884000 */
/* Same +25 mV margin as the newly overclocked CPU clusters carry. */
static int g3d_volt_trim_uv = 25000;
static unsigned int g3d_volt_max_uv = G3D_VOLT_MAX_UV_DEFAULT;

/*
 * How the G3D overclock is delivered.
 *
 *  0 = fvmap: replace the top FVMap level's rate, voltage and dividers and let
 *      the firmware program it like any other OPP.  Cleanest, but it depends on
 *      the firmware reading pll_header.pms[], which is a hypothesis -- nothing
 *      in the kernel touches that array.  See 04-open-questions.md.
 *
 *  1 = pll: leave the FVMap rate alone, raise only its voltage, and let the
 *      kernel program PLL_G3D itself via vclk_set_rate().  Depends on nothing
 *      unverified, because PLL_G3D is a real cmucal node with a real spec.
 *      This is the default for that reason.
 */
static unsigned int g3d_mode = 0;	/* 0 = ACPM programs PLL_G3D */

module_param(cpucl0_oc, bool, 0444);
MODULE_PARM_DESC(cpucl0_oc, "enable the CPUCL0 (Cortex-A55) overclock");
module_param(cpucl0_freq_khz, uint, 0444);
module_param(cpucl0_pms, uint, 0444);
module_param(cpucl0_levels, uint, 0444);
module_param(cpucl0_step_khz, uint, 0444);
module_param(cpucl0_volt_max_uv, uint, 0644);

module_param(cpucl1_oc, bool, 0444);
MODULE_PARM_DESC(cpucl1_oc, "enable the CPUCL1 (Cortex-A76) overclock");
module_param(cpucl1_freq_khz, uint, 0444);
module_param(cpucl1_pms, uint, 0444);
module_param(cpucl1_levels, uint, 0444);
module_param(cpucl1_step_khz, uint, 0444);
module_param(cpucl1_volt_max_uv, uint, 0644);

module_param(cpucl2_oc, bool, 0444);
MODULE_PARM_DESC(cpucl2_oc, "enable the CPUCL2 (M5 prime) overclock");
module_param(cpucl2_freq_khz, uint, 0444);
MODULE_PARM_DESC(cpucl2_freq_khz, "CPUCL2 top OPP label in kHz");
module_param(cpucl2_pms, uint, 0444);
MODULE_PARM_DESC(cpucl2_pms, "CPUCL2 packed PLL dividers (M<<16)|(P<<8)|S");
module_param(cpucl2_volt_max_uv, uint, 0644);
MODULE_PARM_DESC(cpucl2_volt_max_uv, "ceiling for the extrapolated CPUCL2 voltage, uV");
module_param(cpucl2_acpm_label_khz, uint, 0444);
MODULE_PARM_DESC(cpucl2_acpm_label_khz, "name the top CPUCL2 level is published under; 0 publishes its real rate");
module_param(cpucl2_levels, uint, 0444);
MODULE_PARM_DESC(cpucl2_levels, "how many top CPUCL2 levels to replace (1 = just the top)");
module_param(cpucl2_step_khz, uint, 0444);
MODULE_PARM_DESC(cpucl2_step_khz, "spacing of the replacement ladder in kHz; a multiple of 6500 stays on the P=4 divider branch");

module_param(g3d_oc, bool, 0444);
MODULE_PARM_DESC(g3d_oc, "enable the G3D (Mali-G77) overclock");
module_param(g3d_freq_khz, uint, 0444);
MODULE_PARM_DESC(g3d_freq_khz, "G3D top OPP in kHz");
module_param(g3d_pll_hz, ulong, 0444);
MODULE_PARM_DESC(g3d_pll_hz, "G3D PLL target in Hz for g3d_mode=1");
module_param(g3d_pms, uint, 0444);
MODULE_PARM_DESC(g3d_pms, "G3D packed PLL dividers (M<<16)|(P<<8)|S");
module_param(g3d_volt_max_uv, uint, 0644);
MODULE_PARM_DESC(g3d_volt_max_uv, "ceiling for the extrapolated G3D voltage, uV");
module_param(g3d_mode, uint, 0444);
MODULE_PARM_DESC(g3d_mode, "0 = override FVMap dividers, 1 = kernel programs PLL_G3D");

/* ------------------------------------------------------------------------ */
/* Domain descriptors                                                        */
/* ------------------------------------------------------------------------ */

enum e9830_oc_dom {
	E9830_OC_CPUCL0 = 0,
	E9830_OC_CPUCL1,
	E9830_OC_CPUCL2,
	E9830_OC_G3D,
	E9830_OC_NR,
};

struct e9830_oc_dom_state {
	const char *name;		/* ECT DVFS domain / ACPM vclk name */
	bool *enabled;
	unsigned int *freq_khz;
	unsigned int *levels;
	unsigned int *step_khz;
	unsigned int *pms;
	int *trim_uv;
	unsigned int *volt_max_uv;
	unsigned int stock_top_khz;

	/* filled in as the boot-time overrides run, for sysfs and for the
	 * runtime voltage path */
	unsigned int fvmap_dvfs_type;
	unsigned int applied_rate_khz;	/* what the FVMap level now says */
	unsigned int applied_volt_uv;
	unsigned int stock_volt_uv;
	bool ect_applied;
	bool fvmap_applied;
};

static struct e9830_oc_dom_state oc_dom[E9830_OC_NR] = {
	[E9830_OC_CPUCL0] = {
		.name		= "CPUCL0",
		.enabled	= &cpucl0_oc,
		.freq_khz	= &cpucl0_freq_khz,
		.levels		= &cpucl0_levels,
		.step_khz	= &cpucl0_step_khz,
		.pms		= &cpucl0_pms,
		.trim_uv	= &cpucl0_volt_trim_uv,
		.volt_max_uv	= &cpucl0_volt_max_uv,
		.stock_top_khz	= CPUCL0_STOCK_TOP_KHZ,
	},
	[E9830_OC_CPUCL1] = {
		.name		= "CPUCL1",
		.enabled	= &cpucl1_oc,
		.freq_khz	= &cpucl1_freq_khz,
		.levels		= &cpucl1_levels,
		.step_khz	= &cpucl1_step_khz,
		.pms		= &cpucl1_pms,
		.trim_uv	= &cpucl1_volt_trim_uv,
		.volt_max_uv	= &cpucl1_volt_max_uv,
		.stock_top_khz	= CPUCL1_STOCK_TOP_KHZ,
	},
	[E9830_OC_CPUCL2] = {
		.name		= "CPUCL2",
		.enabled	= &cpucl2_oc,
		.freq_khz	= &cpucl2_freq_khz,
		.levels		= &cpucl2_levels,
		.step_khz	= &cpucl2_step_khz,
		.pms		= &cpucl2_pms,
		.trim_uv	= &cpucl2_volt_trim_uv,
		.volt_max_uv	= &cpucl2_volt_max_uv,
		.stock_top_khz	= CPUCL2_STOCK_TOP_KHZ,
	},
	[E9830_OC_G3D] = {
		.name		= "G3D",
		.enabled	= &g3d_oc,
		.freq_khz	= &g3d_freq_khz,
		.levels		= &g3d_levels,
		.step_khz	= &g3d_step_khz,
		.pms		= &g3d_pms,
		.trim_uv	= &g3d_volt_trim_uv,
		.volt_max_uv	= &g3d_volt_max_uv,
		.stock_top_khz	= G3D_STOCK_TOP_KHZ,
	},
};

static struct e9830_oc_dom_state *dom_by_name(const char *name)
{
	int i;

	if (!name)
		return NULL;

	for (i = 0; i < E9830_OC_NR; i++)
		if (!strcmp(oc_dom[i].name, name))
			return &oc_dom[i];

	return NULL;
}

/* ------------------------------------------------------------------------ */
/* Sanity checks on the configured dividers                                  */
/* ------------------------------------------------------------------------ */

static unsigned long pms_to_hz(unsigned int pms)
{
	unsigned int p = E9830_OC_PMS_P(pms);
	unsigned int m = E9830_OC_PMS_M(pms);
	unsigned int s = E9830_OC_PMS_S(pms);

	if (!p || !m)
		return 0;

	return (E9830_OC_FIN_HZ / p) * m >> s;
}

/*
 * Refuse a divider set that does not produce something close to the label.
 * "Close" is 1%: the label is allowed to be nominal (see the CPUCL2 comment
 * above) but it is not allowed to be fiction.
 */
static bool pms_matches_label(const char *who, unsigned int pms,
			      unsigned int label_khz)
{
	unsigned long hz = pms_to_hz(pms);
	unsigned long want = (unsigned long)label_khz * 1000ul;
	unsigned long delta;

	if (!hz) {
		pr_warn("%s: pms %#x has a zero P or M, ignoring\n", who, pms);
		return false;
	}

	delta = hz > want ? hz - want : want - hz;
	if (delta > want / 100) {
		pr_warn("%s: pms %#x is P=%u M=%u S=%u = %lu Hz, which is not %u kHz; ignoring\n",
			who, pms, E9830_OC_PMS_P(pms), E9830_OC_PMS_M(pms),
			E9830_OC_PMS_S(pms), hz, label_khz);
		return false;
	}

	return true;
}

/* ------------------------------------------------------------------------ */
/* The replacement ladder                                                    */
/* ------------------------------------------------------------------------ */

/*
 * P=4, S=0 is the divider branch every stock CPUCL2 and G3D level uses, and on
 * it fout = (FIN/4) * M, so every exact multiple of 6500 kHz is reachable with
 * the label equal to the real rate.  That is what makes a ladder cheap: the
 * dividers for each rung can be solved here instead of being supplied.
 */
#define E9830_OC_P4_STEP_KHZ	((unsigned int)(E9830_OC_FIN_HZ / 4 / 1000))

/* Rung @i of the ladder, 0 being the top.  0 means "no such rung". */
static unsigned int ladder_freq(const struct e9830_oc_dom_state *d,
				unsigned int i)
{
	unsigned int step = d->step_khz ? *d->step_khz : 0;

	if (i == 0)
		return *d->freq_khz;

	if (!step || i * step >= *d->freq_khz)
		return 0;

	return *d->freq_khz - i * step;
}

static unsigned int ladder_levels(const struct e9830_oc_dom_state *d)
{
	unsigned int n = d->levels ? *d->levels : 1;

	if (!n)
		n = 1;
	if (n > E9830_OC_MAX_LEVELS)
		n = E9830_OC_MAX_LEVELS;

	return n;
}

/*
 * Dividers for a rung.  The top rung may carry an explicitly configured word,
 * because the shipped default (3360000) is not on the 6500 kHz grid -- it is
 * labelled 3360000 and really runs 3360500.  Every other rung is solved, and a
 * rung that is not on the grid gets no dividers at all rather than wrong ones.
 */
static unsigned int ladder_pms(const struct e9830_oc_dom_state *d,
			       unsigned int i, unsigned int freq_khz)
{
	if (i == 0 && *d->pms)
		return *d->pms;

	if (!freq_khz || freq_khz % E9830_OC_P4_STEP_KHZ) {
		pr_warn("%s: %u kHz is not a multiple of %u kHz, so it has no exact P=4 S=0 solution; no dividers will be written for it\n",
			d->name, freq_khz, E9830_OC_P4_STEP_KHZ);
		return 0;
	}

	return E9830_OC_PMS(4, freq_khz / E9830_OC_P4_STEP_KHZ, 0);
}

/*
 * The name rung @i is published under.  Only the top CPUCL2 rung is ever
 * renamed; every other rung is published at its real rate.  See
 * CPUCL2_ACPM_LABEL_KHZ_DEFAULT for why the top one is not.
 */
static unsigned int acpm_label(const struct e9830_oc_dom_state *d,
			       unsigned int i, unsigned int freq_khz)
{
	if (i == 0 && d == &oc_dom[E9830_OC_CPUCL2] && cpucl2_acpm_label_khz)
		return cpucl2_acpm_label_khz;

	return freq_khz;
}

/* ------------------------------------------------------------------------ */
/* Voltage extrapolation                                                     */
/* ------------------------------------------------------------------------ */

static unsigned int round_up_step(unsigned int uv)
{
	unsigned int rest = uv % E9830_OC_VOLT_STEP_UV;

	return rest ? uv + (E9830_OC_VOLT_STEP_UV - rest) : uv;
}

/* For a ceiling: rounding a cap *up* would push it past itself. */
static unsigned int round_down_step(unsigned int uv)
{
	return uv - (uv % E9830_OC_VOLT_STEP_UV);
}

/*
 * Extrapolate a voltage for @target_khz from the top of a stock curve.
 *
 * @rate / @volt are the live FVMap table, ordered high frequency first, which
 * is the order fvmap_copy_from_sram() and patch_fvmap() both assume.
 */
static unsigned int extrapolate_volt(const struct e9830_oc_dom_state *d,
				     const unsigned int *rate,
				     const unsigned int *volt,
				     unsigned int num_of_lv,
				     unsigned int target_khz)
{
	unsigned int slope_nv = FALLBACK_SLOPE_NV_PER_KHZ;
	unsigned int uv, cap;

	if (!num_of_lv || !rate[0] || !volt[0])
		return 0;

	/* target at or below the stock top: nothing to extrapolate */
	if (target_khz <= rate[0])
		return volt[0];

	if (num_of_lv >= 2 && rate[0] > rate[1] && volt[0] > volt[1]) {
		unsigned int dv = volt[0] - volt[1];
		unsigned int df = rate[0] - rate[1];

		/* nV per kHz == uV per MHz */
		slope_nv = (dv * 1000u) / df;
		if (!slope_nv)
			slope_nv = FALLBACK_SLOPE_NV_PER_KHZ;
		else if (slope_nv > MAX_SLOPE_NV_PER_KHZ) {
			pr_warn("%s: derived slope %u uV/MHz from %u->%u kHz is implausible; using %u\n",
				d->name, slope_nv, rate[1], rate[0],
				MAX_SLOPE_NV_PER_KHZ);
			slope_nv = MAX_SLOPE_NV_PER_KHZ;
		}
	}

	/* 64-bit: a large cmdline target times the slope cap would overflow 32. */
	uv = volt[0] + (unsigned int)(div_u64((u64)(target_khz - rate[0]) *
					      slope_nv, 1000u));

	if (*d->trim_uv > 0)
		uv += *d->trim_uv;
	else if (*d->trim_uv < 0 && uv > (unsigned int)(-*d->trim_uv))
		uv -= (unsigned int)(-*d->trim_uv);

	uv = round_up_step(uv);

	cap = *d->volt_max_uv;
	if (cap && uv > cap) {
		pr_warn("%s: extrapolated %u uV for %u kHz exceeds the %u uV ceiling; clamping. This is an undervolt relative to the curve and may be unstable.\n",
			d->name, uv, target_khz, cap);
		uv = round_down_step(cap);
	}

	/*
	 * Never hand the firmware less than the level it replaces already had.
	 * This deliberately wins over the ceiling: a ceiling below the stock
	 * voltage is a misconfiguration, not an instruction to undervolt.
	 */
	if (uv < volt[0]) {
		if (cap && volt[0] > cap)
			pr_warn("%s: the %u uV ceiling is below the stock %u uV for this level; using the stock voltage and ignoring the ceiling\n",
				d->name, cap, volt[0]);
		uv = volt[0];
	}

	pr_info("%s: %u kHz -> %u uV (stock top %u kHz at %u uV, slope %u uV/MHz, trim %d uV)\n",
		d->name, target_khz, uv, rate[0], volt[0], slope_nv,
		*d->trim_uv);

	return uv;
}

/* ------------------------------------------------------------------------ */
/* ECT DVFS override                                                         */
/* ------------------------------------------------------------------------ */

/*
 * Called from ect_parse_dvfs_header() once per domain, straight after the
 * domain has been parsed and before any consumer sees it.  The ECT is mapped
 * PAGE_KERNEL, so this edit lands in the shared image and is picked up by
 * cal-if's vclk LUTs, the EMS energy table and exynos-devfreq alike.
 *
 * Only list_level[0].level and max_frequency move.  num_of_level is untouched,
 * so nothing downstream has to resize.
 */
void exynos9830_oc_ect_dvfs_override(struct ect_dvfs_domain *domain)
{
	struct e9830_oc_dom_state *d;
	unsigned int target, old, n, i;

	if (!domain || !domain->domain_name || !domain->list_level)
		return;

	/*
	 * Log every DVFS domain the ECT offers, whether or not this interface
	 * owns it.  Without this a non-match is indistinguishable from a
	 * refusal, and the two have completely different fixes.  Boot-time
	 * only -- sixteen lines once.
	 */
	pr_info("ECT DVFS domain \"%s\": %d levels, top %u kHz (en %d), second %u kHz, max_frequency %u\n",
		domain->domain_name, domain->num_of_level,
		domain->num_of_level >= 1 ? domain->list_level[0].level : 0,
		domain->num_of_level >= 1 ? domain->list_level[0].level_en : -1,
		domain->num_of_level >= 2 ? domain->list_level[1].level : 0,
		domain->max_frequency);

	d = dom_by_name(domain->domain_name);
	if (!d) {
		pr_info("  \"%s\" is not a domain this interface owns; leaving it alone\n",
			domain->domain_name);
		return;
	}

	if (!*d->enabled) {
		pr_info("  %s: overclock disabled by parameter; leaving it alone\n",
			d->name);
		return;
	}

	target = *d->freq_khz;
	if (!target) {
		pr_warn("  %s: target frequency is 0; leaving it alone\n", d->name);
		return;
	}

	n = ladder_levels(d);

	if (domain->num_of_level < 1) {
		pr_warn("%s: ECT domain has no levels, skipping\n", d->name);
		return;
	}

	/*
	 * Never replace so many levels that nothing is left underneath: the
	 * cluster still has to be able to run slowly.  Keep at least half the
	 * table.
	 */
	if (n > (unsigned int)domain->num_of_level / 2) {
		pr_warn("%s: %u replacement levels is more than half of this domain's %d; clamping to 1\n",
			d->name, n, domain->num_of_level);
		n = 1;
	}

	old = domain->list_level[0].level;

	if (old != d->stock_top_khz)
		pr_warn("%s: ECT top level is %u kHz, expected the stock %u kHz. Overriding anyway, but check the target against 02-pll-and-reachable-rates.md.\n",
			d->name, old, d->stock_top_khz);

	if (target < old) {
		pr_warn("%s: target %u kHz is below the stock top %u kHz; refusing to downclock here\n",
			d->name, target, old);
		return;
	}

	if (d == &oc_dom[E9830_OC_G3D] && target > G3D_PLL_FOUT_MAX_KHZ) {
		pr_warn("G3D: %u kHz is above PLL_G3D's %u kHz fvco/fout ceiling; refusing\n",
			target, G3D_PLL_FOUT_MAX_KHZ);
		return;
	}

	/*
	 * Validate the whole ladder before touching anything: every rung must
	 * exist, descend strictly, and the lowest must still sit above the
	 * first level that is being kept.  A half-applied ladder would leave a
	 * non-monotonic table, which cpufreq and the DVFS manager both assume
	 * cannot happen.
	 */
	for (i = 0; i < n; i++) {
		unsigned int f = ladder_freq(d, i);

		if (!f) {
			pr_warn("%s: ladder rung %u is empty (step %u kHz); refusing\n",
				d->name, i, d->step_khz ? *d->step_khz : 0);
			return;
		}

		if (i && f >= ladder_freq(d, i - 1)) {
			pr_warn("%s: ladder is not descending at rung %u (%u >= %u); refusing\n",
				d->name, i, f, ladder_freq(d, i - 1));
			return;
		}

		if (!pms_matches_label(d->name, ladder_pms(d, i, f) ?
						ladder_pms(d, i, f) : *d->pms, f))
			return;
	}

	if ((unsigned int)domain->num_of_level > n &&
	    domain->list_level[n].level >= ladder_freq(d, n - 1)) {
		pr_warn("%s: lowest ladder rung %u kHz is not above the first kept level %u kHz; refusing\n",
			d->name, ladder_freq(d, n - 1), domain->list_level[n].level);
		return;
	}

	for (i = 0; i < n; i++) {
		unsigned int f = ladder_freq(d, i);

		pr_info("%s: ECT level %u: %u -> %u kHz\n",
			d->name, i, domain->list_level[i].level, f);

		domain->list_level[i].level = f;
		domain->list_level[i].level_en = 1;
	}

	if (domain->max_frequency < target)
		domain->max_frequency = target;

	d->ect_applied = true;

	pr_info("%s: ECT top level %u -> %u kHz, %u level(s) replaced (max_frequency %u), %d levels kept\n",
		d->name, old, target, n, domain->max_frequency,
		domain->num_of_level);
}

/*
 * vclk_get_asv_info() runs after vclk_get_dfs_info() and overwrites max_freq
 * and min_freq from the ECT ASV block's level_list, which would put the stock
 * ceiling back even though the DVFS level list now carries the overclock.
 * cal_dfs_get_max_freq() feeds that number straight to consumers --
 * gpexbe_clock_init() uses it as the GPU's max_clock_limit -- so it has to be
 * corrected.
 *
 * Only max_freq is touched.  boot_freq and resume_freq are deliberately left at
 * whatever the ECT says, so neither a cold boot nor a resume from suspend lands
 * directly on an overclocked OPP.
 */
void exynos9830_oc_vclk_fixup(const char *name, unsigned int *max_freq)
{
	struct e9830_oc_dom_state *d;

	if (!name || !max_freq)
		return;

	d = dom_by_name(name);
	if (!d || !*d->enabled || !*d->freq_khz)
		return;

	if (!d->ect_applied)
		return;

	if (*max_freq >= *d->freq_khz)
		return;

	pr_info("%s: vclk max_freq %u -> %u kHz (ASV block had put the stock ceiling back)\n",
		d->name, *max_freq, *d->freq_khz);

	*max_freq = *d->freq_khz;
}

/* ------------------------------------------------------------------------ */
/* FVMap override                                                            */
/* ------------------------------------------------------------------------ */

/*
 * Produce the replacement for FVMap domain @idx's top level.
 *
 * @idx is the ACPM vclk index, so the domain is ACPM_VCLK_TYPE | idx and its
 * name comes from cmucal.  @rate / @volt are the live stock table, highest
 * frequency first.
 *
 * Returns 1 if the caller should write *out_rate / *out_volt / *out_pms into
 * level 0, 0 if there is nothing to do.  Only ever level 0: this interface
 * replaces in place and never grows the table, because rate_volt[], the
 * per-member dvfs_table rows and pll_header.pms[] are parallel arrays indexed
 * by level and growing one alone desynchronises the rest.
 */
int exynos9830_oc_fvmap_plan(const char *name, unsigned int dvfs_type,
			     const unsigned int *rate, const unsigned int *volt,
			     unsigned int num_of_lv,
			     unsigned int *out_rate, unsigned int *out_volt,
			     unsigned int *out_pms, unsigned int capacity)
{
	struct e9830_oc_dom_state *d;
	unsigned int n, i;

	d = dom_by_name(name);
	if (!d || !*d->enabled || !num_of_lv)
		return 0;

	if (!*d->freq_khz)
		return 0;

	d->fvmap_dvfs_type = dvfs_type;
	d->stock_volt_uv = volt[0];

	/*
	 * Only plan what the ECT override actually installed.  If that refused,
	 * the kernel-visible table still describes the stock levels and
	 * rewriting the FVMap underneath it would pair a stock label with an
	 * overclocked rail.
	 */
	if (!d->ect_applied)
		return 0;

	n = ladder_levels(d);
	if (n > capacity)
		n = capacity;
	if (n > num_of_lv)
		n = num_of_lv;

	for (i = 0; i < n; i++) {
		unsigned int f = ladder_freq(d, i);
		unsigned int uv;

		if (!f)
			return i;

		uv = extrapolate_volt(d, rate, volt, num_of_lv, f);
		if (!uv)
			return i;

		out_volt[i] = uv;

		if (d == &oc_dom[E9830_OC_G3D] && g3d_mode == 1) {
			/*
			 * Kernel-programs-the-PLL mode.  The firmware keeps its
			 * own idea of the rate -- it is still asked for the OPP
			 * this level holds, which is what applies the voltage --
			 * and the kernel moves PLL_G3D afterwards.  So rate and
			 * dividers must stay exactly as the firmware shipped
			 * them.
			 */
			out_rate[i] = rate[i];
			out_pms[i] = 0;
			pr_info("G3D: FVMap level %u kept at %u kHz, voltage %u -> %u uV (kernel will program PLL_G3D to %lu Hz)\n",
				i, rate[i], volt[i], uv, g3d_pll_hz);
		} else {
			out_rate[i] = acpm_label(d, i, f);
			out_pms[i] = ladder_pms(d, i, f);
			pr_info("%s: FVMap level %u: %u kHz/%u uV -> %u kHz/%u uV, pms %#x (P=%u M=%u S=%u)\n",
				d->name, i, rate[i], volt[i], f, uv, out_pms[i],
				E9830_OC_PMS_P(out_pms[i]),
				E9830_OC_PMS_M(out_pms[i]),
				E9830_OC_PMS_S(out_pms[i]));
		}
	}

	d->applied_rate_khz = out_rate[0];
	d->applied_volt_uv = out_volt[0];
	d->fvmap_applied = true;

	return n;
}

/* ------------------------------------------------------------------------ */
/* G3D: the one PLL the kernel can program                                   */
/* ------------------------------------------------------------------------ */

/*
 * Non-zero means "@domain_name is G3D, @rate_khz is the overclock level, and
 * the kernel should program PLL_G3D to this many Hz".  Zero means @rate_khz is
 * an ordinary OPP and the caller should take its normal path.
 *
 * The name is passed in rather than resolved here so that this file needs none
 * of cal-if's private cmucal headers.
 */
unsigned int exynos9830_oc_cpucl2_acpm_rate(unsigned long rate_khz)
{
	if (!cpucl2_oc || !cpucl2_acpm_label_khz)
		return 0;

	if (rate_khz != (unsigned long)cpucl2_freq_khz)
		return 0;

	return cpucl2_acpm_label_khz;
}

unsigned long exynos9830_oc_g3d_pll_hz(const char *domain_name,
				       unsigned long rate_khz)
{
	if (!g3d_oc || g3d_mode != 1)
		return 0;

	if (!domain_name || strcmp(domain_name, "G3D"))
		return 0;

	if (rate_khz != g3d_freq_khz)
		return 0;

	return g3d_pll_hz;
}

/*
 * The OPP the firmware is asked for while the kernel owns the clock.  It has to
 * be a level that exists in the FVMap, because that is what makes the firmware
 * apply the voltage this interface patched into it -- which is exactly what the
 * previous GPU patch got wrong by asking for 897000, a rate with no table entry.
 */
unsigned long exynos9830_oc_g3d_base_khz(void)
{
	unsigned int base = oc_dom[E9830_OC_G3D].applied_rate_khz;

	return base ? base : G3D_STOCK_TOP_KHZ;
}

unsigned int exynos9830_oc_g3d_max_freq(void)
{
	return g3d_oc ? g3d_freq_khz : 0;
}

/* ------------------------------------------------------------------------ */
/* sysfs: /sys/kernel/exynos9830_oc/<domain>/                                */
/* ------------------------------------------------------------------------ */

struct oc_attr {
	struct kobj_attribute attr;
	struct e9830_oc_dom_state *dom;
	int which;
};

enum {
	OC_ENABLED, OC_FREQ, OC_PMS, OC_PMS_DECODED, OC_VOLT, OC_VOLT_TRIM,
	OC_VOLT_MAX, OC_STOCK_VOLT, OC_APPLIED, OC_PLL_READBACK,
};

/*
 * What the PLL is ACTUALLY doing, as opposed to what the tables say.
 *
 * The kernel has no cmucal node for PLL_CPUCL2 -- ACPM owns that PLL outright
 * -- so nothing in this driver, in cpufreq, or in scaling_cur_freq can tell
 * you whether the firmware honoured the dividers we published or quietly ran
 * a different level.  This dumps the raw PLL control block so the question can
 * be answered by reading silicon instead of by trusting a label.
 *
 * CMU_CPUCL2 is already mapped and used by cal-if (see cmucal-sfr.c,
 * SFR_BLOCK(CMU_CPUCL2, 0x1d120000, 0x8000)), so this region is safe to read.
 * The exact offset of PLL_CON3_PLL_CPUCL2 is not in this tree, hence the dump:
 * the word that decodes to a sane P/M/S is the one.
 */
#define E9830_CMU_CPUCL2_BASE	0x1d120000u
#define E9830_CMU_PLL_CON_OFF	0x100u
#define E9830_CMU_PLL_CON_LEN	0x40u

static ssize_t cpucl2_pll_readback(char *buf)
{
	void __iomem *base;
	ssize_t n = 0;
	unsigned int i;

	base = ioremap(E9830_CMU_CPUCL2_BASE + E9830_CMU_PLL_CON_OFF,
		       E9830_CMU_PLL_CON_LEN);
	if (!base)
		return sprintf(buf, "ioremap of CMU_CPUCL2 failed\n");

	for (i = 0; i < E9830_CMU_PLL_CON_LEN; i += 4) {
		unsigned int v = readl(base + i);
		unsigned int pp = E9830_OC_PMS_P(v);
		unsigned int mm = E9830_OC_PMS_M(v);
		unsigned int ss = E9830_OC_PMS_S(v);

		n += sprintf(buf + n, "+0x%03x = 0x%08x",
			     E9830_CMU_PLL_CON_OFF + i, v);

		if (pp && mm)
			n += sprintf(buf + n, "   P=%u M=%u S=%u -> %lu kHz",
				     pp, mm, ss,
				     ((E9830_OC_FIN_HZ / pp) * mm >> ss) / 1000);

		n += sprintf(buf + n, "\n");
	}

	iounmap(base);
	return n;
}

#define to_oc_attr(x)	container_of(x, struct oc_attr, attr)

static ssize_t oc_show(struct kobject *kobj, struct kobj_attribute *attr,
		       char *buf)
{
	struct oc_attr *oa = to_oc_attr(attr);
	struct e9830_oc_dom_state *d = oa->dom;

	switch (oa->which) {
	case OC_ENABLED:
		return sprintf(buf, "%d\n", *d->enabled ? 1 : 0);
	case OC_FREQ:
		return sprintf(buf, "%u\n", *d->freq_khz);
	case OC_PLL_READBACK:
		if (d != &oc_dom[E9830_OC_CPUCL2])
			return sprintf(buf, "only CPUCL2 is dumped here\n");
		return cpucl2_pll_readback(buf);
	case OC_PMS:
		return sprintf(buf, "0x%08x\n", *d->pms);
	case OC_PMS_DECODED:
		return sprintf(buf, "P=%u M=%u S=%u fout=%lu Hz\n",
			       E9830_OC_PMS_P(*d->pms), E9830_OC_PMS_M(*d->pms),
			       E9830_OC_PMS_S(*d->pms), pms_to_hz(*d->pms));
	case OC_VOLT:
		return sprintf(buf, "%u\n", d->applied_volt_uv);
	case OC_VOLT_TRIM:
		return sprintf(buf, "%d\n", *d->trim_uv);
	case OC_VOLT_MAX:
		return sprintf(buf, "%u\n", *d->volt_max_uv);
	case OC_STOCK_VOLT:
		return sprintf(buf, "%u\n", d->stock_volt_uv);
	case OC_APPLIED:
		return sprintf(buf, "ect=%d fvmap=%d rate=%u dvfs_type=%u\n",
			       d->ect_applied, d->fvmap_applied,
			       d->applied_rate_khz, d->fvmap_dvfs_type);
	}

	return -EINVAL;
}

/*
 * Writable: the voltage knobs only.  Frequency and dividers are consumed at
 * boot, before sysfs exists, so changing them at runtime would report a lie --
 * set them on the kernel command line instead
 * (exynos9830_oc.cpucl2_freq_khz=..., exynos9830_oc.cpucl2_pms=0x...).
 *
 * A voltage write goes through fvmap_patch(), whose modify path -- the one that
 * mirrors into the SRAM the firmware reads -- is the only sound path in it.
 * It takes effect on the next frequency request for the domain.
 */
static ssize_t oc_store(struct kobject *kobj, struct kobj_attribute *attr,
			const char *buf, size_t count)
{
	struct oc_attr *oa = to_oc_attr(attr);
	struct e9830_oc_dom_state *d = oa->dom;
	unsigned int uv;
	int trim, ret;

	switch (oa->which) {
	case OC_VOLT:
		if (kstrtouint(buf, 0, &uv))
			return -EINVAL;
		if (!d->fvmap_applied || !d->applied_rate_khz)
			return -ENODEV;
		if (uv < E9830_OC_VOLT_STEP_UV)
			return -EINVAL;
		if (*d->volt_max_uv && uv > *d->volt_max_uv) {
			pr_warn("%s: refusing %u uV, above the %u uV ceiling\n",
				d->name, uv, *d->volt_max_uv);
			return -ERANGE;
		}
		uv = round_up_step(uv);
		ret = fvmap_patch(d->fvmap_dvfs_type, d->applied_rate_khz, uv);
		if (ret)
			return ret;
		d->applied_volt_uv = uv;
		pr_info("%s: %u kHz voltage set to %u uV\n",
			d->name, d->applied_rate_khz, uv);
		return count;

	case OC_VOLT_TRIM:
		if (kstrtoint(buf, 0, &trim))
			return -EINVAL;
		*d->trim_uv = trim;
		return count;

	case OC_VOLT_MAX:
		if (kstrtouint(buf, 0, &uv))
			return -EINVAL;
		*d->volt_max_uv = uv;
		return count;
	}

	return -EPERM;
}

#define OC_RO(_dom, _name, _which)					\
	{ .attr = __ATTR(_name, 0444, oc_show, NULL),			\
	  .dom = _dom, .which = _which }
#define OC_RW(_dom, _name, _which)					\
	{ .attr = __ATTR(_name, 0644, oc_show, oc_store),		\
	  .dom = _dom, .which = _which }

static struct kobject *oc_root;

static int __init oc_add_domain(struct e9830_oc_dom_state *d)
{
	static const struct {
		const char *name;
		int which;
		bool rw;
	} defs[] = {
		{ "enabled",	OC_ENABLED,	false },
		{ "freq_khz",	OC_FREQ,	false },
		{ "pms",	OC_PMS,		false },
		{ "pms_decoded",OC_PMS_DECODED,	false },
		{ "pll_readback",OC_PLL_READBACK,false },
		{ "volt_uv",	OC_VOLT,	true  },
		{ "volt_trim_uv",OC_VOLT_TRIM,	true  },
		{ "volt_max_uv",OC_VOLT_MAX,	true  },
		{ "stock_volt_uv",OC_STOCK_VOLT,false },
		{ "applied",	OC_APPLIED,	false },
	};
	struct kobject *kobj;
	struct oc_attr *attrs;
	int i, ret;

	kobj = kobject_create_and_add(d->name, oc_root);
	if (!kobj)
		return -ENOMEM;

	attrs = kcalloc(ARRAY_SIZE(defs), sizeof(*attrs), GFP_KERNEL);
	if (!attrs) {
		kobject_put(kobj);
		return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(defs); i++) {
		attrs[i].dom = d;
		attrs[i].which = defs[i].which;
		attrs[i].attr.attr.name = defs[i].name;
		attrs[i].attr.attr.mode = defs[i].rw ? 0644 : 0444;
		attrs[i].attr.show = oc_show;
		attrs[i].attr.store = defs[i].rw ? oc_store : NULL;

		ret = sysfs_create_file(kobj, &attrs[i].attr.attr);
		if (ret) {
			pr_warn("%s: cannot create %s (%d)\n",
				d->name, defs[i].name, ret);
			/* keep going: a missing node is not worth failing boot */
		}
	}

	return 0;
}

static int __init exynos9830_oc_sysfs_init(void)
{
	int i;

	oc_root = kobject_create_and_add("exynos9830_oc", kernel_kobj);
	if (!oc_root) {
		pr_err("cannot create /sys/kernel/exynos9830_oc\n");
		return -ENOMEM;
	}

	for (i = 0; i < E9830_OC_NR; i++)
		oc_add_domain(&oc_dom[i]);

	for (i = 0; i < E9830_OC_NR; i++)
		pr_info("%s: enabled=%d target=%u kHz ect=%d fvmap=%d volt=%u uV\n",
			oc_dom[i].name, *oc_dom[i].enabled,
			*oc_dom[i].freq_khz, oc_dom[i].ect_applied,
			oc_dom[i].fvmap_applied, oc_dom[i].applied_volt_uv);

	return 0;
}
late_initcall(exynos9830_oc_sysfs_init);

MODULE_DESCRIPTION("Exynos 990 DVFS table override / overclock");
MODULE_LICENSE("GPL v2");
