#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/debugfs.h>
#include <linux/uaccess.h>
#include <linux/kobject.h>
#include <linux/moduleparam.h>
#include <linux/suspend.h>
#include <linux/notifier.h>
#include <soc/samsung/cal-if.h>
#include <soc/samsung/exynos9830-oc.h>

#include "fvmap.h"
#include "cmucal.h"
#include "vclk.h"
#include "ra.h"

#define FVMAP_SIZE		(SZ_8K)
#define STEP_UV			(6250)

void __iomem *fvmap_base;
void __iomem *sram_fvmap_base;

static int init_margin_table[MAX_MARGIN_ID];
static int volt_offset_percent = 0;
static int percent_margin_table[MAX_MARGIN_ID];

static int __init get_mif_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MIF] = volt;

	return 0;
}
early_param("mif", get_mif_volt);

static int __init get_int_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INT] = volt;

	return 0;
}
early_param("int", get_int_volt);

static int __init get_big_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_BIG] = volt;

	return 0;
}
early_param("big", get_big_volt);

static int __init get_mid_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MID] = volt;

	return 0;
}
early_param("mid", get_mid_volt);

static int __init get_lit_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_LIT] = volt;

	return 0;
}
early_param("lit", get_lit_volt);

static int __init get_g3d_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3D] = volt;

	return 0;
}
early_param("g3d", get_g3d_volt);

static int __init get_intcam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INTCAM] = volt;

	return 0;
}
early_param("intcam", get_intcam_volt);

static int __init get_cam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CAM] = volt;

	return 0;
}
early_param("cam", get_cam_volt);

static int __init get_disp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DISP] = volt;

	return 0;
}
early_param("disp", get_disp_volt);

static int __init get_g3dm_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3DM] = volt;

	return 0;
}
early_param("g3dm", get_g3dm_volt);

static int __init get_cp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CP] = volt;

	return 0;
}
early_param("cp", get_cp_volt);

static int __init get_fsys0_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_FSYS0] = volt;

	return 0;
}
early_param("fsys0", get_fsys0_volt);

static int __init get_aud_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_AUD] = volt;

	return 0;
}
early_param("aud", get_aud_volt);

static int __init get_iva_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_IVA] = volt;

	return 0;
}
early_param("iva", get_iva_volt);

static int __init get_score_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_SCORE] = volt;

	return 0;
}
early_param("score", get_score_volt);

static int __init get_npu_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_NPU] = volt;

	return 0;
}
early_param("npu", get_npu_volt);

static int __init get_mfc_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MFC] = volt;

	return 0;
}
early_param("mfc", get_mfc_volt);

static int __init get_dsp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DSP] = volt;

	return 0;
}
early_param("dsp", get_dsp_volt);

static int __init get_dnc_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DNC] = volt;

	return 0;
}
early_param("dnc", get_dnc_volt);

static int __init get_tnr_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_TNR] = volt;

	return 0;
}
early_param("tnr", get_tnr_volt);

static int __init get_percent_margin_volt(char *str)
{
	int percent;

	get_option(&str, &percent);
	volt_offset_percent = percent;

	return 0;
}
early_param("volt_offset_percent", get_percent_margin_volt);

int fvmap_set_raw_voltage_table(unsigned int id, int uV)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int num_of_lv;
	int idx, i;

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		fv_table->table[i].volt += uV;

	return 0;
}

int fvmap_get_voltage_table(unsigned int id, unsigned int *table)
{
	struct fvmap_header *fvmap_header = fvmap_base;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;

	if (!IS_ACPM_VCLK(id))
		return 0;

	idx = GET_IDX(id);

	fvmap_header = fvmap_base;
	fv_table = fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	return num_of_lv;

}

int fvmap_get_raw_voltage_table(unsigned int id)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;
	unsigned int table[20];

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	for (i = 0; i < num_of_lv; i++)
		printk("dvfs id : %d  %d Khz : %d uv\n", ACPM_VCLK_TYPE | id, fv_table->table[i].rate, table[i]);

	return 0;
}

static void check_percent_margin(struct rate_volt_header *head, unsigned int num_of_lv)
{
	int org_volt;
	int percent_volt;
	int i;

	if (!volt_offset_percent)
		return;

	for (i = 0; i < num_of_lv; i++) {
		org_volt = head->table[i].volt;
		percent_volt = org_volt * volt_offset_percent / 100;
		head->table[i].volt = org_volt + rounddown(percent_volt, STEP_UV);
	}
}

static int get_vclk_id_from_margin_id(int margin_id)
{
	int size = cmucal_get_list_size(ACPM_VCLK_TYPE);
	int i;
	struct vclk *vclk;

	for (i = 0; i < size; i++) {
		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);

		if (vclk->margin_id == margin_id)
			return i;
	}

	return -EINVAL;
}

#define attr_percent(margin_id, type)								\
static ssize_t show_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)					\
{												\
	return snprintf(buf, PAGE_SIZE, "%d\n", percent_margin_table[margin_id]);		\
}												\
												\
static ssize_t store_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)		\
{												\
	int input, vclk_id;									\
												\
	if (!sscanf(buf, "%d", &input))								\
		return -EINVAL;									\
												\
	if (input < -100 || input > 100)							\
		return -EINVAL;									\
												\
	vclk_id = get_vclk_id_from_margin_id(margin_id);					\
	if (vclk_id == -EINVAL)									\
		return vclk_id;									\
	percent_margin_table[margin_id] = input;						\
	cal_dfs_set_volt_margin(vclk_id | ACPM_VCLK_TYPE, input);				\
												\
	return count;										\
}												\
												\
static struct kobj_attribute type##_percent =							\
__ATTR(type##_percent, 0600,									\
	show_##type##_percent, store_##type##_percent)

attr_percent(MARGIN_MIF, mif_margin);
attr_percent(MARGIN_INT, int_margin);
attr_percent(MARGIN_BIG, big_margin);
attr_percent(MARGIN_MID, mid_margin);
attr_percent(MARGIN_LIT, lit_margin);
attr_percent(MARGIN_G3D, g3d_margin);
attr_percent(MARGIN_INTCAM, intcam_margin);
attr_percent(MARGIN_CAM, cam_margin);
attr_percent(MARGIN_DISP, disp_margin);
attr_percent(MARGIN_CP, cp_margin);
attr_percent(MARGIN_FSYS0, fsys0_margin);
attr_percent(MARGIN_AUD, aud_margin);
attr_percent(MARGIN_IVA, iva_margin);
attr_percent(MARGIN_SCORE, score_margin);
attr_percent(MARGIN_NPU, npu_margin);
attr_percent(MARGIN_MFC, mfc_margin);

static int boot_margin_big = 0;
static int boot_margin_mid = 0;
static int boot_margin_lit = 0;
static int boot_margin_g3d = 0;
module_param(boot_margin_big, int, 0444);
MODULE_PARM_DESC(boot_margin_big, "CPUCL2 voltage margin in percent, applied at boot");
module_param(boot_margin_mid, int, 0444);
module_param(boot_margin_lit, int, 0444);
module_param(boot_margin_g3d, int, 0444);

static void apply_boot_margin(int margin_id, int percent)
{
	int vclk_id;

	if (!percent)
		return;

	if (percent < -100 || percent > 100) {
		pr_warn("fvmap: boot margin %d%% for id %d is out of range\n",
			percent, margin_id);
		return;
	}

	vclk_id = get_vclk_id_from_margin_id(margin_id);
	if (vclk_id == -EINVAL) {
		pr_warn("fvmap: no ACPM vclk carries margin id %d\n", margin_id);
		return;
	}

	percent_margin_table[margin_id] = percent;
	cal_dfs_set_volt_margin(vclk_id | ACPM_VCLK_TYPE, percent);
	pr_info("fvmap: boot margin %+d%% applied to margin id %d (vclk %d)\n",
		percent, margin_id, vclk_id);
}

/*
 * ACPM does not keep a voltage margin across suspend.  Anything relying on
 * one -- an overclocked top OPP in particular -- resumes at its unmargined
 * ASV voltage and hangs on the first transition.  Re-apply on resume.
 *
 * The current table is replayed rather than the boot defaults, so a value a
 * user set through percent_margin sysfs survives a screen-off too.
 */
static int fvmap_pm_notify(struct notifier_block *nb, unsigned long event,
			   void *unused)
{
	int i;

	if (event != PM_POST_SUSPEND)
		return NOTIFY_DONE;

	for (i = 0; i < MAX_MARGIN_ID; i++) {
		int vclk_id;

		if (!percent_margin_table[i])
			continue;

		vclk_id = get_vclk_id_from_margin_id(i);
		if (vclk_id == -EINVAL)
			continue;

		cal_dfs_set_volt_margin(vclk_id | ACPM_VCLK_TYPE,
					percent_margin_table[i]);
	}

	return NOTIFY_OK;
}

static struct notifier_block fvmap_pm_nb = {
	.notifier_call = fvmap_pm_notify,
};

static struct attribute *percent_margin_attrs[] = {
	&mif_margin_percent.attr,
	&int_margin_percent.attr,
	&big_margin_percent.attr,
	&mid_margin_percent.attr,
	&lit_margin_percent.attr,
	&g3d_margin_percent.attr,
	&intcam_margin_percent.attr,
	&cam_margin_percent.attr,
	&disp_margin_percent.attr,
	&cp_margin_percent.attr,
	&fsys0_margin_percent.attr,
	&aud_margin_percent.attr,
	&iva_margin_percent.attr,
	&score_margin_percent.attr,
	&npu_margin_percent.attr,
	&mfc_margin_percent.attr,
	NULL,
};

static const struct attribute_group percent_margin_group = {
	.attrs = percent_margin_attrs,
};

#ifdef CONFIG_SEC_FACTORY
#ifdef CONFIG_SOC_EXYNOS9830
#include <soc/samsung/ect_parser.h>
#include <soc/samsung/cal-if.h>
#include "asv.h"

#define VUP_0 12500
#define VUP_1 25000

enum spec_volt_type {
	ASV_G_FUSED = 0,
	ASV_G_GRP
};

static int asv_g_yield_volt[4];

static int __init get_mvup(char *str)
{
	asv_g_yield_volt[1] = VUP_0;

	return 0;
}
early_param("mvup", get_mvup);

static int __init get_bvup(char *str)
{
	asv_g_yield_volt[2] = VUP_1;

	return 0;
}
early_param("bvup", get_bvup);

static int __init get_gvup(char *str)
{
	asv_g_yield_volt[3] = VUP_1;

	return 0;
}
early_param("gvup", get_gvup);

static ssize_t show_asv_g_spec(int id, enum spec_volt_type type, char *buf)
{
	void *gen_block;
	struct ect_gen_param_table *spec;
	int asv_tbl_ver, asv_grp, tbl_size, j, vtyp_freq, num_lv;
	unsigned int fused_volt, grp_volt = 0, volt;
	struct dvfs_rate_volt rate_volt[48];
	unsigned int (*spec_table)[10];
	char *spec_table_name[4] = { "SPEC_CPUCL0", "SPEC_CPUCL1", "SPEC_CPUCL2", "SPEC_G3D" };
	int cal_id[4] = { ACPM_VCLK_TYPE | 2, ACPM_VCLK_TYPE | 3, ACPM_VCLK_TYPE | 4, ACPM_VCLK_TYPE | 10 };
	ssize_t size = 0;

	asv_tbl_ver = asv_get_table_ver();
	if (asv_tbl_ver < 3) {
		pr_err("%s: Do not support ASV-G under ASV table version 3\n", __func__);
		goto out;
	}

	gen_block = ect_get_block("GEN");
	if (gen_block == NULL) {
		pr_err("%s: Failed to get gen block from ECT\n", __func__);
		goto out;
	}

	asv_grp = asv_get_grp(cal_id[id]);
	if (!asv_grp) {
		pr_err("%s: There has no ASV-G information for %s group 0\n", __func__, spec_table_name[id]);
		goto out;
	}

	spec = ect_gen_param_get_table(gen_block, spec_table_name[id]);
	if (spec == NULL) {
		pr_err("%s: Failed to get spec table from ECT\n", __func__);
		goto out;
	}
	spec_table = (unsigned int (*)[10])spec->parameter;

	for (j = 0; j < spec->num_of_row; j++) {
		if (spec_table[j][0] == asv_tbl_ver) {
			grp_volt = spec_table[j][asv_grp + 1];
			vtyp_freq = spec_table[j][1];
			break;
		}
	}

	if (!grp_volt) {
		pr_err("%s: Failed to get grp volt\n", __func__);
		goto out;
	}

	num_lv = cal_dfs_get_lv_num(cal_id[id]);
	tbl_size = cal_dfs_get_rate_asv_table(cal_id[id], rate_volt);
	if (!tbl_size) {
		pr_err("%s: Failed to get asv table\n", __func__);
		goto out;
	}

	for (j = 0; j < num_lv; j++){
		if (rate_volt[j].rate == vtyp_freq) {
			fused_volt = rate_volt[j].volt;
			break;
		}
	}
	if (j == num_lv) {
		pr_err("%s: There has no frequency %d on %d domain\n", __func__, vtyp_freq, spec_table_name[id]);
		goto out;
	}

	fused_volt -= asv_g_yield_volt[id];

	volt = (type == ASV_G_FUSED) ? fused_volt : grp_volt;

	size += snprintf(buf + size, PAGE_SIZE, "%d\n", volt);
out:

	return size;
}

#define asv_g_spec(domain, id)									\
static ssize_t show_asv_g_spec_##domain##_fused_volt						\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)					\
{												\
	return show_asv_g_spec(id, ASV_G_FUSED, buf);						\
}												\
static struct kobj_attribute asv_g_spec_##domain##_fused_volt =					\
__ATTR(domain##_fused_volt, 0400, show_asv_g_spec_##domain##_fused_volt, NULL);	\
static ssize_t show_asv_g_spec_##domain##_grp_volt						\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)					\
{												\
	return show_asv_g_spec(id, ASV_G_GRP, buf);						\
}												\
static struct kobj_attribute asv_g_spec_##domain##_grp_volt =					\
__ATTR(domain##_grp_volt, 0400, show_asv_g_spec_##domain##_grp_volt, NULL)

#define asv_g_spec_attr(domain)									\
	&asv_g_spec_##domain##_fused_volt.attr,							\
	&asv_g_spec_##domain##_grp_volt.attr

asv_g_spec(cpucl0, 0);
asv_g_spec(cpucl1, 1);
asv_g_spec(cpucl2, 2);
asv_g_spec(g3d, 3);

static struct attribute *asv_g_spec_attrs[] = {
	asv_g_spec_attr(cpucl0),
	asv_g_spec_attr(cpucl1),
	asv_g_spec_attr(cpucl2),
	asv_g_spec_attr(g3d),
	NULL,
};

static const struct attribute_group asv_g_spec_grp = {
	.attrs = asv_g_spec_attrs,
};
#endif
#endif /* CONFIG_SEC_FACTORY */

#if IS_ENABLED(CONFIG_EXYNOS9830_OC)
/*
 * The FVMap carries one packed PLL divider word per level per PLL member, in
 * pll_header.pms[].  Nothing else in the kernel reads or writes that array --
 * fvmap_copy_from_sram() only dereferences plls->addr, to resolve the member to
 * a cmucal clock id -- so its encoding is not documented anywhere in tree.
 *
 * It is inferred from the register it feeds: PLL_CON3, whose fields are
 * S bits 2:0, P bits 13:8, M bits 25:16 (exynos9830/cmucal-sfr.c:3043-3047).
 *
 * Rather than trust that, prove it against the slot about to be overwritten:
 * decode the stock word and check it reproduces the stock rate for that level.
 * If it does not, the encoding is not what we think and no divider is written.
 */
static struct pll_header *fvmap_oc_pll0(void __iomem *sram_base,
					volatile struct fvmap_header *fv,
					const char *name)
{
	struct clocks *clks;

	if (fv->num_of_pll != 1) {
		pr_warn("fvmap: %s: %u PLL members, expected 1; not touching dividers\n",
			name, fv->num_of_pll);
		return NULL;
	}

	clks = sram_base + fv->o_members;

	return sram_base + clks->addr[0];
}

static bool fvmap_oc_pms_proven(struct pll_header *plls, unsigned int level,
				unsigned int stock_rate_khz, const char *name)
{
	unsigned int word, p, m, sdiv;
	unsigned long hz, want, delta;

	if (level >= plls->level) {
		pr_warn("fvmap: %s: PLL has %u divider levels, cannot address %u\n",
			name, plls->level, level);
		return false;
	}

	word = plls->pms[level];
	p = E9830_OC_PMS_P(word);
	m = E9830_OC_PMS_M(word);
	sdiv = E9830_OC_PMS_S(word);

	if (!p || !m) {
		pr_warn("fvmap: %s: stock divider word %#x at level %u decodes to P=%u M=%u; encoding unconfirmed, not writing\n",
			name, word, level, p, m);
		return false;
	}

	hz = (E9830_OC_FIN_HZ / p) * m >> sdiv;
	want = (unsigned long)stock_rate_khz * 1000ul;
	delta = hz > want ? hz - want : want - hz;

	if (delta > want / 100) {
		pr_warn("fvmap: %s: stock divider word %#x at level %u is P=%u M=%u S=%u = %lu Hz, but the level is %u kHz. Encoding unconfirmed, not writing dividers.\n",
			name, word, level, p, m, sdiv, hz, stock_rate_khz);
		return false;
	}

	pr_info("fvmap: %s: divider encoding confirmed at level %u: %#x = P=%u M=%u S=%u = %lu Hz vs %u kHz\n",
		name, level, word, p, m, sdiv, hz, stock_rate_khz);

	return true;
}

/*
 * Apply the overclock interface's plan to one domain.  Rate and voltage go to
 * both copies; the divider word only to SRAM, because fvmap_copy_from_sram()
 * never copies the member/PLL area into the cached image.
 */
static void fvmap_oc_apply(void __iomem *sram_base,
			   volatile struct fvmap_header *fv,
			   struct rate_volt_header *new,
			   struct rate_volt_header *old,
			   const char *name)
{
	unsigned int rates[64], volts[64];
	unsigned int out_rate[E9830_OC_MAX_LEVELS];
	unsigned int out_volt[E9830_OC_MAX_LEVELS];
	unsigned int out_pms[E9830_OC_MAX_LEVELS];
	struct pll_header *plls = NULL;
	unsigned int n, j;
	bool want_pms = false;

	n = fv->num_of_lv;
	if (!n || n > ARRAY_SIZE(rates))
		return;

	for (j = 0; j < n; j++) {
		rates[j] = new->table[j].rate;
		volts[j] = new->table[j].volt;
	}

	memset(out_rate, 0, sizeof(out_rate));
	memset(out_volt, 0, sizeof(out_volt));
	memset(out_pms, 0, sizeof(out_pms));

	n = exynos9830_oc_fvmap_plan(name, fv->dvfs_type, rates, volts, n,
				     out_rate, out_volt, out_pms,
				     E9830_OC_MAX_LEVELS);
	if (!n)
		return;

	for (j = 0; j < n; j++)
		if (out_pms[j])
			want_pms = true;

	if (want_pms) {
		plls = fvmap_oc_pll0(sram_base, fv, name);

		/*
		 * Prove the encoding against level 0's own stock word before
		 * writing any of them.  If it does not decode to level 0's
		 * stock rate the format is not what we think, and a relabelled
		 * level running stale dividers is worse than no overclock.
		 */
		if (!plls || !fvmap_oc_pms_proven(plls, 0, rates[0], name)) {
			pr_warn("fvmap: %s: leaving the table alone -- a rate change without dividers would make the firmware run the old frequency under the new label\n",
				name);
			return;
		}
	}

	for (j = 0; j < n; j++) {
		if (!out_rate[j] || !out_volt[j])
			break;

		if (out_pms[j]) {
			if (j >= plls->level) {
				pr_warn("fvmap: %s: PLL has %u divider levels, cannot address %u; stopping here\n",
					name, plls->level, j);
				break;
			}
			plls->pms[j] = out_pms[j];
		}

		new->table[j].rate = out_rate[j];
		new->table[j].volt = out_volt[j];
		old->table[j].rate = out_rate[j];
		old->table[j].volt = out_volt[j];

		pr_info("fvmap: %s: level %u is now %u kHz at %u uV (was %u kHz at %u uV)%s\n",
			name, j, out_rate[j], out_volt[j], rates[j], volts[j],
			out_pms[j] ? ", dividers written" : "");
	}
}
#endif /* CONFIG_EXYNOS9830_OC */

static void fvmap_copy_from_sram(void __iomem *map_base, void __iomem *sram_base)
{
	volatile struct fvmap_header *fvmap_header, *header;
	struct rate_volt_header *old, *new;
	struct clocks *clks;
	struct pll_header *plls;
	struct vclk *vclk;
	unsigned int member_addr;
	unsigned int blk_idx;
	int size, margin;
	int i, j;

	fvmap_header = map_base;
	header = sram_base;

	size = cmucal_get_list_size(ACPM_VCLK_TYPE);

	for (i = 0; i < size; i++) {
		/* load fvmap info */
		fvmap_header[i].dvfs_type = header[i].dvfs_type;
		fvmap_header[i].num_of_lv = header[i].num_of_lv;
		fvmap_header[i].num_of_members = header[i].num_of_members;
		fvmap_header[i].num_of_pll = header[i].num_of_pll;
		fvmap_header[i].num_of_mux = header[i].num_of_mux;
		fvmap_header[i].num_of_div = header[i].num_of_div;
		fvmap_header[i].gearratio = header[i].gearratio;
		fvmap_header[i].init_lv = header[i].init_lv;
		fvmap_header[i].num_of_gate = header[i].num_of_gate;
		fvmap_header[i].reserved[0] = header[i].reserved[0];
		fvmap_header[i].reserved[1] = header[i].reserved[1];
		fvmap_header[i].block_addr[0] = header[i].block_addr[0];
		fvmap_header[i].block_addr[1] = header[i].block_addr[1];
		fvmap_header[i].block_addr[2] = header[i].block_addr[2];
		fvmap_header[i].o_members = header[i].o_members;
		fvmap_header[i].o_ratevolt = header[i].o_ratevolt;
		fvmap_header[i].o_tables = header[i].o_tables;

		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);
		if (vclk == NULL)
			continue;
		pr_info("dvfs_type : %s - id : %x\n",
				vclk->name, fvmap_header[i].dvfs_type);
		pr_info("  num_of_lv      : %d\n", fvmap_header[i].num_of_lv);
		pr_info("  num_of_members : %d\n", fvmap_header[i].num_of_members);

		old = sram_base + fvmap_header[i].o_ratevolt;
		new = map_base + fvmap_header[i].o_ratevolt;

		check_percent_margin(old, fvmap_header[i].num_of_lv);

		margin = init_margin_table[vclk->margin_id];
		if (margin)
			cal_dfs_set_volt_margin(i | ACPM_VCLK_TYPE, margin);

		for (j = 0; j < fvmap_header[i].num_of_members; j++) {
			clks = sram_base + fvmap_header[i].o_members;

			if (j < fvmap_header[i].num_of_pll) {
				plls = sram_base + clks->addr[j];
				member_addr = plls->addr - 0x90000000;
			} else {

				member_addr = (clks->addr[j] & ~0x3) & 0xffff;
				blk_idx = clks->addr[j] & 0x3;

				member_addr |= ((fvmap_header[i].block_addr[blk_idx]) << 16) - 0x90000000;
			}


			vclk->list[j] = cmucal_get_id_by_addr(member_addr);

			if (vclk->list[j] == INVALID_CLK_ID)
				pr_info("  Invalid addr :0x%x\n", member_addr);
			else
				pr_info("  DVFS CMU addr:0x%x\n", member_addr);
		}

		for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
			new->table[j].rate = old->table[j].rate;
			new->table[j].volt = old->table[j].volt;
			pr_info("  lv : [%7d], volt = %d uV (%d %%) \n",
					new->table[j].rate, new->table[j].volt,
					volt_offset_percent);
		}

#if IS_ENABLED(CONFIG_EXYNOS9830_OC)
		fvmap_oc_apply(sram_base, &fvmap_header[i],
			       new, old, vclk->name);
#endif
	}
}

static int patch_fvmap(void __iomem *map_base, unsigned int dvfs_type, unsigned int rate, unsigned int volt)
{
	volatile struct fvmap_header *fvmap_header;
	struct rate_volt_header *rvh;
	bool exists = false;
	int size, rest;
	int i, j, k;
	int ret = 0;

	if (rate < 1)
		return -1;

	fvmap_header = map_base;
	size = cmucal_get_list_size(ACPM_VCLK_TYPE);

	if (volt > 10000)
		if ((rest = volt % STEP_UV) != 0) 
				volt += STEP_UV - rest;

	for (i = 0; i < size; i++) {
		if (fvmap_header[i].dvfs_type == dvfs_type) {
			rvh = map_base + fvmap_header[i].o_ratevolt;

			for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
				if (rvh->table[j].rate == rate) {
					exists = true;
					break;
				}
			}

			if (exists) {
				if (volt > 0) {
					for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
						if (rvh->table[j].rate == rate) {
							if (volt > 10000)
								rvh->table[j].volt = volt;
							else
								rvh->table[j].volt += volt * STEP_UV;
							break;
						}
					}
				} else {
					for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
						if (rvh->table[j].rate == rate) {
							for (k = j; k < fvmap_header[i].num_of_lv - 1; k++) {
								rvh->table[k].rate = rvh->table[k + 1].rate;
								rvh->table[k].volt = rvh->table[k + 1].volt;
							}
							fvmap_header[i].num_of_lv--;
							break;
						}
					}
				}
				ret = 1;
			} else {
				int insertPosition = -1;

				for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
					if (rvh->table[j].rate < rate) {
						insertPosition = j;
						break;
					}
				}

				if (insertPosition < 0)
					insertPosition = fvmap_header[i].num_of_lv;

				for (j = fvmap_header[i].num_of_lv; j > insertPosition; j--) {
					rvh->table[j].rate = rvh->table[j - 1].rate;
					rvh->table[j].volt = rvh->table[j - 1].volt;
				}

				rvh->table[insertPosition].rate = rate;
				if (volt > 10000)
					rvh->table[insertPosition].volt = volt;
				else if (volt > 0)
					rvh->table[insertPosition].volt += volt * STEP_UV;

				fvmap_header[i].num_of_lv++;
			}
			break;
		}
	}

	return ret;
}

int fvmap_patch(unsigned int dvfs_type, unsigned int rate, unsigned int volt)
{
	int ret;

	ret = patch_fvmap(fvmap_base, dvfs_type, rate, volt);
	if (ret == 1) {
		ret = 0;
		patch_fvmap(sram_fvmap_base, dvfs_type, rate, volt);
	}

	return ret;
}

/*
 * show_patch() called a print_fvmap() that was never defined anywhere in the
 * tree, and the attribute group holding show_patch() was never registered, so
 * the whole /sys/.../fvmap/patch interface added with the earlier "CPU OC" work
 * was dead code that LTO stripped.  Both halves are fixed here: this is the
 * missing printer, and fvmap_init() now registers the group.
 */
static ssize_t fvmap_print_domain(char *buf, ssize_t len, int idx)
{
	volatile struct fvmap_header *fvmap_header = fvmap_base;
	struct rate_volt_header *rvh;
	struct vclk *vclk;
	int j;

	if (!fvmap_base)
		return len;

	if (idx < 0 || idx >= cmucal_get_list_size(ACPM_VCLK_TYPE))
		return len;

	vclk = cmucal_get_node(ACPM_VCLK_TYPE | idx);
	if (!vclk)
		return len;

	rvh = fvmap_base + fvmap_header[idx].o_ratevolt;

	/* Leave room for one more line plus the terminator before appending. */
	if (len > PAGE_SIZE - 128)
		return len;

	len += snprintf(buf + len, PAGE_SIZE - len, "%s (dvfs_type %u, %u levels)\n",
			vclk->name, fvmap_header[idx].dvfs_type,
			fvmap_header[idx].num_of_lv);

	for (j = 0; j < fvmap_header[idx].num_of_lv; j++) {
		if (len > PAGE_SIZE - 64) {
			len += snprintf(buf + len, PAGE_SIZE - len, "...\n");
			break;
		}
		len += snprintf(buf + len, PAGE_SIZE - len, "\t%8u kHz  %7u uV\n",
				rvh->table[j].rate, rvh->table[j].volt);
	}

	return len;
}

static int fvmap_domain_index_by_name(const char *name)
{
	struct vclk *vclk;
	int i, size;

	size = cmucal_get_list_size(ACPM_VCLK_TYPE);

	for (i = 0; i < size; i++) {
		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);
		if (vclk && vclk->name && !strcmp(vclk->name, name))
			return i;
	}

	return -1;
}

static ssize_t show_patch(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	static const char * const of_interest[] = {
		"CPUCL0", "CPUCL1", "CPUCL2", "G3D", "MIF",
	};
	ssize_t len = 0;
	int i, idx;

	/*
	 * A full dump of all sixteen ACPM domains does not fit in the one page
	 * a sysfs read gets, so print the ones an overclock or undervolt
	 * actually touches.  Everything else is in the boot log.
	 */
	for (i = 0; i < ARRAY_SIZE(of_interest); i++) {
		idx = fvmap_domain_index_by_name(of_interest[i]);
		if (idx >= 0)
			len = fvmap_print_domain(buf, len, idx);
	}

	if (!len)
		len = snprintf(buf, PAGE_SIZE, "fvmap not initialised\n");

	return len;
}

static ssize_t store_patch(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)
{
	volatile struct fvmap_header *fvmap_header;
	unsigned int dvfs, rate, volt = 0;
	struct vclk *vclk;
	char dvfs_name[63];
	size_t ret;
	int size;
	int i;

	if (sscanf(buf, "%s %u %u", dvfs_name, &rate, &volt) != 3 &&
		sscanf(buf, "%u %u %u", &dvfs, &rate, &volt) != 3 &&
		sscanf(buf, "%s:%u:%u", dvfs_name, &rate, &volt) != 3 &&
		sscanf(buf, "%u:%u:%u", &dvfs, &rate, &volt) != 3)
		return -EINVAL;

	if (!dvfs) {
		fvmap_header = fvmap_base;
		size = cmucal_get_list_size(ACPM_VCLK_TYPE);

		for (i = 0; i < size; i++) {
			vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);
			if (vclk == NULL)
				continue;
			if (strstr(vclk->name, dvfs_name) != NULL) {
				dvfs = fvmap_header[i].dvfs_type;
				break;
			}
		}
	}

	if (!dvfs)
		return -EINVAL;

	ret = fvmap_patch(dvfs, rate, volt);
	if (ret)
		return ret;

	return count;
}

static struct kobj_attribute patch =
__ATTR(patch, 0644, show_patch, store_patch);

static struct attribute *fvmap_attrs[] = {
	&patch.attr,
	NULL,
};

static const struct attribute_group fvmap_group = {
	.attrs = fvmap_attrs,
};

int fvmap_init(void __iomem *sram_base)
{
	void __iomem *map_base;
	struct kobject *kobj;
#ifdef CONFIG_SEC_FACTORY
	struct kobject *asv_g_kobj;
#endif /* CONFIG_SEC_FACTORY */

	map_base = kzalloc(FVMAP_SIZE, GFP_KERNEL);

	fvmap_base = map_base;
	sram_fvmap_base = sram_base;
	pr_info("%s:fvmap initialize %p\n", __func__, sram_base);
	fvmap_copy_from_sram(map_base, sram_base);

	/*
	 * Register the fvmap group.  The earlier "CPU OC" work added the
	 * attribute and its store handler but never created the kobject, so
	 * /sys/kernel/power/fvmap/patch did not exist at runtime.
	 *
	 * Writing "<domain> <rate_khz> <volt_uv>" changes an existing level's
	 * voltage in both the cached copy and the SRAM the firmware reads.
	 * That modify path is the only sound one in patch_fvmap(): its insert
	 * path does not mirror into SRAM and does not extend the parallel
	 * per-level arrays, so it must not be used.  See
	 * Documentation/exynos9830-oc/01-prior-experiments.md.
	 */
	kobj = kobject_create_and_add("fvmap", power_kobj);
	if (!kobj)
		pr_err("Fail to create fvmap kobject\n");
	else if (sysfs_create_group(kobj, &fvmap_group))
		pr_err("Fail to create fvmap group\n");

	/* percent margin for each doamin at runtime */
	kobj = kobject_create_and_add("percent_margin", power_kobj);
	if (!kobj)
		pr_err("Fail to create percent_margin kboject\n");

	if (sysfs_create_group(kobj, &percent_margin_group))
		pr_err("Fail to create percent_margin group\n");

	/*
	 * Boot-time voltage margins.
	 *
	 * These go out over the same MARGIN_REQ IPC the percent_margin sysfs
	 * files use, which is the only path ACPM accepts above the voltage the
	 * FVMap itself will take.  Userspace cannot do this job: a manager app
	 * applies its settings ~20 s after boot, and an overclocked top OPP
	 * that depends on the margin has already hung the machine by then.
	 *
	 * A margin applies to the WHOLE curve for that domain, not just the
	 * top rung, so every OPP runs this far over its ASV voltage.  That is
	 * a wear and power cost, not a free win -- keep these at 0 unless a
	 * specific overclock needs them.
	 */
	apply_boot_margin(MARGIN_BIG, boot_margin_big);
	apply_boot_margin(MARGIN_MID, boot_margin_mid);
	apply_boot_margin(MARGIN_LIT, boot_margin_lit);
	apply_boot_margin(MARGIN_G3D, boot_margin_g3d);

	register_pm_notifier(&fvmap_pm_nb);

#ifdef CONFIG_SEC_FACTORY
#ifdef CONFIG_SOC_EXYNOS9830
	asv_g_kobj = kobject_create_and_add("asv_g_spec", power_kobj);
	if (sysfs_create_group(asv_g_kobj, &asv_g_spec_grp))
		pr_err("Fail to create asv_g_spec group\n");
#endif
#endif /* CONFIG_SEC_FACTORY */

	return 0;
}
