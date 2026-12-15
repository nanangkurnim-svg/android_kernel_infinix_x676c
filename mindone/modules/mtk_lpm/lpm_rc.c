#include "mtk_sip_svc_ext.h"
// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>

#include <lpm_plat_common.h>
#include <lpm_module.h>
#include <lpm_internal.h>
#include <lpm_resource_constraint_v1.h>
#include <mt6789/cond.h>

#include "lpm_resource_ctrl.h"

#define LPM_RC_NODE	"constraints"
#define LPM_RC_LISTNODE	"constraint-list"
#define LPM_RC_ID	"id"
#define LPM_RC_VALUE	"value"

/* MT6789 MMSYS_CG_CON0 clock gates, not clock provider indices. */
#define MT6789_MM_DISP_MUTEX0	BIT(0)
#define MT6789_MM_DSI0		BIT(19)

static void __init x676c_set_disp_dram_constraint(void)
{
	/* RC_COND_CTRL packs the constraint in the upper half of the ID. */
	u32 ctrl = (MT_RM_CONSTRAINT_ID_DRAM << 16) | PLAT_SPM_COND_CG_MMSYS_0;
	unsigned long status;

	/*
	 * The command-mode trigger loop can sleep between TE and frame
	 * completion. Do not rely on the independent SSUSB gate to keep
	 * DRAM available. Let SPM re-evaluate the display clocks on each
	 * idle entry so a powered-down display imposes no constraint.
	 */
	status = lpm_smc_spm_dbg(MT_SPM_DBG_SMC_UID_RC_COND_CTRL,
				 MT_LPM_SMC_ACT_SET, ctrl,
				 MT6789_MM_DISP_MUTEX0 | MT6789_MM_DSI0);
	if (status)
		pr_warn("mtk_lpm: X676C display DRAM condition returned %#lx\n",
			status);
}

int __init lpm_rc_parsing(struct device_node *parent)
{
	int ret = 0, idx = 0;
	u32 value = 0, id = 0;
	struct device_node *np = NULL;

	while ((np = of_parse_phandle(parent, LPM_RC_NODE, idx))) {
		idx++;

		of_property_read_u32(np, LPM_RC_ID, &id);
		of_property_read_u32(np, LPM_RC_VALUE, &value);
		of_node_put(np);

		if (!!value)
			lpm_smc_spm_dbg(MT_SPM_DBG_SMC_UID_DOE_RC,
					MT_LPM_SMC_ACT_SET, id, 0);
		else
			lpm_smc_spm_dbg(MT_SPM_DBG_SMC_UID_DOE_RC,
					MT_LPM_SMC_ACT_CLR, id, 0);
	}

	if (of_machine_is_compatible("infinix,x676c"))
		x676c_set_disp_dram_constraint();

	return ret;
}
