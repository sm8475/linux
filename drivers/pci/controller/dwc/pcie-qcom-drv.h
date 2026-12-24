/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _PCIE_QCOM_DRV_H
#define _PCIE_QCOM_DRV_H

#include <linux/errno.h>
#include <linux/types.h>

#ifdef CONFIG_PCIE_QCOM_DRV
int qcom_pcie_drv_enable(u32 rc);
int qcom_pcie_drv_disable(u32 rc);
int qcom_pcie_drv_enable_l1ss_sleep(u32 rc);
int qcom_pcie_drv_disable_l1ss_sleep(u32 rc);
#else
static inline int qcom_pcie_drv_enable(u32 rc)
{
	return -EOPNOTSUPP;
}

static inline int qcom_pcie_drv_disable(u32 rc)
{
	return -EOPNOTSUPP;
}

static inline int qcom_pcie_drv_enable_l1ss_sleep(u32 rc)
{
	return -EOPNOTSUPP;
}

static inline int qcom_pcie_drv_disable_l1ss_sleep(u32 rc)
{
	return -EOPNOTSUPP;
}
#endif

#endif
