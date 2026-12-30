// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal M4U 3.2 bridge for RM6785 ION/camera backed by 6.18 mtk_iommu.
 * Implements the strong m4u_alloc_mva_sg() / m4u_dealloc_mva_sg() symbols
 * consumed by drivers/soc/mediatek/rm6785-ion.c.
 */
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/panic_notifier.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>

/* Debug: reboot straight into recovery on panic so console-ramoops survives. */
static void __iomem *g_wdt_nonrst_reg;

void rm6785_mark_recovery_boot(void)
{
	if (g_wdt_nonrst_reg) {
		u32 val = readl_relaxed(g_wdt_nonrst_reg);

		writel_relaxed((val & ~0x0fU) | 0x02U, g_wdt_nonrst_reg);
		wmb();
	}
}

static int rm6785_panic_to_recovery(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	rm6785_mark_recovery_boot();
	return NOTIFY_DONE;
}

static struct notifier_block rm6785_panic_nb = {
	.notifier_call = rm6785_panic_to_recovery,
	.priority = INT_MAX,
};

static int __init rm6785_panic_to_recovery_init(void)
{
	g_wdt_nonrst_reg = ioremap(0x10007024, 4);
	if (g_wdt_nonrst_reg)
		atomic_notifier_chain_register(&panic_notifier_list,
					       &rm6785_panic_nb);
	return 0;
}
late_initcall(rm6785_panic_to_recovery_init);

struct port_mva_info_t {
	int emoduleid;
	unsigned long va;
	unsigned int buf_size;
	int security;
	int cache_coherent;
	unsigned int flags;
	unsigned int iova_start;
	unsigned int iova_end;
	unsigned int mva;
};

static struct device *g_cam_iommu_dev;
static DEFINE_SPINLOCK(g_cam_iommu_lock);

void rm6785_set_cam_iommu_dev(struct device *dev)
{
	unsigned long flags;

	if (!dev)
		return;
	dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	spin_lock_irqsave(&g_cam_iommu_lock, flags);
	g_cam_iommu_dev = dev;
	spin_unlock_irqrestore(&g_cam_iommu_lock, flags);
	pr_info("rm6785-m4u-bridge: registered IOMMU consumer %s (domain=%p)\n",
		dev_name(dev), iommu_get_domain_for_dev(dev));
}

void rm6785_set_cam_iommu_dev_if_unset(struct device *dev)
{
	unsigned long flags;
	bool set = false;

	if (!dev || !iommu_get_domain_for_dev(dev))
		return;
	dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	spin_lock_irqsave(&g_cam_iommu_lock, flags);
	if (!g_cam_iommu_dev) {
		g_cam_iommu_dev = dev;
		set = true;
	}
	spin_unlock_irqrestore(&g_cam_iommu_lock, flags);
	if (set)
		pr_info("rm6785-m4u-bridge: registered fallback IOMMU consumer %s (domain=%p)\n",
			dev_name(dev), iommu_get_domain_for_dev(dev));
}

phys_addr_t rm6785_cam_iova_to_phys(unsigned int iova)
{
	struct device *dev;
	struct iommu_domain *dom;
	unsigned long flags;

	spin_lock_irqsave(&g_cam_iommu_lock, flags);
	dev = g_cam_iommu_dev;
	spin_unlock_irqrestore(&g_cam_iommu_lock, flags);
	if (!dev)
		return 0;
	dom = iommu_get_domain_for_dev(dev);
	if (!dom)
		return 0;
	return iommu_iova_to_phys(dom, (dma_addr_t)iova);
}

int m4u_alloc_mva_sg(struct port_mva_info_t *port_info,
		     struct sg_table *sg_table)
{
	struct device *dev;
	unsigned long flags;
	int ret;
	dma_addr_t iova;

	if (!port_info || !sg_table || !sg_table->sgl)
		return -EINVAL;

	spin_lock_irqsave(&g_cam_iommu_lock, flags);
	dev = g_cam_iommu_dev;
	spin_unlock_irqrestore(&g_cam_iommu_lock, flags);
	if (!dev || !iommu_get_domain_for_dev(dev))
		return -ENODEV;

	ret = dma_map_sgtable(dev, sg_table, DMA_BIDIRECTIONAL, 0);
	if (ret)
		return ret;

	iova = sg_dma_address(sg_table->sgl);
	if (!iova || upper_32_bits(iova)) {
		dma_unmap_sgtable(dev, sg_table, DMA_BIDIRECTIONAL, 0);
		pr_warn_ratelimited("rm6785-m4u-bridge: bad IOVA %pad for mod %d\n",
				    &iova, port_info->emoduleid);
		return -ERANGE;
	}

	port_info->mva = (unsigned int)iova;
	return 0;
}

int m4u_dealloc_mva_sg(int eModuleID, struct sg_table *sg_table,
		       const unsigned int buf_size,
		       const unsigned int MVA)
{
	struct device *dev;
	unsigned long flags;

	(void)eModuleID;
	(void)buf_size;
	(void)MVA;
	if (!sg_table || !sg_table->sgl)
		return 0;

	spin_lock_irqsave(&g_cam_iommu_lock, flags);
	dev = g_cam_iommu_dev;
	spin_unlock_irqrestore(&g_cam_iommu_lock, flags);
	if (!dev || !iommu_get_domain_for_dev(dev))
		return 0;

	dma_unmap_sgtable(dev, sg_table, DMA_BIDIRECTIONAL, 0);
	return 0;
}
