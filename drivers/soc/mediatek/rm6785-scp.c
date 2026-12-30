// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal LK-preloaded MT6785 SCP (CM4) driver for RM6785 Android 17 (6.18).
 *
 * Modeled directly on the vendor 4.19 driver (drivers/misc/mediatek/scp/cm4):
 * Little Kernel already loads scp1/scp2 into SRAM/DRAM and writes
 * scp_region_info at sram + 0x400. This driver enables the SCP clocks,
 * maps the shared IPI buffers at sram + 0x5c0, handles IPC IRQ (GIC_SPI 201)
 * and awake handshakes, reserves the sensor DRAM pool, and releases reset.
 */

#define pr_fmt(fmt) "rm6785-scp: " fmt

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "rm6785-scp.h"

/* SRAM layout (matches 4.19 scp_helper.h & scp_ipi.h) */
#define SCP_REGION_INFO_OFFSET		0x400
#define SCP_RTOS_START			0x800
#define SCP_SHARE_BUF_SIZE		288
#define SCP_SHARE_PAYLOAD_SIZE		(SCP_SHARE_BUF_SIZE - 16)
#define SCP_A_SHARE_BUF_OFFSET		(SCP_RTOS_START - SCP_SHARE_BUF_SIZE * 2)

/* cfg registers (0x105c0000) */
#define SCP_CFG_SW_RSTN			0x0000
#define SCP_A_TO_HOST_REG		0x001c
#define SCP_IRQ_SCP2HOST		BIT(0)
#define SCP_IRQ_WDT			BIT(8)
#define SCP_TO_SPM_REG			0x0020
#define SCP_GIPC_IN_REG			0x0028
#define SCP_A_IPI_AWAKE_NUM		2
#define SCP_GPR_CM4_A_REBOOT		0x0064
#define SCP_A_WDT_REG			0x0084
#define SCP_A_DEBUG_SP_REG		0x00a8
#define SCP_A_DEBUG_LR_REG		0x00ac
#define SCP_A_DEBUG_PSP_REG		0x00b0
#define SCP_A_DEBUG_PC_REG		0x00b4
#define SCP_SLEEP_STATUS_REG		0x0114

/* clkctrl registers (0x105c4000) */
#define SCP_CLK_SW_SEL			0x0000
#define SCP_CLK_ENABLE			0x0004
#define SCP_SRAM_PDN			0x002c
#define SCP_CLK_CTRL_L1_SRAM_PD		0x0080
#define SCP_CLK_CTRL_TCM_TAIL_SRAM_PD	0x0094

#define SCP_MKIMG_MAGIC			0x58881688U
#define SCP_MKIMG_HDR_SIZE		512
#define SCP_FW_SRAM_COPY_SIZE		0x60800
#define SCP_FW_POOL_SIZE		0x600000
#define SCP_FW_OFS_DRAM			0x200000
#define SCP_FW_OFS_DRAM_BAK		0x300000
#define SCP_FW_OFS_SENS			0x400000
#define SCP_FW_OFS_LOG			0x500000
#define SCP_FW_LOG_SIZE			0x100000

/* infracfg registers (0x10001000) */
#define INFRA_MODULE_RST_SET		0x0140
#define INFRA_MODULE_RST_CLR		0x0144
#define INFRA_MODULE_RST_STA		0x0148
#define SCP_SYS_RESET_BITS		(BIT(3) | BIT(10))
#define INFRA_IRQ_SET			0x0b14
#define INFRA_IRQ_CLEAR			0x0b18
#define AP_AWAKE_LOCK_BIT		0
#define AP_AWAKE_UNLOCK_BIT		1

/* topckgen registers (0x10000000) */
#define TOP_CK_CFG_0			0x0020

#define SCP_AWAKE_TIMEOUT		10000
#define SCP_SENS_MEM_SIZE		SZ_1M
#define SCP_LOG_MEM_SIZE		0x180000

struct scp_log_info_st {
	u32 scp_log_dram_addr;
	u32 scp_log_buf_addr;
	u32 scp_log_start_addr;
	u32 scp_log_end_addr;
	u32 scp_log_buf_maxlen;
};

struct scp_region_info_st {
	u32 ap_loader_start;
	u32 ap_loader_size;
	u32 ap_firmware_start;
	u32 ap_firmware_size;
	u32 ap_dram_start;
	u32 ap_dram_size;
	u32 ap_dram_backup_start;
	u32 struct_size;
	u32 scp_log_thru_ap_uart;
	u32 task_context_ptr;
	u32 il1c_con;
	u32 dl1c_con;
	u32 scpctl;
	u32 ap_params_start;
};

struct scp_share_obj {
	u32 id;
	u32 len;
	u8 reserve[8];
	u8 share_buf[SCP_SHARE_PAYLOAD_SIZE];
};

struct rm6785_scp_ipi_desc {
	rm6785_scp_ipi_handler_t handler;
	const char *name;
	u32 recv_count;
	u32 send_count;
	u32 busy_count;
	u32 error_count;
};

struct rm6785_scp {
	struct device *dev;
	void __iomem *sram;
	resource_size_t sram_size;
	void __iomem *cfg;
	void __iomem *clkctrl;
	void __iomem *l1c;
	struct regmap *infracfg;
	struct regmap *topckgen;
	struct clk *clk_main;
	struct clk *clk_infra;
	int irq;

	struct scp_region_info_st region_info;
	struct scp_share_obj __iomem *rcv_obj;
	struct scp_share_obj __iomem *send_obj;
	u8 send_buf[SCP_SHARE_PAYLOAD_SIZE];
	u8 recv_buf[SCP_SHARE_PAYLOAD_SIZE];

	struct mutex ipi_lock;
	spinlock_t awake_lock;
	int awake_count;
	bool ready;
	bool reset_released;
	u32 irq_count;
	u32 last_ipi_id;
	u32 last_ipi_len;
	u32 pre_rstn;
	u32 pre_clk_sw;
	u32 pre_clk_en;
	u32 pre_sram_pdn;
	u32 pre_l1c_con;
	u32 pre_ck0;
	u32 pre_reboot;
	u32 pre_slp;
	u32 pre_oppo_info[3];
	u32 pre_sensor_magic;
	u32 pre_sensor_w[4];
	u32 data_peek[8];
	u32 data_copied;

	phys_addr_t share_phys;
	void *share_virt;
	size_t share_size;
	bool share_is_dma;

	phys_addr_t sens_phys;
	void *sens_virt;
	size_t sens_size;

	phys_addr_t log_phys;
	void *log_virt;
	size_t log_size;
	bool logger_inited;
	struct scp_log_info_st log_info;
	bool wdt_fired;
	u32 wdt_status;
	u32 wdt_reg;
	u32 wdt_pc;
	u32 wdt_lr;
	u32 wdt_sp;
	u32 wdt_clk_sw;
	u32 wdt_slp;
	u8 raw_log[512];
	char scp_log_snap[512];

	struct rm6785_scp_ipi_desc ipi[RM6785_SCP_NR_IPI];
	struct delayed_work check_work;
	struct delayed_work load_work;
	int load_tries;
	bool fw_loaded;
};

static struct rm6785_scp *g_scp;
static BLOCKING_NOTIFIER_HEAD(rm6785_scp_notifier_list);
static int g_probe_calls;
static int g_probe_err = -ENODEV;
static const char *g_probe_stage = "never";

static void scp_read_words(void *dst, const void __iomem *src, size_t size)
{
	u32 *d = dst;
	const u32 __iomem *s = src;
	size_t i;

	for (i = 0; i < (size + 3) >> 2; i++)
		d[i] = readl(s + i);
}

static void scp_write_words(void __iomem *dst, const void *src, size_t size)
{
	u32 __iomem *d = dst;
	const u32 *s = src;
	size_t i;

	for (i = 0; i < (size + 3) >> 2; i++)
		writel(s[i], d + i);
}

static void scp_zero_words(void __iomem *dst, size_t size)
{
	u32 __iomem *d = dst;
	size_t i;

	for (i = 0; i < (size + 3) >> 2; i++)
		writel(0, d + i);
}

static void rm6785_scp_dump_regs(struct rm6785_scp *scp, const char *when)
{
	u32 ck0 = 0;

	if (scp->topckgen)
		regmap_read(scp->topckgen, TOP_CK_CFG_0, &ck0);

	dev_info(scp->dev,
		 "[%s] rstn=%#x to_host=%#x gipc=%#x reboot=%#x slp=%#x wdt=%#x pc=%#x lr=%#x sp=%#x psp=%#x\n",
		 when,
		 readl(scp->cfg + SCP_CFG_SW_RSTN),
		 readl(scp->cfg + SCP_A_TO_HOST_REG),
		 readl(scp->cfg + SCP_GIPC_IN_REG),
		 readl(scp->cfg + SCP_GPR_CM4_A_REBOOT),
		 readl(scp->cfg + SCP_SLEEP_STATUS_REG),
		 readl(scp->cfg + SCP_A_WDT_REG),
		 readl(scp->cfg + SCP_A_DEBUG_PC_REG),
		 readl(scp->cfg + SCP_A_DEBUG_LR_REG),
		 readl(scp->cfg + SCP_A_DEBUG_SP_REG),
		 readl(scp->cfg + SCP_A_DEBUG_PSP_REG));

	dev_info(scp->dev,
		 "[%s] clk_sw=%#x clk_en=%#x sram_pdn=%#x l1c_con=%#x ck_cfg_0=%#x ready=%d\n",
		 when,
		 readl(scp->clkctrl + SCP_CLK_SW_SEL),
		 readl(scp->clkctrl + SCP_CLK_ENABLE),
		 readl(scp->clkctrl + SCP_SRAM_PDN),
		 scp->l1c ? readl(scp->l1c) : 0,
		 ck0, scp->ready);
}

static int rm6785_scp_awake_lock(struct rm6785_scp *scp)
{
	unsigned long flags;
	u32 val = 0;
	int i, ret = -ETIMEDOUT;

	if (!scp->infracfg)
		return 0;

	spin_lock_irqsave(&scp->awake_lock, flags);
	if (scp->awake_count > 0) {
		scp->awake_count++;
		spin_unlock_irqrestore(&scp->awake_lock, flags);
		return 0;
	}

	regmap_write(scp->infracfg, INFRA_IRQ_SET, 0xA0 | BIT(AP_AWAKE_LOCK_BIT));
	for (i = 0; i < SCP_AWAKE_TIMEOUT; i++) {
		regmap_read(scp->infracfg, INFRA_IRQ_SET, &val);
		if ((val & 0xf0) != 0xA0)
			break;
		if (!(val & BIT(AP_AWAKE_LOCK_BIT))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	regmap_write(scp->infracfg, INFRA_IRQ_CLEAR, val);
	if (!ret)
		scp->awake_count++;
	spin_unlock_irqrestore(&scp->awake_lock, flags);

	if (ret)
		dev_warn_ratelimited(scp->dev, "awake lock failed (infra_irq=%#x)\n", val);
	return ret;
}

static void rm6785_scp_awake_unlock(struct rm6785_scp *scp)
{
	unsigned long flags;
	u32 val = 0;
	int i, ret = -ETIMEDOUT;

	if (!scp->infracfg)
		return;

	spin_lock_irqsave(&scp->awake_lock, flags);
	if (scp->awake_count <= 0) {
		spin_unlock_irqrestore(&scp->awake_lock, flags);
		return;
	}
	if (--scp->awake_count > 0) {
		spin_unlock_irqrestore(&scp->awake_lock, flags);
		return;
	}

	regmap_write(scp->infracfg, INFRA_IRQ_SET, 0xA0 | BIT(AP_AWAKE_UNLOCK_BIT));
	for (i = 0; i < SCP_AWAKE_TIMEOUT; i++) {
		regmap_read(scp->infracfg, INFRA_IRQ_SET, &val);
		if ((val & 0xf0) != 0xA0)
			break;
		if (!(val & BIT(AP_AWAKE_UNLOCK_BIT))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	regmap_write(scp->infracfg, INFRA_IRQ_CLEAR, val);
	spin_unlock_irqrestore(&scp->awake_lock, flags);

	if (ret)
		dev_warn_ratelimited(scp->dev, "awake unlock failed (infra_irq=%#x)\n", val);
}

bool rm6785_scp_is_ready(void)
{
	return g_scp && READ_ONCE(g_scp->ready);
}
EXPORT_SYMBOL_GPL(rm6785_scp_is_ready);

int rm6785_scp_ipi_register(enum rm6785_scp_ipi_id id,
			    rm6785_scp_ipi_handler_t handler,
			    const char *name)
{
	if (!g_scp || id >= RM6785_SCP_NR_IPI || !handler)
		return -EINVAL;

	g_scp->ipi[id].name = name;
	g_scp->ipi[id].handler = handler;
	return 0;
}
EXPORT_SYMBOL_GPL(rm6785_scp_ipi_register);

int rm6785_scp_ipi_unregister(enum rm6785_scp_ipi_id id)
{
	if (!g_scp || id >= RM6785_SCP_NR_IPI)
		return -EINVAL;

	g_scp->ipi[id].handler = NULL;
	g_scp->ipi[id].name = NULL;
	return 0;
}
EXPORT_SYMBOL_GPL(rm6785_scp_ipi_unregister);

enum rm6785_scp_ipi_status rm6785_scp_ipi_send(enum rm6785_scp_ipi_id id,
					       const void *buf,
					       unsigned int len,
					       bool wait)
{
	struct rm6785_scp *scp = g_scp;
	u32 rb_id;
	int i;

	if (!scp || id >= RM6785_SCP_NR_IPI || !buf || len > SCP_SHARE_PAYLOAD_SIZE)
		return RM6785_SCP_IPI_ERROR;
	if (!READ_ONCE(scp->ready)) {
		scp->ipi[id].error_count++;
		return RM6785_SCP_IPI_ERROR;
	}

	if (!mutex_trylock(&scp->ipi_lock)) {
		scp->ipi[id].busy_count++;
		return RM6785_SCP_IPI_BUSY;
	}

	if (rm6785_scp_awake_lock(scp)) {
		scp->ipi[id].error_count++;
		mutex_unlock(&scp->ipi_lock);
		return RM6785_SCP_IPI_ERROR;
	}

	if (readl(scp->cfg + SCP_GIPC_IN_REG) & BIT(0)) {
		rm6785_scp_awake_unlock(scp);
		scp->ipi[id].busy_count++;
		mutex_unlock(&scp->ipi_lock);
		return RM6785_SCP_IPI_BUSY;
	}

	memcpy(scp->send_buf, buf, len);
	scp_write_words(scp->send_obj->share_buf, scp->send_buf, len);
	writel(len, &scp->send_obj->len);
	writel(id, &scp->send_obj->id);

	rb_id = readl(&scp->send_obj->id);
	if (rb_id != id)
		dev_warn(scp->dev, "send id readback mismatch: wrote %u read %u\n", id, rb_id);

	dsb(sy);
	scp->ipi[id].send_count++;
	writel(BIT(0), scp->cfg + SCP_GIPC_IN_REG);

	if (wait) {
		for (i = 0; i < 10000; i++) {
			if (!(readl(scp->cfg + SCP_GIPC_IN_REG) & BIT(0)))
				break;
			udelay(10);
		}
	}

	rm6785_scp_awake_unlock(scp);
	mutex_unlock(&scp->ipi_lock);
	return RM6785_SCP_IPI_DONE;
}
EXPORT_SYMBOL_GPL(rm6785_scp_ipi_send);

int rm6785_scp_get_sens_mem(phys_addr_t *phys, void **virt, size_t *size)
{
	if (!g_scp || !g_scp->sens_virt)
		return -ENODEV;

	if (phys)
		*phys = g_scp->sens_phys;
	if (virt)
		*virt = g_scp->sens_virt;
	if (size)
		*size = g_scp->sens_size;
	return 0;
}
EXPORT_SYMBOL_GPL(rm6785_scp_get_sens_mem);

void rm6785_scp_register_notify(struct notifier_block *nb)
{
	blocking_notifier_chain_register(&rm6785_scp_notifier_list, nb);
	if (rm6785_scp_is_ready() && nb->notifier_call)
		nb->notifier_call(nb, RM6785_SCP_EVENT_READY, NULL);
}
EXPORT_SYMBOL_GPL(rm6785_scp_register_notify);

void rm6785_scp_unregister_notify(struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&rm6785_scp_notifier_list, nb);
}
EXPORT_SYMBOL_GPL(rm6785_scp_unregister_notify);

static void rm6785_scp_ready_ipi(int id, void *data, unsigned int len)
{
	struct rm6785_scp *scp = g_scp;
	u32 image_size = 0;

	if (!scp)
		return;
	if (len >= sizeof(u32))
		image_size = *(u32 *)data;

	dev_info(scp->dev, "SCP_A_READY IPI received (len=%u, scp_image_size=%#x, sram=%#llx)\n",
		 len, image_size, (unsigned long long)scp->sram_size);

	if (!READ_ONCE(scp->ready)) {
		WRITE_ONCE(scp->ready, true);
		cancel_delayed_work(&scp->check_work);
		/* Match vendor scp_helper.c:356: clear stale SCP2SPM wakeup. */
		writel(0xff, scp->cfg + SCP_TO_SPM_REG);
		blocking_notifier_call_chain(&rm6785_scp_notifier_list,
					     RM6785_SCP_EVENT_READY, NULL);
	}
}

static void rm6785_scp_err_info_ipi(int id, void *data, unsigned int len)
{
	if (!g_scp)
		return;
	dev_warn(g_scp->dev, "SCP_ERROR_INFO IPI received (len=%u)\n", len);
}

static void rm6785_scp_snapshot_log(struct rm6785_scp *scp)
{
	u32 ofs = scp->log_info.scp_log_buf_addr;
	u32 maxlen = scp->log_info.scp_log_buf_maxlen;
	u32 len, i;

	if (!ofs || !maxlen || ofs >= scp->sram_size)
		return;
	len = min_t(u32, maxlen, sizeof(scp->raw_log) - 1);
	if (ofs + len > scp->sram_size)
		len = scp->sram_size - ofs;
	scp_read_words(scp->raw_log, scp->sram + ofs, len);
	for (i = 0; i < len; i++) {
		u8 c = scp->raw_log[i];

		if (c == '\r' || c == '\n')
			scp->scp_log_snap[i] = '|';
		else if (c >= 0x20 && c < 0x7f)
			scp->scp_log_snap[i] = (char)c;
		else
			scp->scp_log_snap[i] = '.';
	}
	scp->scp_log_snap[len] = '\0';
}

struct scp_log_ctrl_s {
	u32 base;
	u32 size;
	u32 enable;
	u32 info_ofs;
	u32 buff_ofs;
	u32 buff_size;
};

#define SCP_PLT_LOG_ENABLE		0x504c5402U

static void rm6785_scp_init_log_ctrl(struct rm6785_scp *scp)
{
	struct scp_log_ctrl_s *ctl;
	u32 *buf_info;

	if (!scp->log_virt || scp->log_size < 0x100)
		return;
	ctl = scp->log_virt;
	ctl->base = SCP_PLT_LOG_ENABLE;
	ctl->size = sizeof(*ctl);
	ctl->enable = 1;
	ctl->info_ofs = sizeof(*ctl);
	ctl->buff_ofs = 0x20;
	ctl->buff_size = scp->log_size - 0x20;
	buf_info = (u32 *)((u8 *)scp->log_virt + ctl->info_ofs);
	buf_info[0] = 0;
	buf_info[1] = 0;
	dma_wmb();
	dsb(sy);
}

static void rm6785_scp_logger_init_ipi(int id, void *data, unsigned int len)
{
	struct rm6785_scp *scp = g_scp;
	struct scp_log_info_st *info = data;

	if (!scp || len < sizeof(*info)) {
		if (scp)
			dev_warn(scp->dev, "LOGGER_INIT_A bad len=%u\n", len);
		return;
	}

	scp->log_info = *info;
	dev_info(scp->dev,
		 "LOGGER_INIT_A: dram_ofs=%#x buf=%#x start=%#x end=%#x max=%#x log_pa=%pa\n",
		 info->scp_log_dram_addr, info->scp_log_buf_addr,
		 info->scp_log_start_addr, info->scp_log_end_addr,
		 info->scp_log_buf_maxlen, &scp->log_phys);

	if (scp->log_phys && info->scp_log_dram_addr <= scp->sram_size - 4) {
		rm6785_scp_init_log_ctrl(scp);
		writel((u32)scp->log_phys, scp->sram + info->scp_log_dram_addr);
		dsb(sy);
		scp->logger_inited = true;
	}
}

static void rm6785_scp_sensor_log_ipi(int id, void *data, unsigned int len)
{
	u8 *b = data;

	if (!g_scp)
		return;
	dev_info_ratelimited(g_scp->dev,
			     "IPI_SENSOR rx: len=%u type=%u action=%u w2=%#x\n",
			     len, len > 0 ? b[0] : 0, len > 1 ? b[1] : 0,
			     len >= 8 ? *(u32 *)(b + 4) : 0);
}

static irqreturn_t rm6785_scp_irq_thread(int irq, void *dev_id)
{
	struct rm6785_scp *scp = dev_id;
	u32 status = readl(scp->cfg + SCP_A_TO_HOST_REG);

	if (status & SCP_IRQ_WDT) {
		scp->wdt_fired = true;
		scp->wdt_status = status;
		scp->wdt_reg = readl(scp->cfg + SCP_A_WDT_REG);
		scp->wdt_pc = readl(scp->cfg + SCP_A_DEBUG_PC_REG);
		scp->wdt_lr = readl(scp->cfg + SCP_A_DEBUG_LR_REG);
		scp->wdt_sp = readl(scp->cfg + SCP_A_DEBUG_SP_REG);
		scp->wdt_slp = readl(scp->cfg + SCP_SLEEP_STATUS_REG);
		scp->wdt_clk_sw = readl(scp->clkctrl + SCP_CLK_SW_SEL);
		dev_err(scp->dev, "SCP WDT interrupt (status=%#x) - holding SCP in reset\n", status);
		rm6785_scp_dump_regs(scp, "wdt");
		rm6785_scp_snapshot_log(scp);
		if (scp->scp_log_snap[0])
			dev_err(scp->dev, "SCP_LOG: %s\n", scp->scp_log_snap);
		writel(0, scp->cfg + SCP_CFG_SW_RSTN);
		dsb(sy);
		writel(SCP_IRQ_WDT, scp->cfg + SCP_A_TO_HOST_REG);
		disable_irq_nosync(scp->irq);
		return IRQ_HANDLED;
	}

	if (status & SCP_IRQ_SCP2HOST) {
		u32 id = readl(&scp->rcv_obj->id);
		u32 len = readl(&scp->rcv_obj->len);

		scp->irq_count++;
		scp->last_ipi_id = id;
		scp->last_ipi_len = len;
		if (id > 0 && id < RM6785_SCP_NR_IPI && len <= SCP_SHARE_PAYLOAD_SIZE) {
			rm6785_scp_ipi_handler_t handler = scp->ipi[id].handler;

			if (handler) {
				scp_read_words(scp->recv_buf, scp->rcv_obj->share_buf, len);
				scp->ipi[id].recv_count++;
				handler(id, scp->recv_buf, len);
			} else {
				dev_info_ratelimited(scp->dev,
						     "unhandled SCP IPI id=%u len=%u\n", id, len);
			}
			writel(BIT(SCP_A_IPI_AWAKE_NUM), scp->cfg + SCP_GIPC_IN_REG);
		} else {
			dev_warn_ratelimited(scp->dev,
					     "abnormal SCP IPI id=%u len=%u\n", id, len);
		}

		writel(0x1, scp->cfg + SCP_TO_SPM_REG);
		writel(SCP_IRQ_SCP2HOST, scp->cfg + SCP_A_TO_HOST_REG);
	}

	return IRQ_HANDLED;
}

static void rm6785_scp_check_work(struct work_struct *work)
{
	struct rm6785_scp *scp = container_of(work, struct rm6785_scp, check_work.work);

	if (!READ_ONCE(scp->ready))
		rm6785_scp_dump_regs(scp, "ready-timeout");
}

static void rm6785_scp_enable_sram(struct rm6785_scp *scp)
{
	u32 reg_temp;

	if (scp->infracfg) {
		regmap_write(scp->infracfg, INFRA_MODULE_RST_SET, SCP_SYS_RESET_BITS);
		udelay(50);
		regmap_write(scp->infracfg, INFRA_MODULE_RST_CLR, SCP_SYS_RESET_BITS);
		udelay(50);
	}
	for (reg_temp = 0xffffffffU; reg_temp != 0;) {
		reg_temp >>= 1;
		writel(reg_temp, scp->clkctrl + SCP_SRAM_PDN);
	}
	writel(0, scp->clkctrl + SCP_CLK_CTRL_L1_SRAM_PD);
	writel(0, scp->clkctrl + SCP_CLK_CTRL_TCM_TAIL_SRAM_PD);
	if (scp->l1c) {
		/*
		 * Configure IL1C (0x105d4000) and DL1C (0x105d7000) to cache
		 * 0x00100000..0x00200000 (ap_dram_start) so SCP's L1C_INVL
		 * cache-op during dram_copy does not stall the SCP APB/AXI bus.
		 */
		writel(0x00100100, scp->l1c + 0x2000);
		writel(0x00200000, scp->l1c + 0x2040);
		writel(0x1, scp->l1c + 0x002c);
		writel(0x101, scp->l1c + 0x0000);
		writel(0x00100100, scp->l1c + 0x5000);
		writel(0x00200000, scp->l1c + 0x5040);
		writel(0x1, scp->l1c + 0x302c);
		writel(0x101, scp->l1c + 0x3000);
	}
}

struct scp_mkimg_hdr {
	__le32 magic;
	__le32 dsize;
	char name[32];
};

static bool scp_find_mkimg(const u8 *buf, size_t len, const char *target,
			   const u8 **data_out, u32 *size_out)
{
	size_t off = 0;

	while (off + SCP_MKIMG_HDR_SIZE <= len) {
		const struct scp_mkimg_hdr *h = (const void *)(buf + off);
		u32 magic = le32_to_cpu(h->magic);
		u32 dsize = le32_to_cpu(h->dsize);

		if (magic == SCP_MKIMG_MAGIC && dsize <= len - off - SCP_MKIMG_HDR_SIZE) {
			if (!strncmp(h->name, target, 32)) {
				*data_out = buf + off + SCP_MKIMG_HDR_SIZE;
				*size_out = dsize;
				return true;
			}
			off = (off + SCP_MKIMG_HDR_SIZE + dsize + 15) & ~15UL;
			continue;
		}
		off += 16;
	}
	return false;
}

static void rm6785_scp_load_work(struct work_struct *work)
{
	struct rm6785_scp *scp = container_of(work, struct rm6785_scp, load_work.work);
	const u8 *ldr_data = NULL, *fw_data = NULL, *drm_data = NULL;
	u32 ldr_sz = 0, fw_sz = 0, drm_sz = 0;
	struct file *f;
	loff_t pos = 0;
	u8 *buf = NULL;
	ssize_t n;
	size_t pool_sz = SCP_FW_POOL_SIZE;
	const size_t read_sz = SZ_2M;

	if (scp->reset_released || scp->fw_loaded)
		return;

	f = filp_open("/dev/block/by-name/scp1", O_RDONLY, 0);
	if (IS_ERR(f)) {
		if (++scp->load_tries <= 30) {
			schedule_delayed_work(&scp->load_work, msecs_to_jiffies(1000));
			return;
		}
		dev_warn(scp->dev, "failed to open scp1 after %d tries: %ld\n",
			 scp->load_tries, PTR_ERR(f));
		return;
	}

	buf = kvmalloc(read_sz, GFP_KERNEL);
	if (!buf) {
		filp_close(f, NULL);
		return;
	}

	n = kernel_read(f, buf, read_sz, &pos);
	filp_close(f, NULL);
	if (n < SCP_MKIMG_HDR_SIZE) {
		dev_err(scp->dev, "short read from scp1: %zd\n", n);
		kvfree(buf);
		return;
	}

	if (!scp_find_mkimg(buf, n, "tinysys-loader-CM4_A", &ldr_data, &ldr_sz) ||
	    !scp_find_mkimg(buf, n, "tinysys-scp-CM4_A", &fw_data, &fw_sz) ||
	    !scp_find_mkimg(buf, n, "tinysys-scp-CM4_A_dram", &drm_data, &drm_sz)) {
		dev_err(scp->dev, "missing MKIMG sections in scp1 (ldr=%u fw=%u drm=%u)\n",
			ldr_sz, fw_sz, drm_sz);
		kvfree(buf);
		return;
	}

	if (ldr_sz > SCP_A_SHARE_BUF_OFFSET || fw_sz > SCP_FW_OFS_DRAM ||
	    drm_sz > (SCP_FW_OFS_DRAM_BAK - SCP_FW_OFS_DRAM)) {
		dev_err(scp->dev, "scp1 section too large (ldr=%#x fw=%#x drm=%#x)\n",
			ldr_sz, fw_sz, drm_sz);
		kvfree(buf);
		return;
	}

	if (scp->share_virt && scp->share_size < pool_sz) {
		if (scp->share_is_dma)
			dma_free_coherent(scp->dev, scp->share_size,
					  scp->share_virt, scp->share_phys);
		else
			memunmap(scp->share_virt);
		scp->share_virt = NULL;
		scp->sens_virt = NULL;
		scp->log_virt = NULL;
	}

	if (!scp->share_virt) {
		dma_addr_t dma_addr;

		if (dma_set_mask_and_coherent(scp->dev, DMA_BIT_MASK(32))) {
			dev_err(scp->dev, "32-bit DMA mask failed\n");
			kvfree(buf);
			return;
		}
		scp->share_virt = dma_alloc_coherent(scp->dev, pool_sz,
						     &dma_addr, GFP_KERNEL);
		if (!scp->share_virt) {
			dev_err(scp->dev, "4MB coherent alloc failed\n");
			kvfree(buf);
			return;
		}
		scp->share_phys = dma_addr;
		scp->share_size = pool_sz;
		scp->share_is_dma = true;
	}

	memset(scp->share_virt, 0, scp->share_size);
	memcpy(scp->share_virt, fw_data, fw_sz);
	if (scp->pre_oppo_info[2] >= 0x40000000U &&
	    scp->pre_oppo_info[2] < 0xc0000000U) {
		void *dptr = memremap(scp->pre_oppo_info[2], SZ_64K, MEMREMAP_WC);

		if (dptr) {
			u32 *w = dptr;
			int k;

			for (k = 0; k < 8; k++)
				scp->data_peek[k] = READ_ONCE(w[k]);
			dev_info(scp->dev,
				 "oppo data @ %#x: %#x %#x %#x %#x %#x %#x %#x %#x\n",
				 scp->pre_oppo_info[2],
				 scp->data_peek[0], scp->data_peek[1],
				 scp->data_peek[2], scp->data_peek[3],
				 scp->data_peek[4], scp->data_peek[5],
				 scp->data_peek[6], scp->data_peek[7]);
			if (scp->data_peek[0] == 0x37847857U) {
				memcpy((u8 *)scp->share_virt + (0x5fecc - SCP_RTOS_START),
				       dptr, 0x1134);
				scp->data_copied = 0x1134;
				dev_info(scp->dev, "copied 0x1134-byte sensor table from %#x to fw+0x5f6cc\n",
					 scp->pre_oppo_info[2]);
			}
			memunmap(dptr);
		}
	}
	memcpy((u8 *)scp->share_virt + SCP_FW_OFS_DRAM, drm_data, drm_sz);
	memcpy((u8 *)scp->share_virt + SCP_FW_OFS_DRAM_BAK, drm_data, drm_sz);
	scp->sens_phys = scp->share_phys + SCP_FW_OFS_SENS;
	scp->sens_virt = (u8 *)scp->share_virt + SCP_FW_OFS_SENS;
	scp->sens_size = SCP_SENS_MEM_SIZE;
	scp->log_phys = scp->share_phys + SCP_FW_OFS_LOG;
	scp->log_virt = (u8 *)scp->share_virt + SCP_FW_OFS_LOG;
	scp->log_size = SCP_FW_LOG_SIZE;
	rm6785_scp_init_log_ctrl(scp);

	memset(&scp->region_info, 0, sizeof(scp->region_info));
	scp->region_info.ap_loader_start = (u32)scp->share_phys;
	scp->region_info.ap_loader_size = ALIGN(ldr_sz, 4);
	scp->region_info.ap_firmware_start = (u32)scp->share_phys;
	scp->region_info.ap_firmware_size = min_t(u32, ALIGN(fw_sz, 4), SCP_FW_SRAM_COPY_SIZE);
	scp->region_info.ap_dram_start = (u32)(scp->share_phys + SCP_FW_OFS_DRAM);
	scp->region_info.ap_dram_size = ALIGN(drm_sz, 4);
	scp->region_info.ap_dram_backup_start = (u32)(scp->share_phys + SCP_FW_OFS_DRAM_BAK);
	scp->region_info.struct_size = sizeof(scp->region_info);
	scp->region_info.il1c_con = 0x101;
	scp->region_info.dl1c_con = 0x101;

	dev_info(scp->dev,
		 "loaded scp1: pool=%pa/%#zx ldr=%#x fw=%#x(copy=%#x) drm=%#x sens=%pa log=%pa\n",
		 &scp->share_phys, scp->share_size,
		 ldr_sz, fw_sz, scp->region_info.ap_firmware_size, drm_sz,
		 &scp->sens_phys, &scp->log_phys);

	writel(0, scp->cfg + SCP_CFG_SW_RSTN);
	dsb(sy);
	rm6785_scp_enable_sram(scp);
	scp_zero_words(scp->sram, SCP_RTOS_START);
	/* Copy loader payload (up to 0x400 so region_info stays intact). */
	scp_write_words(scp->sram, ldr_data, min_t(u32, ALIGN(ldr_sz, 4), SCP_REGION_INFO_OFFSET));
	kvfree(buf);
	buf = NULL;
	scp_write_words(scp->sram + SCP_REGION_INFO_OFFSET, &scp->region_info,
			sizeof(scp->region_info));
	if (scp->pre_oppo_info[0] || scp->pre_oppo_info[2])
		scp_write_words(scp->sram + 0x444, scp->pre_oppo_info,
				sizeof(scp->pre_oppo_info));
	if (scp->data_copied)
		scp_write_words(scp->sram + 0x5fecc,
				(u8 *)scp->share_virt + (0x5fecc - SCP_RTOS_START),
				scp->data_copied);
	scp_zero_words(scp->send_obj, SCP_SHARE_BUF_SIZE);
	writel(SCP_IRQ_SCP2HOST, scp->cfg + SCP_A_TO_HOST_REG);
	dma_wmb();
	dsb(sy);

	dev_info(scp->dev, "verify sram: w0=%#x rinfo=%#x/%#x/%#x sram_pdn=%#x clk_sw=%#x\n",
		 readl(scp->sram),
		 readl(scp->sram + SCP_REGION_INFO_OFFSET),
		 readl(scp->sram + SCP_REGION_INFO_OFFSET + 8),
		 readl(scp->sram + SCP_REGION_INFO_OFFSET + 12),
		 readl(scp->clkctrl + SCP_SRAM_PDN),
		 readl(scp->clkctrl + SCP_CLK_SW_SEL));

	scp->fw_loaded = true;
	scp->reset_released = true;
	writel(1, scp->cfg + SCP_CFG_SW_RSTN);
	dsb(sy);
	dev_info(scp->dev, "SCP released from reset (in-kernel scp1 load)\n");
	schedule_delayed_work(&scp->check_work, msecs_to_jiffies(2500));
}

static int rm6785_scp_setup_share_mem(struct rm6785_scp *scp)
{
	struct device_node *rmem_np;
	struct reserved_mem *rmem;

	rmem_np = of_parse_phandle(scp->dev->of_node, "memory-region", 0);
	if (rmem_np) {
		rmem = of_reserved_mem_lookup(rmem_np);
		of_node_put(rmem_np);
		if (rmem && rmem->size >= SCP_SENS_MEM_SIZE &&
		    rmem->base > 0 && rmem->base < 0x90000000ULL) {
			scp->share_phys = rmem->base;
			scp->share_size = rmem->size;
			scp->share_virt = memremap(rmem->base, rmem->size, MEMREMAP_WC);
			if (scp->share_virt) {
				scp->sens_phys = scp->share_phys;
				scp->sens_virt = scp->share_virt;
				scp->sens_size = SCP_SENS_MEM_SIZE;
				memset(scp->sens_virt, 0, scp->sens_size);
				if (scp->share_size >= SCP_SENS_MEM_SIZE + SCP_LOG_MEM_SIZE) {
					scp->log_phys = scp->share_phys + SCP_SENS_MEM_SIZE;
					scp->log_virt = (u8 *)scp->share_virt + SCP_SENS_MEM_SIZE;
					scp->log_size = SCP_LOG_MEM_SIZE;
					memset(scp->log_virt, 0, scp->log_size);
				}
				dev_info(scp->dev,
					 "reserved share mem: pa=%pa size=%#zx sens_size=%#zx log_pa=%pa/%#zx\n",
					 &scp->share_phys, scp->share_size, scp->sens_size,
					 &scp->log_phys, scp->log_size);
				return 0;
			}
		}
		dev_warn(scp->dev, "reserved-memory unusable, falling back to dma_alloc\n");
	}

	if (!dma_set_mask_and_coherent(scp->dev, DMA_BIT_MASK(32))) {
		dma_addr_t dma_addr;

		scp->share_virt = dma_alloc_coherent(scp->dev, SCP_SENS_MEM_SIZE,
						     &dma_addr, GFP_KERNEL);
		if (scp->share_virt) {
			scp->share_phys = dma_addr;
			scp->share_size = SCP_SENS_MEM_SIZE;
			scp->share_is_dma = true;
			scp->sens_phys = dma_addr;
			scp->sens_virt = scp->share_virt;
			scp->sens_size = SCP_SENS_MEM_SIZE;
			dev_info(scp->dev,
				 "dma share mem: pa=%pa size=%#zx\n",
				 &scp->sens_phys, scp->sens_size);
			return 0;
		}
	}

	dev_warn(scp->dev, "no share memory allocated for sensors\n");
	return 0;
}

static ssize_t debug_info_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct rm6785_scp *scp = dev_get_drvdata(dev);
	int n = 0;

	if (!scp)
		return 0;

	n += sysfs_emit_at(buf, n,
			   "released=%d ready=%d fw_loaded=%d logger=%d wdt=%d irq_cnt=%u last_ipi=%u/%u\n",
			   scp->reset_released, READ_ONCE(scp->ready),
			   scp->fw_loaded, scp->logger_inited, scp->wdt_fired,
			   scp->irq_count, scp->last_ipi_id, scp->last_ipi_len);
	n += sysfs_emit_at(buf, n,
			   "share=%pa/%#zx is_dma=%d sens=%pa/%#zx log=%pa/%#zx\n",
			   &scp->share_phys, scp->share_size, scp->share_is_dma,
			   &scp->sens_phys, scp->sens_size,
			   &scp->log_phys, scp->log_size);
	n += sysfs_emit_at(buf, n,
			   "region: ldr=%#x/%#x fw=%#x/%#x dram=%#x/%#x bak=%#x\n",
			   scp->region_info.ap_loader_start,
			   scp->region_info.ap_loader_size,
			   scp->region_info.ap_firmware_start,
			   scp->region_info.ap_firmware_size,
			   scp->region_info.ap_dram_start,
			   scp->region_info.ap_dram_size,
			   scp->region_info.ap_dram_backup_start);
	n += sysfs_emit_at(buf, n,
			   "oppo_info: prj=%u pcb=%u data=%#x copied=%#x smagic=%#x [%#x %#x %#x %#x] pre_l1c=%#x pre_pdn=%#x\n",
			   scp->pre_oppo_info[0], scp->pre_oppo_info[1],
			   scp->pre_oppo_info[2], scp->data_copied,
			   scp->pre_sensor_magic,
			   scp->pre_sensor_w[0], scp->pre_sensor_w[1],
			   scp->pre_sensor_w[2], scp->pre_sensor_w[3],
			   scp->pre_l1c_con, scp->pre_sram_pdn);
	n += sysfs_emit_at(buf, n,
			   "data_peek: %#x %#x %#x %#x %#x %#x %#x %#x\n",
			   scp->data_peek[0], scp->data_peek[1],
			   scp->data_peek[2], scp->data_peek[3],
			   scp->data_peek[4], scp->data_peek[5],
			   scp->data_peek[6], scp->data_peek[7]);
	n += sysfs_emit_at(buf, n,
			   "ipi: rdy_rx=%u sens_rx=%u/%u chre_rx=%u/%u chrex_rx=%u/%u\n",
			   scp->ipi[RM6785_IPI_SCP_A_READY].recv_count,
			   scp->ipi[RM6785_IPI_SENSOR].send_count,
			   scp->ipi[RM6785_IPI_SENSOR].recv_count,
			   scp->ipi[RM6785_IPI_CHRE].send_count,
			   scp->ipi[RM6785_IPI_CHRE].recv_count,
			   scp->ipi[RM6785_IPI_CHREX].send_count,
			   scp->ipi[RM6785_IPI_CHREX].recv_count);
	if (scp->wdt_fired)
		n += sysfs_emit_at(buf, n,
				   "wdt: st=%#x reg=%#x pc=%#x lr=%#x sp=%#x slp=%#x clk_sw=%#x\n",
				   scp->wdt_status, scp->wdt_reg, scp->wdt_pc,
				   scp->wdt_lr, scp->wdt_sp, scp->wdt_slp,
				   scp->wdt_clk_sw);
	if (scp->scp_log_snap[0])
		n += sysfs_emit_at(buf, n, "scp_log: %s\n", scp->scp_log_snap);
	if (scp->logger_inited && scp->log_virt && scp->log_size >= 0x100) {
		u32 *bi = (u32 *)((u8 *)scp->log_virt + 0x18);
		u32 wp = READ_ONCE(bi[1]);
		u32 maxl = scp->log_size - 0x20;
		u32 avail = min_t(u32, wp, 3000);

		if (wp <= maxl && avail > 0) {
			u8 *rb = (u8 *)scp->log_virt + 0x20;
			u32 start = wp > 3000 ? wp - 3000 : 0;
			u32 i;

			n += sysfs_emit_at(buf, n, "dram_log(wp=%u,from=%u): ", wp, start);
			for (i = 0; i < avail && n < PAGE_SIZE - 4; i++) {
				u8 c = rb[start + i];

				if (c == '\r' || c == '\n')
					buf[n++] = '|';
				else if (c >= 0x20 && c < 0x7f)
					buf[n++] = (char)c;
				else
					buf[n++] = '.';
			}
			buf[n++] = '\n';
		}
	}
	return n;
}
static DEVICE_ATTR_RO(debug_info);

static int rm6785_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rm6785_scp *scp;
	struct resource *res;
	int ret;

	dev_info(dev, "probe start (call=%d)\n", ++g_probe_calls);
	g_probe_stage = "alloc";

	scp = devm_kzalloc(dev, sizeof(*scp), GFP_KERNEL);
	if (!scp) {
		g_probe_err = -ENOMEM;
		return -ENOMEM;
	}

	scp->dev = dev;
	mutex_init(&scp->ipi_lock);
	spin_lock_init(&scp->awake_lock);
	INIT_DELAYED_WORK(&scp->check_work, rm6785_scp_check_work);
	INIT_DELAYED_WORK(&scp->load_work, rm6785_scp_load_work);
	platform_set_drvdata(pdev, scp);

	g_probe_stage = "ioremap-sram";
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	scp->sram = devm_ioremap_resource(dev, res);
	if (IS_ERR(scp->sram)) {
		g_probe_err = PTR_ERR(scp->sram);
		return g_probe_err;
	}
	scp->sram_size = resource_size(res);

	g_probe_stage = "ioremap-cfg";
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "cfg");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	scp->cfg = devm_ioremap_resource(dev, res);
	if (IS_ERR(scp->cfg)) {
		g_probe_err = PTR_ERR(scp->cfg);
		return g_probe_err;
	}

	g_probe_stage = "ioremap-clkctrl";
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "clkctrl");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	scp->clkctrl = devm_ioremap_resource(dev, res);
	if (IS_ERR(scp->clkctrl)) {
		g_probe_err = PTR_ERR(scp->clkctrl);
		return g_probe_err;
	}

	g_probe_stage = "ioremap-l1c";
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "l1c");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		scp->l1c = devm_ioremap_resource(dev, res);
		if (IS_ERR(scp->l1c)) {
			dev_warn(dev, "l1c ioremap failed: %ld\n", PTR_ERR(scp->l1c));
			scp->l1c = NULL;
		}
	}

	g_probe_stage = "clks";

	scp->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(scp->infracfg)) {
		dev_warn(dev, "no infracfg syscon: %ld\n", PTR_ERR(scp->infracfg));
		scp->infracfg = NULL;
	}

	scp->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,topckgen");
	if (IS_ERR(scp->topckgen))
		scp->topckgen = NULL;

	scp->clk_main = devm_clk_get_optional(dev, "main");
	if (IS_ERR(scp->clk_main))
		return dev_err_probe(dev, PTR_ERR(scp->clk_main), "get main clk failed\n");

	scp->clk_infra = devm_clk_get_optional(dev, "infra");
	if (IS_ERR(scp->clk_infra))
		return dev_err_probe(dev, PTR_ERR(scp->clk_infra), "get infra clk failed\n");

	dev_info(dev, "step 1: enabling clocks\n");
	ret = clk_prepare_enable(scp->clk_infra);
	if (ret)
		dev_warn(dev, "enable infra clk failed: %d\n", ret);

	ret = clk_prepare_enable(scp->clk_main);
	if (ret)
		dev_warn(dev, "enable main clk failed: %d\n", ret);
	dev_info(dev, "step 2: clocks enabled (main=%lu Hz)\n",
		 scp->clk_main ? clk_get_rate(scp->clk_main) : 0UL);

	scp->irq = platform_get_irq(pdev, 0);
	if (scp->irq < 0)
		return scp->irq;

	dev_info(dev, "step 3: reading clkctrl/cfg/l1c\n");
	scp->pre_rstn = readl(scp->cfg + SCP_CFG_SW_RSTN);
	scp->pre_reboot = readl(scp->cfg + SCP_GPR_CM4_A_REBOOT);
	scp->pre_slp = readl(scp->cfg + SCP_SLEEP_STATUS_REG);
	scp->pre_clk_sw = readl(scp->clkctrl + SCP_CLK_SW_SEL);
	scp->pre_clk_en = readl(scp->clkctrl + SCP_CLK_ENABLE);
	scp->pre_sram_pdn = readl(scp->clkctrl + SCP_SRAM_PDN);
	scp->pre_l1c_con = scp->l1c ? readl(scp->l1c) : 0;
	if (scp->topckgen)
		regmap_read(scp->topckgen, TOP_CK_CFG_0, &scp->pre_ck0);
	rm6785_scp_dump_regs(scp, "pre-sram");

	dev_info(dev, "step 4: reading region_info from sram+0x400\n");
	scp_read_words(&scp->region_info, scp->sram + SCP_REGION_INFO_OFFSET,
		       sizeof(scp->region_info));
	scp_read_words(scp->pre_oppo_info, scp->sram + 0x444,
		       sizeof(scp->pre_oppo_info));
	if (scp->sram_size >= 0x5ff00) {
		scp->pre_sensor_magic = readl(scp->sram + 0x5fecc);
		scp_read_words(scp->pre_sensor_w, scp->sram + 0x5fed0,
			       sizeof(scp->pre_sensor_w));
	}
	dev_info(dev, "oppo_info: prj=%u pcb=%u data=%#x smagic=%#x [%#x %#x %#x %#x]\n",
		 scp->pre_oppo_info[0], scp->pre_oppo_info[1],
		 scp->pre_oppo_info[2], scp->pre_sensor_magic,
		 scp->pre_sensor_w[0], scp->pre_sensor_w[1],
		 scp->pre_sensor_w[2], scp->pre_sensor_w[3]);

	dev_info(dev,
		 "region_info: loader=%#x/%#x fw=%#x/%#x dram=%#x/%#x backup=%#x struct=%u il1c=%#x dl1c=%#x scpctl=%#x params=%#x\n",
		 scp->region_info.ap_loader_start,
		 scp->region_info.ap_loader_size,
		 scp->region_info.ap_firmware_start,
		 scp->region_info.ap_firmware_size,
		 scp->region_info.ap_dram_start,
		 scp->region_info.ap_dram_size,
		 scp->region_info.ap_dram_backup_start,
		 scp->region_info.struct_size,
		 scp->region_info.il1c_con,
		 scp->region_info.dl1c_con,
		 scp->region_info.scpctl,
		 scp->region_info.ap_params_start);

	dev_info(dev, "step 5: setup share mem\n");
	rm6785_scp_setup_share_mem(scp);

	dev_info(dev, "step 6: zeroing send_obj at sram+%#x\n",
		 SCP_A_SHARE_BUF_OFFSET + SCP_SHARE_BUF_SIZE);
	scp->rcv_obj = scp->sram + SCP_A_SHARE_BUF_OFFSET;
	scp->send_obj = scp->rcv_obj + 1;
	scp_zero_words(scp->send_obj, SCP_SHARE_BUF_SIZE);

	g_scp = scp;
	rm6785_scp_ipi_register(RM6785_IPI_SCP_A_READY, rm6785_scp_ready_ipi, "scp_A_ready");
	rm6785_scp_ipi_register(RM6785_IPI_LOGGER_INIT_A, rm6785_scp_logger_init_ipi, "logger_init");
	rm6785_scp_ipi_register(RM6785_IPI_SENSOR, rm6785_scp_sensor_log_ipi, "sensor_log");
	rm6785_scp_ipi_register(RM6785_IPI_SCP_ERROR_INFO, rm6785_scp_err_info_ipi, "scp_err_info");

	/* Clear stale IPC2HOST interrupt before requesting IRQ. */
	writel(SCP_IRQ_SCP2HOST, scp->cfg + SCP_A_TO_HOST_REG);

	ret = devm_request_threaded_irq(dev, scp->irq, NULL, rm6785_scp_irq_thread,
					IRQF_ONESHOT, "rm6785-scp-ipc", scp);
	if (ret) {
		dev_err(dev, "request irq %d failed: %d\n", scp->irq, ret);
		g_scp = NULL;
		return ret;
	}

	device_create_file(dev, &dev_attr_debug_info);

	if (scp->region_info.struct_size == sizeof(scp->region_info) &&
	    scp->region_info.ap_loader_size > 0 &&
	    scp->region_info.ap_loader_size < SZ_1M &&
	    scp->region_info.ap_firmware_size > 0) {
		dev_info(dev, "step 7: releasing LK-preloaded SCP from reset (clk=%lu Hz)\n",
			 scp->clk_main ? clk_get_rate(scp->clk_main) : 0UL);
		writel(1, scp->cfg + SCP_CFG_SW_RSTN);
		dsb(sy);
		scp->reset_released = true;
		schedule_delayed_work(&scp->check_work, msecs_to_jiffies(2500));
	} else {
		dev_info(dev, "LK did not preload SCP region_info; scheduling scp1 load\n");
		schedule_delayed_work(&scp->load_work, msecs_to_jiffies(3000));
	}

	g_probe_stage = "done";
	g_probe_err = 0;
	return 0;
}

static void rm6785_scp_remove(struct platform_device *pdev)
{
	struct rm6785_scp *scp = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_debug_info);
	cancel_delayed_work_sync(&scp->load_work);
	cancel_delayed_work_sync(&scp->check_work);
	if (scp->share_virt) {
		if (scp->share_is_dma)
			dma_free_coherent(scp->dev, scp->share_size,
					  scp->share_virt, scp->share_phys);
		else
			memunmap(scp->share_virt);
	}
	g_scp = NULL;
}

static const struct of_device_id rm6785_scp_of_match[] = {
	{ .compatible = "mediatek,mt6785-scp" },
	{ }
};
MODULE_DEVICE_TABLE(of, rm6785_scp_of_match);

static void rm6785_scp_shutdown(struct platform_device *pdev)
{
	struct rm6785_scp *scp = platform_get_drvdata(pdev);

	if (!scp)
		return;

	dev_info(scp->dev,
		 "SUMMARY: released=%d ready=%d logger=%d wdt=%d irq_cnt=%u last_ipi=%u/%u share=%pa/%#zx\n",
		 scp->reset_released, scp->ready, scp->logger_inited, scp->wdt_fired,
		 scp->irq_count, scp->last_ipi_id, scp->last_ipi_len,
		 &scp->sens_phys, scp->sens_size);
	if (scp->wdt_fired) {
		dev_info(scp->dev,
			 "SUMMARY wdt: status=%#x wdt=%#x pc=%#x lr=%#x sp=%#x slp=%#x clk_sw=%#x\n",
			 scp->wdt_status, scp->wdt_reg, scp->wdt_pc,
			 scp->wdt_lr, scp->wdt_sp, scp->wdt_slp, scp->wdt_clk_sw);
		if (scp->scp_log_snap[0])
			dev_info(scp->dev, "SUMMARY scp_log: %s\n", scp->scp_log_snap);
	}
	dev_info(scp->dev,
		 "SUMMARY region: loader=%#x/%#x fw=%#x/%#x dram=%#x/%#x struct=%u il1c=%#x dl1c=%#x scpctl=%#x\n",
		 scp->region_info.ap_loader_start,
		 scp->region_info.ap_loader_size,
		 scp->region_info.ap_firmware_start,
		 scp->region_info.ap_firmware_size,
		 scp->region_info.ap_dram_start,
		 scp->region_info.ap_dram_size,
		 scp->region_info.struct_size,
		 scp->region_info.il1c_con,
		 scp->region_info.dl1c_con,
		 scp->region_info.scpctl);
	dev_info(scp->dev,
		 "SUMMARY pre: rstn=%#x reboot=%#x slp=%#x clk_sw=%#x clk_en=%#x sram_pdn=%#x l1c=%#x ck0=%#x\n",
		 scp->pre_rstn, scp->pre_reboot, scp->pre_slp,
		 scp->pre_clk_sw, scp->pre_clk_en, scp->pre_sram_pdn,
		 scp->pre_l1c_con, scp->pre_ck0);
	rm6785_scp_dump_regs(scp, "shutdown");
}

static int rm6785_scp_suspend_noirq(struct device *dev)
{
	struct rm6785_scp *scp = dev_get_drvdata(dev);
	u32 to_spm, to_host;

	if (!scp || !scp->cfg)
		return 0;

	to_spm = readl(scp->cfg + SCP_TO_SPM_REG);
	to_host = readl(scp->cfg + SCP_A_TO_HOST_REG);
	if (to_spm || to_host)
		dev_info_ratelimited(dev,
				     "suspend_noirq: SCP_TO_SPM=%#x TO_HOST=%#x\n",
				     to_spm, to_host);
	writel(0xff, scp->cfg + SCP_TO_SPM_REG);
	return 0;
}

static const struct dev_pm_ops rm6785_scp_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(rm6785_scp_suspend_noirq, NULL)
};

static struct platform_driver rm6785_scp_driver = {
	.probe = rm6785_scp_probe,
	.remove = rm6785_scp_remove,
	.shutdown = rm6785_scp_shutdown,
	.driver = {
		.name = "rm6785-scp",
		.of_match_table = rm6785_scp_of_match,
		.pm = pm_sleep_ptr(&rm6785_scp_pm_ops),
	},
};
static int rm6785_scp_reboot_nb(struct notifier_block *nb, unsigned long action,
				  void *data)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-scp");
	const char *status = np ? of_get_property(np, "status", NULL) : NULL;

	pr_info("REBOOT SUMMARY: node=%s avail=%d status='%s' calls=%d stage=%s err=%d g_scp=%d\n",
		np ? np->full_name : "MISSING",
		np ? of_device_is_available(np) : 0,
		status ? status : "(none)",
		g_probe_calls, g_probe_stage, g_probe_err, !!g_scp);
	of_node_put(np);
	return NOTIFY_DONE;
}

static struct notifier_block rm6785_scp_reboot_notifier = {
	.notifier_call = rm6785_scp_reboot_nb,
};

static int __init rm6785_scp_init(void)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-scp");
	const char *status = np ? of_get_property(np, "status", NULL) : NULL;

	pr_info("init: node=%s avail=%d status='%s'\n",
		np ? np->full_name : "MISSING",
		np ? of_device_is_available(np) : 0,
		status ? status : "(none)");
	of_node_put(np);
	register_reboot_notifier(&rm6785_scp_reboot_notifier);
	return platform_driver_register(&rm6785_scp_driver);
}
module_init(rm6785_scp_init);

static void __exit rm6785_scp_exit(void)
{
	unregister_reboot_notifier(&rm6785_scp_reboot_notifier);
	platform_driver_unregister(&rm6785_scp_driver);
}
module_exit(rm6785_scp_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Minimal LK-preloaded MT6785 SCP (CM4) driver for RM6785");
