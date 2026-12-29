// SPDX-License-Identifier: GPL-2.0
/*
 * /dev/camera-rsc driver for RM6785 (MT6785) on Linux 6.18.
 *
 * Implements the legacy MTK 4.19 RSC ioctl ABI (camera_rsc.h) directly on
 * top of the 0x15029000 RSC MMIO block and GIC_SPI 295 interrupt so MtkCam's
 * StreamingFeaturePipe S_RSC node runs without stalling Frame 2+.
 */

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define RSC_DEV_NAME			"camera-rsc"
#define RSC_MAGIC			'r'
#define RSC_REG_RANGE			0x1000
#define RSC_MAX_FRAME_REQUEST		6
#define RSC_MAX_RING_DEPTH		8
#define RSC_INT_ST			BIT(0)
#define RSC_HW_TIMEOUT_MS		500

/* Register offsets from 0x15029000 (matching 4.19 camera_rsc.c) */
#define RSC_RST_OFF			0x00
#define RSC_START_OFF			0x04
#define RSC_DCM_CTL_OFF			0x08
#define RSC_INT_CTL_OFF			0x10
#define RSC_INT_STATUS_OFF		0x14
#define RSC_CTRL_OFF			0x18
#define RSC_SIZE_OFF			0x1c
#define RSC_MV_OFFSET_OFF		0x28
#define RSC_GMV_OFFSET_OFF		0x2c
#define RSC_CAND_NUM_OFF		0x34
#define RSC_RAND_HORZ_LUT_OFF		0x60
#define RSC_RAND_VERT_LUT_OFF		0x64
#define RSC_SAD_CTRL_OFF		0x6c
#define RSC_SAD_EDGE_GAIN_CTRL_OFF	0x70
#define RSC_SAD_CRNR_GAIN_CTRL_OFF	0x74
#define RSC_STILL_STRIP_CTRL_0_OFF	0x78
#define RSC_STILL_STRIP_CTRL_1_OFF	0x7c
#define RSC_RAND_PNLTY_CTRL_OFF		0x88
#define RSC_RAND_PNLTY_GAIN_CTRL_0_OFF	0x8c
#define RSC_RAND_PNLTY_GAIN_CTRL_1_OFF	0x90
#define RSC_IMGI_C_BASE_ADDR_OFF	0x9c
#define RSC_IMGI_C_STRIDE_OFF		0xa0
#define RSC_IMGI_P_BASE_ADDR_OFF	0xa4
#define RSC_IMGI_P_STRIDE_OFF		0xa8
#define RSC_MVI_BASE_ADDR_OFF		0xac
#define RSC_MVI_STRIDE_OFF		0xb0
#define RSC_APLI_C_BASE_ADDR_OFF	0xb4
#define RSC_APLI_P_BASE_ADDR_OFF	0xb8
#define RSC_MVO_BASE_ADDR_OFF		0xbc
#define RSC_MVO_STRIDE_OFF		0xc0
#define RSC_BVO_BASE_ADDR_OFF		0xc4
#define RSC_BVO_STRIDE_OFF		0xc8
#define RSC_STA_0_OFF			0x100
#define RSC_DMA_DBG_OFF			0x7f4
#define RSC_DMA_ERR_RSCO_OFF		0x904
#define RSC_DMA_ERR_RSCI_OFF		0x908

/* Legacy ABI structs (must match 4.19 camera_rsc.h verbatim) */
struct RSC_REG_STRUCT {
	unsigned int module;
	unsigned int Addr;
	unsigned int Val;
};

struct RSC_REG_IO_STRUCT {
	struct RSC_REG_STRUCT *pData;
	unsigned int Count;
};

enum RSC_IRQ_CLEAR_ENUM {
	RSC_IRQ_CLEAR_NONE,
	RSC_IRQ_CLEAR_WAIT,
	RSC_IRQ_WAIT_CLEAR,
	RSC_IRQ_CLEAR_STATUS,
	RSC_IRQ_CLEAR_ALL,
};

enum RSC_IRQ_TYPE_ENUM {
	RSC_IRQ_TYPE_INT_RSC_ST,
	RSC_IRQ_TYPE_AMOUNT,
};

struct RSC_WAIT_IRQ_STRUCT {
	enum RSC_IRQ_CLEAR_ENUM Clear;
	enum RSC_IRQ_TYPE_ENUM Type;
	unsigned int Status;
	unsigned int Timeout;
	int UserKey;
	int ProcessID;
	unsigned int bDumpReg;
};

struct RSC_CLEAR_IRQ_STRUCT {
	enum RSC_IRQ_TYPE_ENUM Type;
	int UserKey;
	unsigned int Status;
};

struct RSC_Config {
	unsigned int RSC_CTRL;
	unsigned int RSC_SIZE;
	unsigned int RSC_IMGI_C_BASE_ADDR;
	unsigned int RSC_IMGI_C_FD;
	unsigned int RSC_IMGI_C_OFFSET;
	unsigned int RSC_IMGI_C_STRIDE;
	unsigned int RSC_IMGI_P_BASE_ADDR;
	unsigned int RSC_IMGI_P_FD;
	unsigned int RSC_IMGI_P_OFFSET;
	unsigned int RSC_IMGI_P_STRIDE;
	unsigned int RSC_MVI_BASE_ADDR;
	unsigned int RSC_MVI_FD;
	unsigned int RSC_MVI_OFFSET;
	unsigned int RSC_MVI_STRIDE;
	unsigned int RSC_APLI_C_BASE_ADDR;
	unsigned int RSC_APLI_C_FD;
	unsigned int RSC_APLI_C_OFFSET;
	unsigned int RSC_APLI_P_BASE_ADDR;
	unsigned int RSC_APLI_P_FD;
	unsigned int RSC_APLI_P_OFFSET;
	unsigned int RSC_MVO_BASE_ADDR;
	unsigned int RSC_MVO_FD;
	unsigned int RSC_MVO_OFFSET;
	unsigned int RSC_MVO_STRIDE;
	unsigned int RSC_BVO_BASE_ADDR;
	unsigned int RSC_BVO_FD;
	unsigned int RSC_BVO_OFFSET;
	unsigned int RSC_BVO_STRIDE;
	unsigned int RSC_MV_OFFSET;
	unsigned int RSC_GMV_OFFSET;
	unsigned int RSC_CAND_NUM;
	unsigned int RSC_RAND_HORZ_LUT;
	unsigned int RSC_RAND_VERT_LUT;
	unsigned int RSC_SAD_CTRL;
	unsigned int RSC_SAD_EDGE_GAIN_CTRL;
	unsigned int RSC_SAD_CRNR_GAIN_CTRL;
	unsigned int RSC_STILL_STRIP_CTRL0;
	unsigned int RSC_STILL_STRIP_CTRL1;
	unsigned int RSC_RAND_PNLTY_CTRL;
	unsigned int RSC_RAND_PNLTY_GAIN_CTRL0;
	unsigned int RSC_RAND_PNLTY_GAIN_CTRL1;
	unsigned int RSC_STA_0;
};

struct RSC_Request {
	unsigned int m_ReqNum;
	struct RSC_Config *m_pRscConfig;
};

enum RSC_CMD_ENUM {
	RSC_CMD_RESET,
	RSC_CMD_DUMP_REG,
	RSC_CMD_DUMP_ISR_LOG,
	RSC_CMD_READ_REG,
	RSC_CMD_WRITE_REG,
	RSC_CMD_WAIT_IRQ,
	RSC_CMD_CLEAR_IRQ,
	RSC_CMD_ENQUE_NUM,
	RSC_CMD_ENQUE,
	RSC_CMD_ENQUE_REQ,
	RSC_CMD_DEQUE_NUM,
	RSC_CMD_DEQUE,
	RSC_CMD_DEQUE_REQ,
	RSC_CMD_TOTAL,
};

#define RSC_RESET		_IO(RSC_MAGIC, RSC_CMD_RESET)
#define RSC_DUMP_REG		_IO(RSC_MAGIC, RSC_CMD_DUMP_REG)
#define RSC_DUMP_ISR_LOG	_IO(RSC_MAGIC, RSC_CMD_DUMP_ISR_LOG)
#define RSC_READ_REGISTER	_IOWR(RSC_MAGIC, RSC_CMD_READ_REG, struct RSC_REG_IO_STRUCT)
#define RSC_WRITE_REGISTER	_IOWR(RSC_MAGIC, RSC_CMD_WRITE_REG, struct RSC_REG_IO_STRUCT)
#define RSC_WAIT_IRQ		_IOW(RSC_MAGIC, RSC_CMD_WAIT_IRQ, struct RSC_WAIT_IRQ_STRUCT)
#define RSC_CLEAR_IRQ		_IOW(RSC_MAGIC, RSC_CMD_CLEAR_IRQ, struct RSC_CLEAR_IRQ_STRUCT)
#define RSC_ENQNUE_NUM		_IOW(RSC_MAGIC, RSC_CMD_ENQUE_NUM, int)
#define RSC_ENQUE		_IOWR(RSC_MAGIC, RSC_CMD_ENQUE, struct RSC_Config)
#define RSC_ENQUE_REQ		_IOWR(RSC_MAGIC, RSC_CMD_ENQUE_REQ, struct RSC_Request)
#define RSC_DEQUE_NUM		_IOR(RSC_MAGIC, RSC_CMD_DEQUE_NUM, int)
#define RSC_DEQUE		_IOWR(RSC_MAGIC, RSC_CMD_DEQUE, struct RSC_Config)
#define RSC_DEQUE_REQ		_IOWR(RSC_MAGIC, RSC_CMD_DEQUE_REQ, struct RSC_Request)

struct rsc_req_slot {
	unsigned int num;
	struct RSC_Config cfg[RSC_MAX_FRAME_REQUEST];
};

struct rm6785_rsc_ctx {
	struct device *dev;
	void __iomem *base;
	int irq;
	struct clk *clk_rsc;
	struct clk *clk_larb5;

	struct mutex hw_lock;
	struct mutex pwr_lock;
	int open_cnt;

	spinlock_t irq_lock;
	wait_queue_head_t irq_wq;
	unsigned int irq_status;
	struct completion hw_done;

	struct rsc_req_slot ring[RSC_MAX_RING_DEPTH];
	unsigned int ring_rd;
	unsigned int ring_wr;
	unsigned int ring_cnt;

	unsigned int done_cnt;
	unsigned int timeout_cnt;
};

static struct rm6785_rsc_ctx *g_rsc;

static irqreturn_t rsc_isr(int irq, void *data)
{
	struct rm6785_rsc_ctx *ctx = data;
	unsigned long flags;
	u32 st;

	st = readl(ctx->base + RSC_INT_STATUS_OFF);
	if (st & RSC_INT_ST) {
		spin_lock_irqsave(&ctx->irq_lock, flags);
		ctx->irq_status |= RSC_INT_ST;
		spin_unlock_irqrestore(&ctx->irq_lock, flags);
		complete(&ctx->hw_done);
		wake_up_interruptible(&ctx->irq_wq);
	}
	return IRQ_HANDLED;
}

static void rsc_hw_reset(struct rm6785_rsc_ctx *ctx)
{
	writel(0x1, ctx->base + RSC_RST_OFF);
	udelay(10);
	writel(0x0, ctx->base + RSC_RST_OFF);
	/* Read-clear any latched status */
	(void)readl(ctx->base + RSC_INT_STATUS_OFF);
}

static int rsc_run_one(struct rm6785_rsc_ctx *ctx, struct RSC_Config *cfg)
{
	unsigned long rem;
	unsigned long flags;

	reinit_completion(&ctx->hw_done);

	writel(0x1, ctx->base + RSC_INT_CTL_OFF);
	writel(cfg->RSC_CTRL, ctx->base + RSC_CTRL_OFF);
	writel(cfg->RSC_SIZE, ctx->base + RSC_SIZE_OFF);
	writel(cfg->RSC_APLI_C_BASE_ADDR, ctx->base + RSC_APLI_C_BASE_ADDR_OFF);
	writel(cfg->RSC_APLI_P_BASE_ADDR, ctx->base + RSC_APLI_P_BASE_ADDR_OFF);
	writel(cfg->RSC_IMGI_C_BASE_ADDR, ctx->base + RSC_IMGI_C_BASE_ADDR_OFF);
	writel(cfg->RSC_IMGI_P_BASE_ADDR, ctx->base + RSC_IMGI_P_BASE_ADDR_OFF);
	writel(cfg->RSC_IMGI_C_STRIDE, ctx->base + RSC_IMGI_C_STRIDE_OFF);
	writel(cfg->RSC_IMGI_P_STRIDE, ctx->base + RSC_IMGI_P_STRIDE_OFF);
	writel(cfg->RSC_MVI_BASE_ADDR, ctx->base + RSC_MVI_BASE_ADDR_OFF);
	writel(cfg->RSC_MVI_STRIDE, ctx->base + RSC_MVI_STRIDE_OFF);
	writel(cfg->RSC_MVO_BASE_ADDR, ctx->base + RSC_MVO_BASE_ADDR_OFF);
	writel(cfg->RSC_MVO_STRIDE, ctx->base + RSC_MVO_STRIDE_OFF);
	writel(cfg->RSC_BVO_BASE_ADDR, ctx->base + RSC_BVO_BASE_ADDR_OFF);
	writel(cfg->RSC_BVO_STRIDE, ctx->base + RSC_BVO_STRIDE_OFF);
	writel(cfg->RSC_MV_OFFSET, ctx->base + RSC_MV_OFFSET_OFF);
	writel(cfg->RSC_GMV_OFFSET, ctx->base + RSC_GMV_OFFSET_OFF);
	writel(cfg->RSC_CAND_NUM, ctx->base + RSC_CAND_NUM_OFF);
	writel(cfg->RSC_RAND_HORZ_LUT, ctx->base + RSC_RAND_HORZ_LUT_OFF);
	writel(cfg->RSC_RAND_VERT_LUT, ctx->base + RSC_RAND_VERT_LUT_OFF);
	writel(cfg->RSC_SAD_CTRL, ctx->base + RSC_SAD_CTRL_OFF);
	writel(cfg->RSC_SAD_EDGE_GAIN_CTRL, ctx->base + RSC_SAD_EDGE_GAIN_CTRL_OFF);
	writel(cfg->RSC_SAD_CRNR_GAIN_CTRL, ctx->base + RSC_SAD_CRNR_GAIN_CTRL_OFF);
	writel(cfg->RSC_STILL_STRIP_CTRL0, ctx->base + RSC_STILL_STRIP_CTRL_0_OFF);
	writel(cfg->RSC_STILL_STRIP_CTRL1, ctx->base + RSC_STILL_STRIP_CTRL_1_OFF);
	writel(cfg->RSC_RAND_PNLTY_CTRL, ctx->base + RSC_RAND_PNLTY_CTRL_OFF);
	writel(cfg->RSC_RAND_PNLTY_GAIN_CTRL0, ctx->base + RSC_RAND_PNLTY_GAIN_CTRL_0_OFF);
	writel(cfg->RSC_RAND_PNLTY_GAIN_CTRL1, ctx->base + RSC_RAND_PNLTY_GAIN_CTRL_1_OFF);
	writel(0x1111, ctx->base + RSC_DCM_CTL_OFF);

	wmb();
	writel(0x1, ctx->base + RSC_START_OFF);

	rem = wait_for_completion_timeout(&ctx->hw_done,
					  msecs_to_jiffies(RSC_HW_TIMEOUT_MS));
	cfg->RSC_STA_0 = readl(ctx->base + RSC_STA_0_OFF);
	writel(0x0, ctx->base + RSC_START_OFF);

	if (!rem) {
		ctx->timeout_cnt++;
		if (ctx->timeout_cnt <= 5)
			dev_warn(ctx->dev,
				 "RSC timeout #%u: ctrl=0x%x size=0x%x imgi_c=0x%x mvo=0x%x sta0=0x%x dma_dbg=0x%x err=o:%x/i:%x\n",
				 ctx->timeout_cnt, cfg->RSC_CTRL, cfg->RSC_SIZE,
				 cfg->RSC_IMGI_C_BASE_ADDR, cfg->RSC_MVO_BASE_ADDR,
				 cfg->RSC_STA_0, readl(ctx->base + RSC_DMA_DBG_OFF),
				 readl(ctx->base + RSC_DMA_ERR_RSCO_OFF),
				 readl(ctx->base + RSC_DMA_ERR_RSCI_OFF));
		rsc_hw_reset(ctx);
		/* Ensure WAIT_IRQ callers are released even on HW timeout. */
		spin_lock_irqsave(&ctx->irq_lock, flags);
		ctx->irq_status |= RSC_INT_ST;
		spin_unlock_irqrestore(&ctx->irq_lock, flags);
		wake_up_interruptible(&ctx->irq_wq);
		return -ETIMEDOUT;
	}

	ctx->done_cnt++;
	if (ctx->done_cnt <= 3)
		dev_info(ctx->dev, "RSC frame #%u done (rem=%lu sta0=0x%x)\n",
			 ctx->done_cnt, rem, cfg->RSC_STA_0);
	return 0;
}

static int rsc_open(struct inode *inode, struct file *filp)
{
	struct rm6785_rsc_ctx *ctx = g_rsc;
	int ret = 0;

	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->pwr_lock);
	if (ctx->open_cnt == 0) {
		ret = pm_runtime_resume_and_get(ctx->dev);
		if (ret < 0)
			dev_warn(ctx->dev, "pm_runtime_get failed: %d\n", ret);
		ret = clk_prepare_enable(ctx->clk_larb5);
		if (ret < 0)
			dev_warn(ctx->dev, "clk_larb5 enable failed: %d\n", ret);
		ret = clk_prepare_enable(ctx->clk_rsc);
		if (ret < 0) {
			dev_err(ctx->dev, "clk_rsc enable failed: %d\n", ret);
			clk_disable_unprepare(ctx->clk_larb5);
			pm_runtime_put_sync(ctx->dev);
			mutex_unlock(&ctx->pwr_lock);
			return ret;
		}
		rsc_hw_reset(ctx);
		ctx->ring_rd = ctx->ring_wr = ctx->ring_cnt = 0;
		ctx->irq_status = 0;
	}
	ctx->open_cnt++;
	mutex_unlock(&ctx->pwr_lock);
	return 0;
}

static int rsc_release(struct inode *inode, struct file *filp)
{
	struct rm6785_rsc_ctx *ctx = g_rsc;

	if (!ctx)
		return 0;

	mutex_lock(&ctx->pwr_lock);
	if (ctx->open_cnt > 0 && --ctx->open_cnt == 0) {
		writel(0x0, ctx->base + RSC_START_OFF);
		writel(0x0, ctx->base + RSC_INT_CTL_OFF);
		clk_disable_unprepare(ctx->clk_rsc);
		clk_disable_unprepare(ctx->clk_larb5);
		pm_runtime_put_sync(ctx->dev);
	}
	mutex_unlock(&ctx->pwr_lock);
	return 0;
}

static long rsc_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct rm6785_rsc_ctx *ctx = g_rsc;
	unsigned long flags;
	long ret = 0;

	if (!ctx)
		return -ENODEV;

	switch (cmd) {
	case RSC_RESET:
		mutex_lock(&ctx->hw_lock);
		rsc_hw_reset(ctx);
		mutex_unlock(&ctx->hw_lock);
		return 0;

	case RSC_DUMP_REG:
	case RSC_DUMP_ISR_LOG:
		return 0;

	case RSC_READ_REGISTER: {
		struct RSC_REG_IO_STRUCT io;
		struct RSC_REG_STRUCT reg;
		unsigned int i;

		if (copy_from_user(&io, (void __user *)arg, sizeof(io)))
			return -EFAULT;
		if (io.Count > 256)
			return -EINVAL;
		for (i = 0; i < io.Count; i++) {
			if (copy_from_user(&reg, (void __user *)&io.pData[i], sizeof(reg)))
				return -EFAULT;
			if (reg.Addr < RSC_REG_RANGE)
				reg.Val = readl(ctx->base + (reg.Addr & ~0x3U));
			else
				reg.Val = 0;
			if (copy_to_user((void __user *)&io.pData[i], &reg, sizeof(reg)))
				return -EFAULT;
		}
		return 0;
	}

	case RSC_WRITE_REGISTER: {
		struct RSC_REG_IO_STRUCT io;
		struct RSC_REG_STRUCT reg;
		unsigned int i;

		if (copy_from_user(&io, (void __user *)arg, sizeof(io)))
			return -EFAULT;
		if (io.Count > 256)
			return -EINVAL;
		for (i = 0; i < io.Count; i++) {
			if (copy_from_user(&reg, (void __user *)&io.pData[i], sizeof(reg)))
				return -EFAULT;
			if (reg.Addr < RSC_REG_RANGE)
				writel(reg.Val, ctx->base + (reg.Addr & ~0x3U));
		}
		return 0;
	}

	case RSC_CLEAR_IRQ: {
		struct RSC_CLEAR_IRQ_STRUCT clr;

		if (copy_from_user(&clr, (void __user *)arg, sizeof(clr)))
			return -EFAULT;
		spin_lock_irqsave(&ctx->irq_lock, flags);
		ctx->irq_status &= ~clr.Status;
		spin_unlock_irqrestore(&ctx->irq_lock, flags);
		return 0;
	}

	case RSC_WAIT_IRQ: {
		struct RSC_WAIT_IRQ_STRUCT wi;
		long wret;

		if (copy_from_user(&wi, (void __user *)arg, sizeof(wi)))
			return -EFAULT;
		if (wi.Clear == RSC_IRQ_CLEAR_STATUS) {
			spin_lock_irqsave(&ctx->irq_lock, flags);
			ctx->irq_status &= ~wi.Status;
			spin_unlock_irqrestore(&ctx->irq_lock, flags);
			return 0;
		}
		if (wi.Clear == RSC_IRQ_CLEAR_WAIT) {
			spin_lock_irqsave(&ctx->irq_lock, flags);
			ctx->irq_status &= ~wi.Status;
			spin_unlock_irqrestore(&ctx->irq_lock, flags);
		} else if (wi.Clear == RSC_IRQ_CLEAR_ALL) {
			spin_lock_irqsave(&ctx->irq_lock, flags);
			ctx->irq_status = 0;
			spin_unlock_irqrestore(&ctx->irq_lock, flags);
		}

		wret = wait_event_interruptible_timeout(
			ctx->irq_wq,
			(READ_ONCE(ctx->irq_status) & wi.Status) == wi.Status,
			msecs_to_jiffies(wi.Timeout ? wi.Timeout : RSC_HW_TIMEOUT_MS));
		if (wret == 0)
			return -ETIME;
		if (wret < 0)
			return wret;

		spin_lock_irqsave(&ctx->irq_lock, flags);
		ctx->irq_status &= ~wi.Status;
		spin_unlock_irqrestore(&ctx->irq_lock, flags);
		return 0;
	}

	case RSC_ENQNUE_NUM:
		return 0;

	case RSC_ENQUE:
	case RSC_ENQUE_REQ: {
		struct RSC_Request req;
		struct rsc_req_slot *slot;
		unsigned int i;

		if (cmd == RSC_ENQUE) {
			req.m_ReqNum = 1;
			req.m_pRscConfig = (struct RSC_Config __user *)arg;
		} else if (copy_from_user(&req, (void __user *)arg, sizeof(req))) {
			return -EFAULT;
		}
		if (!req.m_ReqNum || req.m_ReqNum > RSC_MAX_FRAME_REQUEST)
			return -EINVAL;

		mutex_lock(&ctx->hw_lock);
		if (ctx->ring_cnt >= RSC_MAX_RING_DEPTH) {
			mutex_unlock(&ctx->hw_lock);
			return -EBUSY;
		}
		slot = &ctx->ring[ctx->ring_wr];
		if (copy_from_user(slot->cfg, (void __user *)req.m_pRscConfig,
				   req.m_ReqNum * sizeof(struct RSC_Config))) {
			mutex_unlock(&ctx->hw_lock);
			return -EFAULT;
		}
		slot->num = req.m_ReqNum;
		for (i = 0; i < slot->num; i++)
			rsc_run_one(ctx, &slot->cfg[i]);

		ctx->ring_wr = (ctx->ring_wr + 1) % RSC_MAX_RING_DEPTH;
		ctx->ring_cnt++;
		mutex_unlock(&ctx->hw_lock);
		return 0;
	}

	case RSC_DEQUE_NUM: {
		int num = 0;

		mutex_lock(&ctx->hw_lock);
		if (ctx->ring_cnt)
			num = ctx->ring[ctx->ring_rd].num;
		mutex_unlock(&ctx->hw_lock);
		if (copy_to_user((void __user *)arg, &num, sizeof(num)))
			return -EFAULT;
		return 0;
	}

	case RSC_DEQUE:
	case RSC_DEQUE_REQ: {
		struct RSC_Request req;
		struct rsc_req_slot *slot;

		if (cmd == RSC_DEQUE) {
			req.m_ReqNum = 1;
			req.m_pRscConfig = (struct RSC_Config __user *)arg;
		} else if (copy_from_user(&req, (void __user *)arg, sizeof(req))) {
			return -EFAULT;
		}

		mutex_lock(&ctx->hw_lock);
		if (!ctx->ring_cnt) {
			mutex_unlock(&ctx->hw_lock);
			req.m_ReqNum = 0;
			if (cmd == RSC_DEQUE_REQ &&
			    copy_to_user((void __user *)arg, &req, sizeof(req)))
				return -EFAULT;
			return -EAGAIN;
		}
		slot = &ctx->ring[ctx->ring_rd];
		if (!req.m_pRscConfig) {
			mutex_unlock(&ctx->hw_lock);
			return -EFAULT;
		}
		if (copy_to_user((void __user *)req.m_pRscConfig, slot->cfg,
				 slot->num * sizeof(struct RSC_Config))) {
			mutex_unlock(&ctx->hw_lock);
			return -EFAULT;
		}
		req.m_ReqNum = slot->num;
		ctx->ring_rd = (ctx->ring_rd + 1) % RSC_MAX_RING_DEPTH;
		ctx->ring_cnt--;
		mutex_unlock(&ctx->hw_lock);

		if (cmd == RSC_DEQUE_REQ &&
		    copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return ret;
	}

	default:
		dev_warn(ctx->dev, "unhandled ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
}

static const struct file_operations rsc_fops = {
	.owner = THIS_MODULE,
	.open = rsc_open,
	.release = rsc_release,
	.unlocked_ioctl = rsc_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = rsc_ioctl,
#endif
};

static struct miscdevice rsc_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = RSC_DEV_NAME,
	.fops = &rsc_fops,
	.mode = 0660,
};

static int rm6785_rsc_probe(struct platform_device *pdev)
{
	struct rm6785_rsc_ctx *ctx;
	int ret;

	ctx = devm_kzalloc(&pdev->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = &pdev->dev;
	mutex_init(&ctx->hw_lock);
	mutex_init(&ctx->pwr_lock);
	spin_lock_init(&ctx->irq_lock);
	init_waitqueue_head(&ctx->irq_wq);
	init_completion(&ctx->hw_done);

	ctx->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ctx->base))
		return PTR_ERR(ctx->base);

	ctx->irq = platform_get_irq(pdev, 0);
	if (ctx->irq < 0)
		return ctx->irq;

	ctx->clk_rsc = devm_clk_get(&pdev->dev, "rsc");
	if (IS_ERR(ctx->clk_rsc))
		return PTR_ERR(ctx->clk_rsc);

	ctx->clk_larb5 = devm_clk_get(&pdev->dev, "larb5");
	if (IS_ERR(ctx->clk_larb5))
		return PTR_ERR(ctx->clk_larb5);

	ret = devm_request_irq(&pdev->dev, ctx->irq, rsc_isr,
			       IRQF_TRIGGER_NONE, RSC_DEV_NAME, ctx);
	if (ret)
		return ret;

	pm_runtime_enable(&pdev->dev);
	g_rsc = ctx;
	ret = misc_register(&rsc_misc);
	if (ret) {
		g_rsc = NULL;
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	dev_info(&pdev->dev, "rm6785 RSC driver ready (/dev/camera-rsc, irq=%d)\n",
		 ctx->irq);
	return 0;
}

static void rm6785_rsc_remove(struct platform_device *pdev)
{
	misc_deregister(&rsc_misc);
	g_rsc = NULL;
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id rm6785_rsc_of_ids[] = {
	{ .compatible = "mediatek,rsc" },
	{}
};

static struct platform_driver rm6785_rsc_driver = {
	.probe = rm6785_rsc_probe,
	.remove = rm6785_rsc_remove,
	.driver = {
		.name = "rm6785-rsc",
		.of_match_table = rm6785_rsc_of_ids,
	},
};

module_platform_driver(rm6785_rsc_driver);
MODULE_DESCRIPTION("RM6785 /dev/camera-rsc driver");
MODULE_LICENSE("GPL v2");
