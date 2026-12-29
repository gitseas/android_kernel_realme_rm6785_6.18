// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal /dev/mtk_cmdq compatibility bridge for RM6785 (MT6785) on Linux 6.18.
 *
 * Translates the legacy MTK 4.19 MDP/ISP meta-command ioctls (used by
 * libdpframework.so) onto the mainline mtk-cmdq-mailbox driver using dedicated
 * GCE threads (2..5) so display's threads (0..1) are never touched.
 */

#include <linux/cdev.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/list.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/uaccess.h>

extern phys_addr_t rm6785_cam_iova_to_phys(unsigned int iova);
extern void bg_ion_flush_uncached_buffers(void);

#define CMDQ_DEV_NAME			"mtk_cmdq"
#define CMDQ_IOCTL_MAGIC_NUMBER		'x'

#define CMDQ_SYNC_TOKEN_MAX		0x3FF
#define CMDQ_SUBSYS_MAX_COUNT		44
#define CMDQ_MAX_MDP_PA_BASE_COUNT	1
#define CMDQ_MAX_ENGINE_COUNT		60
#define CMDQ_SUBSYS_GRPNAME_MAX		30
#define CMDQ_ISP_META_CNT		8
#define CMDQ_MAX_META_COUNT		0x10000
#define CMDQ_MAX_DUMP_REG_COUNT		2048
#define CMDQ_MAX_RB_SLOTS		64
#define CMDQ_MAX_RB_SLOT_WORDS		4096
#define CMDQ_SLOT_ID_SHIFT		16
#define CMDQ_MAX_JOB_FDS		32
#define CMDQ_NUM_MBOX_CHANS		4
#define CMDQ_WAIT_TIMEOUT_MS		2000

#define cmdqU32Ptr_t			u64

/* Legacy ABI structs (must match kernel-bakasu cmdq_def.h / mdp_def_ex.h) */
struct SubsysStruct {
	u32 msb;
	s32 subsysID;
	u32 mask;
	char grpName[CMDQ_SUBSYS_GRPNAME_MAX];
};

struct cmdqDTSDataStruct {
	s32 eventTable[CMDQ_SYNC_TOKEN_MAX];
	struct SubsysStruct subsys[CMDQ_SUBSYS_MAX_COUNT];
	u32 MDPBaseAddress[CMDQ_MAX_MDP_PA_BASE_COUNT];
};

struct cmdqUsageInfoStruct {
	u32 count[CMDQ_MAX_ENGINE_COUNT];
};

struct cmdqMetaBuf {
	u64 va;
	u64 size;
};

struct cmdqSecIspMeta {
	struct cmdqMetaBuf ispBufs[CMDQ_ISP_META_CNT];
	u64 CqSecHandle;
	u32 CqSecSize;
	u32 CqDesOft;
	u32 CqVirtOft;
	u64 TpipeSecHandle;
	u32 TpipeSecSize;
	u32 TpipeOft;
	u64 BpciHandle;
	u64 LsciHandle;
	u64 LceiHandle;
	u64 DepiHandle;
	u64 DmgiHandle;
};

struct cmdqSecDataStruct {
	bool is_secure;
	u32 addrMetadataCount;
	cmdqU32Ptr_t addrMetadatas;
	u32 addrMetadataMaxCount;
	u64 enginesNeedDAPC;
	u64 enginesNeedPortSecurity;
	s32 waitCookie;
	bool resetExecCnt;
	struct cmdqSecIspMeta ispMeta;
	u64 extension;
	bool mtee;
	s32 sec_id;
};

enum CMDQ_META_OP {
	CMDQ_MOP_WRITE = 0,
	CMDQ_MOP_READ,
	CMDQ_MOP_POLL,
	CMDQ_MOP_WAIT,
	CMDQ_MOP_WAIT_NO_CLEAR,
	CMDQ_MOP_CLEAR,
	CMDQ_MOP_SET,
	CMDQ_MOP_ACQUIRE,
	CMDQ_MOP_WRITE_FD,
	CMDQ_MOP_WRITE_FROM_REG,
	CMDQ_MOP_WRITE_SEC,
	CMDQ_MOP_READBACK,
	CMDQ_MOP_WRITE_RDMA,
	CMDQ_MOP_WRITE_FD_RDMA,
	CMDQ_MOP_NOP,
};

struct op_meta {
	u8 op;
	u16 engine;
	union {
		u16 offset;
		u16 event;
		struct {
			u8 pipe_idx;
			u8 cpr_idx;
		};
	};
	union {
		u32 value;
		u32 readback_id;
		u32 fd;
		u32 sec_handle;
		struct {
			u16 from_offset;
			u16 from_engine;
		};
	};
	union {
		u32 mask;
		u32 fd_offset;
		u32 sec_index;
	};
};

struct hw_meta {
	u16 offset;
	u16 engine;
};

struct mdp_submit {
	cmdqU32Ptr_t metas;
	u32 meta_count;
	u32 priority;
	u64 engine_flag;
	u32 prop_size;
	u64 prop_addr;
	u64 readback_ext;
	u32 read_count_v1;
	cmdqU32Ptr_t hw_metas_read_v1;
	u64 job_id;
	struct cmdqSecDataStruct secData;
};

struct mdp_read_v1 {
	u32 count;
	cmdqU32Ptr_t ret_values;
};

struct mdp_read_readback {
	u32 count;
	cmdqU32Ptr_t ids;
	cmdqU32Ptr_t ret_values;
};

struct mdp_wait {
	u64 job_id;
	struct mdp_read_v1 read_v1_result;
	struct mdp_read_readback read_result;
};

struct mdp_readback {
	u32 count;
	u32 start_id;
};

#define CMDQ_IOCTL_QUERY_USAGE		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 4, struct cmdqUsageInfoStruct)
#define CMDQ_IOCTL_QUERY_CAP_BITS	_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 10, int)
#define CMDQ_IOCTL_QUERY_DTS		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 11, struct cmdqDTSDataStruct)
#define CMDQ_IOCTL_NOTIFY_ENGINE	_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 12, u64)

#define CMDQ_IOCTL_ASYNC_EXEC		_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 20, struct mdp_submit)
#define CMDQ_IOCTL_ASYNC_WAIT		_IOR(CMDQ_IOCTL_MAGIC_NUMBER, 21, struct mdp_wait)
#define CMDQ_IOCTL_ALLOC_READBACK_SLOTS	_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 22, struct mdp_readback)
#define CMDQ_IOCTL_FREE_READBACK_SLOTS	_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 23, struct mdp_readback)
#define CMDQ_IOCTL_READ_READBACK_SLOTS	_IOW(CMDQ_IOCTL_MAGIC_NUMBER, 24, struct mdp_read_readback)

/* Engine physical base addresses from 4.19 mt6785/mdp_base.h */
static const u32 mt6785_mdp_base[] = {
	[0]  = 0x14000000, /* ENGBASE_MMSYS_CONFIG */
	[1]  = 0x14001000, /* ENGBASE_MDP_RDMA0 */
	[2]  = 0x14002000, /* ENGBASE_MDP_RDMA1 */
	[3]  = 0x14003000, /* ENGBASE_MDP_RSZ0 */
	[4]  = 0x14004000, /* ENGBASE_MDP_RSZ1 */
	[5]  = 0x14005000, /* ENGBASE_MDP_WROT0 */
	[6]  = 0x14020000, /* ENGBASE_MDP_WROT1 */
	[7]  = 0x1400d000, /* ENGBASE_MDP_WDMA */
	[8]  = 0x14007000, /* ENGBASE_MDP_TDSHP0 */
	[9]  = 0x1400e000, /* ENGBASE_MDP_COLOR0 */
	[10] = 0x1401b000, /* ENGBASE_MDP_AAL0 */
	[11] = 0x10000000, /* ENGBASE_MDP_CCORR0 */
	[12] = 0x1401c000, /* ENGBASE_MDP_HDR0 */
	[13] = 0x14016000, /* ENGBASE_MMSYS_MUTEX */
	[14] = 0x15020000, /* ENGBASE_IMGSYS */
	[15] = 0x15022000, /* ENGBASE_ISP_DIP1 */
	[16] = 0x1502a000, /* ENGBASE_ISP_WPE_A */
	[17] = 0x1502d000, /* ENGBASE_ISP_WPE_B */
};

static u32 mdp_get_hw_reg(u16 engine, u16 offset)
{
	if (engine >= ARRAY_SIZE(mt6785_mdp_base) || offset > 0x1000)
		return 0;
	return mt6785_mdp_base[engine] + (offset & ~0x3);
}

static int pa_to_subsys(u32 pa)
{
	switch (pa & 0xffff0000U) {
	case 0x14000000U: return 1;
	case 0x14010000U: return 2;
	case 0x14020000U: return 3;
	case 0x15020000U: return 4;
	default: return -1;
	}
}

/* Pre-built DTS data matching 4.19 mt6785.dts */
static struct cmdqDTSDataStruct g_dts_data;

static void init_dts_data(void)
{
	static const struct {
		u16 idx;
		s32 val;
	} events[] = {
		{ 0, 2 }, { 1, 3 }, { 2, 4 }, { 3, 5 }, { 5, 6 },
		{ 10, 7 }, { 11, 8 }, { 15, 23 }, { 16, 9 }, { 18, 10 },
		{ 19, 11 }, { 20, 0 }, { 21, 1 }, { 23, 12 }, { 26, 13 },
		{ 29, 14 }, { 32, 15 }, { 35, 16 }, { 38, 17 }, { 41, 18 },
		{ 53, 30 }, { 54, 31 }, { 55, 32 }, { 56, 33 }, { 58, 34 },
		{ 64, 35 }, { 66, 36 }, { 68, 35 }, { 70, 36 }, { 74, 37 },
		{ 76, 38 }, { 77, 39 }, { 78, 28 }, { 79, 29 }, { 81, 40 },
		{ 84, 41 }, { 87, 42 }, { 90, 43 }, { 93, 44 }, { 96, 45 },
		{ 103, 46 }, { 105, 47 }, { 114, 21 }, { 115, 52 }, { 116, 150 },
		{ 117, 130 }, { 118, 131 }, { 119, 132 }, { 120, 133 },
		{ 121, 134 }, { 122, 135 }, { 123, 136 }, { 124, 137 },
		{ 125, 138 }, { 126, 139 }, { 127, 140 }, { 128, 141 },
		{ 133, 142 }, { 134, 143 }, { 135, 144 }, { 136, 145 },
		{ 137, 146 }, { 138, 146 }, { 142, 19 }, { 154, 147 },
		{ 155, 148 }, { 158, 151 }, { 160, 153 }, { 163, 154 },
		{ 221, 257 }, { 222, 258 }, { 223, 259 }, { 224, 260 },
		{ 225, 261 }, { 226, 262 }, { 227, 263 }, { 228, 264 },
		{ 229, 265 }, { 230, 266 }, { 231, 267 }, { 232, 268 },
		{ 233, 269 }, { 234, 270 }, { 235, 271 }, { 236, 272 },
		{ 237, 273 }, { 238, 274 }, { 239, 275 }, { 246, 279 },
		{ 251, 290 }, { 258, 321 }, { 259, 322 }, { 266, 326 },
		{ 267, 26 }, { 268, 27 }, { 269, 327 }, { 270, 328 },
		{ 271, 329 }, { 272, 330 }, { 273, 331 }, { 274, 332 },
		{ 275, 333 }, { 276, 334 }, { 288, 22 }, { 292, 49 },
		{ 294, 155 }, { 296, 156 }, { 297, 157 }, { 302, 281 },
		{ 311, 276 }, { 312, 20 }, { 313, 898 }, { 314, 25 },
		{ 316, 24 }, { 317, 51 }, { 318, 50 }, { 319, 282 },
		{ 320, 280 }, { 321, 283 },
		{ 366, 257 }, { 367, 258 }, { 368, 259 }, { 369, 260 },
		{ 370, 261 }, { 371, 262 }, { 372, 263 }, { 373, 264 },
		{ 374, 265 }, { 375, 266 }, { 376, 267 }, { 377, 268 },
		{ 378, 269 }, { 379, 270 }, { 380, 271 }, { 381, 272 },
		{ 382, 273 }, { 383, 274 }, { 384, 275 },
	};
	int i;

	memset(&g_dts_data, 0, sizeof(g_dts_data));
	for (i = 0; i < CMDQ_SYNC_TOKEN_MAX; i++)
		g_dts_data.eventTable[i] = -1;
	for (i = 0; i < ARRAY_SIZE(events); i++)
		g_dts_data.eventTable[events[i].idx] = events[i].val;
	for (i = 0; i < CMDQ_SUBSYS_MAX_COUNT; i++)
		g_dts_data.subsys[i].subsysID = -1;

	/* MMSYS / IMGSYS subsys mappings used by MT6785 MDP/ISP */
	g_dts_data.subsys[1] = (struct SubsysStruct){ 0x14000000, 1, 0xffff0000, "MMSYS" };
	g_dts_data.subsys[2] = (struct SubsysStruct){ 0x14010000, 2, 0xffff0000, "MMSYS" };
	g_dts_data.subsys[3] = (struct SubsysStruct){ 0x14020000, 3, 0xffff0000, "MMSYS" };
	g_dts_data.subsys[4] = (struct SubsysStruct){ 0x15020000, 4, 0xffff0000, "CAM" };

	g_dts_data.MDPBaseAddress[0] = 0x14016000; /* MM_MUTEX */
}

/* Readback slot pool */
struct rb_slot {
	bool used;
	u32 count;
	u32 *va;
	dma_addr_t pa;
};

struct job_fd_map {
	int fd;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	dma_addr_t iova;
};

struct rm6785_cmdq_job {
	struct list_head list;
	struct list_head qnode;
	struct file *owner;
	u64 id;
	int chan_idx;
	struct cmdq_pkt pkt;
	struct completion done;
	int status;
	bool completed;
	bool submitted;
	bool aborted;

	u32 read_v1_count;
	u32 *read_v1_va;
	dma_addr_t read_v1_pa;

	int fd_count;
	struct job_fd_map fds[CMDQ_MAX_JOB_FDS];
};

struct rm6785_cmdq_ctx {
	struct device *dev;
	struct device *larb1_dev;
	struct device *mbox_dev;
	struct cmdq_client *clients[CMDQ_NUM_MBOX_CHANS];
	struct mutex chan_lock[CMDQ_NUM_MBOX_CHANS];
	spinlock_t q_lock[CMDQ_NUM_MBOX_CHANS];
	struct list_head chan_queue[CMDQ_NUM_MBOX_CHANS];
	struct rm6785_cmdq_job *chan_active[CMDQ_NUM_MBOX_CHANS];
	struct work_struct kick_work[CMDQ_NUM_MBOX_CHANS];
	struct list_head zombie_jobs;
	int next_chan;

	struct clk_bulk_data *clks;
	int num_clks;
	struct mutex pwr_lock;
	int pwr_ref;
	bool pwr_on;
	struct delayed_work pwr_put_work;
	bool tokens_init;

	struct mutex job_lock;
	struct list_head jobs;
	u64 next_job_id;

	struct mutex rb_lock;
	struct rb_slot slots[CMDQ_MAX_RB_SLOTS];
};

static struct rm6785_cmdq_ctx *g_ctx;

static int cmdq_power_get(struct rm6785_cmdq_ctx *ctx)
{
	int ret = 0;

	mutex_lock(&ctx->pwr_lock);
	cancel_delayed_work(&ctx->pwr_put_work);
	if (!ctx->pwr_on) {
		ret = pm_runtime_resume_and_get(ctx->dev);
		if (ret < 0)
			dev_warn(ctx->dev, "pm_runtime_get dev failed: %d\n", ret);
		if (ctx->larb1_dev) {
			int r2 = pm_runtime_resume_and_get(ctx->larb1_dev);

			if (r2 < 0)
				dev_warn(ctx->dev, "pm_runtime_get larb1 failed: %d\n", r2);
		}
		if (ctx->mbox_dev) {
			int r3 = pm_runtime_resume_and_get(ctx->mbox_dev);

			if (r3 < 0)
				dev_warn(ctx->dev, "pm_runtime_get gce failed: %d\n", r3);
		}
		ret = clk_bulk_prepare_enable(ctx->num_clks, ctx->clks);
		if (ret < 0) {
			dev_err(ctx->dev, "clk_bulk_prepare_enable failed: %d\n", ret);
			if (ctx->mbox_dev)
				pm_runtime_put_sync(ctx->mbox_dev);
			if (ctx->larb1_dev)
				pm_runtime_put_sync(ctx->larb1_dev);
			pm_runtime_put_sync(ctx->dev);
			mutex_unlock(&ctx->pwr_lock);
			return ret;
		}
		ctx->pwr_on = true;
	}
	ctx->pwr_ref++;
	mutex_unlock(&ctx->pwr_lock);
	return 0;
}

static void cmdq_power_off_locked(struct rm6785_cmdq_ctx *ctx)
{
	if (!ctx->pwr_on)
		return;
	clk_bulk_disable_unprepare(ctx->num_clks, ctx->clks);
	if (ctx->mbox_dev)
		pm_runtime_put_sync(ctx->mbox_dev);
	if (ctx->larb1_dev)
		pm_runtime_put_sync(ctx->larb1_dev);
	pm_runtime_put_sync(ctx->dev);
	ctx->pwr_on = false;
}

static void cmdq_power_put_work(struct work_struct *work)
{
	struct rm6785_cmdq_ctx *ctx =
		container_of(to_delayed_work(work), struct rm6785_cmdq_ctx, pwr_put_work);

	mutex_lock(&ctx->pwr_lock);
	if (ctx->pwr_ref == 0 && ctx->pwr_on)
		cmdq_power_off_locked(ctx);
	mutex_unlock(&ctx->pwr_lock);
}

static void cmdq_power_put(struct rm6785_cmdq_ctx *ctx)
{
	mutex_lock(&ctx->pwr_lock);
	if (ctx->pwr_ref > 0 && --ctx->pwr_ref == 0)
		schedule_delayed_work(&ctx->pwr_put_work, msecs_to_jiffies(2000));
	mutex_unlock(&ctx->pwr_lock);
}

static void cmdq_kick_chan(struct rm6785_cmdq_ctx *ctx, int ch)
{
	struct rm6785_cmdq_job *job;
	unsigned long flags;
	int ret;

	mutex_lock(&ctx->chan_lock[ch]);
	for (;;) {
		spin_lock_irqsave(&ctx->q_lock[ch], flags);
		if (ctx->chan_active[ch] || list_empty(&ctx->chan_queue[ch])) {
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			break;
		}
		job = list_first_entry(&ctx->chan_queue[ch],
				       struct rm6785_cmdq_job, qnode);
		list_del_init(&job->qnode);
		if (job->aborted) {
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			complete(&job->done);
			continue;
		}
		job->submitted = true;
		ctx->chan_active[ch] = job;
		spin_unlock_irqrestore(&ctx->q_lock[ch], flags);

		/* Acknowledge prior completed transfer before sending the next. */
		mbox_client_txdone(ctx->clients[ch]->chan, 0);
		bg_ion_flush_uncached_buffers();
		dma_sync_single_for_device(ctx->mbox_dev, job->pkt.pa_base,
					   job->pkt.cmd_buf_size, DMA_TO_DEVICE);
		ret = mbox_send_message(ctx->clients[ch]->chan, &job->pkt);
		if (ret < 0) {
			dev_err(ctx->dev, "mbox_send_message ch%d job %llu failed: %d\n",
				ch, job->id, ret);
			spin_lock_irqsave(&ctx->q_lock[ch], flags);
			if (ctx->chan_active[ch] == job)
				ctx->chan_active[ch] = NULL;
			job->status = ret;
			job->completed = true;
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			complete(&job->done);
			continue;
		}
		break;
	}
	mutex_unlock(&ctx->chan_lock[ch]);
}

static void cmdq_kick_work(struct work_struct *work)
{
	int ch;

	for (ch = 0; ch < CMDQ_NUM_MBOX_CHANS; ch++) {
		if (g_ctx && work == &g_ctx->kick_work[ch]) {
			cmdq_kick_chan(g_ctx, ch);
			break;
		}
	}
}

static void bridge_rx_callback(struct mbox_client *cl, void *msg)
{
	struct cmdq_cb_data *data = msg;
	struct rm6785_cmdq_job *job;
	unsigned long flags;
	int ch;

	if (!data || !data->pkt || !g_ctx)
		return;
	job = container_of(data->pkt, struct rm6785_cmdq_job, pkt);
	ch = job->chan_idx;
	spin_lock_irqsave(&g_ctx->q_lock[ch], flags);
	job->status = data->sta;
	job->completed = true;
	if (g_ctx->chan_active[ch] == job)
		g_ctx->chan_active[ch] = NULL;
	spin_unlock_irqrestore(&g_ctx->q_lock[ch], flags);
	complete(&job->done);
	schedule_work(&g_ctx->kick_work[ch]);
}

static int job_resolve_fd(struct rm6785_cmdq_ctx *ctx,
			  struct rm6785_cmdq_job *job,
			  int fd, u32 offset, u32 *out_iova)
{
	int i;
	struct dma_buf *db;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	dma_addr_t iova;

	for (i = 0; i < job->fd_count; i++) {
		if (job->fds[i].fd == fd) {
			*out_iova = (u32)(job->fds[i].iova + offset);
			return 0;
		}
	}

	if (job->fd_count >= CMDQ_MAX_JOB_FDS)
		return -ENOSPC;

	db = dma_buf_get(fd);
	if (IS_ERR(db))
		return PTR_ERR(db);

	att = dma_buf_attach(db, ctx->dev);
	if (IS_ERR(att)) {
		dma_buf_put(db);
		return PTR_ERR(att);
	}

	sgt = dma_buf_map_attachment(att, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		dma_buf_detach(db, att);
		dma_buf_put(db);
		return PTR_ERR(sgt);
	}

	iova = sg_dma_address(sgt->sgl);
	i = job->fd_count++;
	job->fds[i].fd = fd;
	job->fds[i].dmabuf = db;
	job->fds[i].attach = att;
	job->fds[i].sgt = sgt;
	job->fds[i].iova = iova;
	*out_iova = (u32)(iova + offset);
	return 0;
}

static void job_release_fds(struct rm6785_cmdq_job *job)
{
	int i;

	for (i = 0; i < job->fd_count; i++) {
		dma_buf_unmap_attachment(job->fds[i].attach,
					 job->fds[i].sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(job->fds[i].dmabuf, job->fds[i].attach);
		dma_buf_put(job->fds[i].dmabuf);
	}
	job->fd_count = 0;
}

static int pkt_write_reg(struct cmdq_pkt *pkt, u32 pa, u32 val, u32 mask)
{
	int subsys = pa_to_subsys(pa);

	if (subsys >= 0) {
		u16 off = pa & 0xffff;

		if (mask == ~0U)
			return cmdq_pkt_write(pkt, (u8)subsys, off, val);
		return cmdq_pkt_write_mask(pkt, (u8)subsys, off, val, mask);
	}
	if (cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(pa)))
		return -ENOMEM;
	if (mask == ~0U)
		return cmdq_pkt_write_s_value(pkt, CMDQ_THR_SPR_IDX0,
					      CMDQ_ADDR_LOW(pa), val);
	return cmdq_pkt_write_s_mask_value(pkt, CMDQ_THR_SPR_IDX0,
					   CMDQ_ADDR_LOW(pa), val, mask);
}

static int pkt_read_reg_to_mem(struct cmdq_pkt *pkt, dma_addr_t dst_pa,
			       u32 word_off, u32 reg_pa)
{
	dma_addr_t target = dst_pa + (dma_addr_t)word_off * sizeof(u32);
	int ret;

	ret = cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(reg_pa));
	if (ret)
		return ret;
	ret = cmdq_pkt_read_s(pkt, CMDQ_THR_SPR_IDX0,
			      CMDQ_ADDR_LOW(reg_pa), CMDQ_THR_SPR_IDX1);
	if (ret)
		return ret;
	ret = cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX2, CMDQ_ADDR_HIGH(target));
	if (ret)
		return ret;
	return cmdq_pkt_write_s(pkt, CMDQ_THR_SPR_IDX2,
				CMDQ_ADDR_LOW(target), CMDQ_THR_SPR_IDX1);
}

static int pkt_poll_reg(struct cmdq_pkt *pkt, u32 pa, u32 val, u32 mask)
{
	int subsys = pa_to_subsys(pa);

	if (subsys >= 0) {
		u16 off = pa & 0xffff;

		if (mask == ~0U)
			return cmdq_pkt_poll(pkt, (u8)subsys, off, val);
		return cmdq_pkt_poll_mask(pkt, (u8)subsys, off, val, mask);
	}
	return cmdq_pkt_poll_addr(pkt, pa, val, mask);
}

static dma_addr_t rb_translate_id(struct rm6785_cmdq_ctx *ctx,
				  u32 readback_id, u32 *out_off)
{
	u32 slot_id = readback_id >> CMDQ_SLOT_ID_SHIFT;
	u32 off = readback_id & ((1U << CMDQ_SLOT_ID_SHIFT) - 1);
	dma_addr_t pa = 0;

	mutex_lock(&ctx->rb_lock);
	if (slot_id < CMDQ_MAX_RB_SLOTS && ctx->slots[slot_id].used &&
	    off < ctx->slots[slot_id].count) {
		pa = ctx->slots[slot_id].pa;
		*out_off = off;
	}
	mutex_unlock(&ctx->rb_lock);
	return pa;
}

static u16 translate_event(u16 ev)
{
	if (ev < CMDQ_SYNC_TOKEN_MAX && g_dts_data.eventTable[ev] >= 0)
		return (u16)g_dts_data.eventTable[ev];
	return ev;
}

static int translate_meta(struct rm6785_cmdq_ctx *ctx,
			  struct rm6785_cmdq_job *job,
			  const struct op_meta *m)
{
	u32 pa;
	u16 ev;

	switch (m->op) {
	case CMDQ_MOP_WRITE:
		pa = mdp_get_hw_reg(m->engine, m->offset);
		if (!pa)
			return -EINVAL;
		return pkt_write_reg(&job->pkt, pa, m->value, m->mask);

	case CMDQ_MOP_WRITE_FD: {
		u32 iova = 0;
		int ret;

		pa = mdp_get_hw_reg(m->engine, m->offset);
		if (!pa)
			return -EINVAL;
		ret = job_resolve_fd(ctx, job, (int)m->fd, m->fd_offset, &iova);
		if (ret)
			return ret;
		return pkt_write_reg(&job->pkt, pa, iova, ~0U);
	}

	case CMDQ_MOP_READ: {
		u32 off = 0;
		dma_addr_t dst_pa;

		pa = mdp_get_hw_reg(m->engine, m->offset);
		if (!pa)
			return -EINVAL;
		dst_pa = rb_translate_id(ctx, m->readback_id, &off);
		if (!dst_pa) {
			dev_warn_ratelimited(ctx->dev,
				"CMDQ_MOP_READ missing rb slot id=0x%x eng=%u off=0x%x; skipping\n",
				m->readback_id, m->engine, m->offset);
			return 0;
		}
		return pkt_read_reg_to_mem(&job->pkt, dst_pa, off, pa);
	}

	case CMDQ_MOP_POLL:
		pa = mdp_get_hw_reg(m->engine, m->offset);
		if (!pa)
			return -EINVAL;
		return pkt_poll_reg(&job->pkt, pa, m->value, m->mask);

	case CMDQ_MOP_WAIT:
		ev = translate_event(m->event);
		return cmdq_pkt_wfe(&job->pkt, ev, true);

	case CMDQ_MOP_WAIT_NO_CLEAR:
		ev = translate_event(m->event);
		return cmdq_pkt_wfe(&job->pkt, ev, false);

	case CMDQ_MOP_CLEAR:
		ev = translate_event(m->event);
		return cmdq_pkt_clear_event(&job->pkt, ev);

	case CMDQ_MOP_SET:
		ev = translate_event(m->event);
		return cmdq_pkt_set_event(&job->pkt, ev);

	case CMDQ_MOP_ACQUIRE:
		ev = translate_event(m->event);
		return cmdq_pkt_acquire_event(&job->pkt, ev);

	case CMDQ_MOP_WRITE_FROM_REG: {
		u32 from_pa = mdp_get_hw_reg(m->from_engine, m->from_offset);
		int ret;

		pa = mdp_get_hw_reg(m->engine, m->offset);
		if (!pa || !from_pa)
			return -EINVAL;
		ret = cmdq_pkt_assign(&job->pkt, CMDQ_THR_SPR_IDX0,
				      CMDQ_ADDR_HIGH(from_pa));
		if (ret)
			return ret;
		ret = cmdq_pkt_read_s(&job->pkt, CMDQ_THR_SPR_IDX0,
				      CMDQ_ADDR_LOW(from_pa), CMDQ_THR_SPR_IDX1);
		if (ret)
			return ret;
		ret = cmdq_pkt_assign(&job->pkt, CMDQ_THR_SPR_IDX2,
				      CMDQ_ADDR_HIGH(pa));
		if (ret)
			return ret;
		return cmdq_pkt_write_s(&job->pkt, CMDQ_THR_SPR_IDX2,
					CMDQ_ADDR_LOW(pa), CMDQ_THR_SPR_IDX1);
	}

	case CMDQ_MOP_READBACK:
	case CMDQ_MOP_NOP:
		return 0;

	default:
		dev_warn(ctx->dev, "unsupported op_meta op=%u eng=%u\n",
			 m->op, m->engine);
		return 0;
	}
}

static long ioctl_async_exec(struct rm6785_cmdq_ctx *ctx, struct file *filp, unsigned long arg)
{
	struct mdp_submit req;
	struct rm6785_cmdq_job *job;
	struct op_meta *metas = NULL;
	struct hw_meta *hw_metas = NULL;
	size_t pkt_size;
	int ret, i, chan_idx;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (!req.meta_count || req.meta_count > CMDQ_MAX_META_COUNT ||
	    req.read_count_v1 > CMDQ_MAX_DUMP_REG_COUNT)
		return -EINVAL;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return -ENOMEM;
	job->owner = filp;
	init_completion(&job->done);

	/* Allocate generous command buffer (up to 4 insts per meta + readback + EOC) */
	pkt_size = ((size_t)req.meta_count * 4 + (size_t)req.read_count_v1 * 4 + 32) *
		   CMDQ_INST_SIZE;
	pkt_size = clamp_t(size_t, PAGE_ALIGN(pkt_size), PAGE_SIZE, 256 * 1024);

	mutex_lock(&ctx->job_lock);
	chan_idx = 0; /* Serialize DIP/MDP jobs on ch0 during bringup. */
	mutex_unlock(&ctx->job_lock);
	job->chan_idx = chan_idx;

	ret = cmdq_pkt_create(ctx->clients[chan_idx], &job->pkt, pkt_size);
	if (ret) {
		kfree(job);
		return ret;
	}

	if (!ctx->tokens_init) {
		static const u16 default_tokens[] = { 700, 701, 702, 703, 704, 710, 711 };

		for (i = 0; i < ARRAY_SIZE(default_tokens); i++)
			cmdq_pkt_set_event(&job->pkt, default_tokens[i]);
		ctx->tokens_init = true;
	}

	metas = kvmalloc_array(req.meta_count, sizeof(*metas), GFP_KERNEL);
	if (!metas) {
		ret = -ENOMEM;
		goto err_pkt;
	}
	if (copy_from_user(metas, (void __user *)(uintptr_t)req.metas,
			   (size_t)req.meta_count * sizeof(*metas))) {
		ret = -EFAULT;
		goto err_metas;
	}

	for (i = 0; i < req.meta_count; i++) {
		ret = translate_meta(ctx, job, &metas[i]);
		if (ret) {
			dev_err(ctx->dev,
				"translate[%d] failed (%d): op=%u eng=%u off=0x%x val=0x%x mask=0x%x\n",
				i, ret, metas[i].op, metas[i].engine,
				metas[i].offset, metas[i].value, metas[i].mask);
			goto err_metas;
		}
	}
	kvfree(metas);
	metas = NULL;

	if (req.read_count_v1 && req.hw_metas_read_v1) {
		hw_metas = kcalloc(req.read_count_v1, sizeof(*hw_metas), GFP_KERNEL);
		if (!hw_metas) {
			ret = -ENOMEM;
			goto err_metas;
		}
		if (copy_from_user(hw_metas,
				   (void __user *)(uintptr_t)req.hw_metas_read_v1,
				   req.read_count_v1 * sizeof(*hw_metas))) {
			ret = -EFAULT;
			goto err_hw;
		}
		job->read_v1_va = dma_alloc_coherent(ctx->mbox_dev,
						     req.read_count_v1 * sizeof(u32),
						     &job->read_v1_pa, GFP_KERNEL);
		if (!job->read_v1_va) {
			ret = -ENOMEM;
			goto err_hw;
		}
		job->read_v1_count = req.read_count_v1;
		for (i = 0; i < req.read_count_v1; i++) {
			u32 pa = mdp_get_hw_reg(hw_metas[i].engine, hw_metas[i].offset);

			if (!pa)
				continue;
			ret = pkt_read_reg_to_mem(&job->pkt, job->read_v1_pa, i, pa);
			if (ret)
				goto err_rb;
		}
		kfree(hw_metas);
		hw_metas = NULL;
	}

	ret = cmdq_pkt_eoc(&job->pkt);
	if (ret)
		goto err_rb;

	ret = cmdq_power_get(ctx);
	if (ret)
		goto err_rb;

	INIT_LIST_HEAD(&job->qnode);
	mutex_lock(&ctx->job_lock);
	if (++ctx->next_job_id == 0)
		ctx->next_job_id = 1;
	job->id = ctx->next_job_id;
	req.job_id = job->id;
	list_add_tail(&job->list, &ctx->jobs);
	mutex_unlock(&ctx->job_lock);

	if (copy_to_user((void __user *)arg, &req, sizeof(req))) {
		mutex_lock(&ctx->job_lock);
		list_del(&job->list);
		mutex_unlock(&ctx->job_lock);
		cmdq_power_put(ctx);
		ret = -EFAULT;
		goto err_rb;
	}

	{
		unsigned long flags;

		spin_lock_irqsave(&ctx->q_lock[chan_idx], flags);
		list_add_tail(&job->qnode, &ctx->chan_queue[chan_idx]);
		spin_unlock_irqrestore(&ctx->q_lock[chan_idx], flags);
	}
	cmdq_kick_chan(ctx, chan_idx);
	return 0;

err_rb:
	if (job->read_v1_va)
		dma_free_coherent(ctx->mbox_dev, job->read_v1_count * sizeof(u32),
				  job->read_v1_va, job->read_v1_pa);
err_hw:
	kfree(hw_metas);
err_metas:
	kvfree(metas);
	job_release_fds(job);
err_pkt:
	cmdq_pkt_destroy(ctx->clients[chan_idx], &job->pkt);
	kfree(job);
	return ret;
}

static long ioctl_read_readback(struct rm6785_cmdq_ctx *ctx,
				struct mdp_read_readback *req)
{
	u32 *ids = NULL, *vals = NULL;
	u32 i;
	long ret = 0;

	if (!req->count)
		return 0;
	if (req->count > CMDQ_MAX_RB_SLOT_WORDS)
		return -EINVAL;

	ids = kcalloc(req->count, sizeof(u32), GFP_KERNEL);
	vals = kcalloc(req->count, sizeof(u32), GFP_KERNEL);
	if (!ids || !vals) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(ids, (void __user *)(uintptr_t)req->ids,
			   req->count * sizeof(u32))) {
		ret = -EFAULT;
		goto out;
	}

	mutex_lock(&ctx->rb_lock);
	for (i = 0; i < req->count; i++) {
		u32 slot_id = ids[i] >> CMDQ_SLOT_ID_SHIFT;
		u32 off = ids[i] & ((1U << CMDQ_SLOT_ID_SHIFT) - 1);

		if (slot_id < CMDQ_MAX_RB_SLOTS && ctx->slots[slot_id].used &&
		    off < ctx->slots[slot_id].count)
			vals[i] = ctx->slots[slot_id].va[off];
	}
	mutex_unlock(&ctx->rb_lock);

	if (copy_to_user((void __user *)(uintptr_t)req->ret_values,
			 vals, req->count * sizeof(u32)))
		ret = -EFAULT;
out:
	kfree(ids);
	kfree(vals);
	return ret;
}

static long ioctl_async_wait(struct rm6785_cmdq_ctx *ctx, unsigned long arg)
{
	struct mdp_wait req;
	struct rm6785_cmdq_job *job = NULL, *tmp;
	long ret = 0;
	unsigned long rem;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	mutex_lock(&ctx->job_lock);
	list_for_each_entry(tmp, &ctx->jobs, list) {
		if (tmp->id == req.job_id) {
			job = tmp;
			list_del(&job->list);
			break;
		}
	}
	mutex_unlock(&ctx->job_lock);

	if (!job)
		return -ENOENT;

	rem = wait_for_completion_timeout(&job->done,
					  msecs_to_jiffies(CMDQ_WAIT_TIMEOUT_MS));
	if (!rem) {
		bool quarantine = false;
		bool need_kick = false;
		int ch = job->chan_idx;
		unsigned long flags;
		int flush_ret = 0;

		void __iomem *gce = ioremap(0x10228000, 0x1000);
		void __iomem *img = ioremap(0x15020000, 0x3000);
		void __iomem *mdp = ioremap(0x14000000, 0x21000);
		void __iomem *mmu = ioremap(0x10220000, 0x1000);

		dev_err(ctx->dev, "job %llu ch%d timed out (pa=0x%llx size=%zu inst=%zu)\n",
			job->id, job->chan_idx, (u64)job->pkt.pa_base,
			job->pkt.cmd_buf_size, job->pkt.cmd_buf_size / CMDQ_INST_SIZE);
		if (gce) {
			u32 tb = 0x100 + (job->chan_idx + 2) * 0x80;
			u32 curr = readl(gce + tb + 0x20);
			u32 end = readl(gce + tb + 0x24);
			u32 wait = readl(gce + tb + 0x30);
			u32 en = readl(gce + tb + 0x04);
			u32 irq = readl(gce + tb + 0x10);
			u32 glb_irq = readl(gce + 0x10);
			u32 cnt = readl(gce + tb + 0x28);

			dev_err(ctx->dev, "  GCE THR%d: en=0x%x irq=0x%x glb=0x%x curr=0x%x(0x%llx) end=0x%x cnt=0x%x wait=0x%x\n",
				job->chan_idx + 2, en, irq, glb_irq,
				curr, (u64)curr << 3, end, cnt, wait);
			{
				u32 v5, v8, v257, v36, v711;

				writel(5, gce + 0x60); v5 = readl(gce + 0x64);
				writel(8, gce + 0x60); v8 = readl(gce + 0x64);
				writel(257, gce + 0x60); v257 = readl(gce + 0x64);
				writel(36, gce + 0x60); v36 = readl(gce + 0x64);
				writel(711, gce + 0x60); v711 = readl(gce + 0x64);
				dev_err(ctx->dev, "  GCE EVT: 5=%u 8=%u 257=%u 36=%u 711=%u\n",
					v5, v8, v257, v36, v711);
			}
			if (job->pkt.va_base) {
				u64 *ins = job->pkt.va_base;
				u64 n = job->pkt.cmd_buf_size / CMDQ_INST_SIZE;
				u64 cpa = (u64)curr << 3;
				int idx = (cpa >= job->pkt.pa_base &&
					   cpa < job->pkt.pa_base + job->pkt.cmd_buf_size) ?
					  (int)((cpa - job->pkt.pa_base) / CMDQ_INST_SIZE) : -1;

				dev_err(ctx->dev, "  stopped at inst[%d/%llu]: 0x%016llx\n",
					idx, n, idx >= 0 ? ins[idx] : 0ULL);
				if (idx > 0)
					dev_err(ctx->dev, "  prev inst[%d]: 0x%016llx\n",
						idx - 1, ins[idx - 1]);
				if (idx >= 0 && idx + 1 < n)
					dev_err(ctx->dev, "  next inst[%d]: 0x%016llx\n",
						idx + 1, ins[idx + 1]);
			}
			iounmap(gce);
		}
		if (img) {
			u32 cq0_base = readl(img + 0x2208);
			u32 tdri_base = readl(img + 0x2304);
			u32 imgi_base = readl(img + 0x2500);
			u32 depi_base = readl(img + 0x2650);
			u32 lcei_base = readl(img + 0x2680);
			u32 smx1i_base = readl(img + 0x2890);
			phys_addr_t cq0_pa = rm6785_cam_iova_to_phys(cq0_base);
			phys_addr_t tdri_pa = rm6785_cam_iova_to_phys(tdri_base);
			phys_addr_t imgi_pa = rm6785_cam_iova_to_phys(imgi_base);
			phys_addr_t depi_pa = rm6785_cam_iova_to_phys(depi_base);
			phys_addr_t lcei_pa = rm6785_cam_iova_to_phys(lcei_base);
			phys_addr_t smx1i_pa = rm6785_cam_iova_to_phys(smx1i_base);
			int p;

			dev_err(ctx->dev, "  IMG CG=0x%x LARB5_STAT=0x%x CON=0x%x SLP=0x%x SWF=0x%x THRT=0x%x OSTD_EN=0x%x\n",
				readl(img + 0x0), readl(img + 0x1000),
				readl(img + 0x1010), readl(img + 0x100c),
				readl(img + 0x1040), readl(img + 0x1024),
				readl(img + 0x1060));
			dev_err(ctx->dev, "  DIP CTL0=0x%x YUV=0x%x YUV2=0x%x RGB=0x%x DMA=0x%x INT=0x%x/0x%x/0x%x/0x%x\n",
				readl(img + 0x2000), readl(img + 0x2004),
				readl(img + 0x2008), readl(img + 0x200c),
				readl(img + 0x2010), readl(img + 0x2030),
				readl(img + 0x2034), readl(img + 0x2038),
				readl(img + 0x203c));
			dev_err(ctx->dev, "  DIP INTX: 40=%x 44=%x a8=%x b8=%x c8=%x d8=%x e8=%x f8=%x IMG30=%x\n",
				readl(img + 0x2040), readl(img + 0x2044),
				readl(img + 0x20a8), readl(img + 0x20b8),
				readl(img + 0x20c8), readl(img + 0x20d8),
				readl(img + 0x20e8), readl(img + 0x20f8),
				readl(img + 0x30));
			dev_err(ctx->dev, "  DIP CQ0=0x%x CTL=0x%x BASE=0x%x(pa=%pa) TDRI=0x%x(pa=%pa) IMGI=0x%x(pa=%pa)\n",
				readl(img + 0x2200), readl(img + 0x2204),
				cq0_base, &cq0_pa, tdri_base, &tdri_pa,
				imgi_base, &imgi_pa);
			dev_err(ctx->dev, "  DIP DEPI=0x%x(pa=%pa) LCEI=0x%x(pa=%pa) SMX1I=0x%x(pa=%pa) TPIPE=0x%x\n",
				depi_base, &depi_pa, lcei_base, &lcei_pa,
				smx1i_base, &smx1i_pa, readl(img + 0x2050));
			dev_err(ctx->dev, "  DIP DCM=0x%x CQ0_SZ=0x%x IMGI_CON=0x%x DEPI_CON=0x%x LCEI_CON=0x%x\n",
				readl(img + 0x20a0), readl(img + 0x220c),
				readl(img + 0x251c), readl(img + 0x266c),
				readl(img + 0x269c));
			dev_err(ctx->dev, "  DIP XS: IMGI=%x/%x TDRI=%x LCEI=%x IMG2O=%x IMG3O=%x\n",
				readl(img + 0x2508), readl(img + 0x250c),
				readl(img + 0x230c), readl(img + 0x2688),
				readl(img + 0x2330), readl(img + 0x2390));
			writel(0x0, img + 0x2080);
			writel(0x000013, img + 0x27bc);
			p = readl(img + 0x2084);
			writel(0x000413, img + 0x27bc);
			{
				u32 d0 = p, d1 = readl(img + 0x2084), d2, d3;

				writel(0x000c13, img + 0x27bc);
				d2 = readl(img + 0x2084);
				writel(0x001013, img + 0x27bc);
				d3 = readl(img + 0x2084);
				dev_err(ctx->dev, "  DIP DBG: 0x13=%x 0x413=%x 0xc13=%x 0x1013=%x\n",
					d0, d1, d2, d3);
				writel(0x000113, img + 0x27bc);
				d0 = readl(img + 0x2084);
				writel(0x000213, img + 0x27bc);
				d1 = readl(img + 0x2084);
				writel(0x000313, img + 0x27bc);
				d2 = readl(img + 0x2084);
				writel(0x001813, img + 0x27bc);
				d3 = readl(img + 0x2084);
				dev_err(ctx->dev, "  DIP DBG2: 0x113=%x 0x213=%x 0x313=%x 0x1813=%x\n",
					d0, d1, d2, d3);
			}
			if (cq0_pa && pfn_valid(__phys_to_pfn(cq0_pa))) {
				u32 *cqp = phys_to_virt(cq0_pa);
				phys_addr_t d50 = rm6785_cam_iova_to_phys(cqp[5]);
				phys_addr_t de0 = rm6785_cam_iova_to_phys(cqp[7]);
				u32 *p50 = (d50 && pfn_valid(__phys_to_pfn(d50))) ? phys_to_virt(d50) : NULL;
				u32 *pe0 = (de0 && pfn_valid(__phys_to_pfn(de0))) ? phys_to_virt(de0) : NULL;

				dev_err(ctx->dev, "  CQ0[0..15]=%08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
					cqp[0], cqp[1], cqp[2], cqp[3],
					cqp[4], cqp[5], cqp[6], cqp[7],
					cqp[8], cqp[9], cqp[10], cqp[11],
					cqp[12], cqp[13], cqp[14], cqp[15]);
				dev_err(ctx->dev, "  CQ0_DATA: 50=%08x/%08x/%08x/%08x e0=%08x HW50=%08x HWE0=%08x\n",
					p50 ? p50[0] : 0, p50 ? p50[1] : 0,
					p50 ? p50[2] : 0, p50 ? p50[3] : 0,
					pe0 ? pe0[0] : 0,
					readl(img + 0x2050), readl(img + 0x20e0));
				dev_err(ctx->dev, "  DIP INT_EN: 20=%x 24=%x 28=%x 2c=%x\n",
					readl(img + 0x2020), readl(img + 0x2024),
					readl(img + 0x2028), readl(img + 0x202c));
			}
			if (lcei_pa && pfn_valid(__phys_to_pfn(lcei_pa))) {
				u32 *lp = phys_to_virt(lcei_pa);

				dev_err(ctx->dev, "  LCEI[0..3]=%08x %08x %08x %08x\n",
					lp[0], lp[1], lp[2], lp[3]);
			}
			dev_err(ctx->dev, "  DIP DMA_ERR: 744=0x%x 748=0x%x 74c=0x%x 750=0x%x 7bc=0x%x\n",
				readl(img + 0x2744), readl(img + 0x2748),
				readl(img + 0x274c), readl(img + 0x2750),
				readl(img + 0x27bc));
			dev_err(ctx->dev, "  DIP DMA_ERR2: imgi=%x depi=%x lcei=%x smx1o=%x smx1i=%x img2o=%x img3o=%x\n",
				readl(img + 0x2760), readl(img + 0x277c),
				readl(img + 0x2780), readl(img + 0x2788),
				readl(img + 0x2798), readl(img + 0x2744),
				readl(img + 0x274c));
			for (p = 0; p < 26; p++) {
				u32 mon = readl(img + 0x1280 + p * 4);
				u32 ns = readl(img + 0x1380 + p * 4);

				if (mon || ns != 1)
					dev_err(ctx->dev, "  LARB5 p%d: ostd_mon=0x%x non_sec=0x%x\n",
						p, mon, ns);
			}
			msleep(500);
			writel(0x000013, img + 0x27bc);
			dev_err(ctx->dev, "  DIP +500ms: CTL0=%x YUV=%x YUV2=%x RGB=%x DMA=%x 40=%x 44=%x 13=%x\n",
				readl(img + 0x2000), readl(img + 0x2004),
				readl(img + 0x2008), readl(img + 0x200c),
				readl(img + 0x2010), readl(img + 0x2040),
				readl(img + 0x2044), readl(img + 0x2084));
			iounmap(img);
		}
		if (mdp) {
			u32 wrot1_base = readl(mdp + 0x20f00);
			phys_addr_t wrot1_pa = rm6785_cam_iova_to_phys(wrot1_base);
			void __iomem *infra = ioremap(0x10001000, 0x1000);
			int p;

			dev_err(ctx->dev, "  SMI_COMM: bus_sel=0x%x l1len=0x%x m4u_th=0x%x dcm=0x%x dummy=0x%x clamp=0x%x dbg=s0:%x/s1:%x/s4:%x/m0:%x/m1:%x infra_mm=%x/%x\n",
				readl(mdp + 0x19220), readl(mdp + 0x19100),
				readl(mdp + 0x19234), readl(mdp + 0x19300),
				readl(mdp + 0x19444), readl(mdp + 0x193c0),
				readl(mdp + 0x19400), readl(mdp + 0x19404),
				readl(mdp + 0x19410), readl(mdp + 0x19430),
				readl(mdp + 0x19434),
				infra ? readl(infra + 0x2d0) : 0xdeadbeef,
				infra ? readl(infra + 0x2ec) : 0xdeadbeef);
			dev_err(ctx->dev, "  MDP MUX: f18=%x f30=%x f5c=%x fac=%x fb8=%x RSZ1_EN=%x IN=%x OUT=%x\n",
				readl(mdp + 0xf18), readl(mdp + 0xf30),
				readl(mdp + 0xf5c), readl(mdp + 0xfac),
				readl(mdp + 0xfb8), readl(mdp + 0x4000),
				readl(mdp + 0x4010), readl(mdp + 0x4014));
			dev_err(ctx->dev, "  MDP RELAY: 938=%x 93c=%x 958=%x 960=%x 994=%x 998=%x 99c=%x\n",
				readl(mdp + 0x938), readl(mdp + 0x93c),
				readl(mdp + 0x958), readl(mdp + 0x960),
				readl(mdp + 0x994), readl(mdp + 0x998),
				readl(mdp + 0x99c));
			dev_err(ctx->dev, "  MDP DL_VALID: %x %x %x %x %x READY: %x %x %x %x %x ASYNC: wd=%x rd=%x\n",
				readl(mdp + 0x8cc), readl(mdp + 0x8d0),
				readl(mdp + 0x8d4), readl(mdp + 0x8d8),
				readl(mdp + 0x8dc),
				readl(mdp + 0x8e0), readl(mdp + 0x8e4),
				readl(mdp + 0x8e8), readl(mdp + 0x8ec),
				readl(mdp + 0x8f0),
				readl(mdp + 0x938), readl(mdp + 0x93c));
			dev_err(ctx->dev, "  WROT1 CFG: en70=%x ctrl00=%x sz04=%x\n",
				readl(mdp + 0x20070), readl(mdp + 0x20000),
				readl(mdp + 0x20004));
			{
				u32 d1, d2, d3, d7;

				writel(0x100, mdp + 0x20018);
				d1 = readl(mdp + 0x200d0);
				writel(0x200, mdp + 0x20018);
				d2 = readl(mdp + 0x200d0);
				writel(0x300, mdp + 0x20018);
				d3 = readl(mdp + 0x200d0);
				writel(0x700, mdp + 0x20018);
				d7 = readl(mdp + 0x200d0);
				dev_err(ctx->dev, "  WROT1 DBG: d1=%x d2=%x d3=%x d7=%x f04=%x 1c=%x 7c=%x\n",
					d1, d2, d3, d7, readl(mdp + 0x20f04),
					readl(mdp + 0x2001c), readl(mdp + 0x2007c));
			}
			if (wrot1_pa && pfn_valid(__phys_to_pfn(wrot1_pa))) {
				u32 *wp = phys_to_virt(wrot1_pa);

				dev_err(ctx->dev, "  WROT1 BUF[0..3]=%08x %08x %08x %08x\n",
					wp[0], wp[1], wp[2], wp[3]);
			}
			if (infra)
				iounmap(infra);
			dev_err(ctx->dev, "  MM CG0=0x%x CG1=0x%x LARB1_STAT=0x%x WROT1_EN=0x%x ST=0x%x F00=0x%x(pa=%pa)\n",
				readl(mdp + 0x100), readl(mdp + 0x110),
				readl(mdp + 0x18000), readl(mdp + 0x20000),
				readl(mdp + 0x20014), wrot1_base, &wrot1_pa);
			for (p = 0; p < 14; p++) {
				u32 mon = readl(mdp + 0x18280 + p * 4);

				if (mon)
					dev_err(ctx->dev, "  LARB1 p%d: ostd_mon=0x%x\n", p, mon);
			}
			iounmap(mdp);
		}
		if (mmu) {
			dev_err(ctx->dev, "  MMU INT0=0x%x INT1=0x%x FAULT_PA=0x%x FAULT_ID=0x%x\n",
				readl(mmu + 0x120), readl(mmu + 0x124),
				readl(mmu + 0x130), readl(mmu + 0x134));
			iounmap(mmu);
		}
		mutex_lock(&ctx->chan_lock[ch]);
		spin_lock_irqsave(&ctx->q_lock[ch], flags);
		if (!job->submitted) {
			/* Never handed to GCE; safe to drop from queue. */
			list_del_init(&job->qnode);
			job->aborted = true;
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			mutex_unlock(&ctx->chan_lock[ch]);
		} else if (ctx->chan_active[ch] == job && !job->completed) {
			job->aborted = true;
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			flush_ret = mbox_flush(ctx->clients[ch]->chan, 100);
			if (flush_ret == 0) {
				void __iomem *mm = ioremap(0x14000000, 0x21000);

				if (mm) {
					u32 sw0 = readl(mm + 0x140);
					u32 sw1 = readl(mm + 0x144);

					writel(1, mm + 0x20010);
					udelay(10);
					writel(0, mm + 0x20010);
					writel(sw0 & ~(BIT(3) | BIT(4)), mm + 0x140);
					writel(sw0 | BIT(3) | BIT(4), mm + 0x140);
					writel(sw1 & ~(BIT(10) | BIT(11)), mm + 0x144);
					writel(sw1 | BIT(10) | BIT(11), mm + 0x144);
					iounmap(mm);
				}
				spin_lock_irqsave(&ctx->q_lock[ch], flags);
				if (ctx->chan_active[ch] == job)
					ctx->chan_active[ch] = NULL;
				spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
				mbox_client_txdone(ctx->clients[ch]->chan, 0);
				need_kick = true;
			} else {
				/* GCE did not stop; never free DMA buffer under it. */
				quarantine = true;
				dev_err(ctx->dev,
					"job %llu ch%d flush failed (%d); quarantining pkt\n",
					job->id, ch, flush_ret);
			}
			mutex_unlock(&ctx->chan_lock[ch]);
		} else {
			/* Completed right as timeout fired. */
			spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
			mutex_unlock(&ctx->chan_lock[ch]);
		}
		if (need_kick)
			schedule_work(&ctx->kick_work[ch]);
		ret = -ETIMEDOUT;
		if (quarantine) {
			mutex_lock(&ctx->job_lock);
			list_add_tail(&job->list, &ctx->zombie_jobs);
			mutex_unlock(&ctx->job_lock);
			return ret;
		}
	} else if (job->status < 0) {
		dev_err(ctx->dev, "job %llu ch%d error %d\n",
			job->id, job->chan_idx, job->status);
		ret = job->status;
	} else {
		if (req.read_v1_result.count && req.read_v1_result.ret_values &&
		    job->read_v1_va) {
			u32 n = min(req.read_v1_result.count, job->read_v1_count);

			if (copy_to_user((void __user *)(uintptr_t)req.read_v1_result.ret_values,
					 job->read_v1_va, n * sizeof(u32)))
				ret = -EFAULT;
		}
		if (!ret)
			ret = ioctl_read_readback(ctx, &req.read_result);
	}

	cmdq_power_put(ctx);

	if (job->read_v1_va)
		dma_free_coherent(ctx->mbox_dev, job->read_v1_count * sizeof(u32),
				  job->read_v1_va, job->read_v1_pa);
	job_release_fds(job);
	cmdq_pkt_destroy(ctx->clients[job->chan_idx], &job->pkt);
	kfree(job);
	return ret;
}

static long ioctl_alloc_rb(struct rm6785_cmdq_ctx *ctx, unsigned long arg)
{
	struct mdp_readback req;
	int i;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (!req.count || req.count > CMDQ_MAX_RB_SLOT_WORDS)
		return -EINVAL;

	mutex_lock(&ctx->rb_lock);
	for (i = 0; i < CMDQ_MAX_RB_SLOTS; i++) {
		if (!ctx->slots[i].used)
			break;
	}
	if (i >= CMDQ_MAX_RB_SLOTS) {
		mutex_unlock(&ctx->rb_lock);
		return -ENOMEM;
	}
	ctx->slots[i].va = dma_alloc_coherent(ctx->mbox_dev,
					      req.count * sizeof(u32),
					      &ctx->slots[i].pa, GFP_KERNEL);
	if (!ctx->slots[i].va) {
		mutex_unlock(&ctx->rb_lock);
		return -ENOMEM;
	}
	ctx->slots[i].count = req.count;
	ctx->slots[i].used = true;
	mutex_unlock(&ctx->rb_lock);

	req.start_id = (u32)i << CMDQ_SLOT_ID_SHIFT;
	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;
	return 0;
}

static long ioctl_free_rb(struct rm6785_cmdq_ctx *ctx, unsigned long arg)
{
	struct mdp_readback req;
	u32 slot_id;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	slot_id = req.start_id >> CMDQ_SLOT_ID_SHIFT;
	if (slot_id >= CMDQ_MAX_RB_SLOTS)
		return -EINVAL;

	mutex_lock(&ctx->rb_lock);
	if (ctx->slots[slot_id].used) {
		dma_free_coherent(ctx->mbox_dev,
				  ctx->slots[slot_id].count * sizeof(u32),
				  ctx->slots[slot_id].va,
				  ctx->slots[slot_id].pa);
		ctx->slots[slot_id].used = false;
		ctx->slots[slot_id].va = NULL;
		ctx->slots[slot_id].pa = 0;
		ctx->slots[slot_id].count = 0;
	}
	mutex_unlock(&ctx->rb_lock);
	return 0;
}

static long cmdq_bridge_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct rm6785_cmdq_ctx *ctx = g_ctx;

	if (!ctx)
		return -ENODEV;

	switch (cmd) {
	case CMDQ_IOCTL_QUERY_USAGE: {
		struct cmdqUsageInfoStruct usage;

		memset(&usage, 0, sizeof(usage));
		if (copy_to_user((void __user *)arg, &usage, sizeof(usage)))
			return -EFAULT;
		return 0;
	}
	case CMDQ_IOCTL_QUERY_CAP_BITS: {
		int cap = 1; /* CMDQ_CAP_WFE */

		if (copy_to_user((void __user *)arg, &cap, sizeof(cap)))
			return -EFAULT;
		return 0;
	}
	case CMDQ_IOCTL_QUERY_DTS:
		if (copy_to_user((void __user *)arg, &g_dts_data, sizeof(g_dts_data)))
			return -EFAULT;
		return 0;
	case CMDQ_IOCTL_NOTIFY_ENGINE:
		return 0;
	case CMDQ_IOCTL_ASYNC_EXEC:
		return ioctl_async_exec(ctx, filp, arg);
	case CMDQ_IOCTL_ASYNC_WAIT:
		return ioctl_async_wait(ctx, arg);
	case CMDQ_IOCTL_ALLOC_READBACK_SLOTS:
		return ioctl_alloc_rb(ctx, arg);
	case CMDQ_IOCTL_FREE_READBACK_SLOTS:
		return ioctl_free_rb(ctx, arg);
	case CMDQ_IOCTL_READ_READBACK_SLOTS: {
		struct mdp_read_readback req;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		return ioctl_read_readback(ctx, &req);
	}
	default:
		dev_warn(ctx->dev, "unhandled ioctl 0x%08x\n", cmd);
		return -ENOIOCTLCMD;
	}
}

static int cmdq_bridge_release(struct inode *inode, struct file *filp)
{
	struct rm6785_cmdq_ctx *ctx = g_ctx;
	struct rm6785_cmdq_job *job, *tmp;
	LIST_HEAD(orphans);
	int ch;

	if (!ctx)
		return 0;

	/* Detach any unwaited jobs owned by this closing fd. */
	mutex_lock(&ctx->job_lock);
	list_for_each_entry_safe(job, tmp, &ctx->jobs, list) {
		if (job->owner == filp) {
			list_move_tail(&job->list, &orphans);
		}
	}
	mutex_unlock(&ctx->job_lock);

	for (ch = 0; ch < CMDQ_NUM_MBOX_CHANS; ch++) {
		unsigned long flags;
		bool flush_needed = false;

		mutex_lock(&ctx->chan_lock[ch]);
		spin_lock_irqsave(&ctx->q_lock[ch], flags);
		list_for_each_entry(job, &orphans, list) {
			if (job->chan_idx != ch)
				continue;
			job->aborted = true;
			if (!job->submitted)
				list_del_init(&job->qnode);
			else if (ctx->chan_active[ch] == job && !job->completed)
				flush_needed = true;
		}
		spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
		if (flush_needed) {
			if (mbox_flush(ctx->clients[ch]->chan, 100) == 0) {
				spin_lock_irqsave(&ctx->q_lock[ch], flags);
				ctx->chan_active[ch] = NULL;
				spin_unlock_irqrestore(&ctx->q_lock[ch], flags);
				mbox_client_txdone(ctx->clients[ch]->chan, 0);
				schedule_work(&ctx->kick_work[ch]);
			}
		}
		mutex_unlock(&ctx->chan_lock[ch]);
	}

	list_for_each_entry_safe(job, tmp, &orphans, list) {
		list_del(&job->list);
		if (job->submitted && !job->completed) {
			mutex_lock(&ctx->job_lock);
			list_add_tail(&job->list, &ctx->zombie_jobs);
			mutex_unlock(&ctx->job_lock);
			continue;
		}
		cmdq_power_put(ctx);
		if (job->read_v1_va)
			dma_free_coherent(ctx->mbox_dev, job->read_v1_count * sizeof(u32),
					  job->read_v1_va, job->read_v1_pa);
		job_release_fds(job);
		cmdq_pkt_destroy(ctx->clients[job->chan_idx], &job->pkt);
		kfree(job);
	}
	return 0;
}

static const struct file_operations cmdq_bridge_fops = {
	.owner = THIS_MODULE,
	.release = cmdq_bridge_release,
	.unlocked_ioctl = cmdq_bridge_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = cmdq_bridge_ioctl,
#endif
};

static struct miscdevice cmdq_bridge_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = CMDQ_DEV_NAME,
	.fops = &cmdq_bridge_fops,
	.mode = 0660,
};

static const char *const mdp_clk_names[] = {
	"mm_smi_larb0",
	"mm_smi_larb1",
	"mm_gals_img2mm",
	"mm_mdp_dl_tx",
	"mm_mdp_dl_rx",
	"mm_ipu_dl_tx",
	"mm_ipu_dl_rx",
	"mm_mdp_rdma0",
	"mm_mdp_rdma1",
	"mm_mdp_rsz0",
	"mm_mdp_rsz1",
	"mm_mdp_tdshp",
	"mm_mdp_wrot0",
	"mm_mdp_wrot1",
	"mm_mdp_aal",
	"mm_mdp_hdr",
	"mm_disp_color0",
};

static int cmdq_bridge_probe(struct platform_device *pdev)
{
	struct rm6785_cmdq_ctx *ctx;
	struct device_node *ln = NULL;
	u32 larb_id = 0;
	int i, ret;

	ctx = devm_kzalloc(&pdev->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = &pdev->dev;
	mutex_init(&ctx->pwr_lock);
	INIT_DELAYED_WORK(&ctx->pwr_put_work, cmdq_power_put_work);
	mutex_init(&ctx->job_lock);
	mutex_init(&ctx->rb_lock);
	INIT_LIST_HEAD(&ctx->jobs);
	INIT_LIST_HEAD(&ctx->zombie_jobs);

	ctx->num_clks = ARRAY_SIZE(mdp_clk_names);
	ctx->clks = devm_kcalloc(&pdev->dev, ctx->num_clks,
				 sizeof(*ctx->clks), GFP_KERNEL);
	if (!ctx->clks)
		return -ENOMEM;
	for (i = 0; i < ctx->num_clks; i++)
		ctx->clks[i].id = mdp_clk_names[i];

	ret = devm_clk_bulk_get(&pdev->dev, ctx->num_clks, ctx->clks);
	if (ret) {
		dev_err(&pdev->dev, "failed to get MDP clocks: %d\n", ret);
		return ret;
	}

	for_each_compatible_node(ln, NULL, "mediatek,mt6785-smi-larb") {
		if (!of_property_read_u32(ln, "mediatek,larb-id", &larb_id) &&
		    larb_id == 1) {
			struct platform_device *lp = of_find_device_by_node(ln);

			if (lp)
				ctx->larb1_dev = &lp->dev;
			of_node_put(ln);
			break;
		}
	}

	for (i = 0; i < CMDQ_NUM_MBOX_CHANS; i++) {
		mutex_init(&ctx->chan_lock[i]);
		spin_lock_init(&ctx->q_lock[i]);
		INIT_LIST_HEAD(&ctx->chan_queue[i]);
		INIT_WORK(&ctx->kick_work[i], cmdq_kick_work);
		ctx->clients[i] = cmdq_mbox_create(&pdev->dev, i);
		if (IS_ERR(ctx->clients[i])) {
			ret = PTR_ERR(ctx->clients[i]);
			dev_err(&pdev->dev, "cmdq_mbox_create(%d) failed: %d\n", i, ret);
			while (--i >= 0)
				cmdq_mbox_destroy(ctx->clients[i]);
			return ret;
		}
		ctx->clients[i]->client.rx_callback = bridge_rx_callback;
	}
	ctx->mbox_dev = ctx->clients[0]->chan->mbox->dev;

	init_dts_data();
	pm_runtime_enable(&pdev->dev);

	g_ctx = ctx;
	ret = misc_register(&cmdq_bridge_misc);
	if (ret) {
		dev_err(&pdev->dev, "misc_register failed: %d\n", ret);
		g_ctx = NULL;
		for (i = 0; i < CMDQ_NUM_MBOX_CHANS; i++)
			cmdq_mbox_destroy(ctx->clients[i]);
		return ret;
	}

	dev_info(&pdev->dev, "rm6785 cmdq bridge ready (/dev/mtk_cmdq, %d ch, larb1=%p)\n",
		 CMDQ_NUM_MBOX_CHANS, ctx->larb1_dev);
	return 0;
}

static void cmdq_bridge_remove(struct platform_device *pdev)
{
	int i;

	misc_deregister(&cmdq_bridge_misc);
	if (g_ctx) {
		cancel_delayed_work_sync(&g_ctx->pwr_put_work);
		mutex_lock(&g_ctx->pwr_lock);
		cmdq_power_off_locked(g_ctx);
		mutex_unlock(&g_ctx->pwr_lock);
		for (i = 0; i < CMDQ_NUM_MBOX_CHANS; i++)
			cancel_work_sync(&g_ctx->kick_work[i]);
		for (i = 0; i < CMDQ_NUM_MBOX_CHANS; i++)
			cmdq_mbox_destroy(g_ctx->clients[i]);
		g_ctx = NULL;
	}
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id cmdq_bridge_of_ids[] = {
	{ .compatible = "realme,rm6785-cmdq-bridge" },
	{}
};

static struct platform_driver cmdq_bridge_driver = {
	.probe = cmdq_bridge_probe,
	.remove = cmdq_bridge_remove,
	.driver = {
		.name = "rm6785-cmdq-bridge",
		.of_match_table = cmdq_bridge_of_ids,
	},
};

module_platform_driver(cmdq_bridge_driver);
MODULE_DESCRIPTION("RM6785 /dev/mtk_cmdq bridge over mainline mtk-cmdq-mailbox");
MODULE_LICENSE("GPL v2");
