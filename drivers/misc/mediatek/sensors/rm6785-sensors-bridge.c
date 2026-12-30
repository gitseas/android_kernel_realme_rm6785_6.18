// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal sensors-1.0 bridge over rm6785-scp (MT6785 CM4 SCP firmware).
 *
 * Implements the legacy Android sensors-1.0 kernel ABI expected by Realme
 * RM6785's vendor sensor HAL:
 *   - /dev/sensorlist (7 x 16-byte physical sensor names)
 *   - /dev/m_{acc,gyro,mag,als,ps,baro,fusion,situ,step_c}_misc
 *   - /sys/class/sensor/m_*_misc/{active,batch,flush,devnum,...}
 *
 * Control path sends nanohub ConfigCmd packets over RM6785_IPI_CHRE (24) with
 * RM6785_IPI_CHREX (25) ACK tokens. Init/config/time-sync/FIFO notify use
 * RM6785_IPI_SENSOR (8) and the shared DRAM sensorFIFO from rm6785-scp.c.
 */

#define pr_fmt(fmt) "rm6785-sensors: " fmt

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <asm/sysreg.h>

#include "../../../soc/mediatek/rm6785-scp.h"

/* Sensor types & handles (matches vendor 4.19 hwmsensor.h) */
#define ST_ACCEL		1
#define ST_MAG			2
#define ST_ORIENTATION		3
#define ST_GYRO			4
#define ST_LIGHT		5
#define ST_PRESSURE		6
#define ST_PROXIMITY		8
#define ST_GRAVITY		9
#define ST_LINEAR_ACCEL		10
#define ST_ROTATION_VEC		11
#define ST_MAG_UNCALI		14
#define ST_GAME_RV		15
#define ST_GYRO_UNCALI		16
#define ST_SMD			17
#define ST_STEP_DETECTOR	18
#define ST_STEP_COUNTER		19
#define ST_GEOMAG_RV		20
#define ST_TILT_DETECTOR	22
#define ST_WAKE_GESTURE		23
#define ST_GLANCE_GESTURE	24
#define ST_PICK_UP		25
#define ST_DEVICE_ORIENT	27
#define ST_STATIONARY		29
#define ST_MOTION_DETECT	30
#define ST_ACCEL_UNCALI		35
#define ST_IN_POCKET		56
#define ST_ACTIVITY		57
#define ST_PDR			58
#define ST_FLAT			60
#define ST_FLOOR_COUNTER	66
#define ST_SAR			72
#define ST_MAX_NUM		73

#define ID_FROM_TYPE(t)		((t) - 1)
#define TYPE_FROM_ID(id)	((id) + 1)

/* SCP_sensorHub actions & events */
#define SH_ACTIVATE		0
#define SH_SET_DELAY		1
#define SH_GET_DATA		2
#define SH_BATCH		3
#define SH_SET_CONFIG		4
#define SH_SET_CUST		5
#define SH_NOTIFY		6
#define SH_BATCH_TIMEOUT	7
#define SH_SET_TIMESTAMP	8

#define SCP_INIT_DONE		0
#define SCP_FIFO_FULL		1
#define SCP_NOTIFY		2
#define SCP_BATCH_TIMEOUT	3
#define SCP_DIRECT_PUSH		4

#define CUST_GET_SENSOR_INFO	12

#define DATA_ACTION		0
#define FLUSH_ACTION		1
#define BIAS_ACTION		2
#define CALI_ACTION		3
#define TEST_ACTION		5

#define SENSOR_DATA_SIZE	44
#define SENSOR_RING_SIZE	2048

/* Nanohub CHRE framing */
#define COMMS_SYNC		0x31
#define CMD_COMMS_ACK		0x00000000
#define CMD_COMMS_WRITE		0x00001091
#define EVT_SENSOR_CFG		0x00000300
#define SENSOR_RATE_ONCHANGE	0xFFFFFF01U
#define SENSOR_RATE_ONESHOT	0xFFFFFF02U

enum {
	CONFIG_CMD_DISABLE	= 0,
	CONFIG_CMD_ENABLE	= 1,
	CONFIG_CMD_FLUSH	= 2,
};

struct __packed sh_config_cmd {
	u32 evt_type;
	u64 latency;
	u32 rate;
	u8 sensor_type;
	u8 cmd;
	u16 flags;
};

struct __packed sh_nanohub_pkt {
	u8 sync;
	u32 seq;
	u32 reason;
	u8 len;
	u8 data[];
};

struct __packed sh_sensor_event {
	s64 time_stamp;
	s8 handle;
	s8 flush_action;
	s8 status;
	s8 reserved;
	s32 word[6];
};

struct __packed sh_data_unit {
	u8 sensor_type;
	u8 flush_action;
	u8 reserve[2];
	u64 time_stamp;
	union {
		struct {
			s32 x, y, z;
			s32 x_bias, y_bias, z_bias;
			s32 status_or_temp;
			u32 status;
		} vec;
		struct {
			s32 a, p, r, s;
			s32 pad[3];
			u32 status;
		} orient;
		s32 light;
		struct {
			u32 steps;
			s32 oneshot;
		} prox;
		struct {
			s32 pressure;
			s32 temperature;
			u32 status;
		} baro;
		struct {
			u32 count;
		} step_c;
		struct {
			s32 state;
		} state;
		s32 data[8];
	};
};

struct __packed sh_sensor_fifo {
	u32 rp;
	u32 wp;
	u32 fifo_size;
	u32 reserve;
	u8 data[];
};

struct __packed sh_set_config_req {
	u8 sensor_type;
	u8 action;
	u8 reserve[2];
	u32 buffer_base;
	u32 buffer_size;
	u64 ap_timestamp;
	u64 arch_counter;
};

struct __packed sh_cust_req {
	u8 sensor_type;
	u8 action;
	u8 reserve[2];
	u32 cust_action;
	u32 pad[10];
};

struct __packed sh_sensor_info_rsp {
	u8 sensor_type;
	u8 action;
	u8 err_code;
	u8 reserve;
	u32 cust_action;
	char name[16];
	char libname[16];
	s8 layout;
	s8 deviceid;
};

struct sh_notify_rsp {
	u8 sensor_type;
	u8 action;
	u8 event;
	u8 reserve;
	union {
		struct {
			u32 curr_wp;
			u64 scp_timestamp;
			u64 arch_counter;
		};
	};
};
static_assert(offsetof(struct sh_notify_rsp, curr_wp) == 8);
static_assert(offsetof(struct sh_notify_rsp, scp_timestamp) == 16);
static_assert(offsetof(struct sh_notify_rsp, arch_counter) == 24);
static_assert(sizeof(struct sh_data_unit) == 44);

/* /dev/sensorlist layout (7 entries x 16 bytes) */
struct sensorlist_entry {
	char name[16];
};

enum {
	SL_ACCEL = 0,
	SL_GYRO,
	SL_MAG,
	SL_ALS,
	SL_PS,
	SL_BARO,
	SL_SAR,
	SL_MAX,
};

/* Virtual device channels under /sys/class/sensor and /dev/ */
enum {
	CH_ACC = 0,
	CH_GYRO,
	CH_MAG,
	CH_ALS,
	CH_PS,
	CH_BARO,
	CH_FUSION,
	CH_SITU,
	CH_STEP_C,
	CH_MAX,
};

struct sh_channel {
	int idx;
	const char *name;
	struct device *dev;
	spinlock_t lock;
	wait_queue_head_t wait;
	struct sh_sensor_event *ring;
	u32 head;
	u32 tail;
	bool full;
	u32 rx_events;
};

struct sh_sensor_state {
	bool enabled;
	u32 rate;
	u64 latency;
	atomic_t flush_cnt;
};

struct rm6785_sensors {
	struct class *cls;
	int major;
	struct sh_channel ch[CH_MAX];
	struct sh_sensor_state state[ST_MAX_NUM];

	struct mutex cmd_lock;
	struct mutex ipi_req_lock;
	struct mutex chre_lock;

	struct completion ipi_rsp_comp;
	u8 ipi_rsp_buf[64];
	u32 ipi_rsp_len;
	bool waiting_rsp;

	struct completion chre_rx_comp;
	u8 chre_rx_buf[288];
	u32 chre_rx_len;
	u32 chre_seq;

	bool scp_ready;
	bool hub_inited;
	atomic_t list_ready;
	struct sensorlist_entry list[SL_MAX];
	spinlock_t list_lock;

	phys_addr_t fifo_phys;
	struct sh_sensor_fifo __iomem *fifo;
	size_t fifo_size;

	u32 latest_wp;
	bool have_wp;

	s64 time_offset_ns;
	struct work_struct init_work;
	struct work_struct dispatch_work;
	struct delayed_work timesync_work;
	struct notifier_block scp_nb;
	struct notifier_block pm_nb;
	bool als_suspend_paused;

	struct miscdevice list_misc;
	u32 dbg_ipi_rx;
	u32 dbg_push_rx;
	u32 dbg_disp_cnt;
	u32 dbg_last_wp;
	u32 dbg_last_rp;
	u32 dbg_raw_wp;
	u32 dbg_raw_rp;
	u32 dbg_raw_sz;
	u32 dbg_push_wp;
	u32 dbg_ff_cnt;
	u32 dbg_last_st;
	u32 dbg_drop_cnt;
	u8 dbg_drop_st;
	u8 dbg_drop_fa;
	s32 dbg_last_acc[3];
	s32 dbg_last_gyro[3];
	s32 dbg_last_mag[3];
	s32 dbg_last_als;
	s32 dbg_last_ps;
	s32 dbg_last_ori[4];
	int dbg_sl_ret[SL_MAX];
	u8 dbg_sl_err[SL_MAX];
	u32 dbg_chre_ok;
	u32 dbg_chre_err;
	u32 dbg_chre_last_reason;
	u32 dbg_chre_last_d0;
	char mag_libname[16];
	s8 mag_layout;
	s8 mag_devid;
};

static struct rm6785_sensors *g_sens;

/* Exact Google nanohub word-oriented CRC32 */
static const u32 nh_crc_table[16] = {
	0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9,
	0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
	0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61,
	0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD,
};

static u32 nh_crc32_word(u32 crc, u32 data)
{
	int i;

	crc ^= data;
	for (i = 0; i < 8; i++)
		crc = (crc << 4) ^ nh_crc_table[crc >> 28];
	return crc;
}

static u32 nh_crc32(const u8 *buf, int len)
{
	u32 crc = ~0U;
	u32 word;
	int i;

	for (i = 0; i < (len >> 2); i++) {
		memcpy(&word, buf + i * 4, 4);
		crc = nh_crc32_word(crc, word);
	}
	if (len & 3) {
		word = 0;
		for (i *= 4; i < len; i++)
			word |= (u32)buf[i] << ((i & 3) * 8);
		crc = nh_crc32_word(crc, word);
	}
	return crc;
}

/* arch counter is 13MHz, mult=161319385, shift=21 */
static inline u64 arch_cnt_to_ns(u64 cyc)
{
	return (cyc * 161319385ULL) >> 21;
}

static int ch_for_type(u8 st)
{
	switch (st) {
	case ST_ACCEL:		return CH_ACC;
	case ST_GYRO:		return CH_GYRO;
	case ST_MAG:		return CH_MAG;
	case ST_LIGHT:		return CH_ALS;
	case ST_PROXIMITY:	return CH_PS;
	case ST_PRESSURE:	return CH_BARO;
	case ST_ORIENTATION:
	case ST_GRAVITY:
	case ST_LINEAR_ACCEL:
	case ST_ROTATION_VEC:
	case ST_GAME_RV:
	case ST_GEOMAG_RV:
	case ST_ACCEL_UNCALI:
	case ST_GYRO_UNCALI:
	case ST_MAG_UNCALI:
	case ST_PDR:
		return CH_FUSION;
	case ST_STEP_COUNTER:
	case ST_STEP_DETECTOR:
	case ST_SMD:
	case ST_FLOOR_COUNTER:
		return CH_STEP_C;
	case ST_IN_POCKET:
	case ST_STATIONARY:
	case ST_WAKE_GESTURE:
	case ST_PICK_UP:
	case ST_GLANCE_GESTURE:
	case ST_TILT_DETECTOR:
	case ST_DEVICE_ORIENT:
	case ST_MOTION_DETECT:
	case ST_FLAT:
	case ST_SAR:
		return CH_SITU;
	default:
		return -1;
	}
}

static u32 default_rate_for_type(u8 st)
{
	switch (st) {
	case ST_LIGHT:
	case ST_PROXIMITY:
	case ST_STEP_COUNTER:
	case ST_DEVICE_ORIENT:
	case ST_FLOOR_COUNTER:
		return SENSOR_RATE_ONCHANGE;
	case ST_SMD:
	case ST_STEP_DETECTOR:
	case ST_TILT_DETECTOR:
	case ST_WAKE_GESTURE:
	case ST_GLANCE_GESTURE:
	case ST_PICK_UP:
	case ST_STATIONARY:
	case ST_MOTION_DETECT:
	case ST_IN_POCKET:
	case ST_FLAT:
		return SENSOR_RATE_ONESHOT;
	default:
		return 50 * 1024; /* ~50 Hz default */
	}
}

static void ch_push(struct sh_channel *ch, const struct sh_sensor_event *ev)
{
	unsigned long flags;
	u32 next;

	spin_lock_irqsave(&ch->lock, flags);
	if (unlikely(ch->full)) {
		ch->tail = (ch->tail + 1) & (SENSOR_RING_SIZE - 1);
		ch->full = false;
	}
	ch->ring[ch->head] = *ev;
	ch->head = (ch->head + 1) & (SENSOR_RING_SIZE - 1);
	next = (ch->head + 1) & (SENSOR_RING_SIZE - 1);
	if (unlikely(next == ch->tail))
		ch->full = true;
	ch->rx_events++;
	spin_unlock_irqrestore(&ch->lock, flags);

	wake_up_interruptible(&ch->wait);
}

static bool ch_pop(struct sh_channel *ch, struct sh_sensor_event *ev)
{
	unsigned long flags;
	bool ok = false;

	spin_lock_irqsave(&ch->lock, flags);
	if (ch->head != ch->tail) {
		*ev = ch->ring[ch->tail];
		ch->tail = (ch->tail + 1) & (SENSOR_RING_SIZE - 1);
		ch->full = false;
		ok = true;
	}
	spin_unlock_irqrestore(&ch->lock, flags);
	return ok;
}

static int scp_send_retry(enum rm6785_scp_ipi_id id, const void *buf,
			  unsigned int len, bool wait)
{
	int retry = 100;
	enum rm6785_scp_ipi_status st = RM6785_SCP_IPI_ERROR;

	while (retry--) {
		st = rm6785_scp_ipi_send(id, buf, len, wait);
		if (st != RM6785_SCP_IPI_BUSY)
			break;
		usleep_range(500, 1000);
	}
	return st == RM6785_SCP_IPI_DONE ? 0 : -EIO;
}

static int sensor_ipi_req_rsp(struct rm6785_sensors *s, const void *req,
			      u32 req_len, void *rsp, u32 rsp_max)
{
	int ret;

	mutex_lock(&s->ipi_req_lock);
	reinit_completion(&s->ipi_rsp_comp);
	s->ipi_rsp_len = 0;
	WRITE_ONCE(s->waiting_rsp, true);

	ret = scp_send_retry(RM6785_IPI_SENSOR, req, req_len, true);
	if (ret) {
		WRITE_ONCE(s->waiting_rsp, false);
		mutex_unlock(&s->ipi_req_lock);
		return ret;
	}

	if (!wait_for_completion_timeout(&s->ipi_rsp_comp,
					 msecs_to_jiffies(200))) {
		WRITE_ONCE(s->waiting_rsp, false);
		mutex_unlock(&s->ipi_req_lock);
		return -ETIMEDOUT;
	}

	if (rsp && rsp_max > 0)
		memcpy(rsp, s->ipi_rsp_buf, min(s->ipi_rsp_len, rsp_max));
	ret = s->ipi_rsp_len;
	mutex_unlock(&s->ipi_req_lock);
	return ret;
}

static int chre_send_config_cmd(struct rm6785_sensors *s,
				const struct sh_config_cmd *cmd)
{
	u8 tx[sizeof(struct sh_nanohub_pkt) + sizeof(*cmd) + 4];
	struct sh_nanohub_pkt *pkt = (struct sh_nanohub_pkt *)tx;
	u32 crc, tx_len, rx_len;
	int tries, ret = -EIO;

	if (!READ_ONCE(s->hub_inited))
		return -ENODEV;

	mutex_lock(&s->chre_lock);
	s->chre_seq++;
	pkt->sync = COMMS_SYNC;
	pkt->seq = s->chre_seq;
	pkt->reason = CMD_COMMS_WRITE;
	pkt->len = sizeof(*cmd);
	memcpy(pkt->data, cmd, sizeof(*cmd));
	crc = nh_crc32(tx, sizeof(*pkt) + sizeof(*cmd));
	memcpy(pkt->data + sizeof(*cmd), &crc, 4);
	tx_len = sizeof(*pkt) + sizeof(*cmd) + 4;

	for (tries = 0; tries < 5; tries++) {
		reinit_completion(&s->chre_rx_comp);
		s->chre_rx_len = 0;
		ret = scp_send_retry(RM6785_IPI_CHRE, tx, tx_len, false);
		if (ret) {
			usleep_range(2000, 3000);
			continue;
		}
		if (wait_for_completion_timeout(&s->chre_rx_comp,
						msecs_to_jiffies(100))) {
			rx_len = s->chre_rx_len;
			scp_send_retry(RM6785_IPI_CHREX, &rx_len, 4, false);
			if (rx_len >= sizeof(*pkt)) {
				struct sh_nanohub_pkt *rp =
					(struct sh_nanohub_pkt *)s->chre_rx_buf;
				if (rp->reason == CMD_COMMS_ACK ||
				    rp->reason == CMD_COMMS_WRITE) {
					s->dbg_chre_ok++;
					s->dbg_chre_last_reason = rp->reason;
					s->dbg_chre_last_d0 = rp->len ? rp->data[0] : 0;
					ret = 0;
					break;
				}
				s->dbg_chre_err++;
				s->dbg_chre_last_reason = rp->reason;
				s->dbg_chre_last_d0 = rp->len ? rp->data[0] : 0;
				pr_warn_ratelimited("chre rsp: rx=%u seq=%u/%u reason=%#x len=%u d0=%#x\n",
						    rx_len, rp->seq, s->chre_seq,
						    rp->reason, rp->len,
						    rp->len ? rp->data[0] : 0);
			}
		}
		usleep_range(5000, 8000);
		ret = -ETIMEDOUT;
	}
	mutex_unlock(&s->chre_lock);
	return ret;
}

static u8 sensor_hw_type(u8 st)
{
	switch (st) {
	case ST_ACCEL_UNCALI:	return ST_ACCEL;
	case ST_GYRO_UNCALI:	return ST_GYRO;
	case ST_MAG_UNCALI:	return ST_MAG;
	default:		return st;
	}
}

static u8 sensor_alt_type(u8 hw_st)
{
	switch (hw_st) {
	case ST_ACCEL:		return ST_ACCEL_UNCALI;
	case ST_GYRO:		return ST_GYRO_UNCALI;
	case ST_MAG:		return ST_MAG_UNCALI;
	default:		return 0;
	}
}

static void sh_build_hw_cmd(struct rm6785_sensors *s, u8 hw_st,
			    struct sh_config_cmd *cmd)
{
	u8 alt = sensor_alt_type(hw_st);
	bool hw_en = s->state[hw_st].enabled;
	bool alt_en = alt && s->state[alt].enabled;

	cmd->evt_type = EVT_SENSOR_CFG;
	cmd->sensor_type = hw_st;
	if (hw_en && alt_en) {
		cmd->cmd = CONFIG_CMD_ENABLE;
		cmd->rate = max(s->state[hw_st].rate, s->state[alt].rate);
		cmd->latency = min(s->state[hw_st].latency, s->state[alt].latency);
	} else if (hw_en) {
		cmd->cmd = CONFIG_CMD_ENABLE;
		cmd->rate = s->state[hw_st].rate;
		cmd->latency = s->state[hw_st].latency;
	} else if (alt_en) {
		cmd->cmd = CONFIG_CMD_ENABLE;
		cmd->rate = s->state[alt].rate;
		cmd->latency = s->state[alt].latency;
	} else {
		cmd->cmd = CONFIG_CMD_DISABLE;
		cmd->rate = s->state[hw_st].rate;
		cmd->latency = s->state[hw_st].latency;
	}
}

static int sh_set_enable(struct rm6785_sensors *s, u8 st, bool en)
{
	struct sh_config_cmd cmd = { };
	u8 hw_st;
	int ret;

	if (st == 0 || st >= ST_MAX_NUM)
		return -EINVAL;

	hw_st = sensor_hw_type(st);
	mutex_lock(&s->cmd_lock);
	s->state[st].enabled = en;
	if (st == ST_LIGHT)
		s->als_suspend_paused = false;
	if (!s->state[st].rate)
		s->state[st].rate = default_rate_for_type(st);
	if (!s->state[hw_st].rate)
		s->state[hw_st].rate = default_rate_for_type(hw_st);
	sh_build_hw_cmd(s, hw_st, &cmd);
	mutex_unlock(&s->cmd_lock);

	ret = chre_send_config_cmd(s, &cmd);
	if (ret)
		pr_warn_ratelimited("enable st=%u(hw=%u) en=%d failed: %d\n",
				    st, hw_st, en, ret);
	return ret;
}

static int sh_set_batch(struct rm6785_sensors *s, u8 st, s64 period_ns,
			s64 latency_ns)
{
	struct sh_config_cmd cmd = { };
	u8 hw_st;
	u32 def_rate;
	bool active;

	if (st == 0 || st >= ST_MAX_NUM)
		return -EINVAL;

	hw_st = sensor_hw_type(st);
	def_rate = default_rate_for_type(st);
	mutex_lock(&s->cmd_lock);
	if (def_rate == SENSOR_RATE_ONCHANGE || def_rate == SENSOR_RATE_ONESHOT)
		s->state[st].rate = def_rate;
	else if (period_ns > 0)
		s->state[st].rate = (u32)div64_u64(1024000000000ULL, (u64)period_ns);
	else
		s->state[st].rate = def_rate;
	s->state[st].latency = latency_ns > 0 ? (u64)latency_ns : 0;

	sh_build_hw_cmd(s, hw_st, &cmd);
	active = (cmd.cmd == CONFIG_CMD_ENABLE);
	mutex_unlock(&s->cmd_lock);

	if (!active)
		return 0;
	return chre_send_config_cmd(s, &cmd);
}

static int sh_flush(struct rm6785_sensors *s, u8 st)
{
	struct sh_config_cmd cmd = { };
	struct sh_sensor_event ev = { };
	u8 hw_st;
	int ch_idx = ch_for_type(st);

	if (st == 0 || st >= ST_MAX_NUM || ch_idx < 0)
		return -EINVAL;

	if (!READ_ONCE(s->hub_inited)) {
		ev.handle = ID_FROM_TYPE(st);
		ev.flush_action = FLUSH_ACTION;
		ch_push(&s->ch[ch_idx], &ev);
		return 0;
	}

	hw_st = sensor_hw_type(st);
	mutex_lock(&s->cmd_lock);
	cmd.evt_type = EVT_SENSOR_CFG;
	cmd.sensor_type = hw_st;
	cmd.cmd = CONFIG_CMD_FLUSH;
	cmd.rate = s->state[hw_st].rate ? s->state[hw_st].rate : default_rate_for_type(hw_st);
	cmd.latency = s->state[hw_st].latency;
	mutex_unlock(&s->cmd_lock);

	atomic_inc(&s->state[st].flush_cnt);
	return chre_send_config_cmd(s, &cmd);
}

static void dispatch_unit(struct rm6785_sensors *s, const struct sh_data_unit *u)
{
	struct sh_sensor_event ev = { };
	/* SCP DRAM FIFO stores 0-based ID_* (mtkType - 1). */
	u8 st = TYPE_FROM_ID(u->sensor_type);
	int ch_idx = (u->sensor_type < ST_MAX_NUM - 1) ? ch_for_type(st) : -1;

	if (ch_idx < 0 || st == 0 || st >= ST_MAX_NUM) {
		s->dbg_drop_cnt++;
		s->dbg_drop_st = u->sensor_type;
		s->dbg_drop_fa = u->flush_action;
		return;
	}

	ev.handle = ID_FROM_TYPE(st);
	ev.flush_action = u->flush_action;
	ev.reserved = u->reserve[0];
	ev.time_stamp = (s64)u->time_stamp + READ_ONCE(s->time_offset_ns);

	if (u->flush_action == FLUSH_ACTION) {
		u8 alt = sensor_alt_type(st);

		if (atomic_read(&s->state[st].flush_cnt) > 0) {
			atomic_dec(&s->state[st].flush_cnt);
			ch_push(&s->ch[ch_idx], &ev);
		}
		if (alt && atomic_read(&s->state[alt].flush_cnt) > 0) {
			int alt_ch = ch_for_type(alt);

			atomic_dec(&s->state[alt].flush_cnt);
			if (alt_ch >= 0) {
				struct sh_sensor_event alt_ev = ev;

				alt_ev.handle = ID_FROM_TYPE(alt);
				ch_push(&s->ch[alt_ch], &alt_ev);
			}
		}
		return;
	}

	switch (st) {
	case ST_ACCEL:
	case ST_GYRO:
	case ST_MAG:
		if (u->flush_action == BIAS_ACTION || u->flush_action == CALI_ACTION) {
			ev.word[0] = u->vec.x_bias;
			ev.word[1] = u->vec.y_bias;
			ev.word[2] = u->vec.z_bias;
		} else {
			ev.word[0] = u->vec.x;
			ev.word[1] = u->vec.y;
			ev.word[2] = u->vec.z;
			ev.status = u->vec.status;
			if (st == ST_ACCEL) {
				s->dbg_last_acc[0] = u->vec.x;
				s->dbg_last_acc[1] = u->vec.y;
				s->dbg_last_acc[2] = u->vec.z;
			} else if (st == ST_GYRO) {
				s->dbg_last_gyro[0] = u->vec.x;
				s->dbg_last_gyro[1] = u->vec.y;
				s->dbg_last_gyro[2] = u->vec.z;
				ev.word[3] = (u->vec.status_or_temp >> 16);
			} else if (st == ST_MAG) {
				s->dbg_last_mag[0] = u->vec.x;
				s->dbg_last_mag[1] = u->vec.y;
				s->dbg_last_mag[2] = u->vec.z;
			}
		}
		break;
	case ST_LIGHT:
		ev.word[0] = u->light;
		ev.status = 2; /* MEDIUM */
		s->dbg_last_als = u->light;
		break;
	case ST_PROXIMITY:
		if (u->flush_action == CALI_ACTION) {
			ev.word[0] = u->data[0];
			ev.word[1] = u->data[1];
		} else {
			/* Vendor alsps.c:ps_data_report_t() adds 1 so HAL sees 2=near, 1=far. */
			ev.word[0] = u->prox.oneshot + 1;
			ev.word[1] = u->prox.steps;
			ev.status = 3; /* HIGH */
			s->dbg_last_ps = u->prox.oneshot;
		}
		break;
	case ST_PRESSURE:
		ev.word[0] = u->baro.pressure;
		ev.status = u->baro.status;
		break;
	case ST_ORIENTATION:
	case ST_ROTATION_VEC:
	case ST_GAME_RV:
	case ST_GEOMAG_RV:
	case ST_GRAVITY:
	case ST_LINEAR_ACCEL:
		ev.word[0] = u->orient.a;
		ev.word[1] = u->orient.p;
		ev.word[2] = u->orient.r;
		ev.word[3] = u->orient.s;
		ev.status = u->orient.status;
		if (st == ST_ORIENTATION) {
			s->dbg_last_ori[0] = u->orient.a;
			s->dbg_last_ori[1] = u->orient.p;
			s->dbg_last_ori[2] = u->orient.r;
			s->dbg_last_ori[3] = u->orient.s;
		}
		break;
	case ST_ACCEL_UNCALI:
	case ST_GYRO_UNCALI:
	case ST_MAG_UNCALI:
		/* Match vendor uncali_*hub.c (CONFIG_NANOHUB): raw = cali + bias. */
		ev.word[0] = u->vec.x + u->vec.x_bias;
		ev.word[1] = u->vec.y + u->vec.y_bias;
		ev.word[2] = u->vec.z + u->vec.z_bias;
		ev.word[3] = u->vec.x_bias;
		ev.word[4] = u->vec.y_bias;
		ev.word[5] = u->vec.z_bias;
		ev.status = u->vec.status;
		break;
	case ST_STEP_COUNTER:
	case ST_FLOOR_COUNTER:
		ev.word[0] = u->step_c.count;
		break;
	case ST_STEP_DETECTOR:
	case ST_SMD:
		ev.word[0] = 1;
		break;
	case ST_SAR:
		ev.word[0] = u->data[0];
		ev.word[1] = u->data[1];
		ev.word[2] = u->data[2];
		break;
	default:
		ev.word[0] = u->state.state;
		break;
	}

	s->dbg_disp_cnt++;
	s->dbg_last_st = st;
	ch_push(&s->ch[ch_idx], &ev);

	/* Match vendor SCP_nanoHub_report_alt_data(): fan out physical
	 * accel/gyro/mag samples to their enabled UNCALI_* alias on CH_FUSION
	 * so AOSP 9-axis fusion (Rotation Vector / Maps compass) runs.
	 */
	if (u->flush_action == DATA_ACTION) {
		u8 alt = sensor_alt_type(st);

		if (alt && READ_ONCE(s->state[alt].enabled)) {
			int alt_ch = ch_for_type(alt);

			if (alt_ch >= 0) {
				struct sh_sensor_event alt_ev = { };

				alt_ev.handle = ID_FROM_TYPE(alt);
				alt_ev.flush_action = DATA_ACTION;
				alt_ev.reserved = ev.reserved;
				alt_ev.time_stamp = ev.time_stamp;
				alt_ev.status = u->vec.status;
				alt_ev.word[0] = u->vec.x + u->vec.x_bias;
				alt_ev.word[1] = u->vec.y + u->vec.y_bias;
				alt_ev.word[2] = u->vec.z + u->vec.z_bias;
				alt_ev.word[3] = u->vec.x_bias;
				alt_ev.word[4] = u->vec.y_bias;
				alt_ev.word[5] = u->vec.z_bias;
				ch_push(&s->ch[alt_ch], &alt_ev);
			}
		}
	}
}

static void sh_dispatch_work(struct work_struct *work)
{
	struct rm6785_sensors *s = container_of(work, struct rm6785_sensors,
						dispatch_work);
	struct sh_data_unit unit;
	u8 __iomem *base;
	u32 fifo_sz, rp, wp, raw_wp, max_slots, avail_slots, steps;

	if (!s->fifo)
		return;

	fifo_sz = readl(&s->fifo->fifo_size);
	rp = readl(&s->fifo->rp);
	raw_wp = readl(&s->fifo->wp);
	wp = READ_ONCE(s->latest_wp);
	s->dbg_raw_sz = fifo_sz;
	s->dbg_raw_rp = rp;
	s->dbg_raw_wp = raw_wp;
	s->dbg_push_wp = wp;

	if (!fifo_sz || fifo_sz > s->fifo_size - sizeof(*s->fifo) ||
	    wp > fifo_sz || rp > fifo_sz ||
	    (wp % SENSOR_DATA_SIZE) != 0 || (rp % SENSOR_DATA_SIZE) != 0) {
		pr_warn_ratelimited("bad FIFO rp=%u wp=%u raw_wp=%u sz=%u\n",
				    rp, wp, raw_wp, fifo_sz);
		if (wp <= fifo_sz && (wp % SENSOR_DATA_SIZE) == 0)
			writel(wp, &s->fifo->rp);
		return;
	}

	if (rp == wp)
		return;

	max_slots = fifo_sz / SENSOR_DATA_SIZE;
	if (wp > rp)
		avail_slots = (wp - rp) / SENSOR_DATA_SIZE;
	else
		avail_slots = (max_slots - (rp / SENSOR_DATA_SIZE)) +
			      (wp / SENSOR_DATA_SIZE);

	/* Never spin through a stale/wrapped 1MB backlog in a kworker. */
	if (avail_slots > 512) {
		s->dbg_ff_cnt += avail_slots;
		s->dbg_last_wp = wp;
		s->dbg_last_rp = rp;
		writel(wp, &s->fifo->rp);
		dma_wmb();
		return;
	}

	base = s->fifo->data;
	for (steps = 0; rp != wp && steps < 512; steps++) {
		if (rp + SENSOR_DATA_SIZE > fifo_sz) {
			rp = 0;
			if (rp == wp)
				break;
		}
		memset(&unit, 0, sizeof(unit));
		memcpy_fromio(&unit, base + rp, SENSOR_DATA_SIZE);
		dispatch_unit(s, &unit);
		rp += SENSOR_DATA_SIZE;
		if (rp >= fifo_sz)
			rp = 0;
	}
	s->dbg_last_wp = wp;
	s->dbg_last_rp = rp;
	writel(rp, &s->fifo->rp);
	dma_wmb();
}

static int sh_send_timestamp(struct rm6785_sensors *s)
{
	struct sh_set_config_req req = { };
	u64 now_ns, cnt;

	local_irq_disable();
	now_ns = ktime_get_boottime_ns();
	cnt = read_sysreg(cntvct_el0);
	local_irq_enable();

	req.action = SH_SET_TIMESTAMP;
	req.ap_timestamp = now_ns;
	req.arch_counter = cnt;
	return sensor_ipi_req_rsp(s, &req, sizeof(req), NULL, 0);
}

static void sh_timesync_work(struct work_struct *work)
{
	struct rm6785_sensors *s = container_of(to_delayed_work(work),
						struct rm6785_sensors,
						timesync_work);

	if (READ_ONCE(s->hub_inited))
		sh_send_timestamp(s);
	schedule_delayed_work(&s->timesync_work, msecs_to_jiffies(10000));
}

static void sh_query_sensorlist(struct rm6785_sensors *s)
{
	static const struct {
		int slot;
		u8 sensor_id;
	} map[SL_MAX] = {
		{ SL_ACCEL, ID_FROM_TYPE(ST_ACCEL) },
		{ SL_GYRO,  ID_FROM_TYPE(ST_GYRO) },
		{ SL_MAG,   ID_FROM_TYPE(ST_MAG) },
		{ SL_ALS,   ID_FROM_TYPE(ST_LIGHT) },
		{ SL_PS,    ID_FROM_TYPE(ST_PROXIMITY) },
		{ SL_BARO,  ID_FROM_TYPE(ST_PRESSURE) },
		{ SL_SAR,   ID_FROM_TYPE(ST_SAR) },
	};
	int i, ret;

	for (i = 0; i < SL_MAX; i++) {
		struct sh_cust_req req = { };
		struct sh_sensor_info_rsp rsp = { };

		req.sensor_type = map[i].sensor_id;
		req.action = SH_SET_CUST;
		req.cust_action = CUST_GET_SENSOR_INFO;
		ret = sensor_ipi_req_rsp(s, &req,
					 offsetof(struct sh_cust_req, pad),
					 &rsp, sizeof(rsp));
		s->dbg_sl_ret[map[i].slot] = ret;
		s->dbg_sl_err[map[i].slot] = rsp.err_code;
		if (ret < 0 || rsp.err_code) {
			pr_info("sensorlist slot=%d id=%u not present (ret=%d err=%u)\n",
				map[i].slot, map[i].sensor_id, ret, rsp.err_code);
			continue;
		}
		rsp.name[15] = '\0';
		rsp.libname[15] = '\0';
		spin_lock(&s->list_lock);
		strscpy(s->list[map[i].slot].name, rsp.name,
			sizeof(s->list[map[i].slot].name));
		spin_unlock(&s->list_lock);
		if (map[i].slot == SL_MAG) {
			strscpy(s->mag_libname, rsp.libname, sizeof(s->mag_libname));
			s->mag_layout = rsp.layout;
			s->mag_devid = rsp.deviceid;
		}
		pr_info("sensorlist[%d] = %s\n", map[i].slot, rsp.name);
	}
	atomic_set(&s->list_ready, 1);
}

static void sh_init_work(struct work_struct *work)
{
	struct rm6785_sensors *s = container_of(work, struct rm6785_sensors,
						init_work);
	struct sh_set_config_req req = { };
	void *virt = NULL;
	int i, ret = -EIO;

	u32 ring_bytes;

	if (rm6785_scp_get_sens_mem(&s->fifo_phys, &virt, &s->fifo_size)) {
		pr_err("no SCP sensor shared DRAM\n");
		return;
	}
	/* Match vendor SCP_nanoHub: ring payload must be an exact multiple of
	 * SENSOR_DATA_SIZE (44B) or SCP's wrap shifts wp off slot alignment.
	 */
	ring_bytes = ((u32)(s->fifo_size - sizeof(*s->fifo)) /
		      SENSOR_DATA_SIZE) * SENSOR_DATA_SIZE;
	s->fifo = (struct sh_sensor_fifo __iomem *)virt;
	writel(0, &s->fifo->rp);
	writel(0, &s->fifo->wp);
	writel(ring_bytes, &s->fifo->fifo_size);
	writel(0, &s->fifo->reserve);
	dma_wmb();
	dsb(sy);
	req.action = SH_SET_CONFIG;
	req.buffer_base = (u32)(s->fifo_phys & 0xffffffffU);
	req.buffer_size = (u32)(sizeof(*s->fifo) + ring_bytes);

	for (i = 0; i < 10; i++) {
		ret = sensor_ipi_req_rsp(s, &req, sizeof(req), NULL, 0);
		if (ret >= 0)
			break;
		msleep(50);
	}
	if (ret < 0) {
		pr_err("SENSOR_HUB_SET_CONFIG failed (%d)\n", ret);
		return;
	}

	WRITE_ONCE(s->hub_inited, true);
	pr_info("SCP sensorHub configured (fifo=%pa/%#zx)\n",
		&s->fifo_phys, s->fifo_size);
	sh_send_timestamp(s);
	sh_query_sensorlist(s);
	schedule_delayed_work(&s->timesync_work, msecs_to_jiffies(10000));
}

static void sh_sensor_ipi_cb(int id, void *data, unsigned int len)
{
	struct rm6785_sensors *s = g_sens;
	u8 *b = data;

	if (!s || len < 2)
		return;
	s->dbg_ipi_rx++;

	if (b[1] == SH_NOTIFY && len >= 4) {
		struct sh_notify_rsp *nr = data;

		if (nr->event == SCP_INIT_DONE) {
			pr_info("SCP_INIT_DONE received\n");
			schedule_work(&s->init_work);
			return;
		}
		if ((nr->event == SCP_DIRECT_PUSH || nr->event == SCP_FIFO_FULL) &&
		    len >= sizeof(*nr)) {
			u64 ap_now = ktime_get_boottime_ns();
			u64 cnt_now = read_sysreg(cntvct_el0);
			u64 scp_now = nr->scp_timestamp +
				      arch_cnt_to_ns(cnt_now - nr->arch_counter);

			WRITE_ONCE(s->time_offset_ns, (s64)ap_now - (s64)scp_now);
			s->dbg_push_rx++;
			WRITE_ONCE(s->latest_wp, nr->curr_wp);
			WRITE_ONCE(s->have_wp, true);
			schedule_work(&s->dispatch_work);
			return;
		}
	}

	if (READ_ONCE(s->waiting_rsp)) {
		u32 copy_len = min_t(u32, len, sizeof(s->ipi_rsp_buf));

		memcpy(s->ipi_rsp_buf, data, copy_len);
		s->ipi_rsp_len = copy_len;
		WRITE_ONCE(s->waiting_rsp, false);
		complete(&s->ipi_rsp_comp);
	}
}

static void sh_chre_ipi_cb(int id, void *data, unsigned int len)
{
	struct rm6785_sensors *s = g_sens;
	u32 copy_len;

	if (!s)
		return;
	copy_len = min_t(u32, len, sizeof(s->chre_rx_buf));
	memcpy(s->chre_rx_buf, data, copy_len);
	s->chre_rx_len = copy_len;
	complete(&s->chre_rx_comp);
}

static int sh_pm_notify_cb(struct notifier_block *nb, unsigned long event,
			   void *ptr)
{
	struct rm6785_sensors *s = container_of(nb, struct rm6785_sensors, pm_nb);
	struct sh_config_cmd cmd = { };
	bool send = false;

	if (!READ_ONCE(s->hub_inited))
		return NOTIFY_DONE;

	/*
	 * vendor.mediatek.hardware.pq@2.2-service keeps non-wakeup ST_LIGHT
	 * open at 200 ms / batch=0 even while the screen is off, causing the
	 * SCP to assert R12_SC_SCP2SPM_WAKEUP (0x800) during deep sleep.
	 * Pause it across system suspend without disturbing wakeup sensors.
	 */
	switch (event) {
	case PM_SUSPEND_PREPARE:
		mutex_lock(&s->cmd_lock);
		if (s->state[ST_LIGHT].enabled && !s->als_suspend_paused) {
			s->als_suspend_paused = true;
			cmd.evt_type = EVT_SENSOR_CFG;
			cmd.sensor_type = ST_LIGHT;
			cmd.cmd = CONFIG_CMD_DISABLE;
			cmd.rate = s->state[ST_LIGHT].rate;
			cmd.latency = s->state[ST_LIGHT].latency;
			send = true;
		}
		mutex_unlock(&s->cmd_lock);
		if (send)
			chre_send_config_cmd(s, &cmd);
		break;
	case PM_POST_SUSPEND:
		mutex_lock(&s->cmd_lock);
		if (s->als_suspend_paused) {
			s->als_suspend_paused = false;
			if (s->state[ST_LIGHT].enabled) {
				cmd.evt_type = EVT_SENSOR_CFG;
				cmd.sensor_type = ST_LIGHT;
				cmd.cmd = CONFIG_CMD_ENABLE;
				cmd.rate = s->state[ST_LIGHT].rate ?
					   s->state[ST_LIGHT].rate :
					   default_rate_for_type(ST_LIGHT);
				cmd.latency = s->state[ST_LIGHT].latency;
				send = true;
			}
		}
		mutex_unlock(&s->cmd_lock);
		if (send)
			chre_send_config_cmd(s, &cmd);
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static int sh_scp_notify_cb(struct notifier_block *nb, unsigned long event,
			    void *ptr)
{
	struct rm6785_sensors *s = container_of(nb, struct rm6785_sensors, scp_nb);
	u32 dummy = 0;

	if (event == RM6785_SCP_EVENT_READY) {
		pr_info("SCP ready notification\n");
		WRITE_ONCE(s->scp_ready, true);
		rm6785_scp_ipi_register(RM6785_IPI_SENSOR, sh_sensor_ipi_cb,
					"sensor_bridge");
		rm6785_scp_ipi_register(RM6785_IPI_CHRE, sh_chre_ipi_cb,
					"chre_bridge");
		/* Trigger SCP sensor init if firmware waits for it; ignore error. */
		rm6785_scp_ipi_send(RM6785_IPI_SENSOR_INIT_START, &dummy, 4, false);
	} else if (event == RM6785_SCP_EVENT_STOP) {
		WRITE_ONCE(s->scp_ready, false);
		WRITE_ONCE(s->hub_inited, false);
	}
	return NOTIFY_DONE;
}

/* Character device operations for /dev/m_*_misc */
static int ch_open(struct inode *inode, struct file *file)
{
	int minor = iminor(inode);

	if (!g_sens || minor < 0 || minor >= CH_MAX)
		return -ENODEV;
	file->private_data = &g_sens->ch[minor];
	return nonseekable_open(inode, file);
}

static ssize_t ch_read(struct file *file, char __user *buf, size_t count,
		       loff_t *ppos)
{
	struct sh_channel *ch = file->private_data;
	struct sh_sensor_event ev;
	size_t read = 0;

	if (count != 0 && count < sizeof(ev))
		return -EINVAL;
	if (count == 0)
		return 0;

	while (read + sizeof(ev) <= count && ch_pop(ch, &ev)) {
		if (copy_to_user(buf + read, &ev, sizeof(ev)))
			return -EFAULT;
		read += sizeof(ev);
	}
	return read;
}

static __poll_t ch_poll(struct file *file, poll_table *wait)
{
	struct sh_channel *ch = file->private_data;
	__poll_t mask = 0;
	unsigned long flags;

	poll_wait(file, &ch->wait, wait);
	spin_lock_irqsave(&ch->lock, flags);
	if (ch->head != ch->tail)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&ch->lock, flags);
	return mask;
}

static const struct file_operations ch_fops = {
	.owner = THIS_MODULE,
	.open = ch_open,
	.read = ch_read,
	.poll = ch_poll,
};

/* /dev/sensorlist */
static int sl_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static ssize_t sl_read(struct file *file, char __user *buf, size_t count,
		       loff_t *ppos)
{
	struct rm6785_sensors *s = g_sens;

	if (!s || !atomic_read(&s->list_ready))
		return -EINVAL;
	if (*ppos >= sizeof(s->list))
		return 0;
	if (count < sizeof(struct sensorlist_entry))
		return -EINVAL;
	if (count > sizeof(s->list) - *ppos)
		count = sizeof(s->list) - *ppos;
	spin_lock(&s->list_lock);
	if (copy_to_user(buf, (const u8 *)s->list + *ppos, count)) {
		spin_unlock(&s->list_lock);
		return -EFAULT;
	}
	*ppos += count;
	spin_unlock(&s->list_lock);
	return count;
}

static const struct file_operations sl_fops = {
	.owner = THIS_MODULE,
	.open = sl_open,
	.read = sl_read,
};

/* Common single-sensor sysfs helpers */
static ssize_t store_single_active(u8 st, const char *buf, size_t count)
{
	int handle = -1, en = -1;

	if (!g_sens)
		return -ENODEV;
	if (sscanf(buf, "%d,%d", &handle, &en) == 2)
		sh_set_enable(g_sens, st, en != 0);
	else if (buf[0] == '1')
		sh_set_enable(g_sens, st, true);
	else if (buf[0] == '0')
		sh_set_enable(g_sens, st, false);
	else
		return -EINVAL;
	return count;
}

static ssize_t store_single_batch(u8 st, const char *buf, size_t count)
{
	int handle, flag;
	s64 period_ns, latency_ns;

	if (!g_sens)
		return -ENODEV;
	if (sscanf(buf, "%d,%d,%lld,%lld", &handle, &flag, &period_ns,
		   &latency_ns) != 4)
		return -EINVAL;
	sh_set_batch(g_sens, st, period_ns, latency_ns);
	return count;
}

static ssize_t store_multi_active(const char *fmt, const char *buf, size_t count)
{
	int handle = -1, en = 0;

	if (!g_sens)
		return -ENODEV;
	if (sscanf(buf, fmt, &handle, &en) != 2)
		return -EINVAL;
	if (handle < 0 || TYPE_FROM_ID(handle) >= ST_MAX_NUM)
		return -EINVAL;
	sh_set_enable(g_sens, TYPE_FROM_ID(handle), en != 0);
	return count;
}

static ssize_t store_multi_batch(const char *buf, size_t count)
{
	int handle, flag;
	s64 period_ns, latency_ns;

	if (!g_sens)
		return -ENODEV;
	if (sscanf(buf, "%d,%d,%lld,%lld", &handle, &flag, &period_ns,
		   &latency_ns) != 4)
		return -EINVAL;
	if (handle < 0 || TYPE_FROM_ID(handle) >= ST_MAX_NUM)
		return -EINVAL;
	sh_set_batch(g_sens, TYPE_FROM_ID(handle), period_ns, latency_ns);
	return count;
}

static ssize_t store_multi_flush(const char *buf, size_t count)
{
	int handle;

	if (!g_sens)
		return -ENODEV;
	if (kstrtoint(buf, 10, &handle))
		return -EINVAL;
	if (handle < 0 || TYPE_FROM_ID(handle) >= ST_MAX_NUM)
		return -EINVAL;
	sh_flush(g_sens, TYPE_FROM_ID(handle));
	return count;
}

#define DEF_SINGLE_ATTRS(pfx, st, div_val) \
static ssize_t pfx##active_show(struct device *d, struct device_attribute *a, char *b) \
	{ return sysfs_emit(b, "%d\n", div_val); } \
static ssize_t pfx##active_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
	{ return store_single_active(st, b, c); } \
static ssize_t pfx##batch_show(struct device *d, struct device_attribute *a, char *b) \
	{ return sysfs_emit(b, "0\n"); } \
static ssize_t pfx##batch_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
	{ return store_single_batch(st, b, c); } \
static ssize_t pfx##flush_show(struct device *d, struct device_attribute *a, char *b) \
	{ return sysfs_emit(b, "0\n"); } \
static ssize_t pfx##flush_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
	{ if (g_sens) sh_flush(g_sens, st); return c; } \
static ssize_t pfx##devnum_show(struct device *d, struct device_attribute *a, char *b) \
	{ return sysfs_emit(b, "0\n"); } \
static ssize_t pfx##cali_show(struct device *d, struct device_attribute *a, char *b) \
	{ return sysfs_emit(b, "0 0 0\n"); } \
static ssize_t pfx##cali_store(struct device *d, struct device_attribute *a, const char *b, size_t c) \
	{ return c; } \
static DEVICE_ATTR_RW(pfx##active); \
static DEVICE_ATTR_RW(pfx##batch); \
static DEVICE_ATTR_RW(pfx##flush); \
static DEVICE_ATTR_RO(pfx##devnum); \
static DEVICE_ATTR_RW(pfx##cali);

static ssize_t gyroactive_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "7505747\n"); }
static ssize_t gyroactive_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_single_active(ST_GYRO, b, c); }
static ssize_t gyrobatch_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t gyrobatch_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_single_batch(ST_GYRO, b, c); }
static ssize_t gyroflush_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t gyroflush_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ if (g_sens) sh_flush(g_sens, ST_GYRO); return c; }
static ssize_t gyrodevnum_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t gyrocali_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0 0 0\n"); }
static ssize_t gyrocali_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return c; }
static DEVICE_ATTR_RW(gyroactive);
static DEVICE_ATTR_RW(gyrobatch);
static DEVICE_ATTR_RW(gyroflush);
static DEVICE_ATTR_RO(gyrodevnum);
static DEVICE_ATTR_RW(gyrocali);

DEF_SINGLE_ATTRS(acc, ST_ACCEL, 1000)
DEF_SINGLE_ATTRS(mag, ST_MAG, 100)		/* vendor maghub.h CONVERT_M_DIV=100 */
DEF_SINGLE_ATTRS(als, ST_LIGHT, 1000)
DEF_SINGLE_ATTRS(ps, ST_PROXIMITY, 1000)
DEF_SINGLE_ATTRS(baro, ST_PRESSURE, 100)	/* vendor barohub.c vender_div=100 */

static ssize_t accenablenodata_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t accenablenodata_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return c; }
static DEVICE_ATTR_RW(accenablenodata);

static ssize_t gyroenablenodata_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t gyroenablenodata_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return c; }
static DEVICE_ATTR_RW(gyroenablenodata);

static ssize_t magdev_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "%d\n", g_sens ? g_sens->mag_devid : 0); }
static DEVICE_ATTR_RO(magdev);

static ssize_t maglibinfo_show(struct device *d, struct device_attribute *a, char *b)
{
	struct {
		char libname[16];
		s8 layout;
		s8 deviceid;
	} info = { };

	if (g_sens) {
		strscpy(info.libname, g_sens->mag_libname, sizeof(info.libname));
		info.layout = g_sens->mag_layout;
		info.deviceid = g_sens->mag_devid;
	}
	memcpy(b, &info, sizeof(info));
	return sizeof(info);
}
static DEVICE_ATTR_RO(maglibinfo);

/* Multi-sensor channels: fusion, situ, step_c */
/* Match vendor vender_div: ori=100, grv/gmrv/rv=1000000, la/grav/unacc=1000,
 * ungyro=7505747 (DEGREE_TO_RAD, matching gyroactive), unmag=100 (matching
 * magactive/uncali_maghub.c), pdr=1000.
 */
static ssize_t fusionactive_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "100,1000000,1000000,1000000,1000,1000,1000,7505747,100,1000\n"); }
static ssize_t fusionactive_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_active("%d,%d", b, c); }
static ssize_t fusionbatch_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t fusionbatch_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_batch(b, c); }
static ssize_t fusionflush_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t fusionflush_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_flush(b, c); }
static ssize_t fusiondevnum_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static DEVICE_ATTR_RW(fusionactive);
static DEVICE_ATTR_RW(fusionbatch);
static DEVICE_ATTR_RW(fusionflush);
static DEVICE_ATTR_RO(fusiondevnum);

static ssize_t situactive_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t situactive_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_active("%d : %d", b, c); }
static ssize_t situbatch_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t situbatch_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_batch(b, c); }
static ssize_t situflush_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t situflush_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_flush(b, c); }
static ssize_t situdevnum_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static DEVICE_ATTR_RW(situactive);
static DEVICE_ATTR_RW(situbatch);
static DEVICE_ATTR_RW(situflush);
static DEVICE_ATTR_RO(situdevnum);

static ssize_t step_cactive_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "1\n"); }
static ssize_t step_cactive_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_active("%d,%d", b, c); }
static ssize_t step_cbatch_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t step_cbatch_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_batch(b, c); }
static ssize_t step_cflush_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t step_cflush_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return store_multi_flush(b, c); }
static ssize_t step_cdelay_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t step_cdelay_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return c; }
static ssize_t step_cenablenodata_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static ssize_t step_cenablenodata_store(struct device *d, struct device_attribute *a, const char *b, size_t c)
	{ return c; }
static ssize_t step_cdevnum_show(struct device *d, struct device_attribute *a, char *b)
	{ return sysfs_emit(b, "0\n"); }
static DEVICE_ATTR_RW(step_cactive);
static DEVICE_ATTR_RW(step_cbatch);
static DEVICE_ATTR_RW(step_cflush);
static DEVICE_ATTR_RW(step_cdelay);
static DEVICE_ATTR_RW(step_cenablenodata);
static DEVICE_ATTR_RO(step_cdevnum);

static ssize_t debug_info_show(struct device *d, struct device_attribute *a, char *b)
{
	struct rm6785_sensors *s = g_sens;

	if (!s)
		return -ENODEV;
	return sysfs_emit(b,
		"scp_ready=%d hub_inited=%d list_ready=%d ipi_rx=%u push_rx=%u disp=%u wp=%u rp=%u raw_wp=%u raw_rp=%u raw_sz=%u push_wp=%u ff=%u st=%u "
		"drop=%u(st=%u,fa=%u) "
		"chre=%u/%u(r=%#x,d0=%#x) sl=%d/%u,%d/%u,%d/%u,%d/%u,%d/%u,%d/%u,%d/%u "
		"acc=%u gyro=%u mag=%u als=%u ps=%u baro=%u fusion=%u situ=%u step=%u "
		"l_acc=%d,%d,%d l_gyro=%d,%d,%d l_mag=%d,%d,%d l_als=%d l_ps=%d l_ori=%d,%d,%d,%d\n",
		READ_ONCE(s->scp_ready), READ_ONCE(s->hub_inited),
		atomic_read(&s->list_ready), s->dbg_ipi_rx, s->dbg_push_rx,
		s->dbg_disp_cnt, s->dbg_last_wp, s->dbg_last_rp,
		s->dbg_raw_wp, s->dbg_raw_rp, s->dbg_raw_sz, s->dbg_push_wp,
		s->dbg_ff_cnt, s->dbg_last_st,
		s->dbg_drop_cnt, s->dbg_drop_st, s->dbg_drop_fa,
		s->dbg_chre_ok, s->dbg_chre_err,
		s->dbg_chre_last_reason, s->dbg_chre_last_d0,
		s->dbg_sl_ret[0], s->dbg_sl_err[0],
		s->dbg_sl_ret[1], s->dbg_sl_err[1],
		s->dbg_sl_ret[2], s->dbg_sl_err[2],
		s->dbg_sl_ret[3], s->dbg_sl_err[3],
		s->dbg_sl_ret[4], s->dbg_sl_err[4],
		s->dbg_sl_ret[5], s->dbg_sl_err[5],
		s->dbg_sl_ret[6], s->dbg_sl_err[6],
		s->ch[CH_ACC].rx_events,
		s->ch[CH_GYRO].rx_events, s->ch[CH_MAG].rx_events,
		s->ch[CH_ALS].rx_events, s->ch[CH_PS].rx_events,
		s->ch[CH_BARO].rx_events, s->ch[CH_FUSION].rx_events,
		s->ch[CH_SITU].rx_events, s->ch[CH_STEP_C].rx_events,
		s->dbg_last_acc[0], s->dbg_last_acc[1], s->dbg_last_acc[2],
		s->dbg_last_gyro[0], s->dbg_last_gyro[1], s->dbg_last_gyro[2],
		s->dbg_last_mag[0], s->dbg_last_mag[1], s->dbg_last_mag[2],
		s->dbg_last_als, s->dbg_last_ps,
		s->dbg_last_ori[0], s->dbg_last_ori[1],
		s->dbg_last_ori[2], s->dbg_last_ori[3]);
}
static DEVICE_ATTR_RO(debug_info);

static struct attribute *acc_attrs[] = {
	&dev_attr_accactive.attr, &dev_attr_accbatch.attr,
	&dev_attr_accflush.attr, &dev_attr_accdevnum.attr,
	&dev_attr_acccali.attr, &dev_attr_accenablenodata.attr,
	&dev_attr_debug_info.attr, NULL,
};
static struct attribute *gyro_attrs[] = {
	&dev_attr_gyroactive.attr, &dev_attr_gyrobatch.attr,
	&dev_attr_gyroflush.attr, &dev_attr_gyrodevnum.attr,
	&dev_attr_gyrocali.attr, &dev_attr_gyroenablenodata.attr, NULL,
};
static struct attribute *mag_attrs[] = {
	&dev_attr_magactive.attr, &dev_attr_magbatch.attr,
	&dev_attr_magflush.attr, &dev_attr_magdevnum.attr,
	&dev_attr_magcali.attr, &dev_attr_magdev.attr,
	&dev_attr_maglibinfo.attr, NULL,
};
static struct attribute *als_attrs[] = {
	&dev_attr_alsactive.attr, &dev_attr_alsbatch.attr,
	&dev_attr_alsflush.attr, &dev_attr_alsdevnum.attr,
	&dev_attr_alscali.attr, NULL,
};
static struct attribute *ps_attrs[] = {
	&dev_attr_psactive.attr, &dev_attr_psbatch.attr,
	&dev_attr_psflush.attr, &dev_attr_psdevnum.attr,
	&dev_attr_pscali.attr, NULL,
};
static struct attribute *baro_attrs[] = {
	&dev_attr_baroactive.attr, &dev_attr_barobatch.attr,
	&dev_attr_baroflush.attr, &dev_attr_barodevnum.attr, NULL,
};
static struct attribute *fusion_attrs[] = {
	&dev_attr_fusionactive.attr, &dev_attr_fusionbatch.attr,
	&dev_attr_fusionflush.attr, &dev_attr_fusiondevnum.attr, NULL,
};
static struct attribute *situ_attrs[] = {
	&dev_attr_situactive.attr, &dev_attr_situbatch.attr,
	&dev_attr_situflush.attr, &dev_attr_situdevnum.attr, NULL,
};
static struct attribute *step_c_attrs[] = {
	&dev_attr_step_cactive.attr, &dev_attr_step_cbatch.attr,
	&dev_attr_step_cflush.attr, &dev_attr_step_cdelay.attr,
	&dev_attr_step_cenablenodata.attr, &dev_attr_step_cdevnum.attr, NULL,
};

static const struct attribute_group ch_groups[CH_MAX] = {
	[CH_ACC]    = { .attrs = acc_attrs },
	[CH_GYRO]   = { .attrs = gyro_attrs },
	[CH_MAG]    = { .attrs = mag_attrs },
	[CH_ALS]    = { .attrs = als_attrs },
	[CH_PS]     = { .attrs = ps_attrs },
	[CH_BARO]   = { .attrs = baro_attrs },
	[CH_FUSION] = { .attrs = fusion_attrs },
	[CH_SITU]   = { .attrs = situ_attrs },
	[CH_STEP_C] = { .attrs = step_c_attrs },
};

static const char *const ch_names[CH_MAX] = {
	[CH_ACC]    = "m_acc_misc",
	[CH_GYRO]   = "m_gyro_misc",
	[CH_MAG]    = "m_mag_misc",
	[CH_ALS]    = "m_als_misc",
	[CH_PS]     = "m_ps_misc",
	[CH_BARO]   = "m_baro_misc",
	[CH_FUSION] = "m_fusion_misc",
	[CH_SITU]   = "m_situ_misc",
	[CH_STEP_C] = "m_step_c_misc",
};

static int __init rm6785_sensors_init(void)
{
	struct rm6785_sensors *s;
	int i, ret;

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	mutex_init(&s->cmd_lock);
	mutex_init(&s->ipi_req_lock);
	mutex_init(&s->chre_lock);
	spin_lock_init(&s->list_lock);
	init_completion(&s->ipi_rsp_comp);
	init_completion(&s->chre_rx_comp);
	INIT_WORK(&s->init_work, sh_init_work);
	INIT_WORK(&s->dispatch_work, sh_dispatch_work);
	INIT_DELAYED_WORK(&s->timesync_work, sh_timesync_work);

	for (i = 0; i < SL_MAX; i++)
		strscpy(s->list[i].name, "NULL", sizeof(s->list[i].name));

	s->cls = class_create("sensor");
	if (IS_ERR(s->cls)) {
		ret = PTR_ERR(s->cls);
		goto err_free;
	}

	s->major = register_chrdev(0, "sensor", &ch_fops);
	if (s->major < 0) {
		ret = s->major;
		goto err_cls;
	}

	for (i = 0; i < CH_MAX; i++) {
		s->ch[i].idx = i;
		s->ch[i].name = ch_names[i];
		spin_lock_init(&s->ch[i].lock);
		init_waitqueue_head(&s->ch[i].wait);
		s->ch[i].ring = vzalloc(SENSOR_RING_SIZE * sizeof(struct sh_sensor_event));
		if (!s->ch[i].ring) {
			ret = -ENOMEM;
			goto err_ch;
		}
		s->ch[i].dev = device_create(s->cls, NULL, MKDEV(s->major, i),
					     &s->ch[i], "%s", ch_names[i]);
		if (IS_ERR(s->ch[i].dev)) {
			ret = PTR_ERR(s->ch[i].dev);
			s->ch[i].dev = NULL;
			goto err_ch;
		}
		ret = sysfs_create_group(&s->ch[i].dev->kobj, &ch_groups[i]);
		if (ret)
			goto err_ch;
	}

	s->list_misc.minor = MISC_DYNAMIC_MINOR;
	s->list_misc.name = "sensorlist";
	s->list_misc.fops = &sl_fops;
	ret = misc_register(&s->list_misc);
	if (ret)
		goto err_ch;

	g_sens = s;
	s->scp_nb.notifier_call = sh_scp_notify_cb;
	rm6785_scp_register_notify(&s->scp_nb);
	s->pm_nb.notifier_call = sh_pm_notify_cb;
	register_pm_notifier(&s->pm_nb);

	pr_info("initialized (major=%d, %d channels)\n", s->major, CH_MAX);
	return 0;

err_ch:
	for (i = CH_MAX - 1; i >= 0; i--) {
		if (s->ch[i].dev) {
			sysfs_remove_group(&s->ch[i].dev->kobj, &ch_groups[i]);
			device_destroy(s->cls, MKDEV(s->major, i));
		}
		vfree(s->ch[i].ring);
	}
	unregister_chrdev(s->major, "sensor");
err_cls:
	class_destroy(s->cls);
err_free:
	kfree(s);
	return ret;
}

static void __exit rm6785_sensors_exit(void)
{
	struct rm6785_sensors *s = g_sens;
	int i;

	if (!s)
		return;
	unregister_pm_notifier(&s->pm_nb);
	rm6785_scp_unregister_notify(&s->scp_nb);
	cancel_delayed_work_sync(&s->timesync_work);
	cancel_work_sync(&s->init_work);
	cancel_work_sync(&s->dispatch_work);
	misc_deregister(&s->list_misc);
	for (i = 0; i < CH_MAX; i++) {
		if (s->ch[i].dev) {
			sysfs_remove_group(&s->ch[i].dev->kobj, &ch_groups[i]);
			device_destroy(s->cls, MKDEV(s->major, i));
		}
		vfree(s->ch[i].ring);
	}
	unregister_chrdev(s->major, "sensor");
	class_destroy(s->cls);
	g_sens = NULL;
	kfree(s);
}

late_initcall(rm6785_sensors_init);
module_exit(rm6785_sensors_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Minimal RM6785 sensors-1.0 bridge over rm6785-scp");
