/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __RM6785_SCP_H__
#define __RM6785_SCP_H__

#include <linux/notifier.h>
#include <linux/types.h>

enum rm6785_scp_ipi_id {
	RM6785_IPI_WDT = 0,
	RM6785_IPI_TEST1,
	RM6785_IPI_LOGGER_ENABLE,
	RM6785_IPI_LOGGER_WAKEUP,
	RM6785_IPI_LOGGER_INIT_A,
	RM6785_IPI_VOW,
	RM6785_IPI_AUDIO,
	RM6785_IPI_DVT_TEST,
	RM6785_IPI_SENSOR,
	RM6785_IPI_TIME_SYNC,
	RM6785_IPI_SHF,
	RM6785_IPI_CONSYS,
	RM6785_IPI_SCP_A_READY,
	RM6785_IPI_APCCCI,
	RM6785_IPI_SCP_A_RAM_DUMP,
	RM6785_IPI_DVFS_DEBUG,
	RM6785_IPI_DVFS_FIX_OPP_SET,
	RM6785_IPI_DVFS_FIX_OPP_EN,
	RM6785_IPI_DVFS_LIMIT_OPP_SET,
	RM6785_IPI_DVFS_LIMIT_OPP_EN,
	RM6785_IPI_DVFS_DISABLE,
	RM6785_IPI_DVFS_SLEEP,
	RM6785_IPI_PMICW_MODE_DEBUG,
	RM6785_IPI_DVFS_SET_FREQ,
	RM6785_IPI_CHRE,
	RM6785_IPI_CHREX,
	RM6785_IPI_SCP_PLL_CTRL,
	RM6785_IPI_DO_AP_MSG,
	RM6785_IPI_DO_SCP_MSG,
	RM6785_IPI_MET_SCP,
	RM6785_IPI_SCP_TIMER,
	RM6785_IPI_SCP_ERROR_INFO,
	RM6785_IPI_SCPCTL,
	RM6785_IPI_SCP_LOG_FILTER = 33,
	RM6785_IPI_SENSOR_INIT_START = 34,
	RM6785_SCP_NR_IPI,
};

enum rm6785_scp_ipi_status {
	RM6785_SCP_IPI_ERROR = -1,
	RM6785_SCP_IPI_DONE = 0,
	RM6785_SCP_IPI_BUSY = 1,
};

enum rm6785_scp_notify_event {
	RM6785_SCP_EVENT_READY = 0,
	RM6785_SCP_EVENT_STOP = 1,
};

typedef void (*rm6785_scp_ipi_handler_t)(int id, void *data, unsigned int len);

bool rm6785_scp_is_ready(void);
int rm6785_scp_ipi_register(enum rm6785_scp_ipi_id id,
			    rm6785_scp_ipi_handler_t handler,
			    const char *name);
int rm6785_scp_ipi_unregister(enum rm6785_scp_ipi_id id);
enum rm6785_scp_ipi_status rm6785_scp_ipi_send(enum rm6785_scp_ipi_id id,
					       const void *buf,
					       unsigned int len,
					       bool wait);
int rm6785_scp_get_sens_mem(phys_addr_t *phys, void **virt, size_t *size);
void rm6785_scp_register_notify(struct notifier_block *nb);
void rm6785_scp_unregister_notify(struct notifier_block *nb);

#endif /* __RM6785_SCP_H__ */
