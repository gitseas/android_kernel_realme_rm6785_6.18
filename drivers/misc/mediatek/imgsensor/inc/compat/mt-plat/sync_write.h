/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _COMPAT_MT_SYNC_WRITE_H_
#define _COMPAT_MT_SYNC_WRITE_H_

#include <linux/io.h>

#define mt_reg_sync_writel(v, a) writel((v), (void __iomem *)(a))
#define mt_reg_sync_writew(v, a) writew((v), (void __iomem *)(a))
#define mt_reg_sync_writeb(v, a) writeb((v), (void __iomem *)(a))

#endif /* _COMPAT_MT_SYNC_WRITE_H_ */
