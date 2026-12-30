// SPDX-License-Identifier: GPL-2.0-only
/* Minimal Android /dev/ion compatibility bridge backed by Linux 7.3.10 dma-buf.
 * Matches Android 4.14 / Begonia ION UAPI (ALLOC, FREE, MAP/SHARE, IMPORT,
 * SYNC, HEAP_QUERY) so vendor allocator/surfaceflinger/composer can open
 * /dev/ion and allocate mappable dma-buf buffers on Linux 7.3.10.
 */
#include <linux/debugfs.h>
#include <linux/dma-buf.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/iosys-map.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>

#define ION_IOC_MAGIC		'I'
#define MAX_HEAP_NAME		32

struct ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	int handle;
};

struct ion_compat_allocation_data {
	__u32 len;
	__u32 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
};

struct ion_new_allocation_data {
	__u64 len;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_fd_data {
	int handle;
	int fd;
};

struct ion_handle_data {
	int handle;
};

struct ion_custom_data {
	unsigned int cmd;
	unsigned long arg;
};

struct ion_compat_custom_data {
	__u32 cmd;
	__u32 arg;
};

struct ion_heap_data {
	char name[MAX_HEAP_NAME];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_COMPAT_ALLOC	_IOWR(ION_IOC_MAGIC, 0, struct ion_compat_allocation_data)
#define ION_IOC_NEW_ALLOC	_IOWR(ION_IOC_MAGIC, 0, struct ion_new_allocation_data)
#define ION_IOC_FREE		_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define ION_IOC_MAP		_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE		_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT		_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_CUSTOM		_IOWR(ION_IOC_MAGIC, 6, struct ion_custom_data)
#define ION_IOC_COMPAT_CUSTOM	_IOWR(ION_IOC_MAGIC, 6, struct ion_compat_custom_data)
#define ION_IOC_SYNC		_IOWR(ION_IOC_MAGIC, 7, struct ion_fd_data)
#define ION_IOC_HEAP_QUERY	_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)

#define ION_MAX_ALLOC_SIZE	(64UL * 1024 * 1024)
#define ION_FLAG_CACHED		1U

/* MTK ION custom ioctl ABI (matching Suzaku-bka ion_drv.h) */
enum bg_ion_cmds {
	BG_ION_CMD_SYSTEM = 0,
	BG_ION_CMD_MULTIMEDIA = 1,
	BG_ION_CMD_MULTIMEDIA_SEC = 2,
};

enum bg_ion_sys_cmds {
	BG_ION_SYS_CACHE_SYNC = 0,
	BG_ION_SYS_GET_PHYS = 1,
	BG_ION_SYS_GET_CLIENT = 2,
	BG_ION_SYS_SET_HANDLE_BACKTRACE = 3,
	BG_ION_SYS_SET_CLIENT_NAME = 4,
	BG_ION_SYS_DMA_OP = 5,
};

enum bg_ion_mm_cmds {
	BG_ION_MM_CONFIG_BUFFER = 0,
	BG_ION_MM_SET_DEBUG_INFO = 1,
	BG_ION_MM_GET_DEBUG_INFO = 2,
	BG_ION_MM_SET_SF_BUF_INFO = 3,
	BG_ION_MM_GET_SF_BUF_INFO = 4,
	BG_ION_MM_CONFIG_BUFFER_EXT = 5,
	BG_ION_MM_ACQ_CACHE_POOL = 6,
	BG_ION_MM_QRY_CACHE_POOL = 7,
	BG_ION_MM_GET_IOVA = 8,
	BG_ION_MM_GET_IOVA_EXT = 9,
};

enum bg_ion_cache_sync_type {
	BG_ION_CACHE_CLEAN_BY_RANGE = 0,
	BG_ION_CACHE_INVALID_BY_RANGE = 1,
	BG_ION_CACHE_FLUSH_BY_RANGE = 2,
	BG_ION_CACHE_CLEAN_BY_RANGE_USE_PA = 3,
	BG_ION_CACHE_INVALID_BY_RANGE_USE_PA = 4,
	BG_ION_CACHE_FLUSH_BY_RANGE_USE_PA = 5,
	BG_ION_CACHE_CLEAN_ALL = 6,
	BG_ION_CACHE_INVALID_ALL = 7,
	BG_ION_CACHE_FLUSH_ALL = 8,
};

struct bg_ion_sys_cache_sync_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	enum bg_ion_cache_sync_type sync_type;
	unsigned long long iova;
};

struct bg_ion_sys_get_phys_param {
	union {
		int handle;
		void *kernel_handle;
	};
	unsigned long phy_addr;
	unsigned long len;
};

struct bg_ion_dma_param {
	union {
		int handle;
		void *kernel_handle;
	};
	void *va;
	unsigned int size;
	int dma_type;
	int dma_dir;
};

struct bg_ion_sys_data {
	enum bg_ion_sys_cmds sys_cmd;
	union {
		struct bg_ion_sys_cache_sync_param cache_sync_param;
		struct bg_ion_sys_get_phys_param get_phys_param;
		unsigned int get_client_param;
		char client_name[48];
		struct bg_ion_dma_param dma_param;
		u8 _pad[128];
	};
};

struct bg_ion_mm_config_buffer_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
};

struct bg_ion_mm_get_iova_param {
	union {
		int handle;
		void *kernel_handle;
	};
	int module_id;
	unsigned int security;
	unsigned int coherent;
	unsigned int reserve_iova_start;
	unsigned int reserve_iova_end;
	unsigned long long phy_addr;
	unsigned long len;
};

struct bg_ion_mm_data {
	enum bg_ion_mm_cmds mm_cmd;
	union {
		struct bg_ion_mm_config_buffer_param config_buffer_param;
		struct bg_ion_mm_get_iova_param get_phys_param;
		u8 _pad[80];
	};
};

/* 32-bit ARM EABI5 compat layouts (matching kernel-bakasu compat_ion.c) */
struct bg_ion_compat_sys_cache_sync_param {
	__s32 handle;
	__u32 va;
	__u32 size;
	__u32 sync_type;
	__u64 iova;
};

struct bg_ion_compat_sys_get_phys_param {
	__s32 handle;
	__u32 phy_addr;
	__u32 len;
};

struct bg_ion_compat_dma_param {
	__s32 handle;
	__u32 va;
	__u32 size;
	__s32 dma_type;
	__s32 dma_dir;
};

struct bg_ion_compat_sys_data {
	__u32 sys_cmd;
	union {
		struct bg_ion_compat_sys_cache_sync_param cache_sync_param;
		struct bg_ion_compat_sys_get_phys_param get_phys_param;
		__u32 get_client_param;
		char client_name[48];
		struct bg_ion_compat_dma_param dma_param;
	};
};

struct bg_ion_compat_mm_config_buffer_param {
	__s32 handle;
	__s32 module_id;
	__u32 security;
	__u32 coherent;
	__u32 reserve_iova_start;
	__u32 reserve_iova_end;
};

struct bg_ion_compat_mm_get_iova_param {
	__s32 handle;
	__s32 module_id;
	__u32 security;
	__u32 coherent;
	__u32 reserve_iova_start;
	__u32 reserve_iova_end;
	__u64 phy_addr;
	__u32 len;
};

struct bg_ion_compat_mm_data {
	__u32 mm_cmd;
	__u32 _pad0; /* ARM32 EABI aligns union containing u64 to 8 bytes */
	union {
		struct bg_ion_compat_mm_config_buffer_param config_buffer_param;
		struct bg_ion_compat_mm_get_iova_param get_phys_param;
	};
};

/* M4U 3.2 bridge (defined in drivers/soc/mediatek/camera/m4u/m4u.c) */
#define BG_M4U_FLAGS_SG_READY	(1 << 4)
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
int m4u_alloc_mva_sg(struct port_mva_info_t *port_info,
		     struct sg_table *sg_table);
int m4u_dealloc_mva_sg(int eModuleID, struct sg_table *sg_table,
		       const unsigned int buf_size,
		       const unsigned int MVA);
int __weak m4u_alloc_mva_sg(struct port_mva_info_t *port_info,
			    struct sg_table *sg_table)
{
	return -ENODEV;
}
int __weak m4u_dealloc_mva_sg(int eModuleID, struct sg_table *sg_table,
			      const unsigned int buf_size,
			      const unsigned int MVA)
{
	return 0;
}
void bg_ion_flush_uncached_buffers(void);
int bg_ion_get_disp_mva(struct dma_buf *dmabuf, u32 *mva_out);

struct bg_ion_buf {
	size_t size;
	unsigned int nr_pages;
	struct page **pages;
	void *cached_vaddr;
	struct mutex mva_lock;
	struct sg_table *m4u_sgt;
	u32 mva;
	int m4u_module_id;
	bool m4u_mapped;
	bool cached;
	struct list_head uncached_node;
};

static LIST_HEAD(g_uncached_bufs);
static DEFINE_MUTEX(g_uncached_lock);
static u32 g_flush_max_kb = 256;

void bg_ion_flush_uncached_buffers(void)
{
	struct bg_ion_buf *buf;
	unsigned int i, cnt = 0, uncached = 0, skipped_big = 0;
	size_t max_bytes = (size_t)READ_ONCE(g_flush_max_kb) * 1024UL;
	size_t max_big = 0;

	if (!max_bytes)
		return;
	if (!mutex_trylock(&g_uncached_lock))
		return;
	list_for_each_entry(buf, &g_uncached_bufs, uncached_node) {
		if (!READ_ONCE(buf->m4u_mapped))
			continue;
		if (!buf->cached) {
			uncached++;
			continue;
		}
		if (buf->size > max_bytes) {
			skipped_big++;
			if (buf->size > max_big)
				max_big = buf->size;
			continue;
		}
		for (i = 0; i < buf->nr_pages; i++) {
			unsigned long va = (unsigned long)page_address(buf->pages[i]);

			dcache_clean_inval_poc(va, va + PAGE_SIZE);
		}
		cnt++;
	}
	mutex_unlock(&g_uncached_lock);
	pr_info_once("begonia-ion: CMDQ pre-flush synced %u cached m4u bufs (skipped %u WC, %u >%uKB max=%zu)\n",
		     cnt, uncached, skipped_big, READ_ONCE(g_flush_max_kb), max_big);
}
EXPORT_SYMBOL(bg_ion_flush_uncached_buffers);

struct bg_ion_handle {
	struct dma_buf *dmabuf;
	int ref;
};

struct bg_ion_client {
	struct mutex lock;
	struct idr handles;
};

static struct dma_buf *bg_ion_get_handle_dmabuf(struct bg_ion_client *client,
						int handle)
{
	struct bg_ion_handle *h;
	struct dma_buf *dmabuf = NULL;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle);
	if (h && h->dmabuf) {
		dmabuf = h->dmabuf;
		get_dma_buf(dmabuf);
	}
	mutex_unlock(&client->lock);
	return dmabuf;
}

static int bg_ion_add_handle(struct bg_ion_client *client,
			     struct dma_buf *dmabuf, bool dedup)
{
	struct bg_ion_handle *h;
	int id;

	mutex_lock(&client->lock);
	if (dedup) {
		idr_for_each_entry(&client->handles, h, id) {
			if (h->dmabuf == dmabuf) {
				h->ref++;
				mutex_unlock(&client->lock);
				/* Caller holds an extra dma_buf ref from dma_buf_get. */
				dma_buf_put(dmabuf);
				return id;
			}
		}
	}
	h = kmalloc(sizeof(*h), GFP_KERNEL);
	if (!h) {
		mutex_unlock(&client->lock);
		return -ENOMEM;
	}
	h->dmabuf = dmabuf;
	h->ref = 1;
	id = idr_alloc(&client->handles, h, 1, 0, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0)
		kfree(h);
	return id;
}

static int bg_ion_put_handle(struct bg_ion_client *client, int handle)
{
	struct bg_ion_handle *h;
	struct dma_buf *dmabuf = NULL;

	mutex_lock(&client->lock);
	h = idr_find(&client->handles, handle);
	if (!h) {
		mutex_unlock(&client->lock);
		return -EINVAL;
	}
	if (--h->ref <= 0) {
		idr_remove(&client->handles, handle);
		dmabuf = h->dmabuf;
		kfree(h);
	}
	mutex_unlock(&client->lock);
	if (dmabuf)
		dma_buf_put(dmabuf);
	return 0;
}

static struct sg_table *bg_ion_map_dma_buf(struct dma_buf_attachment *att,
					   enum dma_data_direction dir)
{
	struct bg_ion_buf *buf = att->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table_from_pages(sgt, buf->pages, buf->nr_pages,
					0, buf->size, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	if (dma_map_sgtable(att->dev, sgt, dir, 0)) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	return sgt;
}

static void bg_ion_unmap_dma_buf(struct dma_buf_attachment *att,
				 struct sg_table *sgt,
				 enum dma_data_direction dir)
{
	dma_unmap_sgtable(att->dev, sgt, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);
}

static void bg_ion_release(struct dma_buf *dmabuf)
{
	struct bg_ion_buf *buf = dmabuf->priv;
	unsigned int i;

	if (!list_empty(&buf->uncached_node)) {
		mutex_lock(&g_uncached_lock);
		list_del_init(&buf->uncached_node);
		mutex_unlock(&g_uncached_lock);
	}
	if (buf->cached_vaddr)
		vunmap(buf->cached_vaddr);
	if (buf->m4u_mapped && m4u_dealloc_mva_sg && buf->m4u_sgt)
		m4u_dealloc_mva_sg(buf->m4u_module_id, buf->m4u_sgt,
				   buf->size, buf->mva);
	if (buf->m4u_sgt) {
		sg_free_table(buf->m4u_sgt);
		kfree(buf->m4u_sgt);
	}
	for (i = 0; i < buf->nr_pages; i++)
		if (buf->pages[i])
			__free_page(buf->pages[i]);
	kvfree(buf->pages);
	kfree(buf);
}

static int bg_ion_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct bg_ion_buf *buf = dmabuf->priv;
	unsigned long addr = vma->vm_start;
	unsigned long pgoff = vma->vm_pgoff;
	unsigned long left = vma->vm_end - vma->vm_start;
	unsigned int i;

	if (pgoff >= buf->nr_pages || (left >> PAGE_SHIFT) > buf->nr_pages - pgoff)
		return -EINVAL;
	if (!buf->cached)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	for (i = pgoff; left > 0 && i < buf->nr_pages; i++) {
		int ret = vm_insert_page(vma, addr, buf->pages[i]);

		if (ret)
			return ret;
		addr += PAGE_SIZE;
		left -= PAGE_SIZE;
	}
	return 0;
}

static int bg_ion_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct bg_ion_buf *buf = dmabuf->priv;

	/* Cache vmap mapping for the lifetime of the dma_buf so 60fps display
	 * scanout does not trigger 60x/sec 8-CPU TLB shootdown IPIs on vunmap.
	 */
	if (!buf->cached_vaddr) {
		void *vaddr = vmap(buf->pages, buf->nr_pages, VM_MAP, PAGE_KERNEL);

		if (!vaddr)
			return -ENOMEM;
		if (cmpxchg(&buf->cached_vaddr, NULL, vaddr) != NULL)
			vunmap(vaddr);
	}
	iosys_map_set_vaddr(map, buf->cached_vaddr);
	return 0;
}

static void bg_ion_vunmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	iosys_map_clear(map);
}

static int bg_ion_begin_cpu_access(struct dma_buf *dmabuf,
				   enum dma_data_direction dir)
{
	struct bg_ion_buf *buf = dmabuf->priv;
	unsigned int i;

	if (dir == DMA_FROM_DEVICE || dir == DMA_BIDIRECTIONAL) {
		for (i = 0; i < buf->nr_pages; i++) {
			unsigned long va = (unsigned long)page_address(buf->pages[i]);

			dcache_inval_poc(va, va + PAGE_SIZE);
		}
	}
	return 0;
}

static int bg_ion_end_cpu_access(struct dma_buf *dmabuf,
				 enum dma_data_direction dir)
{
	struct bg_ion_buf *buf = dmabuf->priv;
	unsigned int i;

	if (dir == DMA_TO_DEVICE || dir == DMA_BIDIRECTIONAL) {
		for (i = 0; i < buf->nr_pages; i++) {
			unsigned long va = (unsigned long)page_address(buf->pages[i]);

			dcache_clean_inval_poc(va, va + PAGE_SIZE);
		}
	}
	return 0;
}

static const struct dma_buf_ops bg_ion_dmabuf_ops = {
	.map_dma_buf		= bg_ion_map_dma_buf,
	.unmap_dma_buf		= bg_ion_unmap_dma_buf,
	.release		= bg_ion_release,
	.mmap			= bg_ion_mmap,
	.vmap			= bg_ion_vmap,
	.vunmap			= bg_ion_vunmap,
	.begin_cpu_access	= bg_ion_begin_cpu_access,
	.end_cpu_access		= bg_ion_end_cpu_access,
};

int bg_ion_get_disp_mva(struct dma_buf *dmabuf, u32 *mva_out)
{
	struct bg_ion_buf *buf;

	if (!dmabuf || !mva_out || dmabuf->ops != &bg_ion_dmabuf_ops)
		return -EINVAL;
	buf = dmabuf->priv;
	if (!buf)
		return -EINVAL;
	if (READ_ONCE(buf->m4u_mapped) && buf->mva) {
		*mva_out = buf->mva;
		return 0;
	}
	mutex_lock(&buf->mva_lock);
	if (!buf->m4u_mapped && m4u_alloc_mva_sg) {
		struct port_mva_info_t pi = {0};
		struct sg_table *sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);

		if (sgt && !sg_alloc_table_from_pages(sgt, buf->pages,
				buf->nr_pages, 0, buf->size, GFP_KERNEL)) {
			pi.emoduleid = 3; /* M4U_PORT_DISP_OVL0 */
			pi.buf_size = buf->size;
			pi.flags = BG_M4U_FLAGS_SG_READY;
			if (!m4u_alloc_mva_sg(&pi, sgt) && pi.mva) {
				buf->m4u_sgt = sgt;
				buf->mva = pi.mva;
				buf->m4u_module_id = pi.emoduleid;
				smp_wmb();
				buf->m4u_mapped = true;
			} else {
				sg_free_table(sgt);
				kfree(sgt);
			}
		} else {
			kfree(sgt);
		}
	}
	*mva_out = buf->mva;
	mutex_unlock(&buf->mva_lock);
	return *mva_out ? 0 : -ENODEV;
}
EXPORT_SYMBOL(bg_ion_get_disp_mva);

static struct dma_buf *bg_ion_alloc_dmabuf(size_t len, unsigned int flags)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct bg_ion_buf *buf;
	struct dma_buf *dmabuf;
	unsigned int i;

	len = PAGE_ALIGN(len);
	if (!len || len > ION_MAX_ALLOC_SIZE)
		return ERR_PTR(-EINVAL);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	buf->size = len;
	buf->nr_pages = len >> PAGE_SHIFT;
	buf->cached = !!(flags & ION_FLAG_CACHED);
	INIT_LIST_HEAD(&buf->uncached_node);
	mutex_init(&buf->mva_lock);
	buf->m4u_module_id = -1;
	buf->pages = kvmalloc_array(buf->nr_pages, sizeof(struct page *),
				    GFP_KERNEL | __GFP_ZERO);
	if (!buf->pages) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	for (i = 0; i < buf->nr_pages; i++) {
		unsigned long va;

		buf->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!buf->pages[i])
			goto err_pages;
		/* Flush zeroed dirty cache lines to DRAM so later eviction
		 * cannot clobber non-coherent Mali-G76 AFBC writes.
		 */
		va = (unsigned long)page_address(buf->pages[i]);
		dcache_clean_inval_poc(va, va + PAGE_SIZE);
	}

	exp.ops = &bg_ion_dmabuf_ops;
	exp.size = len;
	exp.flags = O_RDWR;
	exp.priv = buf;
	dmabuf = dma_buf_export(&exp);
	if (IS_ERR(dmabuf))
		goto err_pages;
	if (buf->size <= (8UL * 1024 * 1024)) {
		mutex_lock(&g_uncached_lock);
		list_add_tail(&buf->uncached_node, &g_uncached_bufs);
		mutex_unlock(&g_uncached_lock);
	}
	return dmabuf;

err_pages:
	for (i = 0; i < buf->nr_pages; i++)
		if (buf->pages[i])
			__free_page(buf->pages[i]);
	kvfree(buf->pages);
	kfree(buf);
	return ERR_PTR(-ENOMEM);
}

static int bg_ion_open(struct inode *inode, struct file *file)
{
	struct bg_ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;
	mutex_init(&client->lock);
	idr_init(&client->handles);
	file->private_data = client;
	return 0;
}

static int bg_ion_release_client(struct inode *inode, struct file *file)
{
	struct bg_ion_client *client = file->private_data;
	struct bg_ion_handle *h;
	int id;

	mutex_lock(&client->lock);
	idr_for_each_entry(&client->handles, h, id) {
		idr_remove(&client->handles, id);
		if (h->dmabuf)
			dma_buf_put(h->dmabuf);
		kfree(h);
	}
	mutex_unlock(&client->lock);
	idr_destroy(&client->handles);
	kfree(client);
	return 0;
}

static int bg_ion_query_heaps(struct ion_heap_query *q)
{
	static const struct ion_heap_data heaps[] = {
		{ .name = "ion_system_heap", .type = 0, .heap_id = 0 },
		{ .name = "ion_mm_heap", .type = 0, .heap_id = 10 },
	};
	unsigned int max_cnt = q->cnt;

	q->cnt = ARRAY_SIZE(heaps);
	if (!q->heaps)
		return 0;
	if (max_cnt < ARRAY_SIZE(heaps))
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(q->heaps), heaps, sizeof(heaps)))
		return -EFAULT;
	return 0;
}

static long bg_ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct bg_ion_client *client = file->private_data;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case ION_IOC_ALLOC: {
		struct ion_allocation_data data;
		struct dma_buf *dmabuf;
		int id;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = bg_ion_alloc_dmabuf(data.len, data.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		id = bg_ion_add_handle(client, dmabuf, false);
		if (id < 0) {
			dma_buf_put(dmabuf);
			return id;
		}
		data.handle = id;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			bg_ion_put_handle(client, id);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_COMPAT_ALLOC: {
		struct ion_compat_allocation_data data;
		struct dma_buf *dmabuf;
		int id;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = bg_ion_alloc_dmabuf(data.len, data.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		id = bg_ion_add_handle(client, dmabuf, false);
		if (id < 0) {
			dma_buf_put(dmabuf);
			return id;
		}
		data.handle = id;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			bg_ion_put_handle(client, id);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_NEW_ALLOC: {
		struct ion_new_allocation_data data;
		struct dma_buf *dmabuf;
		int fd;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = bg_ion_alloc_dmabuf(data.len, data.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}
		data.fd = fd;
		if (copy_to_user(uarg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case ION_IOC_FREE: {
		struct ion_handle_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return bg_ion_put_handle(client, data.handle);
	}
	case ION_IOC_MAP:
	case ION_IOC_SHARE: {
		struct ion_fd_data data;
		struct dma_buf *dmabuf;
		int fd;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = bg_ion_get_handle_dmabuf(client, data.handle);
		if (!dmabuf)
			return -EINVAL;
		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}
		data.fd = fd;
		if (copy_to_user(uarg, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case ION_IOC_IMPORT: {
		struct ion_fd_data data;
		struct dma_buf *dmabuf;
		int id;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = dma_buf_get(data.fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		id = bg_ion_add_handle(client, dmabuf, true);
		if (id < 0) {
			dma_buf_put(dmabuf);
			return id;
		}
		data.handle = id;
		if (copy_to_user(uarg, &data, sizeof(data))) {
			bg_ion_put_handle(client, id);
			return -EFAULT;
		}
		return 0;
	}
	case ION_IOC_SYNC: {
		struct ion_fd_data data;
		struct dma_buf *dmabuf;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		dmabuf = dma_buf_get(data.fd);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);
		dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		dma_buf_put(dmabuf);
		return 0;
	}
	case ION_IOC_HEAP_QUERY: {
		struct ion_heap_query q;
		int ret;

		if (copy_from_user(&q, uarg, sizeof(q)))
			return -EFAULT;
		ret = bg_ion_query_heaps(&q);
		if (ret)
			return ret;
		if (copy_to_user(uarg, &q, sizeof(q)))
			return -EFAULT;
		return 0;
	}
	case ION_IOC_CUSTOM:
	case ION_IOC_COMPAT_CUSTOM: {
		struct ion_custom_data custom;
		bool is_compat = (cmd == ION_IOC_COMPAT_CUSTOM);
		void __user *carg;

		if (is_compat) {
			struct ion_compat_custom_data c32;

			if (copy_from_user(&c32, uarg, sizeof(c32)))
				return -EFAULT;
			custom.cmd = c32.cmd;
			custom.arg = c32.arg;
		} else {
			if (copy_from_user(&custom, uarg, sizeof(custom)))
				return -EFAULT;
		}
		carg = (void __user *)custom.arg;

		if (custom.cmd == BG_ION_CMD_SYSTEM) {
			struct bg_ion_sys_data sdata;
			struct bg_ion_compat_sys_data sdata32;
			struct dma_buf *dmabuf = NULL;
			struct bg_ion_buf *buf;

			if (is_compat) {
				__u32 sys_cmd;

				if (copy_from_user(&sys_cmd, carg, sizeof(sys_cmd)))
					return -EFAULT;
				memset(&sdata, 0, sizeof(sdata));
				sdata.sys_cmd = sys_cmd;
				if (sys_cmd == BG_ION_SYS_GET_PHYS) {
					if (copy_from_user(&sdata32.get_phys_param,
							   (u8 __user *)carg + offsetof(struct bg_ion_compat_sys_data, get_phys_param),
							   sizeof(sdata32.get_phys_param)))
						return -EFAULT;
					sdata.get_phys_param.handle = sdata32.get_phys_param.handle;
				} else if (sys_cmd == BG_ION_SYS_CACHE_SYNC) {
					if (copy_from_user(&sdata32.cache_sync_param,
							   (u8 __user *)carg + offsetof(struct bg_ion_compat_sys_data, cache_sync_param),
							   sizeof(sdata32.cache_sync_param)))
						return -EFAULT;
					sdata.cache_sync_param.handle = sdata32.cache_sync_param.handle;
					sdata.cache_sync_param.size = sdata32.cache_sync_param.size;
					sdata.cache_sync_param.sync_type = sdata32.cache_sync_param.sync_type;
					sdata.cache_sync_param.iova = sdata32.cache_sync_param.iova;
				} else if (sys_cmd == BG_ION_SYS_DMA_OP) {
					if (copy_from_user(&sdata32.dma_param,
							   (u8 __user *)carg + offsetof(struct bg_ion_compat_sys_data, dma_param),
							   sizeof(sdata32.dma_param)))
						return -EFAULT;
					sdata.dma_param.handle = sdata32.dma_param.handle;
					sdata.dma_param.size = sdata32.dma_param.size;
					sdata.dma_param.dma_type = sdata32.dma_param.dma_type;
					sdata.dma_param.dma_dir = sdata32.dma_param.dma_dir;
				}
			} else {
				if (copy_from_user(&sdata, carg, sizeof(sdata)))
					return -EFAULT;
			}

			if (sdata.sys_cmd == BG_ION_SYS_GET_PHYS) {
				dmabuf = bg_ion_get_handle_dmabuf(client,
							sdata.get_phys_param.handle);
				if (!dmabuf || dmabuf->ops != &bg_ion_dmabuf_ops) {
					if (dmabuf)
						dma_buf_put(dmabuf);
					return -EINVAL;
				}
				buf = dmabuf->priv;
				mutex_lock(&buf->mva_lock);
				if (!buf->m4u_mapped && m4u_alloc_mva_sg) {
					struct port_mva_info_t pi = {0};
					struct sg_table *sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);

					if (sgt && !sg_alloc_table_from_pages(sgt, buf->pages,
							buf->nr_pages, 0, buf->size, GFP_KERNEL)) {
						pi.emoduleid = (buf->m4u_module_id >= 0) ?
							       buf->m4u_module_id : 0;
						pi.buf_size = buf->size;
						pi.flags = BG_M4U_FLAGS_SG_READY;
						if (!m4u_alloc_mva_sg(&pi, sgt) && pi.mva) {
							buf->m4u_sgt = sgt;
							buf->mva = pi.mva;
							buf->m4u_module_id = pi.emoduleid;
							buf->m4u_mapped = true;
						} else {
							sg_free_table(sgt);
							kfree(sgt);
						}
					} else {
						kfree(sgt);
					}
				}
				sdata.get_phys_param.phy_addr = buf->mva;
				sdata.get_phys_param.len = buf->size;
				mutex_unlock(&buf->mva_lock);
				dma_buf_put(dmabuf);
				if (is_compat) {
					sdata32.get_phys_param.handle = sdata.get_phys_param.handle;
					sdata32.get_phys_param.phy_addr = (__u32)sdata.get_phys_param.phy_addr;
					sdata32.get_phys_param.len = (__u32)sdata.get_phys_param.len;
					if (copy_to_user((u8 __user *)carg + offsetof(struct bg_ion_compat_sys_data, get_phys_param),
							 &sdata32.get_phys_param,
							 sizeof(sdata32.get_phys_param)))
						return -EFAULT;
					return 0;
				}
				if (copy_to_user(carg, &sdata, sizeof(sdata)))
					return -EFAULT;
				return 0;
			} else if (sdata.sys_cmd == BG_ION_SYS_CACHE_SYNC) {
				unsigned int i;
				int id;

				if (sdata.cache_sync_param.sync_type >= BG_ION_CACHE_CLEAN_ALL) {
					struct bg_ion_handle *h;

					mutex_lock(&client->lock);
					idr_for_each_entry(&client->handles, h, id) {
						dmabuf = h->dmabuf;
						if (!dmabuf || dmabuf->ops != &bg_ion_dmabuf_ops)
							continue;
						buf = dmabuf->priv;
						for (i = 0; i < buf->nr_pages; i++) {
							unsigned long va = (unsigned long)page_address(buf->pages[i]);

							dcache_clean_inval_poc(va, va + PAGE_SIZE);
						}
					}
					mutex_unlock(&client->lock);
					return 0;
				}
				dmabuf = bg_ion_get_handle_dmabuf(client,
							sdata.cache_sync_param.handle);
				if (dmabuf && dmabuf->ops == &bg_ion_dmabuf_ops) {
					buf = dmabuf->priv;
					for (i = 0; i < buf->nr_pages; i++) {
						unsigned long va = (unsigned long)page_address(buf->pages[i]);

						if (sdata.cache_sync_param.sync_type == BG_ION_CACHE_INVALID_BY_RANGE ||
						    sdata.cache_sync_param.sync_type == BG_ION_CACHE_INVALID_BY_RANGE_USE_PA)
							dcache_inval_poc(va, va + PAGE_SIZE);
						else
							dcache_clean_inval_poc(va, va + PAGE_SIZE);
					}
				}
				if (dmabuf)
					dma_buf_put(dmabuf);
				return 0;
			} else if (sdata.sys_cmd == BG_ION_SYS_DMA_OP) {
				unsigned int i;

				dmabuf = bg_ion_get_handle_dmabuf(client,
							sdata.dma_param.handle);
				if (dmabuf && dmabuf->ops == &bg_ion_dmabuf_ops) {
					buf = dmabuf->priv;
					for (i = 0; i < buf->nr_pages; i++) {
						unsigned long va = (unsigned long)page_address(buf->pages[i]);

						dcache_clean_inval_poc(va, va + PAGE_SIZE);
					}
				}
				if (dmabuf)
					dma_buf_put(dmabuf);
				return 0;
			}
			return 0;
		}

		if (custom.cmd == BG_ION_CMD_MULTIMEDIA) {
			struct bg_ion_mm_data mdata;
			struct bg_ion_compat_mm_data mdata32;
			struct dma_buf *dmabuf = NULL;
			struct bg_ion_buf *buf;

			if (is_compat) {
				if (copy_from_user(&mdata32, carg, sizeof(mdata32)))
					return -EFAULT;
				memset(&mdata, 0, sizeof(mdata));
				mdata.mm_cmd = mdata32.mm_cmd;
				if (mdata.mm_cmd == BG_ION_MM_CONFIG_BUFFER ||
				    mdata.mm_cmd == BG_ION_MM_CONFIG_BUFFER_EXT) {
					mdata.config_buffer_param.handle = mdata32.config_buffer_param.handle;
					mdata.config_buffer_param.module_id = mdata32.config_buffer_param.module_id;
					mdata.config_buffer_param.security = mdata32.config_buffer_param.security;
					mdata.config_buffer_param.coherent = mdata32.config_buffer_param.coherent;
					mdata.config_buffer_param.reserve_iova_start = mdata32.config_buffer_param.reserve_iova_start;
					mdata.config_buffer_param.reserve_iova_end = mdata32.config_buffer_param.reserve_iova_end;
				} else if (mdata.mm_cmd == BG_ION_MM_GET_IOVA ||
					   mdata.mm_cmd == BG_ION_MM_GET_IOVA_EXT) {
					mdata.get_phys_param.handle = mdata32.get_phys_param.handle;
					mdata.get_phys_param.module_id = mdata32.get_phys_param.module_id;
					mdata.get_phys_param.security = mdata32.get_phys_param.security;
					mdata.get_phys_param.coherent = mdata32.get_phys_param.coherent;
					mdata.get_phys_param.reserve_iova_start = mdata32.get_phys_param.reserve_iova_start;
					mdata.get_phys_param.reserve_iova_end = mdata32.get_phys_param.reserve_iova_end;
				}
			} else {
				if (copy_from_user(&mdata, carg, sizeof(mdata)))
					return -EFAULT;
			}

			if (mdata.mm_cmd == BG_ION_MM_CONFIG_BUFFER ||
			    mdata.mm_cmd == BG_ION_MM_CONFIG_BUFFER_EXT) {
				dmabuf = bg_ion_get_handle_dmabuf(client,
							mdata.config_buffer_param.handle);
				if (dmabuf && dmabuf->ops == &bg_ion_dmabuf_ops) {
					buf = dmabuf->priv;
					mutex_lock(&buf->mva_lock);
					if (mdata.config_buffer_param.module_id >= 0)
						buf->m4u_module_id =
							mdata.config_buffer_param.module_id;
					mutex_unlock(&buf->mva_lock);
				}
				if (dmabuf)
					dma_buf_put(dmabuf);
				return 0;
			} else if (mdata.mm_cmd == BG_ION_MM_GET_IOVA ||
				   mdata.mm_cmd == BG_ION_MM_GET_IOVA_EXT) {
				dmabuf = bg_ion_get_handle_dmabuf(client,
							mdata.get_phys_param.handle);
				if (!dmabuf || dmabuf->ops != &bg_ion_dmabuf_ops) {
					pr_warn_ratelimited("rm6785-ion: GET_IOVA non-ion dmabuf=%p ops=%ps compat=%d handle=%d\n",
							    dmabuf, dmabuf ? dmabuf->ops : NULL,
							    is_compat, mdata.get_phys_param.handle);
					if (dmabuf)
						dma_buf_put(dmabuf);
					return -EINVAL;
				}
				buf = dmabuf->priv;
				mutex_lock(&buf->mva_lock);
				if (!buf->m4u_mapped && m4u_alloc_mva_sg) {
					struct port_mva_info_t pi = {0};
					struct sg_table *sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);

					if (sgt && !sg_alloc_table_from_pages(sgt, buf->pages,
							buf->nr_pages, 0, buf->size, GFP_KERNEL)) {
						int mid = mdata.get_phys_param.module_id;
						int mret;

						if (mid < 0)
							mid = (buf->m4u_module_id >= 0) ?
							      buf->m4u_module_id : 0;
						pi.emoduleid = mid;
						pi.buf_size = buf->size;
						pi.security = mdata.get_phys_param.security;
						pi.cache_coherent = mdata.get_phys_param.coherent;
						pi.iova_start = mdata.get_phys_param.reserve_iova_start;
						pi.iova_end = mdata.get_phys_param.reserve_iova_end;
						pi.flags = BG_M4U_FLAGS_SG_READY;
						mret = m4u_alloc_mva_sg(&pi, sgt);
						if (!mret && pi.mva) {
							buf->m4u_sgt = sgt;
							buf->mva = pi.mva;
							buf->m4u_module_id = pi.emoduleid;
							buf->m4u_mapped = true;
						} else {
							pr_warn_ratelimited("rm6785-ion: m4u_alloc_mva_sg failed ret=%d mva=%#x mid=%d sz=%zu\n",
									    mret, pi.mva, mid, buf->size);
							sg_free_table(sgt);
							kfree(sgt);
						}
					} else {
						kfree(sgt);
					}
				}
				mdata.get_phys_param.phy_addr = buf->mva;
				mdata.get_phys_param.len = buf->size;
				mutex_unlock(&buf->mva_lock);
				dma_buf_put(dmabuf);
				if (is_compat) {
					mdata32.get_phys_param.phy_addr = mdata.get_phys_param.phy_addr;
					mdata32.get_phys_param.len = (__u32)mdata.get_phys_param.len;
					if (copy_to_user((u8 __user *)carg + offsetof(struct bg_ion_compat_mm_data, get_phys_param),
							 &mdata32.get_phys_param,
							 sizeof(mdata32.get_phys_param)))
						return -EFAULT;
					return 0;
				}
				if (copy_to_user(carg, &mdata, sizeof(mdata)))
					return -EFAULT;
				return 0;
			}
			return 0;
		}
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations bg_ion_fops = {
	.owner		= THIS_MODULE,
	.open		= bg_ion_open,
	.release	= bg_ion_release_client,
	.unlocked_ioctl	= bg_ion_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= bg_ion_ioctl,
#endif
};

static struct miscdevice bg_ion_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "ion",
	.fops	= &bg_ion_fops,
};

#include <linux/seq_file.h>

static int bg_ion_dbg_show(struct seq_file *m, void *v)
{
	struct bg_ion_buf *buf;
	unsigned int total = 0, cached = 0, uncached = 0;
	size_t total_kb = 0, flush_kb = 0;
	size_t max_bytes = (size_t)READ_ONCE(g_flush_max_kb) * 1024UL;

	seq_printf(m, "flush_max_kb=%u\n", READ_ONCE(g_flush_max_kb));
	mutex_lock(&g_uncached_lock);
	list_for_each_entry(buf, &g_uncached_bufs, uncached_node) {
		total++;
		total_kb += buf->size >> 10;
		if (buf->cached)
			cached++;
		else
			uncached++;
		if (buf->m4u_mapped && buf->cached && buf->size <= max_bytes)
			flush_kb += buf->size >> 10;
		if (buf->m4u_mapped)
			seq_printf(m, "mod=%d cached=%d kb=%zu mva=%#x\n",
				   buf->m4u_module_id, buf->cached,
				   buf->size >> 10, buf->mva);
	}
	mutex_unlock(&g_uncached_lock);
	seq_printf(m, "SUMMARY total=%u cached=%u uncached=%u total_kb=%zu flushed_per_kick_kb=%zu\n",
		   total, cached, uncached, total_kb, flush_kb);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(bg_ion_dbg);

static int __init begonia_ion_init(void)
{
	debugfs_create_u32("begonia_ion_flush_max_kb", 0644, NULL, &g_flush_max_kb);
	debugfs_create_file("begonia_ion", 0444, NULL, NULL, &bg_ion_dbg_fops);
	return misc_register(&bg_ion_misc);
}
device_initcall(begonia_ion_init);
