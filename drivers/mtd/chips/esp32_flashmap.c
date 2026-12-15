// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 Paulneja
 *
 * An mtd made of scattered erase blocks of another one. A read only map
 * (FLASHMAP_XIP) gets its blocks lined up in free entries of the ESP32-S3
 * cache MMU, so cramfs on it still runs from flash.
 */
#include <linux/capability.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mtd/esp32-flash.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <uapi/mtd/esp32-flashmap.h>

#include <platform/cache.h>

#define MMU_TABLE	0x600c5000
#define MMU_ENTRIES	512
#define MMU_INVALID	0x4000
#define PAGE_64K	0x10000
#define IBUS		0x42000000
#define DBUS		0x3c000000

#define EXTMEM			0x600c4000
#define DCACHE_SYNC_CTRL	(EXTMEM + 0x28)
#define DCACHE_SYNC_ADDR	(EXTMEM + 0x2c)
#define DCACHE_SYNC_SIZE	(EXTMEM + 0x30)
#define DCACHE_INVALIDATE	BIT(0)
#define DCACHE_SYNC_DONE	BIT(3)
#define ICACHE_SYNC_CTRL	(EXTMEM + 0x88)
#define ICACHE_SYNC_ADDR	(EXTMEM + 0x8c)
#define ICACHE_SYNC_SIZE	(EXTMEM + 0x90)
#define ICACHE_INVALIDATE	BIT(0)
#define ICACHE_SYNC_DONE	BIT(1)

struct fmap {
	struct mtd_info mtd;
	struct mtd_info *parent;
	struct list_head list;
	struct work_struct free;
	bool dead;
	u32 flags, offset, count;
	int win;
	char name[FLASHMAP_NAME];
	u32 block[];
};

static DEFINE_MUTEX(lock);
static LIST_HEAD(maps);
static u32 __iomem *mmu;
static bool window_ready;
static DECLARE_BITMAP(window, MMU_ENTRIES);

/* the sync size registers count cache lines, not bytes */
static u32 dcache_lines(unsigned long bytes)
{
	return bytes / (16 << ((readl((void __iomem *)EXTMEM) >> 3) & 3));
}

static u32 icache_lines(unsigned long bytes)
{
	return bytes / (16 << ((readl((void __iomem *)(EXTMEM + 0x60)) >> 3) & 1));
}

static void cache_sync(unsigned long ctrl, unsigned long addr_reg, unsigned long size_reg,
		       u32 op, u32 done, unsigned long addr, u32 lines)
{
	void __iomem *c = (void __iomem *)ctrl;
	u32 v;

	writel(addr, (void __iomem *)addr_reg);
	writel(lines, (void __iomem *)size_reg);
	writel(op, c);
	readl_poll_timeout_atomic(c, v, v & done, 0, 100000);
}

/*
 * The window is reused for other blocks, so nothing of the old ones may stay
 * cached. One page at a time: a sync over more than 256 KB held the cache
 * long enough for core 0 to miss its watchdog.
 */
static void set_window(struct fmap *f, bool on)
{
	for (u32 i = 0; i < f->count; i++) {
		unsigned long at = (f->win + i) * PAGE_64K;
		bool locked = esp32_flash_lock();

		writel(on ? mtd_get_master_ofs(f->parent, (u64)f->block[i] * PAGE_64K) / PAGE_64K :
			    MMU_INVALID, &mmu[f->win + i]);
		cache_sync(DCACHE_SYNC_CTRL, DCACHE_SYNC_ADDR, DCACHE_SYNC_SIZE, DCACHE_INVALIDATE,
			   DCACHE_SYNC_DONE, DBUS + at, dcache_lines(PAGE_64K));
		cache_sync(ICACHE_SYNC_CTRL, ICACHE_SYNC_ADDR, ICACHE_SYNC_SIZE, ICACHE_INVALIDATE,
			   ICACHE_SYNC_DONE, IBUS + at, icache_lines(PAGE_64K));
		if (locked)
			esp32_flash_unlock();
		cond_resched();
	}
}

static loff_t to_parent(struct fmap *f, loff_t ofs)
{
	u32 es = f->parent->erasesize;
	u64 b = ofs + f->offset;
	u32 rest = do_div(b, es);

	return (loff_t)f->block[b] * es + rest;
}

static size_t chunk(struct fmap *f, loff_t ofs, size_t len)
{
	u32 es = f->parent->erasesize;
	u64 b = ofs + f->offset;
	size_t left = es - do_div(b, es);

	return min(len, left);
}

static int fmap_read(struct mtd_info *mtd, loff_t from, size_t len, size_t *retlen, u_char *buf)
{
	struct fmap *f = mtd->priv;
	int ret = 0;

	*retlen = 0;
	while (len) {
		size_t n = chunk(f, from, len), r = 0;

		ret = mtd_read(f->parent, to_parent(f, from), n, &r, buf);
		*retlen += r;
		if (ret && !mtd_is_bitflip(ret))
			return ret;
		from += n, buf += n, len -= n;
	}
	return ret;
}

static int fmap_write(struct mtd_info *mtd, loff_t to, size_t len, size_t *retlen,
		      const u_char *buf)
{
	struct fmap *f = mtd->priv;

	*retlen = 0;
	while (len) {
		size_t n = chunk(f, to, len), r = 0;
		int ret = mtd_write(f->parent, to_parent(f, to), n, &r, buf);

		*retlen += r;
		if (ret)
			return ret;
		to += n, buf += n, len -= n;
	}
	return 0;
}

static int fmap_erase(struct mtd_info *mtd, struct erase_info *instr)
{
	struct fmap *f = mtd->priv;
	u64 addr = instr->addr, end = instr->addr + instr->len;

	for (; addr < end; addr += mtd->erasesize) {
		struct erase_info ei = {.addr = to_parent(f, addr), .len = mtd->erasesize};
		int ret = mtd_erase(f->parent, &ei);

		if (ret) {
			instr->fail_addr = addr;
			return ret;
		}
	}
	return 0;
}

static bool in_order(struct fmap *f)
{
	for (u32 i = 1; i < f->count; i++)
		if (f->block[i] != f->block[0] + i)
			return false;
	return true;
}

static int fmap_point(struct mtd_info *mtd, loff_t from, size_t len, size_t *retlen,
		      void **virt, resource_size_t *phys)
{
	struct fmap *f = mtd->priv;
	unsigned long at;

	if (f->win < 0)
		return mtd_point(f->parent, to_parent(f, from), len, retlen, virt, phys);
	at = IBUS + f->win * PAGE_64K + f->offset + (unsigned long)from;
	*virt = (void *)at;
	if (phys)
		*phys = at;
	*retlen = len;
	return 0;
}

static int fmap_unpoint(struct mtd_info *mtd, loff_t from, size_t len)
{
	struct fmap *f = mtd->priv;

	return f->win < 0 ? mtd_unpoint(f->parent, to_parent(f, from), len) : 0;
}

static int map_window(struct fmap *f)
{
	unsigned long at = bitmap_find_next_zero_area(window, MMU_ENTRIES, 0, f->count, 0);

	if (at >= MMU_ENTRIES)
		return -ENOSPC;
	bitmap_set(window, at, f->count);
	f->win = at;
	set_window(f, true);
	return 0;
}

int esp32_mmu_window_get(unsigned int count)
{
	int at = -1;

	mutex_lock(&lock);
	if (window_ready && count && count <= MMU_ENTRIES)
		for (at = MMU_ENTRIES - count; at >= 0; at--)
			if (find_next_bit(window, at + count, at) >= at + count)
				break;
	if (at >= 0)
		bitmap_set(window, at, count);
	mutex_unlock(&lock);
	return at >= 0 ? at : -ENOSPC;
}

void esp32_mmu_window_put(unsigned int at, unsigned int count)
{
	mutex_lock(&lock);
	bitmap_clear(window, at, count);
	mutex_unlock(&lock);
}

static void unmap_window(struct fmap *f)
{
	if (f->win < 0)
		return;
	set_window(f, false);
	bitmap_clear(window, f->win, f->count);
	f->win = -1;
}

static void fmap_free(struct work_struct *work)
{
	struct fmap *f = container_of(work, struct fmap, free);

	mutex_lock(&lock);
	unmap_window(f);
	mutex_unlock(&lock);
	put_mtd_device(f->parent);
	kfree(f);
}

/* runs under mtd_table_mutex after every put, a mount can outlive the del */
static void fmap_put_device(struct mtd_info *mtd)
{
	struct fmap *f = mtd->priv;

	if (f->dead && !kref_read(&mtd->refcnt))
		schedule_work(&f->free);
}

static struct fmap *find(const char *name)
{
	struct fmap *f;

	list_for_each_entry(f, &maps, list)
		if (!strcmp(f->name, name))
			return f;
	return NULL;
}

static int fmap_add(struct flashmap_add *a)
{
	bool xip = a->flags & FLASHMAP_XIP;
	struct mtd_info *parent;
	struct fmap *f;
	u32 blocks;
	int ret;

	a->name[FLASHMAP_NAME - 1] = 0;
	if (!a->name[0] || !a->count || a->count > FLASHMAP_MAX || a->flags & ~FLASHMAP_XIP)
		return -EINVAL;
	if (find(a->name))
		return -EEXIST;
	parent = get_mtd_device(NULL, a->parent);
	if (IS_ERR(parent))
		return PTR_ERR(parent);
	ret = -EINVAL;
	if (a->offset >= parent->erasesize || (a->offset && !xip))
		goto put;
	/* the MMU maps 64 KB pages, the flash's erase blocks */
	ret = -EOPNOTSUPP;
	if (xip && (parent->erasesize != PAGE_64K || !mtd_get_master(parent)->_point))
		goto put;
	blocks = div_u64(parent->size, parent->erasesize);
	f = kzalloc(struct_size(f, block, a->count), GFP_KERNEL);
	if (!f) {
		ret = -ENOMEM;
		goto put;
	}
	INIT_WORK(&f->free, fmap_free);
	f->parent = parent;
	f->flags = a->flags;
	f->offset = a->offset;
	f->count = a->count;
	f->win = -1;
	strscpy(f->name, a->name, sizeof(f->name));
	ret = -EINVAL;
	for (u32 i = 0; i < a->count; i++) {
		if (a->block[i] >= blocks)
			goto free;
		for (u32 j = 0; j < i; j++)
			if (a->block[j] == a->block[i])
				goto free;
		f->block[i] = a->block[i];
	}
	if (xip && !in_order(f)) {
		ret = map_window(f);
		if (ret)
			goto free;
	}
	f->mtd.name = f->name;
	f->mtd.type = xip ? MTD_ROM : parent->type;
	f->mtd.flags = xip ? MTD_NO_ERASE : parent->flags;
	f->mtd.size = (u64)a->count * parent->erasesize - a->offset;
	f->mtd.erasesize = parent->erasesize;
	f->mtd.writesize = parent->writesize;
	f->mtd.writebufsize = parent->writebufsize;
	f->mtd.owner = THIS_MODULE;
	f->mtd.priv = f;
	f->mtd._read = fmap_read;
	f->mtd._put_device = fmap_put_device;
	if (xip) {
		f->mtd._point = fmap_point;
		f->mtd._unpoint = fmap_unpoint;
	} else {
		f->mtd._write = fmap_write;
		f->mtd._erase = fmap_erase;
	}
	ret = mtd_device_register(&f->mtd, NULL, 0);
	if (ret)
		goto unmap;
	list_add(&f->list, &maps);
	return 0;
unmap:
	unmap_window(f);
free:
	kfree(f);
put:
	put_mtd_device(parent);
	return ret;
}

static int fmap_del(const char *name)
{
	struct fmap *f = find(name);
	int ret;

	if (!f)
		return -ENOENT;
	ret = PTR_ERR_OR_ZERO(get_mtd_device(&f->mtd, -1));
	if (ret)
		return ret;
	/* the registration and ours, anything more is a mount */
	if (kref_read(&f->mtd.refcnt) > 2)
		ret = -EBUSY;
	else
		ret = mtd_device_unregister(&f->mtd);
	if (!ret) {
		list_del(&f->list);
		f->dead = true;
	}
	put_mtd_device(&f->mtd);
	return ret;
}

static long fmap_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	char name[FLASHMAP_NAME];
	struct flashmap_add *a;
	long ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	switch (cmd) {
	case FLASHMAP_ADD:
		a = memdup_user((void __user *)arg, sizeof(*a));
		if (IS_ERR(a))
			return PTR_ERR(a);
		mutex_lock(&lock);
		ret = fmap_add(a);
		mutex_unlock(&lock);
		kfree(a);
		return ret;
	case FLASHMAP_DEL:
		if (copy_from_user(name, (void __user *)arg, sizeof(name)))
			return -EFAULT;
		name[FLASHMAP_NAME - 1] = 0;
		mutex_lock(&lock);
		ret = fmap_del(name);
		mutex_unlock(&lock);
		return ret;
	}
	return -ENOTTY;
}

static const struct file_operations fmap_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = fmap_ioctl,
};

static struct miscdevice fmap_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "flashmap",
	.fops = &fmap_fops,
};

static int __init fmap_init(void)
{
	mmu = ioremap(MMU_TABLE, MMU_ENTRIES * 4);
	if (!mmu)
		return -ENOMEM;
	/* entries the firmware left invalid are the window, the rest are taken */
	for (int i = 0; i < MMU_ENTRIES; i++)
		if (!(readl(&mmu[i]) & MMU_INVALID))
			set_bit(i, window);
	pr_info("flashmap: %u MMU entries free for blocks out of order\n",
		MMU_ENTRIES - bitmap_weight(window, MMU_ENTRIES));
	window_ready = true;
	return misc_register(&fmap_dev);
}
module_init(fmap_init);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("ESP32-S3 mtd of scattered erase blocks, run in place through the cache MMU");
