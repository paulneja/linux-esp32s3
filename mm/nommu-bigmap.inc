/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Included by nommu.c after nommu-bank.inc. A private map that finds no free
 * run long enough is built from free 64 KB pieces wherever they are, lined up
 * in free entries of the cache MMU. The pieces stay in the linear map as well
 * and the data cache is tagged by virtual address: the linear lines are
 * written back n dropped before the window is used, and a page leaves the
 * window's lines before it is freed.
 */
#include <platform/cache.h>

#define BIG_DBUS	0x3c000000UL
#define BIG_ENTRIES	512
#define BIG_PAGES	(SZ_64K >> PAGE_SHIFT)
#define BIG_ORDER	ilog2(BIG_PAGES)
#define BIG_MAX		32
#define BIG_INVALID	BIT(14)

/* 1: when no run is long enough, 2: first, to test it */
static unsigned int nommu_bigmap = 1;
module_param_named(bigmap, nommu_bigmap, uint, 0644);
static unsigned long nommu_bigmap_maps;
module_param_named(bigmap_maps, nommu_bigmap_maps, ulong, 0444);
static unsigned int nommu_bigmap_entries;
module_param_named(bigmap_entries, nommu_bigmap_entries, uint, 0444);

static DEFINE_SPINLOCK(bigmap_lock);
static struct page *bigmap_page[BIG_ENTRIES];
static u8 bigmap_live[BIG_ENTRIES];

static unsigned int bigmap_entry(unsigned long addr)
{
	return (addr - BIG_DBUS) >> 16;
}

bool nommu_bigmap_addr(unsigned long addr)
{
	return addr >= BIG_DBUS && addr < PAGE_OFFSET &&
	       READ_ONCE(bigmap_page[bigmap_entry(addr)]);
}

static struct page *nommu_user_page(unsigned long addr)
{
	if (nommu_bigmap_addr(addr))
		return bigmap_page[bigmap_entry(addr)] + ((addr >> PAGE_SHIFT) & (BIG_PAGES - 1));
	return virt_to_page((void *)addr);
}

static u32 bigmap_lines(unsigned long bytes)
{
	return bytes / (16 << ((s3_rd(S3_DCACHE_CTRL) >> 3) & 3));
}

static void bigmap_set(unsigned int e, struct page *page)
{
	unsigned long lin = (unsigned long)page_address(page), win = BIG_DBUS + e * SZ_64K;
	u32 lines = bigmap_lines(SZ_64K), autoload;
	unsigned long flags;

	local_irq_save(flags);
	autoload = s3_autoload_suspend();
	s3_dcache_sync(S3_SYNC_WRITEBACK, lin, lines);
	s3_dcache_sync(S3_SYNC_INVALIDATE, lin, lines);
	mb();
	*s3_mmu_entry(win) = *s3_mmu_entry(lin);
	mb();
	s3_dcache_sync(S3_SYNC_INVALIDATE, win, lines);
	s3_autoload_resume(autoload);
	local_irq_restore(flags);
}

static bool bigmap_put(unsigned long addr)
{
	unsigned int e;
	unsigned long flags;
	struct page *page;
	u32 autoload;
	bool last;

	if (!nommu_bigmap_addr(addr))
		return false;
	e = bigmap_entry(addr);
	page = bigmap_page[e] + ((addr >> PAGE_SHIFT) & (BIG_PAGES - 1));

	local_irq_save(flags);
	autoload = s3_autoload_suspend();
	s3_dcache_sync(S3_SYNC_INVALIDATE, addr & PAGE_MASK, bigmap_lines(PAGE_SIZE));
	s3_autoload_resume(autoload);
	local_irq_restore(flags);

	spin_lock(&bigmap_lock);
	last = !--bigmap_live[e];
	if (last)
		WRITE_ONCE(bigmap_page[e], NULL);
	spin_unlock(&bigmap_lock);
	put_page(page);
	if (last) {
		local_irq_save(flags);
		mb();
		*s3_mmu_entry(BIG_DBUS + e * SZ_64K) = BIG_INVALID;
		mb();
		local_irq_restore(flags);
		esp32_mmu_window_put(e, 1);
		nommu_bigmap_entries--;
	}
	return true;
}

static bool bigmap_first(void)
{
	return READ_ONCE(nommu_bigmap) == 2;
}

static void *bigmap_alloc(unsigned long pages)
{
	unsigned int n = DIV_ROUND_UP(pages, BIG_PAGES), i;
	struct page *chunk[BIG_MAX];
	unsigned long j, base;
	int at;

	if (!READ_ONCE(nommu_bigmap) || pages <= BIG_PAGES || n > BIG_MAX)
		return NULL;
	for (i = 0; i < n; i++) {
		chunk[i] = alloc_pages(GFP_HIGHUSER_MOVABLE | __GFP_NOWARN | __GFP_NORETRY,
				       BIG_ORDER);
		if (!chunk[i])
			goto undo;
	}
	at = esp32_mmu_window_get(n);
	if (at < 0)
		goto undo;
	for (i = 0; i < n; i++) {
		split_page(chunk[i], BIG_ORDER);
		bigmap_set(at + i, chunk[i]);
		spin_lock(&bigmap_lock);
		bigmap_live[at + i] = BIG_PAGES;
		WRITE_ONCE(bigmap_page[at + i], chunk[i]);
		spin_unlock(&bigmap_lock);
	}
	nommu_bigmap_entries += n;
	nommu_bigmap_maps++;
	base = BIG_DBUS + at * SZ_64K;
	/* what the last piece has past the map goes back now */
	for (j = pages; j < n * BIG_PAGES; j++)
		bigmap_put(base + j * PAGE_SIZE);
	return (void *)base;

undo:
	while (i--)
		__free_pages(chunk[i], BIG_ORDER);
	return NULL;
}
