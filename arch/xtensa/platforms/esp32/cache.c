// SPDX-License-Identifier: GPL-2.0-only
/*
 * The two caches in front of the ESP32-S3's PSRAM. Code written through the
 * data cache runs through the instruction cache: the first is written back
 * and the second dropped over the bytes before they run. Module loading,
 * flush_icache_range and the cacheflush system call come here.
 */
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqflags.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/types.h>
#include <linux/export.h>
#include <asm/cacheflush.h>
#include <platform/cache.h>

#define EXTMEM			0x600c4000
#define DCACHE_CTRL		(EXTMEM + 0x00)
#define DCACHE_SYNC_CTRL	(EXTMEM + 0x28)
#define DCACHE_SYNC_ADDR	(EXTMEM + 0x2c)
#define DCACHE_SYNC_SIZE	(EXTMEM + 0x30)
#define DCACHE_WRITEBACK	BIT(1)
#define DCACHE_SYNC_DONE	BIT(3)
#define DCACHE_AUTOLOAD_CTRL	(EXTMEM + 0x4c)
#define DCACHE_AUTOLOAD_ENA	BIT(2)
#define DCACHE_AUTOLOAD_DONE	BIT(3)
#define DCACHE_FREEZE		(EXTMEM + 0x150)
#define DCACHE_FREEZE_ENA	BIT(0)
#define DCACHE_FREEZE_MODE	BIT(1)
#define DCACHE_FREEZE_DONE	BIT(2)
#define ICACHE_CTRL		(EXTMEM + 0x60)
#define ICACHE_SYNC_CTRL	(EXTMEM + 0x88)
#define ICACHE_SYNC_ADDR	(EXTMEM + 0x8c)
#define ICACHE_SYNC_SIZE	(EXTMEM + 0x90)
#define ICACHE_INVALIDATE	BIT(0)
#define ICACHE_SYNC_DONE	BIT(1)

/* the sync size registers count cache lines of the given size, not bytes;
 * interrupts stay off so no other sync, a fork bank switch's, lands between
 * the register writes */
static void sync_op(unsigned long ctrl, unsigned long addr_reg, unsigned long size_reg,
		    u32 op, u32 done, unsigned long addr, unsigned long size, u32 line)
{
	void __iomem *c = (void __iomem *)ctrl;
	unsigned long flags;
	u32 v;

	size += addr & (line - 1);
	addr &= ~(unsigned long)(line - 1);
	local_irq_save(flags);
	writel(addr, (void __iomem *)addr_reg);
	writel(DIV_ROUND_UP(size, line), (void __iomem *)size_reg);
	writel(op, c);
	readl_poll_timeout_atomic(c, v, v & done, 0, 100000);
	local_irq_restore(flags);
}

static void dcache_writeback_frozen(unsigned long addr)
{
	u32 t, m;

	writel(addr, (void __iomem *)DCACHE_SYNC_ADDR);
	writel(1, (void __iomem *)DCACHE_SYNC_SIZE);
	/* nothing behind the data cache may be touched while it is frozen */
	asm volatile("	memw\n"
		     "	l32i	%[t], %[f], 0\n"
		     "	movi	%[m], %[nmode]\n"
		     "	and	%[t], %[t], %[m]\n"
		     "	movi	%[m], %[ena]\n"
		     "	or	%[t], %[t], %[m]\n"
		     "	s32i	%[t], %[f], 0\n"
		     "	memw\n"
		     "	movi	%[m], %[fdone]\n"
		     "1:	l32i	%[t], %[f], 0\n"
		     "	memw\n"
		     "	bnone	%[t], %[m], 1b\n"
		     "	movi	%[t], %[wb]\n"
		     "	s32i	%[t], %[s], 0\n"
		     "	memw\n"
		     "	movi	%[m], %[sdone]\n"
		     "2:	l32i	%[t], %[s], 0\n"
		     "	memw\n"
		     "	bnone	%[t], %[m], 2b\n"
		     "	l32i	%[t], %[f], 0\n"
		     "	movi	%[m], %[nena]\n"
		     "	and	%[t], %[t], %[m]\n"
		     "	s32i	%[t], %[f], 0\n"
		     "	memw\n"
		     "	movi	%[m], %[fdone]\n"
		     "3:	l32i	%[t], %[f], 0\n"
		     "	memw\n"
		     "	bany	%[t], %[m], 3b\n"
		     : [t] "=&r" (t), [m] "=&r" (m)
		     : [f] "r" (DCACHE_FREEZE), [s] "r" (DCACHE_SYNC_CTRL),
		       [nmode] "i" (~DCACHE_FREEZE_MODE), [ena] "i" (DCACHE_FREEZE_ENA),
		       [nena] "i" (~DCACHE_FREEZE_ENA), [fdone] "i" (DCACHE_FREEZE_DONE),
		       [wb] "i" (DCACHE_WRITEBACK), [sdone] "i" (DCACHE_SYNC_DONE)
		     : "memory");
}

static void dcache_writeback(unsigned long addr, unsigned long size, u32 line)
{
	void __iomem *al = (void __iomem *)DCACHE_AUTOLOAD_CTRL;
	unsigned long end = addr + size;
	unsigned long lo = round_up(addr, line), hi = round_down(end, line);
	unsigned long flags;
	u32 autoload, v;

	local_irq_save(flags);
	if (addr < lo)
		dcache_writeback_frozen(round_down(addr, line));
	if (hi < end && hi >= lo)
		dcache_writeback_frozen(hi);
	if (lo < hi) {
		autoload = readl(al);
		writel(autoload & ~DCACHE_AUTOLOAD_ENA, al);
		readl_poll_timeout_atomic(al, v, v & DCACHE_AUTOLOAD_DONE, 0, 100000);
		sync_op(DCACHE_SYNC_CTRL, DCACHE_SYNC_ADDR, DCACHE_SYNC_SIZE, DCACHE_WRITEBACK, DCACHE_SYNC_DONE,
			lo, hi - lo, line);
		writel(readl(al) | (autoload & DCACHE_AUTOLOAD_ENA), al);
	}
	local_irq_restore(flags);
}

/* the window holds flash pages too, the kernel's own code among them: only
 * the 64 KB pages the cache MMU maps to PSRAM are synced, one at a time, so
 * interrupts are never off for more than a page */
#define MMU_TABLE		0x600c5000
#define MMU_PAGE		0x10000UL
#define MMU_KIND		(BIT(15) | BIT(14))
#define MMU_PSRAM		BIT(15)

static bool psram_page(unsigned long addr)
{
	u32 e = readl((void __iomem *)(MMU_TABLE + 4 * ((addr & (ESP32_PSRAM_WINDOW - 1)) >> 16)));

	return (e & MMU_KIND) == MMU_PSRAM;
}

void esp32_cache_sync(unsigned long addr, unsigned long size)
{
	unsigned long end, next;

	addr = esp32_dbus_addr(addr);
	if (!size || addr < ESP32_DBUS_PSRAM || addr >= ESP32_DBUS_PSRAM + ESP32_PSRAM_WINDOW)
		return;
	if (size > ESP32_DBUS_PSRAM + ESP32_PSRAM_WINDOW - addr)
		size = ESP32_DBUS_PSRAM + ESP32_PSRAM_WINDOW - addr;
	for (end = addr + size; addr < end; addr = next) {
		next = min((addr & ~(MMU_PAGE - 1)) + MMU_PAGE, end);
		if (!psram_page(addr))
			continue;
		dcache_writeback(addr, next - addr, 16 << ((readl((void __iomem *)DCACHE_CTRL) >> 3) & 3));
		sync_op(ICACHE_SYNC_CTRL, ICACHE_SYNC_ADDR, ICACHE_SYNC_SIZE, ICACHE_INVALIDATE, ICACHE_SYNC_DONE,
			addr + ESP32_IBUS_DELTA, next - addr, 16 << ((readl((void __iomem *)ICACHE_CTRL) >> 3) & 1));
	}
}

void esp32_flush_icache_range(unsigned long start, unsigned long end)
{
	if (end > start)
		esp32_cache_sync(start, end - start);
}
EXPORT_SYMBOL(esp32_flush_icache_range);
