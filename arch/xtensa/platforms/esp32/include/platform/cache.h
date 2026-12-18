/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _XTENSA_PLATFORM_ESP32_CACHE_H
#define _XTENSA_PLATFORM_ESP32_CACHE_H

/* PSRAM is seen twice: data at 0x3c000000 through the data cache, code at
 * 0x42000000 through the instruction cache */
#define ESP32_DBUS_PSRAM	0x3c000000UL
#define ESP32_IBUS_PSRAM	0x42000000UL
#define ESP32_PSRAM_WINDOW	0x02000000UL
#define ESP32_IBUS_DELTA	(ESP32_IBUS_PSRAM - ESP32_DBUS_PSRAM)

/* write the data cache back over [addr, addr + size) on the data bus and
 * drop the instruction cache over the same bytes on the code bus */
void esp32_cache_sync(unsigned long addr, unsigned long size);

/* free cache MMU entries, shared w the flashmap, taken from the top */
int esp32_mmu_window_get(unsigned int count);
void esp32_mmu_window_put(unsigned int at, unsigned int count);

static inline unsigned long esp32_dbus_addr(unsigned long addr)
{
	if (addr >= ESP32_IBUS_PSRAM && addr < ESP32_IBUS_PSRAM + ESP32_PSRAM_WINDOW)
		return addr - ESP32_IBUS_DELTA;
	return addr;
}

#endif
