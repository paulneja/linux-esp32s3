/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SERIAL_ESP32_H
#define _LINUX_SERIAL_ESP32_H

#include <linux/compiler.h>
#include <linux/io.h>
#include <linux/types.h>

#define ESP32_UART_STASH_BYTES	1024

struct esp32_uart_stash {
	u32 base;
	u32 cnt_mask;
	u32 len;
	u32 buf[ESP32_UART_STASH_BYTES / 4];
};

#ifdef CONFIG_SERIAL_ESP32

extern struct esp32_uart_stash esp32_uart_stash;
void esp32_uart_stash_push(void);
#define ESP32_UART_STASH	(&esp32_uart_stash)

/*
 * Called while core 0 has the flash cache off: no calls, nothing in PSRAM,
 * and the stash lives in IRAM, which only takes 32 bit accesses.
 */
static __always_inline void esp32_uart_stash_poll(struct esp32_uart_stash *s)
{
	u32 base = READ_ONCE(s->base);
	u32 len, n;

	if (!base)
		return;
	len = READ_ONCE(s->len);
	n = readl((void __iomem *)(base + 0x1c)) & READ_ONCE(s->cnt_mask);
	for (; n && len < ESP32_UART_STASH_BYTES; n--, len++) {
		u32 c = readl((void __iomem *)base) & 0xff;
		u32 *w = &s->buf[len / 4];
		u32 shift = len % 4 * 8;

		WRITE_ONCE(*w, (shift ? READ_ONCE(*w) : 0) | c << shift);
	}
	WRITE_ONCE(s->len, len);
}

#else

#define ESP32_UART_STASH	NULL
static inline void esp32_uart_stash_push(void) {}
static __always_inline void esp32_uart_stash_poll(struct esp32_uart_stash *s) {}

#endif

#endif
