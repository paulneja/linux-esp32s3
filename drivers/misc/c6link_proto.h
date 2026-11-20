/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The ESP SDIO slave packet counters, shared by c6link.c and the user mode
 * harness in tools/testing/c6link. Nothing here touches the bus.
 */
#ifndef C6LINK_PROTO_H
#define C6LINK_PROTO_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/ioctl.h>
#else
#include <stdint.h>
#include <linux/ioctl.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
#endif

#define C6L_TOKEN_RDATA		0x044
#define C6L_INT_RAW		0x050
#define C6L_INT_ST		0x058
#define C6L_PKT_LEN		0x060
#define C6L_CONF_W0		0x06C
/* a byte written here raises the C6's interrupts 0 to 7 */
#define C6L_SLAVE_INT		0x08C
#define C6L_INT_CLR		0x0D4
#define C6L_FUNC1_INT_ENA	0x0DC

#define C6L_END_ADDR		0x1F800
#define C6L_BLOCK		512
#define C6L_TOKEN_MASK		0xFFF
#define C6L_LEN_MASK		0xFFFFF
#define C6L_INT_GENERAL		0xFFu
#define C6L_INT_READY		(1u << 7)
/* asks the agent to drop what it queued n start its counters again */
#define C6L_SLAVE_RESTART	(1u << 0)
#define C6L_INT_NEW_PACKET	(1u << 23)
#define C6L_INT_ENABLE		(C6L_INT_GENERAL | C6L_INT_NEW_PACKET)

/* shared bytes the agent fills in */
#define C6L_SHARED_N		11
#define C6L_MAGIC		"C6AG"

/* more than this waiting means the counters no longer match the C6's */
#define C6L_RX_SANE		0x20000

/* shared byte n, as essl_sdio.c maps it (24 to 27 are the slave interrupt) */
static inline u32 c6l_shared_addr(unsigned int n)
{
	if (n >= 28)
		n += 4;
	return C6L_CONF_W0 + n + (n > 23 ? 4 : 0) + (n > 31 ? 12 : 0);
}

static inline u32 c6l_buffers_for(u32 len, u32 bufsize)
{
	return (len + bufsize - 1) / bufsize;
}

/* receive buffers the C6 has free for us */
static inline u32 c6l_tx_free(u32 token, u32 sent)
{
	return (token - sent) & C6L_TOKEN_MASK;
}

/* bytes the C6 has queued that we have not read */
static inline u32 c6l_rx_avail(u32 pkt_len, u32 got)
{
	return (pkt_len - got) & C6L_LEN_MASK;
}

/*
 * The next CMD53 of a transfer with remaining bytes still to go: whole 512
 * byte blocks while there are, then the rest in byte mode rounded up to 4,
 * always at 0x1F800 - remaining.
 */
struct c6l_piece {
	u32 addr;
	u32 len;
	u32 xfer;
	int blocks;
};

static inline void c6l_next_piece(u32 remaining, struct c6l_piece *p)
{
	p->addr = C6L_END_ADDR - remaining;
	if (remaining >= C6L_BLOCK) {
		p->len = remaining - remaining % C6L_BLOCK;
		p->xfer = p->len;
		p->blocks = 1;
	} else {
		p->len = remaining;
		p->xfer = (remaining + 3) & ~3u;
		p->blocks = 0;
	}
}

/* what the C6's shared bytes say, the same layout for the ioctl */
struct c6link_info {
	u8 shared[C6L_SHARED_N];
	u8 ready;
	u32 bufsize;
	u32 nbuf;
	u32 sent;
	u32 got;
	u32 resets;
	u32 rx_bytes;
	u32 tx_bytes;
	u32 irqs;
	u32 pulls;
};

#define C6LINK_IOC_INFO		_IOR('C', 0x60, struct c6link_info)
#define C6LINK_IOC_RESET	_IO('C', 0x61)

#endif
