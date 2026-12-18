// SPDX-License-Identifier: GPL-2.0
/*
 * The counters and CMD53 pieces of drivers/misc/c6link.c against a model of
 * the ESP SDIO slave as IDF's sdio_slave driver runs it: receive buffers the
 * slave loads one by one (TOKEN), packets it queues (PKT_LEN), and transfers
 * whose length is told by their address. Several MB both ways, so the 12 and
 * 20 bit counters wrap many times, with random sizes and a slow slave.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

#include "../../../drivers/misc/c6link_proto.h"

#define NBUF 16
#define BUFSZ 2048

static struct {
	/* host to slave */
	u32 token;		/* buffers loaded so far */
	int loaded;		/* loaded and empty */
	u32 pkt_left;		/* bytes still due of the packet being written */
	u32 pkt_bufs;
	u8 in[1 << 22];
	u32 in_len;
	/* slave to host */
	u8 out[1 << 22];
	u32 out_len, out_read;
	u32 pkt_len;
} s;

static unsigned int seed = 1;

static u32 rnd(u32 n)
{
	seed = seed * 1103515245 + 12345;
	return (seed >> 8) % n;
}

static void slave_load(void)
{
	while (s.loaded < NBUF) {
		s.loaded++;
		s.token = (s.token + 1) & C6L_TOKEN_MASK;
	}
}

static void slave_write_piece(u32 addr, const u8 *buf, u32 xfer, int blocks)
{
	u32 rem = C6L_END_ADDR - addr, take;

	if (blocks)
		assert(xfer % C6L_BLOCK == 0);
	else
		assert(xfer % 4 == 0 && xfer <= 512);
	if (!s.pkt_left) {
		s.pkt_left = rem;
		s.pkt_bufs = c6l_buffers_for(rem, BUFSZ);
		assert((int)s.pkt_bufs <= s.loaded);
	}
	assert(rem == s.pkt_left);
	take = xfer < rem ? xfer : rem;
	memcpy(s.in + s.in_len, buf, take);
	s.in_len += take;
	s.pkt_left -= take;
	if (!s.pkt_left)
		s.loaded -= s.pkt_bufs;
}

static void slave_read_piece(u32 addr, u8 *buf, u32 xfer)
{
	u32 rem = C6L_END_ADDR - addr, take = xfer < rem ? xfer : rem;

	assert(s.out_read + take <= s.out_len);
	memcpy(buf, s.out + s.out_read, take);
	memset(buf + take, 0xEE, xfer - take);
	s.out_read += take;
}

static void slave_queue(u32 n)
{
	u32 i;

	for (i = 0; i < n; i++)
		s.out[s.out_len + i] = (u8)(s.out_len + i) ^ 0x5A;
	s.out_len += n;
	s.pkt_len = (s.pkt_len + n) & C6L_LEN_MASK;
}

/* the host side, the same steps as c6l_pull and c6l_push */
static u32 sent, got, token;
static u8 xbuf[16384 + 4];
static u8 txdata[1 << 22];
static u32 tx_done, rx_total, bufs_used;

static void xfer(int write, u8 *buf, u32 len)
{
	struct c6l_piece p;

	while (len) {
		c6l_next_piece(len, &p);
		if (write)
			slave_write_piece(p.addr, buf, p.xfer, p.blocks);
		else
			slave_read_piece(p.addr, buf, p.xfer);
		buf += p.len;
		len -= p.len;
	}
}

static void host_pull(u32 room)
{
	u32 avail = c6l_rx_avail(s.pkt_len, got), n;

	assert(avail <= C6L_RX_SANE);
	n = avail < room ? avail : room;
	if (n > 16384)
		n = 16384;
	if (!n)
		return;
	xfer(0, xbuf, n);
	for (u32 i = 0; i < n; i++)
		assert(xbuf[i] == (u8)((rx_total + i) ^ 0x5A));
	rx_total += n;
	got = (got + n) & C6L_LEN_MASK;
}

static void host_push(u32 len)
{
	u32 free = c6l_tx_free(token, sent), n, bufs;

	if (free < c6l_buffers_for(len, BUFSZ)) {
		token = s.token;
		free = c6l_tx_free(token, sent);
	}
	if (!free)
		return;
	n = len < free * BUFSZ ? len : free * BUFSZ;
	bufs = c6l_buffers_for(n, BUFSZ);
	memcpy(xbuf, txdata + tx_done, n);
	xfer(1, xbuf, n);
	sent = (sent + bufs) & C6L_TOKEN_MASK;
	bufs_used += bufs;
	tx_done += n;
}

int main(int argc, char **argv)
{
	u32 goal = argc > 1 ? atoi(argv[1]) : 3 << 20;
	int rounds = 0;

	if (argc > 2)
		seed = atoi(argv[2]);
	assert(c6l_shared_addr(0) == 0x6C && c6l_shared_addr(10) == 0x76);
	assert(c6l_shared_addr(23) == 0x83 && c6l_shared_addr(28) == 0x9C);
	for (u32 i = 0; i < sizeof(txdata); i++)
		txdata[i] = rnd(256);
	/*
	 * attach: a host comes to a slave another host already used, idle with
	 * every buffer loaded, and takes its counters as c6l_sync does
	 */
	if (argc > 3) {
		s.token = 3000;
		s.loaded = NBUF;
		s.pkt_len = 0xFFF00;
		token = s.token;
		sent = (s.token - NBUF) & C6L_TOKEN_MASK;
		got = s.pkt_len;
	}
	while (tx_done < goal || s.out_len < goal || rx_total < s.out_len) {
		if (rnd(3) == 0)
			slave_load();
		if (s.out_len < goal && rnd(2))
			slave_queue(1 + rnd(rnd(16) ? 64 : 9000));
		if (tx_done < goal) {
			u32 len = 1 + rnd(rnd(16) ? 64 : 16384);

			if (tx_done + len > goal)
				len = goal - tx_done;
			host_push(len);
		}
		host_pull(1 + rnd(32768));
		rounds++;
	}
	assert(s.in_len == tx_done && !memcmp(s.in, txdata, tx_done));
	assert(rx_total == s.out_len);
	printf("ok: %u bytes each way in %d rounds, token wrapped %u times, pkt_len %u times\n",
	       goal, rounds, bufs_used >> 12, goal >> 20);
	return 0;
}
