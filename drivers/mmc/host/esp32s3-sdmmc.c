// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S3 SD/MMC host: a DesignWare controller with two slots behind one
 * data path. Linux RAM is PSRAM, which the IDMAC cannot reach, so data goes
 * through a buffer in internal SRAM the core 0 firmware leaves aside, or
 * through the FIFO by the CPU.
 *
 * Copyright (c) 2026 Paulneja
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/sdio.h>
#include <linux/mmc/slot-gpio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define CTRL		0x00
#define  CTRL_RESET	(BIT(0) | BIT(1) | BIT(2))
#define  CTRL_FIFO_DMA_RESET (BIT(1) | BIT(2))
#define  CTRL_INT_EN	BIT(4)
#define  CTRL_DMA_EN	BIT(5)
#define  CTRL_IDMAC	BIT(25)
#define PWREN		0x04
#define CLKDIV		0x08
#define CLKSRC		0x0c
#define CLKENA		0x10
#define TMOUT		0x14
#define CTYPE		0x18
#define BLKSIZ		0x1c
#define BYTCNT		0x20
#define INTMASK		0x24
#define CMDARG		0x28
#define CMD		0x2c
#define  CMD_RESP	BIT(6)
#define  CMD_LONG	BIT(7)
#define  CMD_CRC	BIT(8)
#define  CMD_DATA	BIT(9)
#define  CMD_WRITE	BIT(10)
#define  CMD_AUTO_STOP	BIT(12)
#define  CMD_WAIT_PRV	BIT(13)
#define  CMD_STOP	BIT(14)
#define  CMD_INIT	BIT(15)
#define  CMD_CARD(n)	((n) << 16)
#define  CMD_UPD_CLK	BIT(21)
#define  CMD_HOLD	BIT(29)
#define  CMD_START	BIT(31)
#define RESP(n)		(0x30 + 4 * (n))
#define MINTSTS		0x40
#define RINTSTS		0x44
#define  INT_RE		BIT(1)
#define  INT_CD		BIT(2)
#define  INT_DTO	BIT(3)
#define  INT_TXDR	BIT(4)
#define  INT_RXDR	BIT(5)
#define  INT_RCRC	BIT(6)
#define  INT_DCRC	BIT(7)
#define  INT_RTO	BIT(8)
#define  INT_DRTO	BIT(9)
#define  INT_HTO	BIT(10)
#define  INT_FRUN	BIT(11)
#define  INT_HLE	BIT(12)
#define  INT_SBE	BIT(13)
#define  INT_ACD	BIT(14)
#define  INT_EBE	BIT(15)
#define  INT_SDIO(n)	BIT(16 + (n))
#define  INT_CMD_ERR	(INT_RE | INT_RCRC | INT_RTO | INT_HLE)
#define  INT_DATA_ERR	(INT_DCRC | INT_DRTO | INT_HTO | INT_FRUN | INT_SBE | INT_EBE)
#define  INT_PIO	(INT_TXDR | INT_RXDR)
#define STATUS		0x48
#define  STATUS_BUSY	BIT(9)
#define  STATUS_COUNT(s) FIELD_GET(GENMASK(29, 17), s)
#define FIFOTH		0x4c
#define BMOD		0x80
#define  BMOD_SWR	BIT(0)
#define  BMOD_FB	BIT(1)
#define  BMOD_DE	BIT(7)
#define PLDMND		0x84
#define DBADDR		0x88
#define IDSTS		0x8c
#define IDINTEN		0x90
#define  ID_ERR		(BIT(2) | BIT(4))
#define  ID_AI		BIT(9)
#define CARDTHRCTL	0x100
#define FIFO		0x200
#define CLOCK		0x800

/* the core clock: PLL 160 MHz / 4 = 40 MHz, data out 90 degrees late */
#define HOST_HZ		40000000
#define CLOCK_40MHZ	(1 | 1 << 9 | 3 << 13 | 3 << 17 | BIT(23))

#define DESC_OWN	BIT(31)
#define DESC_CH		BIT(4)
#define DESC_FS		BIT(3)
#define DESC_LD		BIT(2)
#define DESC_DIC	BIT(1)
#define DESC_BUF	4096

/* the firmware leaves this in the last word of the SRAM it keeps out of its
 * heap, its heap figures in the three before. Without it the range may be
 * core 0's heap and is not touched */
#define SRAM_MAGIC	0x434d4453

/* D1 is read through the GPIO matrix to see an SDIO interrupt still held */
#define GPIO_BASE	0x60004000
#define GPIO_IN(n)	(GPIO_BASE + 0x3c + 4 * ((n) / 32))
#define GPIO_IN_SEL(sig) (GPIO_BASE + 0x154 + 4 * (sig))

struct esp_desc {
	u32 des0, des1, buf, next;
};

struct esp_slot;

struct esp_host {
	struct device *dev;
	void __iomem *regs;
	u8 *buf;
	struct esp_desc *desc;
	size_t buf_size;
	bool pio;
	unsigned int fifo_depth;
	u32 din_phase;
	spinlock_t lock;
	struct mutex mutex;
	wait_queue_head_t wq;
	bool busy;
	unsigned int last;
	struct esp_slot *slot[2];

	struct esp_slot *cur;
	struct mmc_request *mrq;
	struct mmc_command *cmd;
	bool data_wait;
	bool recover;
	bool auto_stop;
	struct mmc_command abort;
	unsigned int ok_count;
	size_t pio_pos, pio_len;
	u32 events;
	u32 id_events;
	u32 acc;
	u32 id_acc;
	u32 acc_err;
	unsigned long deadline;
	struct delayed_work timeout;
};

struct esp_slot {
	struct esp_host *host;
	struct mmc_host *mmc;
	struct platform_device *pdev;
	unsigned int id;
	bool init;
	bool sdio_irq;
	struct pinctrl *pins;
	struct pinctrl_state *pins_on, *pins_off;
	int d1;
	struct mmc_request *pending;
};

static bool pio;
module_param(pio, bool, 0444);
MODULE_PARM_DESC(pio, "move data through the FIFO, not the SRAM buffer");

static bool debug;
module_param(debug, bool, 0644);
MODULE_PARM_DESC(debug, "print the raw status of every failed command or transfer");

static bool lowpwr = true;
module_param(lowpwr, bool, 0644);
MODULE_PARM_DESC(lowpwr, "stop an SD card's clock between commands, an SDIO card's never");

static unsigned int fail_data;
module_param(fail_data, uint, 0644);
MODULE_PARM_DESC(fail_data, "test hook: report every Nth transfer as a CRC error, 0 never");

static bool auto_stop;
module_param(auto_stop, bool, 0644);
MODULE_PARM_DESC(auto_stop, "the controller sends CMD12 itself after a multi-block transfer, as the IDF does");

static unsigned int pio_kb = 64;
module_param(pio_kb, uint, 0644);
MODULE_PARM_DESC(pio_kb, "largest request through the FIFO in KB, halved down to 16 when RAM is short, read when the host starts");

static unsigned int poll_us = 2000;
module_param(poll_us, uint, 0644);
MODULE_PARM_DESC(poll_us, "how long to keep moving the FIFO before waiting for its interrupt again, 0 waits every half FIFO");

static int din_phase = -1;
module_param(din_phase, int, 0644);
MODULE_PARM_DESC(din_phase, "where data in is sampled: 0, 1 (90), 4 (180) or 6 (270 degrees), from the next clock change, -1 takes esp,din-phase from the device tree");

static inline u32 rd(struct esp_host *h, u32 r)
{
	return readl(h->regs + r);
}

static inline void wr(struct esp_host *h, u32 r, u32 v)
{
	writel(v, h->regs + r);
}

static void rmw(struct esp_host *h, u32 r, u32 clear, u32 set)
{
	wr(h, r, (rd(h, r) & ~clear) | set);
}

static int wait_start(struct esp_host *h)
{
	u32 v;

	return readl_poll_timeout_atomic(h->regs + CMD, v, !(v & CMD_START), 1, 20000);
}

static void reset_fifo_dma(struct esp_host *h)
{
	u32 v;

	if (!h->pio)
		wr(h, BMOD, 0);
	rmw(h, CTRL, 0, CTRL_FIFO_DMA_RESET);
	readl_poll_timeout_atomic(h->regs + CTRL, v, !(v & CTRL_FIFO_DMA_RESET), 1, 10000);
	if (!h->pio)
		wr(h, BMOD, BMOD_SWR);
}

static int update_clock(struct esp_host *h, unsigned int id);

/* after a failed transfer the card side state machines may be stuck mid
 * block, only a whole controller reset brings them back */
static void reset_all(struct esp_host *h)
{
	u32 v;

	if (!h->pio)
		wr(h, BMOD, 0);
	rmw(h, CTRL, 0, CTRL_RESET);
	readl_poll_timeout_atomic(h->regs + CTRL, v, !(v & CTRL_RESET), 1, 100000);
	if (!h->pio)
		wr(h, BMOD, BMOD_SWR);
	wr(h, RINTSTS, ~(INT_SDIO(0) | INT_SDIO(1)));
	wr(h, IDSTS, ~0);
	update_clock(h, h->cur->id);
	if (readl_poll_timeout_atomic(h->regs + STATUS, v, !(v & STATUS_BUSY), 10, 50000) && debug)
		dev_warn(h->dev, "slot %u: the card still holds DAT0 low\n", h->cur->id);
}

/*
 * CMD0 w DAT3 low puts a card in SPI mode until it loses power. A card left
 * sending in 4 bit mode drives DAT3 itself, so it is told to stop first.
 */
static void abort_card(struct esp_host *h)
{
	unsigned long flags;
	u32 v, mask = INT_CD | INT_CMD_ERR;

	spin_lock_irqsave(&h->lock, flags);
	rmw(h, INTMASK, mask, 0);
	spin_unlock_irqrestore(&h->lock, flags);
	for (int i = 0; i < 3; i++) {
		wr(h, RINTSTS, mask);
		wait_start(h);
		wr(h, CMDARG, 0);
		wr(h, CMD, MMC_STOP_TRANSMISSION | CMD_RESP | CMD_STOP | CMD_CARD(h->cur->id) |
			   CMD_HOLD | CMD_START);
		readl_poll_timeout_atomic(h->regs + RINTSTS, v, v & INT_CD, 10, 20000);
		if (!readl_poll_timeout_atomic(h->regs + STATUS, v, !(v & STATUS_BUSY), 10, 50000))
			break;
		if (debug)
			dev_warn(h->dev, "slot %u: DAT0 still low after CMD12, status %08x\n",
				 h->cur->id, v);
	}
	if (v & STATUS_BUSY)
		dev_warn_ratelimited(h->dev, "slot %u: the card holds DAT0 low, only a power cycle brings it back%s\n",
				     h->cur->id, IS_ERR(h->cur->mmc->supply.vmmc) ?
				     ", give the slot a vmmc-supply" : "");
	wr(h, RINTSTS, mask);
	spin_lock_irqsave(&h->lock, flags);
	rmw(h, INTMASK, 0, mask);
	spin_unlock_irqrestore(&h->lock, flags);
}

/* clock registers reach the card side only through this pseudo command */
static int update_clock(struct esp_host *h, unsigned int id)
{
	int tries = 10;

	while (tries--) {
		wr(h, RINTSTS, INT_HLE);
		wr(h, CMD, CMD_START | CMD_UPD_CLK | CMD_WAIT_PRV | CMD_CARD(id));
		if (!wait_start(h) && !(rd(h, RINTSTS) & INT_HLE))
			return 0;
	}
	dev_err(h->dev, "slot %u: clock update not taken\n", id);
	return -ETIMEDOUT;
}

static void send_cmd(struct esp_host *h, struct mmc_command *cmd)
{
	struct esp_slot *s = h->cur;
	u32 c = cmd->opcode | CMD_CARD(s->id) | CMD_HOLD | CMD_START;

	if (cmd->flags & MMC_RSP_PRESENT)
		c |= CMD_RESP;
	if (cmd->flags & MMC_RSP_136)
		c |= CMD_LONG;
	if (cmd->flags & MMC_RSP_CRC)
		c |= CMD_CRC;
	if (cmd->opcode == MMC_STOP_TRANSMISSION ||
	    (cmd->opcode == SD_IO_RW_DIRECT && (cmd->arg & 0x9ffffe00) == 0x80000c00))
		c |= CMD_STOP;
	else
		c |= CMD_WAIT_PRV;
	if (s->init || cmd->opcode == MMC_GO_IDLE_STATE) {
		c |= CMD_INIT;
		s->init = false;
	}
	if (cmd->data && cmd == h->mrq->cmd) {
		c |= CMD_DATA;
		if (cmd->data->flags & MMC_DATA_WRITE)
			c |= CMD_WRITE;
		/* the controller can send CMD12 the moment the last byte is
		 * in, as the IDF has it do, but QEMU then answers it w a
		 * timeout, so by default the driver sends it */
		if (auto_stop && h->mrq->stop && (cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
				     cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK)) {
			c |= CMD_AUTO_STOP;
			h->auto_stop = true;
		}
	}
	h->cmd = cmd;
	wait_start(h);
	wr(h, CMDARG, cmd->arg);
	wr(h, CMD, c);
}

static void pio_pump(struct esp_host *h)
{
	struct mmc_data *data = h->mrq->data;
	u32 *p = (u32 *)(h->buf + h->pio_pos);
	unsigned int n = DIV_ROUND_UP(h->pio_len - h->pio_pos, 4);
	unsigned int count = STATUS_COUNT(rd(h, STATUS));

	if (data->flags & MMC_DATA_READ) {
		n = min(n, count);
		for (unsigned int i = 0; i < n; i++)
			*p++ = readl(h->regs + FIFO);
	} else {
		n = min(n, h->fifo_depth - count);
		for (unsigned int i = 0; i < n; i++)
			writel(*p++, h->regs + FIFO);
	}
	h->pio_pos = min_t(size_t, h->pio_pos + 4 * n, h->pio_len);
}

static void start_data(struct esp_host *h, struct mmc_data *data)
{
	size_t len = data->blksz * data->blocks;

	if (data->flags & MMC_DATA_WRITE)
		sg_copy_to_buffer(data->sg, data->sg_len, h->buf, len);
	reset_fifo_dma(h);
	wr(h, BLKSIZ, data->blksz);
	wr(h, BYTCNT, len);
	if (h->pio) {
		h->pio_pos = 0;
		h->pio_len = len;
		wr(h, RINTSTS, INT_PIO);
		rmw(h, INTMASK, 0, INT_PIO);
		if (data->flags & MMC_DATA_WRITE)
			pio_pump(h);
	} else {
		unsigned int i, n = DIV_ROUND_UP(len, DESC_BUF);

		for (i = 0; i < n; i++) {
			size_t sz = min_t(size_t, len - i * DESC_BUF, DESC_BUF);
			struct esp_desc *d = &h->desc[i];

			d->des1 = ALIGN(sz, 4);
			d->buf = (u32)(unsigned long)h->buf + i * DESC_BUF;
			d->next = (u32)(unsigned long)&h->desc[i + 1];
			d->des0 = DESC_OWN | DESC_CH | DESC_DIC |
				  (i ? 0 : DESC_FS) | (i == n - 1 ? DESC_LD : 0);
		}
		h->desc[n - 1].next = 0;
		wmb();
		wr(h, DBADDR, (u32)(unsigned long)h->desc);
		wr(h, BMOD, BMOD_DE | BMOD_FB);
	}
	h->data_wait = true;
}

static void finish(struct esp_host *h);

static void start_request(struct esp_host *h, struct esp_slot *s, struct mmc_request *mrq)
{
	unsigned long flags, t = msecs_to_jiffies(mrq->data ? 3000 : 1000);

	h->cur = s;
	h->mrq = mrq;
	h->data_wait = false;
	h->recover = false;
	h->auto_stop = false;
	spin_lock_irqsave(&h->lock, flags);
	h->events = 0;
	h->id_events = 0;
	h->acc = 0;
	h->id_acc = 0;
	h->acc_err = 0;
	wr(h, RINTSTS, ~(INT_SDIO(0) | INT_SDIO(1)));
	wr(h, IDSTS, ~0);
	spin_unlock_irqrestore(&h->lock, flags);
	h->deadline = jiffies + t;
	schedule_delayed_work(&h->timeout, t);
	if (mrq->cmd->opcode == MMC_GO_IDLE_STATE)
		abort_card(h);
	if (mrq->data)
		start_data(h, mrq->data);
	send_cmd(h, mrq->cmd);
	/* after the command: QEMU moves the data the moment it is asked */
	if (mrq->data && !h->pio)
		wr(h, PLDMND, 1);
}

/* takes the next queued request, the other slot first, drops busy when none */
static void run_next(struct esp_host *h)
{
	struct esp_slot *s = NULL;
	struct mmc_request *mrq = NULL;
	unsigned long flags;

	spin_lock_irqsave(&h->lock, flags);
	for (unsigned int i = 1; i <= 2 && !mrq; i++) {
		s = h->slot[(h->last + i) % 2];
		if (s && s->pending) {
			mrq = s->pending;
			s->pending = NULL;
			h->last = s->id;
		}
	}
	if (!mrq)
		h->busy = false;
	spin_unlock_irqrestore(&h->lock, flags);
	if (mrq)
		start_request(h, s, mrq);
	else
		wake_up(&h->wq);
}

static void finish(struct esp_host *h)
{
	struct mmc_request *mrq = h->mrq;
	struct mmc_host *mmc = h->cur->mmc;

	cancel_delayed_work(&h->timeout);
	if (h->pio)
		rmw(h, INTMASK, INT_PIO, 0);
	if (h->recover)
		reset_all(h);
	h->mrq = NULL;
	h->cmd = NULL;
	run_next(h);
	mmc_request_done(mmc, mrq);
}

static void read_resp(struct esp_host *h, struct mmc_command *cmd, u32 ev)
{
	if (ev & INT_RTO)
		cmd->error = -ETIMEDOUT;
	else if ((ev & INT_RCRC) && (cmd->flags & MMC_RSP_CRC))
		cmd->error = -EILSEQ;
	else if (ev & (INT_RE | INT_HLE))
		cmd->error = -EIO;
	if (cmd->error && debug)
		dev_warn(h->dev, "slot %u CMD%u arg %08x: %d, RINTSTS %08x STATUS %08x\n",
			 h->cur->id, cmd->opcode, cmd->arg, cmd->error, ev, rd(h, STATUS));
	if (cmd->flags & MMC_RSP_136) {
		cmd->resp[3] = rd(h, RESP(0));
		cmd->resp[2] = rd(h, RESP(1));
		cmd->resp[1] = rd(h, RESP(2));
		cmd->resp[0] = rd(h, RESP(3));
	} else {
		cmd->resp[0] = rd(h, RESP(0));
	}
}

static void step(struct esp_host *h, u32 ev, u32 id_ev)
{
	struct mmc_request *mrq = h->mrq;
	struct mmc_data *data = mrq->data;
	u32 acc;

	if (h->pio && h->data_wait && (ev & (INT_PIO | INT_DTO)))
		pio_pump(h);
	h->acc |= ev & ~INT_PIO;
	h->id_acc |= id_ev;
	acc = h->acc;

	/* a command error comes before CMD_DONE or with it, not instead */
	if (h->cmd == mrq->cmd && (acc & INT_CD)) {
		read_resp(h, mrq->cmd, acc);
		h->acc &= ~(INT_CD | INT_CMD_ERR);
		h->cmd = NULL;
		if (!data) {
			finish(h);
			return;
		}
		if (mrq->cmd->error) {
			if (!h->pio)
				wr(h, BMOD, 0);
			h->recover = true;
			h->data_wait = false;
			data->error = mrq->cmd->error;
			goto stop;
		}
		if (!h->data_wait)
			goto stop;
	}

	/* DATA_OVER ends the data after an error too, but for a start bit one */
	if (h->data_wait && (acc & (INT_DTO | INT_SBE) || h->id_acc)) {
		h->data_wait = false;
		if (fail_data && !(acc & INT_DATA_ERR) && ++h->ok_count >= fail_data) {
			h->ok_count = 0;
			acc |= INT_DCRC;
		}
		if (acc & INT_DCRC)
			data->error = -EILSEQ;
		else if (acc & INT_DATA_ERR || h->id_acc)
			data->error = -ETIMEDOUT;
		h->acc_err = acc & INT_DATA_ERR;
		if (data->error && debug)
			dev_warn(h->dev, "slot %u CMD%u arg %08x %ux%u: %d, RINTSTS %08x IDSTS %08x STATUS %08x CTYPE %08x CLKDIV %08x\n",
				 h->cur->id, mrq->cmd->opcode, mrq->cmd->arg, data->blocks,
				 data->blksz, data->error, acc, h->id_acc, rd(h, STATUS),
				 rd(h, CTYPE), rd(h, CLKDIV));
		h->acc &= ~(INT_DTO | INT_DATA_ERR);
		h->id_acc = 0;
		if (data->error) {
			if (!h->pio)
				wr(h, BMOD, 0);
			h->recover = true;
		} else {
			if (h->pio)
				pio_pump(h);
			data->bytes_xfered = data->blksz * data->blocks;
			if (data->flags & MMC_DATA_READ) {
				rmb();
				sg_copy_from_buffer(data->sg, data->sg_len, h->buf,
						    data->bytes_xfered);
			}
		}
		if (h->cmd)
			return;
		goto stop;
	}

	if (h->cmd && (h->cmd == mrq->stop || h->cmd == &h->abort) && (acc & INT_CD)) {
		read_resp(h, h->cmd, acc);
		h->acc &= ~(INT_CD | INT_CMD_ERR);
		finish(h);
	}
	return;

stop:
	if (mrq->stop && h->auto_stop) {
		u32 v;

		/* the automatic CMD12 answers in RESP1, it is not in INTMASK */
		if (!readl_poll_timeout(h->regs + RINTSTS, v, v & INT_ACD, 10, 5000)) {
			wr(h, RINTSTS, INT_ACD);
			mrq->stop->resp[0] = rd(h, RESP(1));
			finish(h);
			return;
		}
		if (debug)
			dev_warn(h->dev, "slot %u: no automatic CMD12, sending one\n", h->cur->id);
	}
	if (mrq->stop && (data->error || !mrq->sbc)) {
		send_cmd(h, mrq->stop);
		return;
	}
	/* a failed single block read may leave the card sending, as dw_mmc
	 * does it is told to stop, what it answers does not matter */
	if (data->error && !(h->acc_err & (INT_DRTO | INT_EBE))) {
		h->abort.opcode = MMC_STOP_TRANSMISSION;
		h->abort.arg = 0;
		h->abort.flags = MMC_RSP_R1B | MMC_CMD_AC;
		h->abort.error = 0;
		send_cmd(h, &h->abort);
		return;
	}
	finish(h);
}

static irqreturn_t esp_irq(int irq, void *dev_id)
{
	struct esp_host *h = dev_id;
	u32 ev, id_raw, id_ev, sdio;
	irqreturn_t ret = IRQ_NONE;

	spin_lock(&h->lock);
	ev = rd(h, MINTSTS);
	/* the summary bits stick until written back with the rest */
	id_raw = rd(h, IDSTS);
	id_ev = id_raw & ID_ERR;
	if (id_raw) {
		wr(h, IDSTS, id_raw);
		ret = IRQ_HANDLED;
	}
	sdio = ev & (INT_SDIO(0) | INT_SDIO(1));
	if (sdio) {
		rmw(h, INTMASK, sdio, 0);
		wr(h, RINTSTS, sdio);
		ret = IRQ_HANDLED;
	}
	ev &= ~sdio;
	if (h->pio)
		rmw(h, INTMASK, ev & INT_PIO, 0);
	if (ev || id_ev) {
		wr(h, RINTSTS, ev);
		h->events |= ev;
		h->id_events |= id_ev;
		ret = IRQ_WAKE_THREAD;
	}
	spin_unlock(&h->lock);

	for (unsigned int i = 0; i < 2; i++)
		if (sdio & INT_SDIO(i) && h->slot[i])
			sdio_signal_irq(h->slot[i]->mmc);
	return ret;
}

/* one interrupt per half FIFO costs more than the data it moves */
static void pio_poll(struct esp_host *h)
{
	bool rx = h->mrq->data->flags & MMC_DATA_READ;
	ktime_t end = ktime_add_us(ktime_get(), poll_us);

	while (!READ_ONCE(h->events)) {
		if (rd(h, RINTSTS) & (INT_DTO | INT_DATA_ERR))
			return;
		if (rx ? STATUS_COUNT(rd(h, STATUS)) : h->pio_pos < h->pio_len)
			pio_pump(h);
		else if (!rx)
			return;
		if (ktime_after(ktime_get(), end))
			return;
		cpu_relax();
	}
}

static irqreturn_t esp_irq_thread(int irq, void *dev_id)
{
	struct esp_host *h = dev_id;
	unsigned long flags;
	u32 ev, id_ev;

	mutex_lock(&h->mutex);
	spin_lock_irqsave(&h->lock, flags);
	ev = h->events;
	id_ev = h->id_events;
	h->events = 0;
	h->id_events = 0;
	spin_unlock_irqrestore(&h->lock, flags);
	if (h->mrq)
		step(h, ev, id_ev);
	if (h->mrq && h->pio && h->data_wait && poll_us)
		pio_poll(h);
	if (h->mrq && h->pio && h->data_wait) {
		bool rx = h->mrq->data->flags & MMC_DATA_READ;

		spin_lock_irqsave(&h->lock, flags);
		if (rx || h->pio_pos < h->pio_len)
			rmw(h, INTMASK, 0, rx ? INT_RXDR : INT_TXDR);
		spin_unlock_irqrestore(&h->lock, flags);
	}
	mutex_unlock(&h->mutex);
	return IRQ_HANDLED;
}

static void esp_timeout(struct work_struct *work)
{
	struct esp_host *h = container_of(work, struct esp_host, timeout.work);
	struct mmc_request *mrq;

	mutex_lock(&h->mutex);
	mrq = h->mrq;
	if (mrq && time_after_eq(jiffies, h->deadline)) {
		dev_warn(h->dev, "slot %u: CMD%u got no answer, status %08x\n",
			 h->cur->id, h->cmd ? h->cmd->opcode : mrq->cmd->opcode, rd(h, RINTSTS));
		if (h->cmd)
			h->cmd->error = -ETIMEDOUT;
		if (mrq->data && !mrq->data->error && h->data_wait)
			mrq->data->error = -ETIMEDOUT;
		h->recover = true;
		finish(h);
	}
	mutex_unlock(&h->mutex);
}

static void esp_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct esp_slot *s = mmc_priv(mmc);
	struct esp_host *h = s->host;
	unsigned long flags;
	bool go;

	spin_lock_irqsave(&h->lock, flags);
	s->pending = mrq;
	go = !h->busy;
	h->busy = true;
	spin_unlock_irqrestore(&h->lock, flags);
	if (go)
		run_next(h);
}

static bool claim(struct esp_host *h)
{
	unsigned long flags;
	bool got;

	spin_lock_irqsave(&h->lock, flags);
	got = !h->busy;
	h->busy = true;
	spin_unlock_irqrestore(&h->lock, flags);
	return got;
}

static void esp_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct esp_slot *s = mmc_priv(mmc);
	struct esp_host *h = s->host;
	u32 bit = BIT(s->id), div = 0;

	wait_event(h->wq, claim(h));
	mutex_lock(&h->mutex);

	switch (ios->power_mode) {
	case MMC_POWER_UP:
		if (s->pins_off)
			pinctrl_select_state(s->pins, s->pins_on);
		if (!IS_ERR(mmc->supply.vmmc))
			mmc_regulator_set_ocr(mmc, mmc->supply.vmmc, ios->vdd);
		rmw(h, PWREN, 0, bit);
		s->init = true;
		break;
	case MMC_POWER_OFF:
		rmw(h, PWREN, bit, 0);
		break;
	default:
		break;
	}

	rmw(h, CTYPE, bit | bit << 16,
	    ios->bus_width == MMC_BUS_WIDTH_8 ? bit << 16 :
	    ios->bus_width == MMC_BUS_WIDTH_4 ? bit : 0);

	rmw(h, CLKENA, bit | bit << 16, 0);
	update_clock(h, s->id);
	wr(h, CLOCK, CLOCK_40MHZ | ((din_phase >= 0 ? din_phase : h->din_phase) & 7) << 3);
	if (ios->clock && ios->power_mode != MMC_POWER_OFF) {
		if (ios->clock < HOST_HZ)
			div = min_t(u32, DIV_ROUND_UP(HOST_HZ, 2 * ios->clock), 255);
		rmw(h, CLKDIV, 0xff << (8 * s->id), div << (8 * s->id));
		rmw(h, CLKSRC, 3 << (2 * s->id), s->id << (2 * s->id));
		update_clock(h, s->id);
		/*
		 * the controller stops the clock only between commands, never
		 * mid block. A clock left running at 20 MHz cost the N16's wifi
		 * half its packets. An SDIO card needs it for its interrupt.
		 */
		rmw(h, CLKENA, 0, bit | (lowpwr && !(mmc->caps & MMC_CAP_SDIO_IRQ) ? bit << 16 : 0));
		update_clock(h, s->id);
		mmc->actual_clock = div ? HOST_HZ / (2 * div) : HOST_HZ;
	} else {
		mmc->actual_clock = 0;
	}

	/* the clock is stopped, then the power and the pull-ups go: through
	 * them the pins would keep a switched off card half powered */
	if (ios->power_mode == MMC_POWER_OFF) {
		if (!IS_ERR(mmc->supply.vmmc))
			mmc_regulator_set_ocr(mmc, mmc->supply.vmmc, 0);
		if (s->pins_off)
			pinctrl_select_state(s->pins, s->pins_off);
	}

	mutex_unlock(&h->mutex);
	run_next(h);
}

static int esp_card_busy(struct mmc_host *mmc)
{
	struct esp_slot *s = mmc_priv(mmc);

	return !!(rd(s->host, STATUS) & STATUS_BUSY);
}

static void esp_enable_sdio_irq(struct mmc_host *mmc, int enable)
{
	struct esp_slot *s = mmc_priv(mmc);
	struct esp_host *h = s->host;
	unsigned long flags;

	bool low;

	spin_lock_irqsave(&h->lock, flags);
	s->sdio_irq = enable;
	rmw(h, INTMASK, INT_SDIO(s->id), enable ? INT_SDIO(s->id) : 0);
	/* a card that held D1 low before this gives no falling edge */
	low = enable && s->d1 >= 0 && !(readl((void __iomem *)GPIO_IN(s->d1)) & BIT(s->d1 % 32));
	spin_unlock_irqrestore(&h->lock, flags);
	if (low)
		sdio_signal_irq(mmc);
}

static void esp_ack_sdio_irq(struct mmc_host *mmc)
{
	struct esp_slot *s = mmc_priv(mmc);
	struct esp_host *h = s->host;
	unsigned long flags;

	bool again = false;

	spin_lock_irqsave(&h->lock, flags);
	if (s->sdio_irq) {
		rmw(h, INTMASK, 0, INT_SDIO(s->id));
		/* the status bit only takes a falling edge: a card still
		 * holding D1 low gives none, so look at the pin */
		if (s->d1 >= 0 && !(readl((void __iomem *)GPIO_IN(s->d1)) & BIT(s->d1 % 32))) {
			rmw(h, INTMASK, INT_SDIO(s->id), 0);
			again = true;
		}
	}
	spin_unlock_irqrestore(&h->lock, flags);
	if (again)
		sdio_signal_irq(mmc);
}

static const struct mmc_host_ops esp_ops = {
	.request = esp_request,
	.set_ios = esp_set_ios,
	.get_cd = mmc_gpio_get_cd,
	.get_ro = mmc_gpio_get_ro,
	.card_busy = esp_card_busy,
	.enable_sdio_irq = esp_enable_sdio_irq,
	.ack_sdio_irq = esp_ack_sdio_irq,
};

static int esp_add_slot(struct esp_host *h, struct device_node *np)
{
	struct platform_device *pdev;
	struct mmc_host *mmc;
	struct pinctrl_state *on, *off = ERR_PTR(-ENODEV);
	struct pinctrl *pins;
	struct esp_slot *s;
	u32 id, v;
	int ret;

	if (of_property_read_u32(np, "reg", &id) || id > 1 || h->slot[id])
		return dev_err_probe(h->dev, -EINVAL, "%pOF: reg must be 0 or 1\n", np);
	pdev = of_platform_device_create(np, NULL, h->dev);
	if (!pdev)
		return -ENOMEM;
	/* nothing binds the slot device, so its pins are set here. An "off"
	 * state, pins w no pull-ups, is used while the card has no power */
	pins = devm_pinctrl_get(&pdev->dev);
	ret = PTR_ERR_OR_ZERO(pins);
	if (ret && ret != -ENODEV)
		goto err_dev;
	on = ret ? ERR_PTR(ret) : pinctrl_lookup_state(pins, PINCTRL_STATE_DEFAULT);
	if (!IS_ERR(on)) {
		off = pinctrl_lookup_state(pins, "off");
		ret = pinctrl_select_state(pins, on);
		if (ret)
			goto err_dev;
	}
	ret = 0;
	mmc = mmc_alloc_host(sizeof(*s), &pdev->dev);
	if (!mmc) {
		ret = -ENOMEM;
		goto err_dev;
	}
	s = mmc_priv(mmc);
	s->host = h;
	s->mmc = mmc;
	s->pdev = pdev;
	s->id = id;
	if (!IS_ERR(on) && !IS_ERR(off)) {
		s->pins = pins;
		s->pins_on = on;
		s->pins_off = off;
	}
	v = readl((void __iomem *)GPIO_IN_SEL(id ? 214 : 181));
	s->d1 = v & BIT(7) && (v & 0x3f) < 49 ? (v & 0x3f) : -1;
	dev_dbg(&pdev->dev, "slot %d: D1 on GPIO %d\n", id, s->d1);

	mmc->ops = &esp_ops;
	mmc->f_min = 400000;
	mmc->f_max = 20000000;
	ret = mmc_regulator_get_supply(mmc);
	if (ret)
		goto err_host;
	if (!mmc->ocr_avail)
		mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	ret = mmc_of_parse(mmc);
	if (ret)
		goto err_host;
	mmc->f_max = min_t(u32, mmc->f_max, HOST_HZ);
	if (mmc->f_max > 25000000)
		mmc->caps |= MMC_CAP_SD_HIGHSPEED | MMC_CAP_MMC_HIGHSPEED;
	if (mmc->caps & MMC_CAP_SDIO_IRQ)
		mmc->caps2 |= MMC_CAP2_SDIO_IRQ_NOTHREAD;
	/* the block queue keeps 64 requests, each w a list of max_segs: no more than one request can use */
	mmc->max_segs = h->buf_size / PAGE_SIZE + 1;
	mmc->max_blk_size = 512;
	mmc->max_req_size = h->buf_size;
	mmc->max_seg_size = h->buf_size;
	mmc->max_blk_count = h->buf_size / 512;

	h->slot[id] = s;
	ret = mmc_add_host(mmc);
	if (ret) {
		h->slot[id] = NULL;
		goto err_host;
	}
	return 0;

err_host:
	mmc_free_host(mmc);
err_dev:
	of_platform_device_destroy(&pdev->dev, NULL);
	return ret;
}

static void remove_slots(struct esp_host *h);

static int esp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp_host *h;
	struct resource *res;
	struct reset_control *rst;
	struct clk *clk;
	u32 v;
	int irq, ret, n = 0;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	spin_lock_init(&h->lock);
	mutex_init(&h->mutex);
	init_waitqueue_head(&h->wq);
	INIT_DELAYED_WORK(&h->timeout, esp_timeout);

	h->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(h->regs))
		return PTR_ERR(h->regs);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	h->pio = pio || of_property_read_bool(dev->of_node, "esp,pio") || !res;
	if (!h->pio) {
		size_t size = resource_size(res) - 16;
		u32 __iomem *end = (u32 __iomem *)(unsigned long)(res->end + 1);

		/* the buffer in 4 KB steps, the descriptors after it, the
		 * firmware's last 16 bytes after them */
		h->buf_size = size >= DESC_BUF + 512 ?
			      rounddown(size - size / DESC_BUF * sizeof(struct esp_desc), DESC_BUF) :
			      rounddown(size - sizeof(struct esp_desc), 512);
		if (!h->buf_size)
			return dev_err_probe(dev, -EINVAL, "%pR is too small\n", res);
		if (!devm_request_mem_region(dev, res->start, resource_size(res), dev_name(dev)))
			return -EBUSY;
		if (readl(end - 1) == SRAM_MAGIC) {
			dev_info(dev, "core 0 heap at boot: %u free, %u in one piece, %u at its lowest\n",
				 readl(end - 2), readl(end - 3), readl(end - 4));
			h->buf = (u8 *)(unsigned long)res->start;
			h->desc = (struct esp_desc *)(h->buf + h->buf_size);
		} else {
			dev_warn(dev, "the firmware does not keep %pR for us, FIFO by the CPU\n", res);
			h->pio = true;
		}
	}
	if (h->pio && !h->buf) {
		for (h->buf_size = clamp(pio_kb, 16U, 256U) * 1024; ; h->buf_size /= 2) {
			h->buf = devm_kmalloc(dev, h->buf_size, GFP_KERNEL | __GFP_NOWARN);
			if (h->buf || h->buf_size <= 16384)
				break;
		}
		if (!h->buf)
			return -ENOMEM;
	}

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	rst = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	reset_control_assert(rst);
	udelay(10);
	reset_control_deassert(rst);

	wr(h, CLOCK, CLOCK_40MHZ);
	udelay(10);
	wr(h, CTRL, CTRL_RESET);
	if (readl_poll_timeout(h->regs + CTRL, v, !(v & CTRL_RESET), 10, 100000))
		return dev_err_probe(dev, -ETIMEDOUT, "controller does not come out of reset\n");
	wr(h, RINTSTS, ~0);
	wr(h, INTMASK, INT_CD | INT_DTO | INT_CMD_ERR | INT_DATA_ERR);
	wr(h, TMOUT, ~0);
	/* no busy clear interrupt, bit 13 stays a start bit error */
	wr(h, CARDTHRCTL, 0);
	of_property_read_u32(dev->of_node, "esp,din-phase", &h->din_phase);
	h->fifo_depth = FIELD_GET(GENMASK(27, 16), rd(h, FIFOTH)) + 1;
	if (h->pio) {
		/* half full either way, single transfers */
		wr(h, FIFOTH, (h->fifo_depth / 2 - 1) << 16 | h->fifo_depth / 2);
		wr(h, CTRL, CTRL_INT_EN);
	} else {
		wr(h, IDSTS, ~0);
		wr(h, IDINTEN, ID_AI | ID_ERR);
		wr(h, BMOD, BMOD_SWR);
		wr(h, BMOD, BMOD_DE | BMOD_FB);
		wr(h, CTRL, CTRL_INT_EN | CTRL_DMA_EN | CTRL_IDMAC);
	}

	ret = devm_request_threaded_irq(dev, irq, esp_irq, esp_irq_thread, 0, dev_name(dev), h);
	if (ret)
		return ret;

	/* slot 0 first, so it is mmc0 whatever order an overlay left */
	for (u32 id = 0; id < 3; id++) {
		for_each_available_child_of_node_scoped(dev->of_node, np) {
			u32 reg = 2;

			of_property_read_u32(np, "reg", &reg);
			if (min(reg, 2U) != id)
				continue;
			ret = esp_add_slot(h, np);
			if (ret == -EPROBE_DEFER) {
				remove_slots(h);
				return ret;
			}
			if (ret)
				dev_err(dev, "%pOF: %d\n", np, ret);
			else
				n++;
		}
	}
	platform_set_drvdata(pdev, h);
	dev_info(dev, "%d slot%s, %s, %zu byte requests\n", n, n == 1 ? "" : "s",
		 h->pio ? "FIFO by the CPU" : "SRAM buffer", h->buf_size);
	return n ? 0 : -ENODEV;
}

static void remove_slots(struct esp_host *h)
{
	for (unsigned int i = 0; i < 2; i++) {
		struct esp_slot *s = h->slot[i];
		struct platform_device *spdev;

		if (!s)
			continue;
		spdev = s->pdev;
		mmc_remove_host(s->mmc);
		h->slot[i] = NULL;
		mmc_free_host(s->mmc);
		of_platform_device_destroy(&spdev->dev, NULL);
	}
}

static void esp_remove(struct platform_device *pdev)
{
	struct esp_host *h = platform_get_drvdata(pdev);

	remove_slots(h);
	cancel_delayed_work_sync(&h->timeout);
	wr(h, INTMASK, 0);
	wr(h, CTRL, 0);
}

static const struct of_device_id esp_of_match[] = {
	{ .compatible = "esp,esp32s3-sdmmc" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp_of_match);

static struct platform_driver esp_driver = {
	.probe = esp_probe,
	.remove = esp_remove,
	.driver = {
		.name = "esp32s3-sdmmc",
		.of_match_table = esp_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(esp_driver);

MODULE_DESCRIPTION("ESP32-S3 SD/MMC host");
MODULE_LICENSE("GPL");
