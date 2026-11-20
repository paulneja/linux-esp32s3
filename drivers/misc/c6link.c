// SPDX-License-Identifier: GPL-2.0
/*
 * c6link: an ESP32-C6 running c6/agent as an SDIO slave, seen as
 * /dev/c6link, a byte stream both ways. The frames on it are the agent's
 * business (c6d), this only moves bytes with the ESP slave packet counters.
 *
 * Copyright (c) 2026 Paulneja
 */
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/poll.h>
#include <linux/miscdevice.h>
#include <linux/workqueue.h>
#include <linux/uaccess.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/mmc/host.h>
#include <linux/mmc/card.h>
#include <linux/mmc/sdio.h>
#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>

#include "c6link_proto.h"

#define C6L_RING	16384
#define C6L_TX_MAX	8192
#define C6L_XBUF	(C6L_TX_MAX + 4)
/*
 * read and write move this much per call, through buffers kept from probe:
 * two pages in one piece are often not there w no mmu
 */
#define C6L_IO		2048

static unsigned int poll_ms;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "also look for data every poll_ms, for hosts without the SDIO interrupt");

struct c6link {
	struct kref ref;
	struct sdio_func *func;
	struct miscdevice misc;
	struct workqueue_struct *wq;
	struct delayed_work work;
	spinlock_t lock;
	wait_queue_head_t rwait;
	wait_queue_head_t wwait;

	u8 *rx;
	u32 rx_head;
	u32 rx_len;
	u8 *tx;
	u32 tx_len;
	u8 *xbuf;
	u8 *rbuf;
	u8 *wbuf;
	struct mutex rlock;
	struct mutex wlock;

	u32 sent;
	u32 got;
	u32 token;
	u32 bufsize;
	u32 nbuf;
	u8 shared[C6L_SHARED_N];
	bool ready;
	bool reboot;
	bool dead;
	bool open;
	int errors;
	u32 resets;
	u32 rx_bytes;
	u32 tx_bytes;
	u32 irqs;
	u32 pulls;
};

static void c6l_free(struct kref *ref)
{
	struct c6link *c6 = container_of(ref, struct c6link, ref);

	kfree(c6->rx);
	kfree(c6->tx);
	kfree(c6->xbuf);
	kfree(c6->rbuf);
	kfree(c6->wbuf);
	kfree(c6);
}

/* host claimed from here to c6l_work's end */
static int c6l_read_shared(struct c6link *c6)
{
	int i, err = 0;

	for (i = 0; i < C6L_SHARED_N && !err; i++)
		c6->shared[i] = sdio_readb(c6->func, c6l_shared_addr(i), &err);
	if (err)
		return err;
	c6->ready = !memcmp(c6->shared, C6L_MAGIC, 4) && c6->shared[4] == 2;
	c6->bufsize = c6->shared[8] | c6->shared[9] << 8;
	c6->nbuf = c6->shared[10];
	if (!c6->bufsize)
		c6->bufsize = 2048;
	return 0;
}

static int c6l_setup(struct c6link *c6)
{
	int err;

	err = sdio_enable_func(c6->func);
	if (err)
		return err;
	err = sdio_set_block_size(c6->func, C6L_BLOCK);
	if (err)
		return err;
	sdio_writel(c6->func, C6L_INT_ENABLE, C6L_FUNC1_INT_ENA, &err);
	if (err)
		return err;
	sdio_writel(c6->func, ~0u, C6L_INT_CLR, &err);
	return err;
}

static void c6l_drop_tx(struct c6link *c6)
{
	unsigned long flags;

	spin_lock_irqsave(&c6->lock, flags);
	c6->tx_len = 0;
	spin_unlock_irqrestore(&c6->lock, flags);
	wake_up_interruptible(&c6->wwait);
}

/*
 * The counters as the C6 has them now, for a C6 that kept running while
 * the S3 rebooted or lost count: what it queued before is dropped, and its
 * receive buffers are taken as all loaded, as they are when it is idle.
 */
static void c6l_sync(struct c6link *c6)
{
	u32 t, pkt;
	int err, err2;

	c6l_read_shared(c6);
	t = sdio_readl(c6->func, C6L_TOKEN_RDATA, &err);
	pkt = sdio_readl(c6->func, C6L_PKT_LEN, &err2);
	if (err || err2)
		return;
	c6->token = (t >> 16) & C6L_TOKEN_MASK;
	c6->sent = (c6->token - (c6->nbuf ? c6->nbuf : 1)) & C6L_TOKEN_MASK;
	c6->got = pkt & C6L_LEN_MASK;
	c6->resets++;
	c6l_drop_tx(c6);
}

/*
 * What the C6 queued for a host before this one stays in its slave until
 * read, and blocks what comes after it. The agent drops it and starts both
 * counters again on our interrupt 0, then raises 7. One from before that
 * never answers: its counters are taken as they are.
 */
static bool c6l_restart_slave(struct c6link *c6)
{
	int err, i;

	sdio_writel(c6->func, C6L_INT_READY, C6L_INT_CLR, &err);
	if (!err)
		sdio_writeb(c6->func, C6L_SLAVE_RESTART, C6L_SLAVE_INT, &err);
	if (err)
		return false;
	for (i = 0; i < 200; i++) {
		usleep_range(4000, 5000);
		if (sdio_readl(c6->func, C6L_INT_RAW, &err) & C6L_INT_READY && !err) {
			sdio_writel(c6->func, C6L_INT_READY, C6L_INT_CLR, &err);
			dev_info(&c6->func->dev, "the C6 started its queue n counters again in %d ms\n", i * 5);
			return true;
		}
	}
	dev_info(&c6->func->dev, "no answer to the restart, an agent before 0.1.3 keeps its counters\n");
	return false;
}

/* a C6 that just booted: its counters start at 0 */
static void c6l_reset(struct c6link *c6)
{
	unsigned long flags;

	c6->sent = 0;
	c6->got = 0;
	c6->token = 0;
	c6->resets++;
	spin_lock_irqsave(&c6->lock, flags);
	c6->tx_len = 0;
	spin_unlock_irqrestore(&c6->lock, flags);
	c6l_read_shared(c6);
	wake_up_interruptible(&c6->wwait);
	wake_up_interruptible(&c6->rwait);
}

static int c6l_xfer(struct c6link *c6, bool write, u8 *buf, u32 len)
{
	struct c6l_piece p;
	int err = 0;

	while (len && !err) {
		c6l_next_piece(len, &p);
		if (write)
			err = sdio_memcpy_toio(c6->func, p.addr, buf, p.xfer);
		else
			err = sdio_memcpy_fromio(c6->func, buf, p.addr, p.xfer);
		buf += p.len;
		len -= p.len;
	}
	return err;
}

/* pulls what the C6 has queued while the ring has room, true when more is left */
static bool c6l_pull(struct c6link *c6)
{
	unsigned long flags;
	u32 pkt, avail, room, n, at, first;
	int err;

	pkt = sdio_readl(c6->func, C6L_PKT_LEN, &err);
	if (err) {
		c6->errors++;
		return false;
	}
	avail = c6l_rx_avail(pkt & C6L_LEN_MASK, c6->got);
	if (avail > C6L_RX_SANE) {
		dev_warn(&c6->func->dev, "packet counter off by %u, taking the C6's counters\n", avail);
		c6l_sync(c6);
		return false;
	}
	spin_lock_irqsave(&c6->lock, flags);
	room = C6L_RING - c6->rx_len;
	spin_unlock_irqrestore(&c6->lock, flags);
	n = min3(avail, room, (u32)C6L_TX_MAX);
	if (!n)
		return false;
	/* the slack past n in xbuf takes the rounding to 4 */
	err = c6l_xfer(c6, false, c6->xbuf, n);
	if (err) {
		dev_err(&c6->func->dev, "read of %u bytes failed: %d\n", n, err);
		c6->errors++;
		return false;
	}
	c6->errors = 0;
	c6->got = (c6->got + n) & C6L_LEN_MASK;
	spin_lock_irqsave(&c6->lock, flags);
	at = (c6->rx_head + c6->rx_len) % C6L_RING;
	first = min(n, C6L_RING - at);
	memcpy(c6->rx + at, c6->xbuf, first);
	memcpy(c6->rx, c6->xbuf + first, n - first);
	c6->rx_len += n;
	c6->rx_bytes += n;
	c6->pulls++;
	spin_unlock_irqrestore(&c6->lock, flags);
	wake_up_interruptible(&c6->rwait);
	return avail > n;
}

/* sends what fits in the C6's free buffers, true when some is still waiting */
static bool c6l_push(struct c6link *c6)
{
	unsigned long flags;
	u32 len, n, free, bufs;
	int err;

	spin_lock_irqsave(&c6->lock, flags);
	len = c6->tx_len;
	spin_unlock_irqrestore(&c6->lock, flags);
	if (!len)
		return false;
	free = c6l_tx_free(c6->token, c6->sent);
	if (free < c6l_buffers_for(len, c6->bufsize)) {
		u32 t = sdio_readl(c6->func, C6L_TOKEN_RDATA, &err);

		if (err)
			return true;
		c6->token = (t >> 16) & C6L_TOKEN_MASK;
		free = c6l_tx_free(c6->token, c6->sent);
	}
	if (!free)
		return true;
	n = min(len, free * c6->bufsize);
	bufs = c6l_buffers_for(n, c6->bufsize);
	spin_lock_irqsave(&c6->lock, flags);
	memcpy(c6->xbuf, c6->tx, n);
	spin_unlock_irqrestore(&c6->lock, flags);
	memset(c6->xbuf + n, 0, 4);
	err = c6l_xfer(c6, true, c6->xbuf, n);
	if (err) {
		dev_err(&c6->func->dev, "write of %u bytes failed: %d\n", n, err);
		c6->errors++;
		return true;
	}
	c6->errors = 0;
	c6->sent = (c6->sent + bufs) & C6L_TOKEN_MASK;
	spin_lock_irqsave(&c6->lock, flags);
	memmove(c6->tx, c6->tx + n, c6->tx_len - n);
	c6->tx_len -= n;
	c6->tx_bytes += n;
	len = c6->tx_len;
	spin_unlock_irqrestore(&c6->lock, flags);
	wake_up_interruptible(&c6->wwait);
	return len != 0;
}

static void c6l_work(struct work_struct *w)
{
	struct c6link *c6 = container_of(to_delayed_work(w), struct c6link, work);
	bool more, waiting;
	unsigned long later = 0;

	if (c6->dead)
		return;
	sdio_claim_host(c6->func);
	if (c6->reboot) {
		c6->reboot = false;
		c6l_setup(c6);
		c6l_reset(c6);
	}
	more = c6l_pull(c6);
	waiting = c6l_push(c6);
	sdio_release_host(c6->func);
	/*
	 * a C6 that rebooted on its own (an update, a crash) forgets the SDIO
	 * session: the card is set up again, which probes this driver anew
	 */
	if (c6->errors >= 5) {
		int err;

		dev_warn(&c6->func->dev, "the C6 stopped answering, setting the card up again\n");
		c6->errors = 0;
		sdio_claim_host(c6->func);
		err = mmc_hw_reset(c6->func->card);
		if (!err)
			err = c6l_setup(c6);
		if (!err && c6l_restart_slave(c6))
			c6l_reset(c6);
		else if (!err)
			c6l_sync(c6);
		sdio_release_host(c6->func);
		if (err) {
			c6->errors = 4;
			queue_delayed_work(c6->wq, &c6->work, HZ);
			return;
		}
	}

	if (more) {
		unsigned long flags;

		spin_lock_irqsave(&c6->lock, flags);
		more = c6->rx_len < C6L_RING;
		spin_unlock_irqrestore(&c6->lock, flags);
	}
	if (more)
		later = 0;
	else if (waiting)
		later = 1;
	else if (poll_ms)
		later = msecs_to_jiffies(poll_ms);
	else
		return;
	queue_delayed_work(c6->wq, &c6->work, later);
}

static void c6l_irq(struct sdio_func *func)
{
	struct c6link *c6 = sdio_get_drvdata(func);
	u32 st;
	int err;

	c6->irqs++;
	st = sdio_readl(func, C6L_INT_ST, &err);
	if (err || !st)
		return;
	sdio_writel(func, st, C6L_INT_CLR, &err);
	if (st & C6L_INT_READY)
		c6->reboot = true;
	mod_delayed_work(c6->wq, &c6->work, 0);
}

static struct c6link *file_c6(struct file *f)
{
	return f->private_data;
}

static int c6l_open(struct inode *inode, struct file *f)
{
	struct c6link *c6 = container_of(f->private_data, struct c6link, misc);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&c6->lock, flags);
	if (c6->open)
		ret = -EBUSY;
	else if (c6->dead)
		ret = -ENODEV;
	else
		c6->open = true;
	spin_unlock_irqrestore(&c6->lock, flags);
	if (ret)
		return ret;
	kref_get(&c6->ref);
	f->private_data = c6;
	stream_open(inode, f);
	mod_delayed_work(c6->wq, &c6->work, 0);
	return 0;
}

static int c6l_release(struct inode *inode, struct file *f)
{
	struct c6link *c6 = file_c6(f);
	unsigned long flags;

	spin_lock_irqsave(&c6->lock, flags);
	c6->open = false;
	spin_unlock_irqrestore(&c6->lock, flags);
	kref_put(&c6->ref, c6l_free);
	return 0;
}

static ssize_t c6l_read(struct file *f, char __user *buf, size_t count, loff_t *pos)
{
	struct c6link *c6 = file_c6(f);
	unsigned long flags;
	u32 n, first, head;
	int ret;

	if (!count)
		return 0;
	if (mutex_lock_interruptible(&c6->rlock))
		return -ERESTARTSYS;
	for (;;) {
		spin_lock_irqsave(&c6->lock, flags);
		n = c6->rx_len;
		spin_unlock_irqrestore(&c6->lock, flags);
		if (n)
			break;
		ret = c6->dead ? -ENODEV : f->f_flags & O_NONBLOCK ? -EAGAIN :
		      wait_event_interruptible(c6->rwait, c6->rx_len || c6->dead);
		if (ret) {
			mutex_unlock(&c6->rlock);
			return ret;
		}
	}
	n = min_t(size_t, n, count);
	n = min_t(u32, n, C6L_IO);
	spin_lock_irqsave(&c6->lock, flags);
	head = c6->rx_head;
	first = min(n, C6L_RING - head);
	memcpy(c6->rbuf, c6->rx + head, first);
	memcpy(c6->rbuf + first, c6->rx, n - first);
	c6->rx_head = (head + n) % C6L_RING;
	c6->rx_len -= n;
	spin_unlock_irqrestore(&c6->lock, flags);
	ret = copy_to_user(buf, c6->rbuf, n) ? -EFAULT : n;
	mutex_unlock(&c6->rlock);
	/* room again for what the C6 may still hold */
	mod_delayed_work(c6->wq, &c6->work, 0);
	return ret;
}

static ssize_t c6l_write(struct file *f, const char __user *buf, size_t count, loff_t *pos)
{
	struct c6link *c6 = file_c6(f);
	unsigned long flags;
	u32 room, n;
	int ret;

	if (!count)
		return 0;
	if (mutex_lock_interruptible(&c6->wlock))
		return -ERESTARTSYS;
	for (;;) {
		spin_lock_irqsave(&c6->lock, flags);
		room = C6L_TX_MAX - c6->tx_len;
		spin_unlock_irqrestore(&c6->lock, flags);
		if (room && !c6->dead)
			break;
		ret = c6->dead ? -ENODEV : f->f_flags & O_NONBLOCK ? -EAGAIN :
		      wait_event_interruptible(c6->wwait, c6->tx_len < C6L_TX_MAX || c6->dead);
		if (ret) {
			mutex_unlock(&c6->wlock);
			return ret;
		}
	}
	n = min_t(size_t, count, room);
	n = min_t(u32, n, C6L_IO);
	if (copy_from_user(c6->wbuf, buf, n)) {
		mutex_unlock(&c6->wlock);
		return -EFAULT;
	}
	/* only this writer adds to tx, the worker only takes: the room stays */
	spin_lock_irqsave(&c6->lock, flags);
	memcpy(c6->tx + c6->tx_len, c6->wbuf, n);
	c6->tx_len += n;
	spin_unlock_irqrestore(&c6->lock, flags);
	mutex_unlock(&c6->wlock);
	mod_delayed_work(c6->wq, &c6->work, 0);
	return n;
}

static __poll_t c6l_poll(struct file *f, poll_table *wait)
{
	struct c6link *c6 = file_c6(f);
	__poll_t mask = 0;

	poll_wait(f, &c6->rwait, wait);
	poll_wait(f, &c6->wwait, wait);
	if (c6->rx_len)
		mask |= EPOLLIN | EPOLLRDNORM;
	if (c6->tx_len < C6L_TX_MAX)
		mask |= EPOLLOUT | EPOLLWRNORM;
	if (c6->dead)
		mask |= EPOLLHUP | EPOLLERR;
	return mask;
}

static long c6l_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct c6link *c6 = file_c6(f);
	struct c6link_info info = {};

	if (c6->dead)
		return -ENODEV;
	switch (cmd) {
	case C6LINK_IOC_INFO:
		sdio_claim_host(c6->func);
		c6l_read_shared(c6);
		memcpy(info.shared, c6->shared, sizeof(info.shared));
		info.ready = c6->ready;
		info.bufsize = c6->bufsize;
		info.nbuf = c6->nbuf;
		info.sent = c6->sent;
		info.got = c6->got;
		info.resets = c6->resets;
		info.rx_bytes = c6->rx_bytes;
		info.tx_bytes = c6->tx_bytes;
		info.irqs = c6->irqs;
		info.pulls = c6->pulls;
		sdio_release_host(c6->func);
		return copy_to_user((void __user *)arg, &info, sizeof(info)) ? -EFAULT : 0;
	case C6LINK_IOC_RESET:
		c6->reboot = true;
		mod_delayed_work(c6->wq, &c6->work, 0);
		return 0;
	}
	return -ENOTTY;
}

static const struct file_operations c6l_fops = {
	.owner = THIS_MODULE,
	.open = c6l_open,
	.release = c6l_release,
	.read = c6l_read,
	.write = c6l_write,
	.poll = c6l_poll,
	.unlocked_ioctl = c6l_ioctl,
};

static int c6l_probe(struct sdio_func *func, const struct sdio_device_id *id)
{
	struct c6link *c6;
	int err;

	c6 = kzalloc(sizeof(*c6), GFP_KERNEL);
	if (!c6)
		return -ENOMEM;
	kref_init(&c6->ref);
	c6->func = func;
	spin_lock_init(&c6->lock);
	init_waitqueue_head(&c6->rwait);
	init_waitqueue_head(&c6->wwait);
	INIT_DELAYED_WORK(&c6->work, c6l_work);
	c6->bufsize = 2048;
	c6->rx = kmalloc(C6L_RING, GFP_KERNEL);
	c6->tx = kmalloc(C6L_TX_MAX, GFP_KERNEL);
	c6->xbuf = kmalloc(C6L_XBUF, GFP_KERNEL);
	c6->rbuf = kmalloc(C6L_IO, GFP_KERNEL);
	c6->wbuf = kmalloc(C6L_IO, GFP_KERNEL);
	mutex_init(&c6->rlock);
	mutex_init(&c6->wlock);
	err = -ENOMEM;
	if (!c6->rx || !c6->tx || !c6->xbuf || !c6->rbuf || !c6->wbuf)
		goto free;
	c6->wq = alloc_ordered_workqueue("c6link", 0);
	if (!c6->wq)
		goto free;
	sdio_set_drvdata(func, c6);

	sdio_claim_host(func);
	err = c6l_setup(c6);
	if (!err)
		err = c6l_read_shared(c6);
	if (!err && c6l_restart_slave(c6))
		c6l_reset(c6);
	else if (!err)
		c6l_sync(c6);
	if (!err)
		err = sdio_claim_irq(func, c6l_irq);
	sdio_release_host(func);
	if (err) {
		dev_err(&func->dev, "setup failed: %d\n", err);
		goto wq;
	}
	if (!(func->card->host->caps & MMC_CAP_SDIO_IRQ) && !poll_ms)
		poll_ms = 10;

	c6->misc.minor = MISC_DYNAMIC_MINOR;
	c6->misc.name = "c6link";
	c6->misc.fops = &c6l_fops;
	c6->misc.parent = &func->dev;
	err = misc_register(&c6->misc);
	if (err)
		goto irq;
	dev_info(&func->dev, "ESP32-C6 agent %s, %u buffers of %u bytes, /dev/c6link\n",
		 c6->ready ? "ready" : "not ready yet", c6->nbuf, c6->bufsize);
	queue_delayed_work(c6->wq, &c6->work, 0);
	return 0;

irq:
	sdio_claim_host(func);
	sdio_release_irq(func);
	sdio_release_host(func);
wq:
	destroy_workqueue(c6->wq);
free:
	kref_put(&c6->ref, c6l_free);
	return err;
}

static void c6l_remove(struct sdio_func *func)
{
	struct c6link *c6 = sdio_get_drvdata(func);

	sdio_claim_host(func);
	sdio_release_irq(func);
	sdio_release_host(func);
	c6->dead = true;
	misc_deregister(&c6->misc);
	cancel_delayed_work_sync(&c6->work);
	destroy_workqueue(c6->wq);
	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
	wake_up_interruptible(&c6->rwait);
	wake_up_interruptible(&c6->wwait);
	kref_put(&c6->ref, c6l_free);
}

/* the C6's SDIO slave as IDF leaves it, the ids esp-hosted matches too */
static const struct sdio_device_id c6l_ids[] = {
	{ SDIO_DEVICE(0x0092, 0x6666) },
	{ }
};
MODULE_DEVICE_TABLE(sdio, c6l_ids);

static struct sdio_driver c6l_driver = {
	.name = "c6link",
	.id_table = c6l_ids,
	.probe = c6l_probe,
	.remove = c6l_remove,
};
module_sdio_driver(c6l_driver);

MODULE_DESCRIPTION("ESP32-C6 agent over SDIO as a byte stream");
MODULE_LICENSE("GPL");
