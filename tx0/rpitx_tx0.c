// SPDX-License-Identifier: GPL-2.0
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_dma.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include "../src/tx0.h"

// 单个硬件链中的各段自动交接，避免每次提交都等待中断处理。
#define SLOT SZ_256K
#define SLOTS 16
#define LINKS 4096

struct tx0 {
	struct dma_chan *chan;
	void *buf[SLOTS];
	dma_addr_t addr[SLOTS];
	struct mutex lock;
	struct delayed_work monitor;
	wait_queue_head_t wait;
	dma_cookie_t cookie, next;
	u64 produced, consumed, cleared, chain_end;
	unsigned int previous;
	unsigned int slot;
	unsigned long last;
	bool draining, active;
	int error;
};

static atomic_t exclusive = ATOMIC_INIT(0);

static int submit(struct tx0 *t, dma_cookie_t *cookie)
{
	struct dma_async_tx_descriptor *desc;
	struct scatterlist *sg;
	int i;

	sg = kvmalloc_array(LINKS, sizeof(*sg), GFP_KERNEL);
	if (!sg)
		return -ENOMEM;
	sg_init_table(sg, LINKS);
	for (i = 0; i < LINKS; ++i) {
		sg_dma_address(&sg[i]) = t->addr[i % SLOTS];
		sg_dma_len(&sg[i]) = t->slot;
	}
	desc = dmaengine_prep_slave_sg(t->chan, sg, LINKS, DMA_MEM_TO_DEV,
					DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	kvfree(sg);
	if (!desc)
		return -EIO;
	*cookie = dmaengine_submit(desc);
	return dma_submit_error(*cookie);
}

static int start(struct tx0 *t)
{
	int ret = submit(t, &t->cookie);
	if (ret)
		return ret;
	t->active = true;
	t->chain_end = LINKS * t->slot;
	t->last = jiffies;
	dma_wmb();
	dma_async_issue_pending(t->chan);
	schedule_delayed_work(&t->monitor, 1);
	return 0;
}

static void stop(struct tx0 *t)
{
	if (t->active) {
		dmaengine_terminate_sync(t->chan);
		t->active = false;
	}
}

static int advance(struct tx0 *t)
{
	struct dma_tx_state state = {};
	enum dma_status status = dmaengine_tx_status(t->chan, t->cookie, &state);
	unsigned int pos, delta;
	const unsigned int chain = LINKS * t->slot, ring = SLOTS * t->slot;

	if (status == DMA_COMPLETE && t->next) {
		t->cookie = t->next;
		t->next = 0;
		t->chain_end += chain;
		status = dmaengine_tx_status(t->chan, t->cookie, &state);
	}
	if (status != DMA_IN_PROGRESS || state.residue > chain)
		return -EIO;
	// RP1 通过当前源地址报告进度。相同缓冲区地址重复出现时只取环内位置。
	pos = (chain - state.residue) % ring;
	delta = (pos + ring - t->previous) % ring;
	if (time_after(jiffies, t->last + msecs_to_jiffies(t->slot == SLOT ? 200 : 100)))
		return -ETIMEDOUT;
	if (delta) {
		t->last = jiffies;
		t->previous = pos;
		t->consumed += delta;
	}
	if (t->consumed >= t->produced) {
		if (!t->draining)
			return -EPIPE;
		stop(t);
		return 0;
	}
	// 已经传完的区域先清零，输入中断时不会重复发送旧内容。
	while (t->cleared + t->slot <= t->consumed) {
		memset(t->buf[t->cleared / t->slot % SLOTS], 0, t->slot);
		t->cleared += t->slot;
	}
	// 提前排队，传输时长不受单条描述符链的长度限制。
	if (!t->next && t->consumed + ring >= t->chain_end) {
		int ret = submit(t, &t->next);
		if (ret)
			return ret;
		dma_async_issue_pending(t->chan);
	}
	return 0;
}

static void monitor(struct work_struct *job)
{
	struct tx0 *t = container_of(to_delayed_work(job), struct tx0, monitor);

	mutex_lock(&t->lock);
	if (t->active) {
		t->error = advance(t);
		if (t->error)
			stop(t);
		if (t->active)
			schedule_delayed_work(&t->monitor, 1);
	}
	mutex_unlock(&t->lock);
	wake_up_all(&t->wait);
}

static long tx_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct tx0 *t = file->private_data;
	int ret = 0;

	if (cmd != RPITX_TX0_PACKED)
		return -ENOTTY;
	mutex_lock(&t->lock);
	if (t->produced || t->draining)
		ret = -EBUSY;
	else
		t->slot = RPITX_TX0_PACKED_BYTES;
	mutex_unlock(&t->lock);
	return ret;
}

static ssize_t tx_write(struct file *file, const char __user *data,
			size_t len, loff_t *off)
{
	struct tx0 *t = file->private_data;
	int ret;

	if (!len || len > SLOT || len % sizeof(u32))
		return -EINVAL;
	for (;;) {
		mutex_lock(&t->lock);
		if (t->draining || t->error || t->produced - t->cleared < (SLOTS - 1) * t->slot)
			break;
		mutex_unlock(&t->lock);
		ret = wait_event_interruptible_timeout(t->wait, READ_ONCE(t->error) ||
			READ_ONCE(t->produced) - READ_ONCE(t->cleared) < (SLOTS - 1) * t->slot, HZ);
		if (ret <= 0)
			return ret ? ret : -ETIMEDOUT;
	}
	ret = t->error;
	if (!ret && (len > t->slot || t->draining || t->produced % t->slot))
		ret = -EINVAL;
	if (!ret && copy_from_user(t->buf[t->produced / t->slot % SLOTS], data, len))
		ret = -EFAULT;
	if (!ret) {
		dma_wmb();
		t->produced += len;
		if (!t->active && t->produced >= 4 * t->slot)
			ret = t->error = start(t);
	}
	mutex_unlock(&t->lock);
	return ret ? ret : len;
}

static int tx_drain(struct file *file, loff_t from, loff_t to, int datasync)
{
	struct tx0 *t = file->private_data;
	int ret;

	mutex_lock(&t->lock);
	if (!t->draining && t->produced && !t->error && !t->active)
		t->error = start(t);
	t->draining = true;
	while (t->active) {
		t->error = advance(t);
		if (t->error)
			stop(t);
		if (t->active)
			usleep_range(250, 450);
	}
	ret = t->error;
	mutex_unlock(&t->lock);
	return ret;
}

static void destroy(struct tx0 *t)
{
	int i;
	for (i = 0; i < SLOTS; ++i)
		if (t->buf[i])
			dma_free_coherent(t->chan->device->dev, SLOT, t->buf[i], t->addr[i]);
	dma_release_channel(t->chan);
	kfree(t);
}

static int tx_open(struct inode *inode, struct file *file)
{
	struct dma_slave_config cfg = {};
	struct device_node *np;
	struct resource res;
	struct tx0 *t;
	int i, ret;

	if (atomic_xchg(&exclusive, 1))
		return -EBUSY;
	np = of_find_compatible_node(NULL, NULL, "raspberrypi,rp1-pio");
	if (!np || of_address_to_resource(np, 0, &res)) {
		ret = -ENODEV;
		goto out;
	}
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t) {
		ret = -ENOMEM;
		goto out;
	}
	t->chan = of_dma_request_slave_channel(np, "tx0");
	if (IS_ERR(t->chan)) {
		ret = PTR_ERR(t->chan);
		kfree(t);
		goto out;
	}
	cfg.direction = DMA_MEM_TO_DEV;
	cfg.dst_addr = res.start;
	cfg.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	cfg.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	cfg.dst_maxburst = 4;
	ret = dmaengine_slave_config(t->chan, &cfg);
	if (ret)
		goto fail;
	for (i = 0; i < SLOTS; ++i) {
		t->buf[i] = dma_alloc_coherent(t->chan->device->dev, SLOT, &t->addr[i], GFP_KERNEL);
		if (!t->buf[i]) {
			ret = -ENOMEM;
			goto fail;
		}
		memset(t->buf[i], 0, SLOT);
	}
	t->slot = SLOT;
	mutex_init(&t->lock);
	INIT_DELAYED_WORK(&t->monitor, monitor);
	init_waitqueue_head(&t->wait);
	file->private_data = t;
	of_node_put(np);
	return nonseekable_open(inode, file);
fail:
	destroy(t);
out:
	of_node_put(np);
	atomic_set(&exclusive, 0);
	return ret;
}

static int tx_release(struct inode *inode, struct file *file)
{
	struct tx0 *t = file->private_data;
	cancel_delayed_work_sync(&t->monitor);
	stop(t);
	destroy(t);
	atomic_set(&exclusive, 0);
	return 0;
}

static const struct file_operations tx_ops = {
	.owner = THIS_MODULE, .open = tx_open, .release = tx_release,
	.write = tx_write, .fsync = tx_drain, .unlocked_ioctl = tx_ioctl,
};

static struct miscdevice tx_dev = {
	.minor = MISC_DYNAMIC_MINOR, .name = "rpitx-tx0",
	.fops = &tx_ops, .mode = 0600,
};
module_misc_device(tx_dev);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("RP1 PIO TX0 continuous serializer");
