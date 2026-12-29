/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/config.h>
#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sched.h>
#include <linux/blk.h>
#include <linux/blkpg.h>
#include <linux/genhd.h>
#include <linux/init.h>
#include <linux/highmem.h>
#include <linux/delay.h>
#include <linux/notifier.h>
#include <linux/reboot.h>
#include <asm/semaphore.h>
#include <asm/io.h>
#include "xhci.h"

#define SD_MAJOR 8
#define SD_DRIVES 2
#define SD_MINORS 32
#define SD_SECTOR_SIZE 512
#define SD_MAX_CHUNK 65536

static int sd_initialized;
static int sd_count;
static struct xhci_dev *sd_devs[SD_DRIVES];
static int sd_sizes[SD_MINORS];
static int sd_blocksizes[SD_MINORS];
static int sd_hardsizes[SD_MINORS];
static struct hd_struct sd_parts[SD_MINORS];
static int sd_max_sectors[SD_MINORS];
static int sd_dirty[SD_DRIVES];
static DECLARE_WAIT_QUEUE_HEAD(sd_wait);

static int sd_open(struct inode *inode, struct file *file);
static int sd_release(struct inode *inode, struct file *file);
static int sd_ioctl(struct inode *inode, struct file *file,
		    unsigned int cmd, unsigned long arg);
static void sd_flush(void);

static struct block_device_operations sd_fops = {
	open:		sd_open,
	release:	sd_release,
	ioctl:		sd_ioctl,
};

static struct gendisk sd_gendisk = {
	major:		SD_MAJOR,
	major_name:	"sd",
	minor_shift:	4,
	max_p:		16,
	fops:		&sd_fops,
};

static u32 get_be32(u8 *p)
{
	return ((u32)p[0] << 24) | ((u32)p[1] << 16) |
	       ((u32)p[2] << 8) | (u32)p[3];
}

static u32 get_le32(u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) |
	       ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static void put_be32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)(v >> 16);
	p[2] = (u8)(v >> 8);
	p[3] = (u8)v;
}

static void put_le32(u8 *p, u32 v)
{
	p[0] = (u8)v;
	p[1] = (u8)(v >> 8);
	p[2] = (u8)(v >> 16);
	p[3] = (u8)(v >> 24);
}

static int bot_command(struct xhci_dev *dev, u8 *cdb, int cdblen,
		       void *data, int datalen, int data_in)
{
	u8 cbw[31];
	u8 csw[13];
	u32 tag;
	int ret;

	tag = dev->tag++;
	memset(cbw, 0, sizeof(cbw));
	put_le32(cbw + 0, 0x43425355U);
	put_le32(cbw + 4, tag);
	put_le32(cbw + 8, (u32)datalen);
	cbw[12] = (u8)(data_in ? 0x80 : 0x00);
	cbw[13] = 0;
	cbw[14] = (u8)cdblen;
	memcpy(cbw + 15, cdb, cdblen);

	ret = xhci_bulk(dev, 0, cbw, 31);
	if (ret)
		return ret;
	if (datalen > 0 && data) {
		ret = xhci_bulk(dev, data_in, data, datalen);
		if (ret)
			return ret;
	}
	memset(csw, 0, sizeof(csw));
	ret = xhci_bulk(dev, 1, csw, 13);
	if (ret)
		return ret;
	if (get_le32(csw) != 0x53425355U)
		return -EIO;
	if (get_le32(csw + 4) != tag)
		return -EIO;
	if (csw[12] != 0)
		return -EIO;
	return 0;
}

static int scsi_inquiry(struct xhci_dev *dev)
{
	u8 cdb[6];
	u8 data[36];

	memset(cdb, 0, sizeof(cdb));
	cdb[0] = 0x12;
	cdb[4] = sizeof(data);
	memset(data, 0, sizeof(data));
	if (bot_command(dev, cdb, 6, data, sizeof(data), 1))
		return -EIO;
	return 0;
}

static int scsi_request_sense(struct xhci_dev *dev)
{
	u8 cdb[6];
	u8 data[18];

	memset(cdb, 0, sizeof(cdb));
	cdb[0] = 0x03;
	cdb[4] = sizeof(data);
	memset(data, 0, sizeof(data));
	return bot_command(dev, cdb, 6, data, sizeof(data), 1);
}

static int scsi_tur(struct xhci_dev *dev)
{
	u8 cdb[6];
	int i;

	memset(cdb, 0, sizeof(cdb));
	cdb[0] = 0x00;
	for (i = 0; i < 20; i++) {
		if (bot_command(dev, cdb, 6, NULL, 0, 0) == 0)
			return 0;
		scsi_request_sense(dev);
		mdelay(100);
	}
	return -EIO;
}

static int scsi_read_capacity(struct xhci_dev *dev)
{
	u8 cdb[10];
	u8 data[8];
	u32 last;
	u32 block;

	memset(cdb, 0, sizeof(cdb));
	cdb[0] = 0x25;
	memset(data, 0, sizeof(data));
	if (bot_command(dev, cdb, 10, data, sizeof(data), 1))
		return -EIO;
	last = get_be32(data);
	block = get_be32(data + 4);
	if (block != 512)
		return -EIO;
	dev->capacity = (unsigned long)last + 1UL;
	return 0;
}

static int scsi_sync_cache(struct xhci_dev *dev)
{
	u8 cdb[10];

	memset(cdb, 0, sizeof(cdb));
	cdb[0] = 0x35;
	return bot_command(dev, cdb, 10, NULL, 0, 0);
}

static int scsi_read_write(struct xhci_dev *dev, int write,
			   unsigned long sector, int bytes, u8 *buf)
{
	while (bytes > 0) {
		u8 cdb[10];
		int chunk = bytes;
		int sectors;
		u32 lba;

		if (chunk > SD_MAX_CHUNK)
			chunk = SD_MAX_CHUNK;
		chunk &= ~(SD_SECTOR_SIZE - 1);
		if (chunk == 0)
			return -EIO;
		sectors = chunk >> 9;
		lba = (u32)sector;
		memset(cdb, 0, sizeof(cdb));
		cdb[0] = write ? 0x2A : 0x28;
		cdb[2] = (u8)(lba >> 24);
		cdb[3] = (u8)(lba >> 16);
		cdb[4] = (u8)(lba >> 8);
		cdb[5] = (u8)lba;
		cdb[7] = (u8)(sectors >> 8);
		cdb[8] = (u8)sectors;
		if (bot_command(dev, cdb, 10, buf, chunk, !write))
			return -EIO;
		sector += sectors;
		buf += chunk;
		bytes -= chunk;
	}
	return 0;
}

static int sd_open(struct inode *inode, struct file *file)
{
	int minor = MINOR(inode->i_rdev);
	if ((minor >> 4) >= sd_count)
		return -ENXIO;
	return 0;
}

static int sd_release(struct inode *inode, struct file *file)
{
	sd_flush();
	return 0;
}

static int sd_ioctl(struct inode *inode, struct file *file,
		    unsigned int cmd, unsigned long arg)
{
	return blk_ioctl(inode->i_rdev, cmd, arg);
}

/* flush the drive cache if we wrote anything */
static void sd_flush(void)
{
	int i;

	for (i = 0; i < sd_count; i++) {
		struct xhci_dev *dev = sd_devs[i];

		down(&dev->lock);
		if (sd_dirty[i]) {
			sd_dirty[i] = 0;
			scsi_sync_cache(dev);
		}
		up(&dev->lock);
	}
}

static int sd_reboot(struct notifier_block *nb, unsigned long event, void *p)
{
	sd_flush();
	return NOTIFY_DONE;
}

static struct notifier_block sd_reboot_notifier = { sd_reboot, NULL, 0 };

/* one request, can be lots of merged buffers */
static int sd_transfer(struct request *req)
{
	int minor = MINOR(req->rq_dev);
	int drive = minor >> 4;
	int write = req->cmd == WRITE;
	unsigned long sector = req->sector + sd_parts[minor].start_sect;
	struct buffer_head *bh;
	struct xhci_dev *dev;
	int bytes = 0;
	int ret;

	if (drive >= sd_count)
		return -EIO;
	dev = sd_devs[drive];
	for (bh = req->bh; bh; bh = bh->b_reqnext)
		bytes += bh->b_size;
	if (bytes > dev->bounce_len || sector + (bytes >> 9) > dev->capacity)
		return -EIO;

	down(&dev->lock);
	bytes = 0;
	for (bh = req->bh; bh; bh = bh->b_reqnext) {
		if (write) {
			char *p = bh_kmap(bh);
			memcpy(dev->bounce + bytes, p, bh->b_size);
			bh_kunmap(bh);
		}
		bytes += bh->b_size;
	}
	ret = scsi_read_write(dev, write, sector, bytes, dev->bounce);
	if (write)
		sd_dirty[drive] = 1;
	bytes = 0;
	for (bh = req->bh; bh && !write && !ret; bh = bh->b_reqnext) {
		char *p = bh_kmap(bh);
		memcpy(p, dev->bounce + bytes, bh->b_size);
		bh_kunmap(bh);
		bytes += bh->b_size;
	}
	up(&dev->lock);
	return ret;
}

/* xhci is polled so this needs a thread */
static int sd_thread(void *unused)
{
	request_queue_t *q = BLK_DEFAULT_QUEUE(SD_MAJOR);
	DECLARE_WAITQUEUE(wait, current);
	unsigned long flushed = jiffies;
	struct request *req;
	int ok;

	daemonize();
	strcpy(current->comm, "usb-storage");
	sigfillset(&current->blocked);
	add_wait_queue(&sd_wait, &wait);
	for (;;) {
		set_current_state(TASK_INTERRUPTIBLE);
		spin_lock_irq(&io_request_lock);
		req = NULL;
		if (!list_empty(&q->queue_head)) {
			req = blkdev_entry_next_request(&q->queue_head);
			blkdev_dequeue_request(req);
		}
		spin_unlock_irq(&io_request_lock);
		if (!req) {
			/* idle for 1s, flush */
			if (!schedule_timeout(HZ)) {
				sd_flush();
				flushed = jiffies;
			}
			continue;
		}
		set_current_state(TASK_RUNNING);
		ok = sd_transfer(req) == 0;
		while (end_that_request_first(req, ok, "sd"))
			;
		spin_lock_irq(&io_request_lock);
		end_that_request_last(req);
		spin_unlock_irq(&io_request_lock);
		if (jiffies - flushed > 5 * HZ) {
			sd_flush();
			flushed = jiffies;
		}
		if (current->need_resched)
			schedule();
	}
	return 0;
}

static void sd_request(request_queue_t *q)
{
	wake_up(&sd_wait);
}

void usb_storage_init(void)
{
	int i;

	if (sd_initialized)
		return;
	sd_initialized = 1;
	memset(sd_sizes, 0, sizeof(sd_sizes));
	memset(sd_blocksizes, 0, sizeof(sd_blocksizes));
	memset(sd_hardsizes, 0, sizeof(sd_hardsizes));
	memset(sd_parts, 0, sizeof(sd_parts));
	for (i = 0; i < SD_MINORS; i++) {
		sd_blocksizes[i] = 1024;
		sd_hardsizes[i] = 512;
		sd_max_sectors[i] = SD_MAX_CHUNK / SD_SECTOR_SIZE;
	}
	sd_gendisk.sizes = sd_sizes;
	sd_gendisk.part = sd_parts;
	sd_gendisk.nr_real = 0;
	sd_gendisk.flags = NULL;
	sd_gendisk.de_arr = NULL;

	if (register_blkdev(SD_MAJOR, "sd", &sd_fops) < 0) {
		printk(KERN_INFO "sd: could not register major %d\n", SD_MAJOR);
		return;
	}
	add_gendisk(&sd_gendisk);
	blk_init_queue(BLK_DEFAULT_QUEUE(SD_MAJOR), sd_request);
	/* we dequeue before doing the io */
	blk_queue_headactive(BLK_DEFAULT_QUEUE(SD_MAJOR), 0);
	/* sd_transfer() copes with highmem */
	blk_queue_bounce_limit(BLK_DEFAULT_QUEUE(SD_MAJOR), BLK_BOUNCE_ANY);
	blk_size[SD_MAJOR] = sd_sizes;
	blksize_size[SD_MAJOR] = sd_blocksizes;
	hardsect_size[SD_MAJOR] = sd_hardsizes;
	max_sectors[SD_MAJOR] = sd_max_sectors;
	read_ahead[SD_MAJOR] = 128;
	register_reboot_notifier(&sd_reboot_notifier);
	kernel_thread(sd_thread, NULL, CLONE_FS | CLONE_FILES | CLONE_SIGNAL);
}

int usb_storage_probe(struct xhci_dev *dev)
{
	int drive;
	int ret;

	if (sd_count >= SD_DRIVES)
		return -ENOSPC;
	drive = sd_count;
	dev->drive = drive;

	xhci_control(dev, 0x21, 0xff, 0, (u16)dev->iface, NULL, 0);
	ret = scsi_tur(dev);
	if (ret) {
		printk(KERN_INFO "sd: device not ready\n");
		return ret;
	}
	ret = scsi_inquiry(dev);
	if (ret) {
		printk(KERN_INFO "sd: inquiry failed\n");
		return ret;
	}
	ret = scsi_read_capacity(dev);
	if (ret) {
		printk(KERN_INFO "sd: read capacity failed\n");
		return ret;
	}
	if (dev->capacity == 0)
		return -ENODEV;

	sd_devs[drive] = dev;
	sd_count++;
	sd_gendisk.nr_real = sd_count;
	register_disk(&sd_gendisk, MKDEV(SD_MAJOR, drive << 4), 16,
		      &sd_fops, (long)dev->capacity);
	printk(KERN_INFO "sd: sd%c capacity %lu sectors\n",
	       'a' + drive, dev->capacity);
	return 0;
}
