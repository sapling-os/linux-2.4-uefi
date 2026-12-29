/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/config.h>
#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/ioport.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <asm/io.h>
#include <asm/delay.h>
#include <asm/semaphore.h>
#include <asm/system.h>
#include "xhci.h"

#define XHCI_CAPLENGTH		0x00
#define XHCI_HCSPARAMS1		0x04
#define XHCI_HCSPARAMS2		0x08
#define XHCI_HCCPARAMS		0x10
#define XHCI_DBOFF		0x14
#define XHCI_RTSOFF		0x18

#define XHCI_USBCMD		0x00
#define XHCI_USBSTS		0x04
#define XHCI_CONFIG		0x38
#define XHCI_CRCR		0x18
#define XHCI_DCBAAP		0x30
#define XHCI_PORTSC		0x400

#define XHCI_IMAN		0x20
#define XHCI_ERSTSZ		0x28
#define XHCI_ERSTBA		0x30
#define XHCI_ERDP		0x38

#define XHCI_CMD_ENABLE_SLOT	9
#define XHCI_CMD_ADDRESS_DEV	11
#define XHCI_CMD_CONFIG_EP	12
#define XHCI_CMD_EVAL_CTX	13
#define XHCI_CMD_RESET_EP	14
#define XHCI_CMD_STOP_EP	15
#define XHCI_CMD_SET_DEQ	16

#define XHCI_TRB_NORMAL		1
#define XHCI_TRB_SETUP		2
#define XHCI_TRB_DATA		3
#define XHCI_TRB_STATUS		4
#define XHCI_TRB_LINK		6
#define XHCI_TRB_TRANSFER	32
#define XHCI_TRB_CMD_COMPLETE	33
#define XHCI_TRB_PORT_CHANGE	34

#define XHCI_TRB_CYCLE		(1U << 0)
#define XHCI_TRB_TC		(1U << 1)
#define XHCI_TRB_ISP		(1U << 2)
#define XHCI_TRB_IOC		(1U << 5)
#define XHCI_TRB_IDT		(1U << 6)
#define XHCI_TRB_DIR_IN		(1U << 16)
#define XHCI_TRB_TYPE(t)	((u32)(t) << 10)

#define XHCI_PORT_CCS		(1U << 0)
#define XHCI_PORT_PED		(1U << 1)
#define XHCI_PORT_PR		(1U << 4)
#define XHCI_PORT_PP		(1U << 9)
#define XHCI_PORT_CHANGE	(0x00fe0000U)
#define XHCI_PORT_PLS(p)	(((p) >> 5) & 0xf)
#define XHCI_PORT_RO		((1U << 0) | (1U << 1) | (1U << 3) | (0x0fU << 10) | (1U << 24) | (1U << 30))
#define XHCI_PORT_RWS		((1U << 9) | (3U << 14) | (1U << 16) | (7U << 25))

#define XHCI_USBCMD_RS		(1U << 0)
#define XHCI_USBCMD_HCRST	(1U << 1)
#define XHCI_USBSTS_HCH		(1U << 0)
#define XHCI_USBSTS_CNR		(1U << 11)

#define XHCI_EP_TYPE_CONTROL	4
#define XHCI_EP_TYPE_BULK_OUT	2
#define XHCI_EP_TYPE_BULK_IN	6
#define XHCI_EP_RUNNING		1
#define XHCI_EP_STOPPED		3

static u32 xhci_readl(struct xhci_hcd *hcd, unsigned long off)
{
	return readl((unsigned long)hcd->mmio + off);
}

static void xhci_writel(struct xhci_hcd *hcd, unsigned long off, u32 val)
{
	writel(val, (unsigned long)hcd->mmio + off);
}

static u32 xhci_dma_readl(const void *addr)
{
	return *(volatile const u32 *)addr;
}

static void xhci_ring_doorbell(struct xhci_hcd *hcd, unsigned long off, u32 val)
{
	wmb();
	xhci_writel(hcd, off, val);
	(void)xhci_readl(hcd, off);
}

static void xhci_write64(struct xhci_hcd *hcd, unsigned long off, u64 val)
{
	xhci_writel(hcd, off, (u32)val);
	xhci_writel(hcd, off + 4, (u32)(val >> 32));
}

static void xhci_delay_ms(int ms)
{
	while (ms-- > 0)
		udelay(1000);
}

static void *xhci_alloc(struct xhci_hcd *hcd, size_t size, unsigned long *dma)
{
	dma_addr_t d;
	void *p;

	p = pci_alloc_consistent(hcd->pci, size, &d);
	if (!p)
		return NULL;
	memset(p, 0, size);
	*dma = (unsigned long)d;
	return p;
}

static void xhci_ring_init(struct xhci_ring *r, struct xhci_trb *trbs,
			   unsigned long dma)
{
	r->trbs = trbs;
	r->dma = dma;
	r->idx = 0;
	r->cycle = 1;
	memset(trbs, 0, XHCI_RING_SIZE * sizeof(struct xhci_trb));
}

static void xhci_ring_push(struct xhci_ring *r, struct xhci_trb *trb)
{
	struct xhci_trb *slot;

	if (r->idx == XHCI_RING_SIZE - 1) {
		slot = &r->trbs[r->idx];
		slot->p0 = (u32)r->dma;
		slot->p1 = (u32)((u64)r->dma >> 32);
		slot->p2 = 0;
		slot->p3 = XHCI_TRB_TYPE(XHCI_TRB_LINK) | XHCI_TRB_TC | r->cycle;
		r->cycle ^= 1;
		r->idx = 0;
	}

	slot = &r->trbs[r->idx];
	slot->p0 = trb->p0;
	slot->p1 = trb->p1;
	slot->p2 = trb->p2;
	slot->p3 = (trb->p3 & ~1U) | r->cycle;
	r->idx++;
}

static void xhci_event_advance(struct xhci_hcd *hcd)
{
	hcd->ev.idx++;
	if (hcd->ev.idx >= XHCI_RING_SIZE) {
		hcd->ev.idx = 0;
		hcd->ev.cycle ^= 1;
	}
	xhci_write64(hcd, hcd->rt_base + XHCI_ERDP,
		     (u64)(hcd->ev.dma + (unsigned long)hcd->ev.idx * 16) | 8);
	{
		u32 iman = xhci_readl(hcd, hcd->rt_base + XHCI_IMAN);

		xhci_writel(hcd, hcd->rt_base + XHCI_IMAN, iman | 1U);
		(void)xhci_readl(hcd, hcd->rt_base + XHCI_IMAN);
	}
}

static int xhci_wait_event(struct xhci_hcd *hcd, int want_type,
			   int want_dci, u32 *out_slot, int *out_code)
{
	int loops;
	int i;

	for (loops = 0; loops < 20000; loops++) {
		for (i = 0; i < XHCI_RING_SIZE; i++) {
			struct xhci_trb *ev = &hcd->ev.trbs[hcd->ev.idx];
			u32 p3;
			u32 p2;
			u32 type;
			int code;

			p3 = xhci_dma_readl(&ev->p3);
			if ((p3 & 1) != hcd->ev.cycle)
				break;
			mb();
			p3 = xhci_dma_readl(&ev->p3);
			p2 = xhci_dma_readl(&ev->p2);
			type = (p3 >> 10) & 0x3f;
			code = (int)(p2 >> 24);
			if (type == XHCI_TRB_TRANSFER &&
			    want_type == XHCI_TRB_TRANSFER) {
				int dci = (int)((p3 >> 16) & 0xff);
				if (dci == want_dci) {
					if (out_code)
						*out_code = code;
					xhci_event_advance(hcd);
					if (code == 1 || code == 13)
						return 0;
					return -EIO;
				}
			} else if (type == XHCI_TRB_CMD_COMPLETE &&
				   want_type == XHCI_TRB_CMD_COMPLETE) {
				if (out_slot)
					*out_slot = (int)((p3 >> 24) & 0xff);
				if (out_code)
					*out_code = code;
				xhci_event_advance(hcd);
				if (code == 1)
					return 0;
				return -EIO;
			}
			xhci_event_advance(hcd);
		}
		/* usually quick, back off if not */
		if (loops < 1000) {
			udelay(1);
		} else {
			udelay(100);
			if (current->need_resched)
				schedule();
		}
	}
	return -ETIMEDOUT;
}

static int xhci_command(struct xhci_hcd *hcd, u32 p0, u32 p1, u32 p2,
			u32 p3, int *slot_out)
{
	struct xhci_trb trb;

	trb.p0 = p0;
	trb.p1 = p1;
	trb.p2 = p2;
	trb.p3 = p3;
	xhci_ring_push(&hcd->cmd, &trb);
	xhci_ring_doorbell(hcd, hcd->db_base, 0);
	return xhci_wait_event(hcd, XHCI_TRB_CMD_COMPLETE, -1, slot_out, NULL);
}

static int xhci_cmd_reset_endpoint(struct xhci_dev *dev, int dci)
{
	return xhci_command(dev->hcd, 0, 0, 0,
			    XHCI_TRB_TYPE(XHCI_CMD_RESET_EP) |
			    ((u32)dev->slot_id << 24) | ((u32)dci << 16),
			    NULL);
}

static int xhci_cmd_stop_endpoint(struct xhci_dev *dev, int dci)
{
	return xhci_command(dev->hcd, 0, 0, 0,
			    XHCI_TRB_TYPE(XHCI_CMD_STOP_EP) |
			    ((u32)dev->slot_id << 24) | ((u32)dci << 16),
			    NULL);
}

static int xhci_cmd_set_dequeue(struct xhci_dev *dev, int dci,
				unsigned long deq)
{
	u64 ptr = (u64)deq;

	return xhci_command(dev->hcd, (u32)ptr, (u32)(ptr >> 32), 0,
			    XHCI_TRB_TYPE(XHCI_CMD_SET_DEQ) |
			    ((u32)dev->slot_id << 24) | ((u32)dci << 16),
			    NULL);
}

static int xhci_enable_slot(struct xhci_hcd *hcd)
{
	int slot = 0;
	int ret;

	ret = xhci_command(hcd, 0, 0, 0,
			   XHCI_TRB_TYPE(XHCI_CMD_ENABLE_SLOT), &slot);
	if (ret)
		return ret;
	if (slot <= 0 || slot > hcd->max_slots)
		return -EIO;
	return slot;
}

static void xhci_setup_input_ctx(struct xhci_dev *dev, u32 add, u32 drop)
{
	u32 *ctx = dev->in_ctx;
	int cs = dev->hcd->ctx_size;

	memset(ctx, 0, 33 * cs);
	ctx[0] = drop;
	ctx[1] = add;
}

static u32 *xhci_ctx_slot(struct xhci_dev *dev)
{
	return (u32 *)((u8 *)dev->in_ctx + dev->hcd->ctx_size);
}

static u32 *xhci_ctx_ep(struct xhci_dev *dev, int dci)
{
	return (u32 *)((u8 *)dev->in_ctx +
		       (dci + 1) * dev->hcd->ctx_size);
}

static u32 xhci_ep0_state(struct xhci_dev *dev)
{
	u32 *ep = (u32 *)((u8 *)dev->out_ctx + dev->hcd->ctx_size);

	mb();
	return xhci_dma_readl(&ep[0]) & 7;
}

static unsigned long xhci_ep0_deq(struct xhci_dev *dev, int idx, int cycle)
{
	return dev->ep0.dma +
	       (unsigned long)idx * sizeof(struct xhci_trb) |
	       (unsigned long)(cycle & 1);
}

static int xhci_recover_ep0(struct xhci_dev *dev, unsigned long deq,
			    int do_reset)
{
	int rst = -1;
	int stop = -1;
	int set = -1;
	int ret = 0;
	u32 state;

	if (do_reset) {
		rst = xhci_cmd_reset_endpoint(dev, 1);
		if (rst)
			ret = rst;
	}
	state = xhci_ep0_state(dev);
	if (!ret) {
		if (state == XHCI_EP_RUNNING) {
			stop = xhci_cmd_stop_endpoint(dev, 1);
			if (stop) {
				ret = stop;
			} else {
				state = xhci_ep0_state(dev);
			}
		}
		if (!ret && state == XHCI_EP_STOPPED) {
			set = xhci_cmd_set_dequeue(dev, 1, deq);
			if (set)
				ret = set;
		} else if (!ret) {
			ret = -EIO;
		}
	}
	return ret;
}

static void xhci_recover_ep0_stall(struct xhci_dev *dev)
{
	int idx = dev->ep0.idx;
	int cycle = dev->ep0.cycle;
	unsigned long deq;

	if (idx == XHCI_RING_SIZE - 1) {
		idx = 0;
		cycle ^= 1;
	}
	deq = xhci_ep0_deq(dev, idx, cycle);
	(void)xhci_recover_ep0(dev, deq, 1);
}

static void xhci_set_slot_ctx(struct xhci_dev *dev, int max_dci)
{
	u32 *slot = xhci_ctx_slot(dev);

	slot[0] = ((u32)dev->speed << 20) | ((u32)max_dci << 27);
	slot[1] = (u32)dev->port << 16;
	slot[2] = 0;
	slot[3] = 0;
}

static void xhci_set_ep_ctx(struct xhci_dev *dev, int dci, int type,
			    int mps, unsigned long ring_dma)
{
	u32 *ep = xhci_ctx_ep(dev, dci);

	ep[0] = 0;
	ep[1] = ((u32)mps << 16) | ((u32)type << 3) | (3U << 1);
	ep[2] = (u32)(ring_dma & ~0xfUL) | 1U;
	ep[3] = (u32)((u64)ring_dma >> 32);
	ep[4] = 8;
}

static int xhci_ep0_mps(int speed)
{
	if (speed >= 4)
		return 512;
	if (speed == 1 || speed == 3)
		return 64;
	return 8;
}

static int xhci_address_device(struct xhci_dev *dev)
{
	struct xhci_hcd *hcd = dev->hcd;
	int mps = xhci_ep0_mps(dev->speed);
	u32 *slot;
	u32 p0, p1;

	xhci_setup_input_ctx(dev, 0x3, 0);
	slot = xhci_ctx_slot(dev);
	xhci_set_slot_ctx(dev, 1);
	(void)slot;
	xhci_set_ep_ctx(dev, 1, XHCI_EP_TYPE_CONTROL, mps, dev->ep0.dma);

	p0 = (u32)dev->in_ctx_dma;
	p1 = (u32)((u64)dev->in_ctx_dma >> 32);
	return xhci_command(hcd, p0, p1, 0,
			    XHCI_TRB_TYPE(XHCI_CMD_ADDRESS_DEV) |
			    ((u32)dev->slot_id << 24), NULL);
}

static int xhci_evaluate_ep0(struct xhci_dev *dev, int mps)
{
	struct xhci_hcd *hcd = dev->hcd;
	u32 *ep;
	unsigned long ring_dma;
	u32 p0, p1;
	int ret;

	xhci_setup_input_ctx(dev, 0x2, 0);
	ep = xhci_ctx_ep(dev, 1);
	ring_dma = dev->ep0.dma +
		   (unsigned long)dev->ep0.idx * sizeof(struct xhci_trb);
	ep[0] = 0;
	ep[1] = ((u32)mps << 16) | (XHCI_EP_TYPE_CONTROL << 3) | (3U << 1);
	ep[2] = (u32)(ring_dma & ~0xfUL) | (u32)(dev->ep0.cycle & 1);
	ep[3] = (u32)((u64)ring_dma >> 32);
	ep[4] = 8;
	p0 = (u32)dev->in_ctx_dma;
	p1 = (u32)((u64)dev->in_ctx_dma >> 32);
	ret = xhci_command(hcd, p0, p1, 0,
			   XHCI_TRB_TYPE(XHCI_CMD_EVAL_CTX) |
			   ((u32)dev->slot_id << 24), NULL);
	if (ret)
		printk(KERN_INFO "xhci evp p%d m%d r%d\n",
		       dev->port, mps, ret);
	return ret;
}

static int xhci_configure_endpoint(struct xhci_dev *dev)
{
	struct xhci_hcd *hcd = dev->hcd;
	int max_dci;
	u32 add;
	u32 p0, p1;

	max_dci = dev->dci_in > dev->dci_out ? dev->dci_in : dev->dci_out;
	add = 1U | (1U << dev->dci_in) | (1U << dev->dci_out);

	xhci_setup_input_ctx(dev, add, 0);
	xhci_set_slot_ctx(dev, max_dci);
	xhci_set_ep_ctx(dev, dev->dci_out, XHCI_EP_TYPE_BULK_OUT,
			dev->mps_out, dev->out_ring.dma);
	xhci_set_ep_ctx(dev, dev->dci_in, XHCI_EP_TYPE_BULK_IN,
			dev->mps_in, dev->in_ring.dma);

	p0 = (u32)dev->in_ctx_dma;
	p1 = (u32)((u64)dev->in_ctx_dma >> 32);
	return xhci_command(hcd, p0, p1, 0,
			    XHCI_TRB_TYPE(XHCI_CMD_CONFIG_EP) |
			    ((u32)dev->slot_id << 24), NULL);
}

static int xhci_port_reset(struct xhci_hcd *hcd, int port, int *speed)
{
	unsigned long reg = hcd->op_base + XHCI_PORTSC + (port - 1) * 0x10;
	u32 portsc;
	u32 neutral;
	int i;

	portsc = xhci_readl(hcd, reg);
	if (!(portsc & XHCI_PORT_CCS))
		return -ENODEV;

	if (hcd->ppc && !(portsc & XHCI_PORT_PP)) {
		neutral = portsc & XHCI_PORT_RWS;
		xhci_writel(hcd, reg, neutral | XHCI_PORT_PP);
		xhci_delay_ms(20);
		portsc = xhci_readl(hcd, reg);
	}

	neutral = portsc & XHCI_PORT_RWS;
	xhci_writel(hcd, reg, neutral | XHCI_PORT_CHANGE);
	xhci_delay_ms(1);
	portsc = xhci_readl(hcd, reg);
	neutral = portsc & XHCI_PORT_RWS;
	xhci_writel(hcd, reg, neutral | XHCI_PORT_PR);

	for (i = 0; i < 500; i++) {
		portsc = xhci_readl(hcd, reg);
		if (!(portsc & XHCI_PORT_PR))
			break;
		xhci_delay_ms(1);
	}
	if (portsc & XHCI_PORT_PR)
		return -ETIMEDOUT;

	for (i = 0; i < 500; i++) {
		portsc = xhci_readl(hcd, reg);
		if (portsc & XHCI_PORT_PED)
			break;
		xhci_delay_ms(1);
	}
	if (!(portsc & XHCI_PORT_PED))
		return -ETIMEDOUT;
	neutral = portsc & XHCI_PORT_RWS;
	xhci_writel(hcd, reg, neutral | XHCI_PORT_CHANGE);
	portsc = xhci_readl(hcd, reg);
	if (!(portsc & XHCI_PORT_CCS))
		return -ENODEV;
	*speed = (int)((portsc >> 10) & 0xf);
	if (*speed >= 4) {
		for (i = 0; i < 100; i++) {
			portsc = xhci_readl(hcd, reg);
			if (XHCI_PORT_PLS(portsc) == 0)
				break;
			xhci_delay_ms(1);
		}
		if (XHCI_PORT_PLS(portsc) != 0)
			return -EIO;
	}
	return 0;
}

static int xhci_get_device_descriptor(struct xhci_dev *dev, u8 *desc, int len)
{
	return xhci_control(dev, 0x80, 6, 0x0100, 0, desc, len);
}

static int xhci_get_config_descriptor(struct xhci_dev *dev, u8 *desc, int len)
{
	return xhci_control(dev, 0x80, 6, 0x0200, 0, desc, len);
}

static int xhci_set_configuration(struct xhci_dev *dev, int cfg)
{
	return xhci_control(dev, 0x00, 9, (u16)cfg, 0, NULL, 0);
}

static int xhci_parse_config(struct xhci_dev *dev, u8 *buf, int len)
{
	int pos = 0;
	int iface = -1;
	int in_ep = 0;
	int out_ep = 0;
	int in_mps = 0;
	int out_mps = 0;
	int found_iface = 0;

	while (pos + 2 <= len) {
		int dlen = buf[pos];
		int dtype = buf[pos + 1];
		u8 *p = buf + pos;

		if (dlen < 2 || pos + dlen > len)
			break;
		if (dtype == 4 && dlen >= 9) {
			int cls = p[5];
			int sub = p[6];
			int proto = p[7];
			if (cls == 8 && sub == 6 && proto == 0x50) {
				iface = p[2];
				found_iface = 1;
				in_ep = out_ep = 0;
			} else {
				iface = -1;
			}
		} else if (dtype == 5 && dlen >= 7 && iface >= 0) {
			int addr = p[2];
			int attr = p[3] & 3;
			int mps = p[4] | (p[5] << 8);
			if (attr == 2) {
				if (addr & 0x80) {
					in_ep = addr;
					in_mps = mps & 0x7ff;
				} else {
					out_ep = addr;
					out_mps = mps & 0x7ff;
				}
			}
		}
		pos += dlen;
	}

	if (!found_iface || !in_ep || !out_ep)
		return -ENODEV;
	dev->iface = iface;
	dev->ep_in = in_ep;
	dev->ep_out = out_ep;
	dev->mps_in = in_mps;
	dev->mps_out = out_mps;
	dev->dci_in = (in_ep & 0x0f) * 2 + 1;
	dev->dci_out = (out_ep & 0x0f) * 2;
	return 0;
}

static struct xhci_dev *xhci_alloc_device(struct xhci_hcd *hcd, int slot,
					  int port, int speed)
{
	struct xhci_dev *dev;

	dev = kmalloc(sizeof(struct xhci_dev), GFP_KERNEL);
	if (!dev)
		return NULL;
	memset(dev, 0, sizeof(*dev));
	dev->hcd = hcd;
	dev->slot_id = slot;
	dev->port = port;
	dev->speed = speed;
	dev->drive = -1;
	dev->tag = 1;
	init_MUTEX(&dev->lock);

	dev->out_ctx = xhci_alloc(hcd, 32 * hcd->ctx_size, &dev->out_ctx_dma);
	dev->in_ctx = xhci_alloc(hcd, 33 * hcd->ctx_size, &dev->in_ctx_dma);
	if (!dev->out_ctx || !dev->in_ctx)
		return NULL;

	dev->ep0.trbs = xhci_alloc(hcd, XHCI_RING_SIZE * sizeof(struct xhci_trb),
				   &dev->ep0.dma);
	if (!dev->ep0.trbs)
		return NULL;
	xhci_ring_init(&dev->ep0, dev->ep0.trbs, dev->ep0.dma);

	dev->bounce_len = 65536;
	dev->bounce = xhci_alloc(hcd, dev->bounce_len, &dev->bounce_dma);
	if (!dev->bounce)
		return NULL;

	hcd->dcbaa[slot] = (u64)dev->out_ctx_dma;
	return dev;
}

static int xhci_probe_device(struct xhci_hcd *hcd, int port, int speed)
{
	struct xhci_dev *dev;
	u8 desc[64];
	u8 cfg[256];
	int slot;
	int cfg_len;
	int have_desc18 = 0;
	int ret;

	slot = xhci_enable_slot(hcd);
	if (slot < 0)
		return slot;
	dev = xhci_alloc_device(hcd, slot, port, speed);
	if (!dev)
		return -ENOMEM;

	ret = xhci_address_device(dev);
	if (ret) {
		printk(KERN_INFO "xhci p%d addr r%d\n", port, ret);
		return ret;
	}
	xhci_delay_ms(10);

	memset(desc, 0, sizeof(desc));
	ret = xhci_get_device_descriptor(dev, desc, 8);
	if (ret == -EIO) {
		memset(desc, 0, sizeof(desc));
		ret = xhci_get_device_descriptor(dev, desc, 18);
		if (!ret) {
			have_desc18 = 1;
		} else {
			memset(desc, 0, sizeof(desc));
			ret = xhci_get_device_descriptor(dev, desc, 64);
			if (ret)
				return ret;
			have_desc18 = 1;
		}
	} else if (ret) {
		return ret;
	}
	if (speed == 1 || speed == 2) {
		int mps0 = desc[7];

		if (mps0 != 8 && mps0 != 16 && mps0 != 32 && mps0 != 64) {
			printk(KERN_INFO "xhci p%d mps%d invalid\n", port, mps0);
			return -EIO;
		}
		if (speed == 2 && mps0 != 8) {
			printk(KERN_INFO "xhci p%d ls mps%d\n", port, mps0);
			return -EIO;
		}
		if (speed == 1 && mps0 != xhci_ep0_mps(speed)) {
			ret = xhci_evaluate_ep0(dev, mps0);
			if (ret)
				return ret;
		}
	}
	if (!have_desc18) {
		ret = xhci_get_device_descriptor(dev, desc, 18);
		if (ret)
			return ret;
	}

	memset(cfg, 0, sizeof(cfg));
	ret = xhci_get_config_descriptor(dev, cfg, 9);
	if (ret)
		return ret;
	cfg_len = cfg[2] | (cfg[3] << 8);
	if (cfg_len < 9 || cfg_len > sizeof(cfg))
		return -EIO;
	memset(cfg, 0, sizeof(cfg));
	ret = xhci_get_config_descriptor(dev, cfg, cfg_len);
	if (ret)
		return ret;

	ret = xhci_parse_config(dev, cfg, cfg_len);
	if (ret) {
		printk(KERN_INFO "xhci p%d notbot\n", port);
		return ret;
	}

	dev->in_ring.trbs = xhci_alloc(hcd, XHCI_RING_SIZE * sizeof(struct xhci_trb),
				       &dev->in_ring.dma);
	dev->out_ring.trbs = xhci_alloc(hcd, XHCI_RING_SIZE * sizeof(struct xhci_trb),
					&dev->out_ring.dma);
	if (!dev->in_ring.trbs || !dev->out_ring.trbs)
		return -ENOMEM;
	xhci_ring_init(&dev->in_ring, dev->in_ring.trbs, dev->in_ring.dma);
	xhci_ring_init(&dev->out_ring, dev->out_ring.trbs, dev->out_ring.dma);

	ret = xhci_set_configuration(dev, 1);
	if (ret) {
		printk(KERN_INFO "xhci p%d setcfg r%d\n", port, ret);
		return ret;
	}
	ret = xhci_configure_endpoint(dev);
	if (ret) {
		printk(KERN_INFO "xhci p%d cfgep r%d\n", port, ret);
		return ret;
	}

	dev->configured = 1;
	return usb_storage_probe(dev);
}

static void xhci_power_ports(struct xhci_hcd *hcd)
{
	int port;
	int changed = 0;
	unsigned long reg;
	u32 portsc;

	if (!hcd->ppc)
		return;

	for (port = 1; port <= hcd->max_ports && port <= XHCI_MAX_PORTS; port++) {
		reg = hcd->op_base + XHCI_PORTSC + (port - 1) * 0x10;
		portsc = xhci_readl(hcd, reg);
		if (!(portsc & XHCI_PORT_PP)) {
			xhci_writel(hcd, reg, (portsc & XHCI_PORT_RWS) | XHCI_PORT_PP);
			changed = 1;
		}
	}
	if (changed)
		xhci_delay_ms(20);
}

static int xhci_any_port_connected(struct xhci_hcd *hcd)
{
	int port;
	u32 portsc;

	for (port = 1; port <= hcd->max_ports && port <= XHCI_MAX_PORTS; port++) {
		portsc = xhci_readl(hcd, hcd->op_base + XHCI_PORTSC +
				   (port - 1) * 0x10);
		if (portsc & XHCI_PORT_CCS)
			return 1;
	}
	return 0;
}

static void xhci_scan_ports(struct xhci_hcd *hcd)
{
	int port;
	int wait;
	int speed;
	int ret;
	u32 portsc;

	xhci_power_ports(hcd);
	for (wait = 0; wait < 100; wait++) {
		if (xhci_any_port_connected(hcd))
			break;
		xhci_delay_ms(10);
	}

	for (port = 1; port <= hcd->max_ports && port <= XHCI_MAX_PORTS; port++) {
		portsc = xhci_readl(hcd, hcd->op_base + XHCI_PORTSC +
				   (port - 1) * 0x10);
		if (!(portsc & XHCI_PORT_CCS))
			continue;
		speed = 0;
		ret = xhci_port_reset(hcd, port, &speed);
		if (ret) {
			printk(KERN_INFO "xhci p%d rst r%d\n", port, ret);
			continue;
		}
		xhci_delay_ms(100);
		xhci_probe_device(hcd, port, speed);
	}
}

static int xhci_legacy_handoff(struct xhci_hcd *hcd)
{
	u32 hcc = xhci_readl(hcd, XHCI_HCCPARAMS);
	u32 xecp = (hcc >> 16) << 2;
	int guard = 0;

	while (xecp && guard++ < 32) {
		u32 cap = xhci_readl(hcd, xecp);
		if ((cap & 0xff) == 1) {
			u32 val = cap;
			int i;
			val |= (1U << 24);
			xhci_writel(hcd, xecp, val);
			for (i = 0; i < 1000; i++) {
				if (!(xhci_readl(hcd, xecp) & (1U << 16)))
					break;
				xhci_delay_ms(1);
			}
			break;
		}
		xecp = ((cap >> 8) & 0xff) << 2;
	}
	return 0;
}

static int xhci_hcd_init(struct xhci_hcd *hcd)
{
	u32 cap, hcs1, hcs2, hcc, db, rt, val;
	u32 scratch_lo, scratch_hi;
	int i;
	int loops;

	cap = xhci_readl(hcd, XHCI_CAPLENGTH);
	hcd->caplen = (int)(cap & 0xff);
	if ((cap >> 16) < 0x100 || (cap >> 16) >= 0x200 ||
	    hcd->caplen < 0x20 || hcd->caplen >= hcd->mmio_len) {
		printk(KERN_INFO "xhci: bad capability %08x caplen %d\n",
		       cap, hcd->caplen);
		return -EIO;
	}
	hcs1 = xhci_readl(hcd, XHCI_HCSPARAMS1);
	hcs2 = xhci_readl(hcd, XHCI_HCSPARAMS2);
	hcc = xhci_readl(hcd, XHCI_HCCPARAMS);
	db = xhci_readl(hcd, XHCI_DBOFF);
	rt = xhci_readl(hcd, XHCI_RTSOFF);
	if (!db || db >= hcd->mmio_len || (db & 3) ||
	    !rt || rt >= hcd->mmio_len || (rt & 3)) {
		printk(KERN_INFO "xhci: bad register offsets db %08x rt %08x\n",
		       db, rt);
		return -EIO;
	}

	hcd->max_ports = (int)((hcs1 >> 24) & 0xff);
	hcd->max_slots = (int)(hcs1 & 0xff);
	hcd->csz = (int)((hcc >> 2) & 1);
	hcd->ctx_size = hcd->csz ? 64 : 32;
	hcd->ppc = (int)((hcc >> 3) & 1);
	hcd->op_base = (unsigned long)hcd->caplen;
	hcd->db_base = (unsigned long)db;
	hcd->rt_base = (unsigned long)rt;

	if (!hcd->max_ports || !hcd->max_slots)
		return -EIO;
	if (hcd->max_slots > 255)
		hcd->max_slots = 255;

	scratch_lo = (hcs2 >> 21) & 0x1f;
	scratch_hi = (hcs2 >> 27) & 0x1f;
	hcd->nscratch = (int)((scratch_hi << 5) | scratch_lo);
	if (hcd->nscratch > XHCI_MAX_SCRATCH)
		return -EINVAL;

	hcd->dcbaa = xhci_alloc(hcd, (hcd->max_slots + 1) * 8,
				&hcd->dcbaa_dma);
	if (!hcd->dcbaa)
		return -ENOMEM;

	if (hcd->nscratch) {
		hcd->scratch_array = xhci_alloc(hcd, hcd->nscratch * 8,
						&hcd->scratch_array_dma);
		if (!hcd->scratch_array)
			return -ENOMEM;
		hcd->scratch_va = kmalloc(hcd->nscratch * sizeof(void *),
					  GFP_KERNEL);
		hcd->scratch_dma = kmalloc(hcd->nscratch * sizeof(unsigned long),
					   GFP_KERNEL);
		if (!hcd->scratch_va || !hcd->scratch_dma)
			return -ENOMEM;
		memset(hcd->scratch_va, 0,
		       hcd->nscratch * sizeof(void *));
		memset(hcd->scratch_dma, 0,
		       hcd->nscratch * sizeof(unsigned long));
		for (i = 0; i < hcd->nscratch; i++) {
			hcd->scratch_va[i] = xhci_alloc(hcd, 4096,
							&hcd->scratch_dma[i]);
			if (!hcd->scratch_va[i])
				return -ENOMEM;
			hcd->scratch_array[i] = (u64)hcd->scratch_dma[i];
		}
		hcd->dcbaa[0] = (u64)hcd->scratch_array_dma;
	}

	hcd->cmd.trbs = xhci_alloc(hcd, XHCI_RING_SIZE * sizeof(struct xhci_trb),
				   &hcd->cmd.dma);
	if (!hcd->cmd.trbs)
		return -ENOMEM;
	xhci_ring_init(&hcd->cmd, hcd->cmd.trbs, hcd->cmd.dma);

	hcd->ev.trbs = xhci_alloc(hcd, XHCI_RING_SIZE * sizeof(struct xhci_trb),
				  &hcd->ev.dma);
	if (!hcd->ev.trbs)
		return -ENOMEM;
	xhci_ring_init(&hcd->ev, hcd->ev.trbs, hcd->ev.dma);
	hcd->ev.idx = 0;
	hcd->ev.cycle = 1;

	hcd->erst = xhci_alloc(hcd, 16, &hcd->erst_dma);
	if (!hcd->erst)
		return -ENOMEM;
	hcd->erst[0] = (u32)hcd->ev.dma;
	hcd->erst[1] = (u32)((u64)hcd->ev.dma >> 32);
	hcd->erst[2] = XHCI_RING_SIZE;
	hcd->erst[3] = 0;

	xhci_legacy_handoff(hcd);

	xhci_writel(hcd, hcd->op_base + XHCI_USBCMD, 0);
	for (loops = 0; loops < 100; loops++) {
		if (xhci_readl(hcd, hcd->op_base + XHCI_USBSTS) & XHCI_USBSTS_HCH)
			break;
		xhci_delay_ms(1);
	}
	xhci_writel(hcd, hcd->op_base + XHCI_USBCMD, XHCI_USBCMD_HCRST);
	for (loops = 0; loops < 100; loops++) {
		if (!(xhci_readl(hcd, hcd->op_base + XHCI_USBCMD) & XHCI_USBCMD_HCRST))
			break;
		xhci_delay_ms(1);
	}
	for (loops = 0; loops < 100; loops++) {
		val = xhci_readl(hcd, hcd->op_base + XHCI_USBSTS);
		if (!(val & XHCI_USBSTS_CNR))
			break;
		xhci_delay_ms(1);
	}
	if (xhci_readl(hcd, hcd->op_base + XHCI_USBSTS) & XHCI_USBSTS_CNR)
		return -ETIMEDOUT;

	xhci_writel(hcd, hcd->op_base + XHCI_CONFIG, (u32)hcd->max_slots);
	xhci_write64(hcd, hcd->op_base + XHCI_DCBAAP, (u64)hcd->dcbaa_dma);
	xhci_write64(hcd, hcd->op_base + XHCI_CRCR, (u64)hcd->cmd.dma | 1);

	xhci_writel(hcd, hcd->rt_base + XHCI_ERSTSZ, 1);
	xhci_write64(hcd, hcd->rt_base + XHCI_ERDP, (u64)hcd->ev.dma);
	xhci_write64(hcd, hcd->rt_base + XHCI_ERSTBA, (u64)hcd->erst_dma);
	xhci_writel(hcd, hcd->rt_base + XHCI_IMAN, 2);

	wmb();
	xhci_writel(hcd, hcd->op_base + XHCI_USBCMD, XHCI_USBCMD_RS);
	for (loops = 0; loops < 100; loops++) {
		val = xhci_readl(hcd, hcd->op_base + XHCI_USBSTS);
		if (!(val & XHCI_USBSTS_HCH))
			break;
		xhci_delay_ms(1);
	}
	if (xhci_readl(hcd, hcd->op_base + XHCI_USBSTS) & XHCI_USBSTS_HCH)
		return -ETIMEDOUT;
	xhci_delay_ms(100);
	return 0;
}

/* find a spot under 4G if the firmware put the BAR above it */
static unsigned long xhci_find_low_window(unsigned long size)
{
	struct pci_dev *dev;
	unsigned long top = 0;
	unsigned long a;
	int i;

	pci_for_each_dev(dev) {
		for (i = 0; i < DEVICE_COUNT_RESOURCE; i++) {
			struct resource *res = &dev->resource[i];

			if (!(res->flags & IORESOURCE_MEM) ||
			    res->start < 0x1000000UL || res->end < res->start ||
			    res->end >= 0xfec00000UL)
				continue;
			if (res->end > top)
				top = res->end;
		}
	}
	if (!top)
		return 0;
	for (a = (top + 0xfffffUL) & ~0xfffffUL; a + size <= 0xfec00000UL; a += size) {
		if (request_mem_region(a, size, "xhci"))
			return a;
	}
	return 0;
}

static int xhci_setup_bar(struct xhci_hcd *hcd, unsigned long *bar_phys,
			  unsigned long *bar_len)
{
	struct pci_dev *pdev = hcd->pci;
	u32 bar0, bar1, lo, hi;
	u16 cmd;
	u64 addr;
	unsigned long size = 0x10000UL;
	unsigned long low;
	int is64;
	int ret;

	pci_read_config_dword(pdev, 0x10, &bar0);
	pci_read_config_dword(pdev, 0x14, &bar1);
	is64 = ((bar0 & 0x6) == 0x4);
	addr = (u64)(bar0 & ~0xfU);
	if (is64)
		addr |= ((u64)bar1 << 32);

	if (addr && addr + size <= 0xffffffffULL) {
		low = (unsigned long)addr;
		if (request_mem_region(low, size, "xhci")) {
			*bar_phys = low;
			*bar_len = size;
			return 0;
		}
	}

	low = xhci_find_low_window(size);
	if (!low)
		return -ENOMEM;

	pci_read_config_word(pdev, PCI_COMMAND, &cmd);
	cmd &= ~PCI_COMMAND_MEMORY;
	pci_write_config_word(pdev, PCI_COMMAND, cmd);

	lo = (u32)low | (bar0 & 0xf);
	hi = (u32)((u64)low >> 32);
	pci_write_config_dword(pdev, 0x10, lo);
	if (is64)
		pci_write_config_dword(pdev, 0x14, hi);
	pci_read_config_dword(pdev, 0x10, &bar0);
	pci_read_config_dword(pdev, 0x14, &bar1);
	addr = (u64)(bar0 & ~0xfU);
	if (is64)
		addr |= ((u64)bar1 << 32);
	if ((unsigned long)addr != low) {
		release_mem_region(low, size);
		return -EIO;
	}

	pci_read_config_word(pdev, PCI_COMMAND, &cmd);
	cmd |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
	pci_write_config_word(pdev, PCI_COMMAND, cmd);

	*bar_phys = low;
	*bar_len = size;
	ret = 0;
	return ret;
}

static int xhci_probe(struct pci_dev *pdev)
{
	struct xhci_hcd *hcd;
	unsigned long bar_phys = 0;
	unsigned long bar_len = 0;
	u16 cmd;
	int ret;

	hcd = kmalloc(sizeof(struct xhci_hcd), GFP_KERNEL);
	if (!hcd)
		return -ENOMEM;
	memset(hcd, 0, sizeof(*hcd));
	hcd->pci = pdev;

	ret = pci_enable_device(pdev);
	if (ret) {
		printk(KERN_INFO "xhci: could not enable device (%d)\n", ret);
		return ret;
	}

	pdev->dma_mask = 0xffffffff;
	pci_read_config_word(pdev, PCI_COMMAND, &cmd);
	cmd |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
	pci_write_config_word(pdev, PCI_COMMAND, cmd);

	ret = xhci_setup_bar(hcd, &bar_phys, &bar_len);
	if (ret) {
		printk(KERN_INFO "xhci: could not set up BAR (%d)\n", ret);
		return ret;
	}
	hcd->mmio_phys = bar_phys;
	hcd->mmio_len = bar_len;
	hcd->mmio = ioremap_nocache(bar_phys, bar_len);
	if (!hcd->mmio) {
		release_mem_region(bar_phys, bar_len);
		return -ENOMEM;
	}
	xhci_delay_ms(10);

	ret = xhci_hcd_init(hcd);
	if (ret) {
		printk(KERN_INFO "xhci: controller init failed (%d)\n", ret);
		iounmap(hcd->mmio);
		release_mem_region(bar_phys, bar_len);
		return ret;
	}
	printk(KERN_INFO "xhci ctl %02x:%02x.%d p%d sl%d cz%d sc%d\n",
	       pdev->bus->number, PCI_SLOT(pdev->devfn),
	       PCI_FUNC(pdev->devfn), hcd->max_ports, hcd->max_slots,
	       hcd->csz, hcd->nscratch);

	xhci_scan_ports(hcd);
	return 0;
}

void xhci_usb_init(void)
{
	struct pci_dev *pdev = NULL;
	int found = 0;

	usb_storage_init();
	for (;;) {
		pdev = pci_find_class(0x0c0330, pdev);
		if (!pdev)
			break;
		found++;
		xhci_probe(pdev);
	}
	if (!found)
		printk(KERN_INFO "xhci: no controllers found\n");
}

int xhci_control(struct xhci_dev *dev, u8 bmRequestType, u8 bRequest,
		 u16 wValue, u16 wIndex, void *buf, int len)
{
	struct xhci_hcd *hcd = dev->hcd;
	struct xhci_trb trb;
	u32 setup0, setup1;
	int in;
	int status_in;
	int start_idx;
	int start_cycle;
	u32 start_dma;

	start_idx = dev->ep0.idx;
	start_cycle = dev->ep0.cycle;
	if (start_idx == XHCI_RING_SIZE - 1) {
		start_idx = 0;
		start_cycle ^= 1;
	}
	start_dma = (u32)(dev->ep0.dma +
			  (unsigned long)start_idx * sizeof(struct xhci_trb));
	in = (bmRequestType & 0x80) ? 1 : 0;
	setup0 = (u32)bmRequestType | ((u32)bRequest << 8) | ((u32)wValue << 16);
	setup1 = (u32)wIndex | ((u32)len << 16);

	trb.p0 = setup0;
	trb.p1 = setup1;
	trb.p2 = 8;
	trb.p3 = XHCI_TRB_TYPE(XHCI_TRB_SETUP) | XHCI_TRB_IDT;
	if (len)
		trb.p3 |= (u32)(in ? 3 : 2) << 16;
	xhci_ring_push(&dev->ep0, &trb);

	if (len) {
		trb.p0 = (u32)virt_to_bus(buf);
		trb.p1 = (u32)((u64)virt_to_bus(buf) >> 32);
		trb.p2 = (u32)len;
		trb.p3 = XHCI_TRB_TYPE(XHCI_TRB_DATA) |
			 (in ? (XHCI_TRB_DIR_IN | XHCI_TRB_ISP) : 0);
		xhci_ring_push(&dev->ep0, &trb);
	}

	status_in = (len == 0) || !in;
	trb.p0 = 0;
	trb.p1 = 0;
	trb.p2 = 0;
	trb.p3 = XHCI_TRB_TYPE(XHCI_TRB_STATUS) | XHCI_TRB_IOC |
		 (status_in ? XHCI_TRB_DIR_IN : 0);
	xhci_ring_push(&dev->ep0, &trb);

	{
		int code = 0;
		int ret;
		u32 db = hcd->db_base + 4 * dev->slot_id;

		xhci_ring_doorbell(hcd, db, 1);
		ret = xhci_wait_event(hcd, XHCI_TRB_TRANSFER, 1, NULL, &code);
		if (ret == -ETIMEDOUT) {
			code = 0;
			xhci_ring_doorbell(hcd, db, 1);
			ret = xhci_wait_event(hcd, XHCI_TRB_TRANSFER, 1, NULL,
					      &code);
		}
		if (ret == -ETIMEDOUT) {
			ret = xhci_recover_ep0(dev,
					       (unsigned long)start_dma |
					       (unsigned long)(start_cycle & 1),
					       0);
			if (!ret) {
				code = 0;
				xhci_ring_doorbell(hcd, db, 1);
				ret = xhci_wait_event(hcd, XHCI_TRB_TRANSFER, 1,
						      NULL, &code);
			}
		}
		if (ret == -EIO && code == 6) {
			xhci_recover_ep0_stall(dev);
			ret = -EIO;
		} else if (!ret && code != 1 && !(in && code == 13)) {
			ret = -EIO;
		}
		return ret;
	}
}

int xhci_bulk(struct xhci_dev *dev, int in, void *buf, int len)
{
	struct xhci_hcd *hcd = dev->hcd;
	struct xhci_ring *ring;
	struct xhci_trb trb;
	int dci;

	ring = in ? &dev->in_ring : &dev->out_ring;
	dci = in ? dev->dci_in : dev->dci_out;
	trb.p0 = (u32)virt_to_bus(buf);
	trb.p1 = (u32)((u64)virt_to_bus(buf) >> 32);
	trb.p2 = (u32)len;
	trb.p3 = XHCI_TRB_TYPE(XHCI_TRB_NORMAL) | XHCI_TRB_IOC |
		 (in ? (XHCI_TRB_DIR_IN | XHCI_TRB_ISP) : 0);
	xhci_ring_push(ring, &trb);
	xhci_ring_doorbell(hcd, hcd->db_base + 4 * dev->slot_id, (u32)dci);
	return xhci_wait_event(hcd, XHCI_TRB_TRANSFER, dci, NULL, NULL);
}

int xhci_reset_endpoint(struct xhci_dev *dev, int dci)
{
	return xhci_cmd_reset_endpoint(dev, dci);
}
