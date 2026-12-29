/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_XHCI_H
#define _LINUX_XHCI_H

#include <linux/types.h>
#include <linux/pci.h>
#include <linux/sched.h>

#define XHCI_RING_SIZE 64
#define XHCI_MAX_PORTS 32
#define XHCI_MAX_SCRATCH 1023

struct xhci_trb {
	u32 p0;
	u32 p1;
	u32 p2;
	u32 p3;
};

struct xhci_ring {
	struct xhci_trb *trbs;
	unsigned long dma;
	int idx;
	int cycle;
};

struct xhci_hcd {
	struct pci_dev *pci;
	void *mmio;
	unsigned long mmio_phys;
	unsigned long mmio_len;
	int caplen;
	unsigned long op_base;
	unsigned long rt_base;
	unsigned long db_base;
	int max_ports;
	int max_slots;
	int ctx_size;
	int csz;
	int ppc;
	struct xhci_ring cmd;
	struct xhci_ring ev;
	u64 *dcbaa;
	unsigned long dcbaa_dma;
	u32 *erst;
	unsigned long erst_dma;
	u64 *scratch_array;
	unsigned long scratch_array_dma;
	int nscratch;
	void **scratch_va;
	unsigned long *scratch_dma;
};

struct xhci_dev {
	struct xhci_hcd *hcd;
	int slot_id;
	int port;
	int speed;
	u64 *out_ctx;
	unsigned long out_ctx_dma;
	u32 *in_ctx;
	unsigned long in_ctx_dma;
	struct xhci_ring ep0;
	struct xhci_ring in_ring;
	struct xhci_ring out_ring;
	int dci_in;
	int dci_out;
	int ep_in;
	int ep_out;
	int mps_in;
	int mps_out;
	int iface;
	int configured;
	u32 tag;
	u8 *bounce;
	unsigned long bounce_dma;
	int bounce_len;
	struct semaphore lock;
	unsigned long capacity;
	int drive;
};

int xhci_control(struct xhci_dev *dev, u8 bmRequestType, u8 bRequest,
		 u16 wValue, u16 wIndex, void *buf, int len);
int xhci_bulk(struct xhci_dev *dev, int in, void *buf, int len);
int xhci_reset_endpoint(struct xhci_dev *dev, int dci);

void usb_storage_init(void);
int usb_storage_probe(struct xhci_dev *dev);

void xhci_usb_init(void);

#endif
