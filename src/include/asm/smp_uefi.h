/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_SMP_UEFI_H
#define _ASM_SMP_UEFI_H

/* time.c, xapic or x2apic */
extern int local_apic_x2;
extern int local_apic_init(void);
extern unsigned int local_apic_read(unsigned int reg);
extern void local_apic_write(unsigned int reg, unsigned int value);

/* smp_uefi.c */
extern void send_IPI_mask(int mask, int vector);
extern void send_IPI_allbutself(int vector);
extern void ack_APIC_irq(void);
extern void disable_local_APIC(void);

#endif
