/* SPDX-License-Identifier: GPL-2.0-only */
/* SMP without MP tables, budboot gives us the APIC IDs. PIC stays on cpu 0 */
#include <linux/config.h>
#include <linux/init.h>
#include <linux/mm.h>
#include <linux/bootmem.h>
#include <linux/kernel_stat.h>
#include <linux/smp_lock.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <asm/pgalloc.h>
#include <asm/desc.h>
#include <asm/hw_irq.h>
#include <asm/smp_uefi.h>

/* count, 32 apic ids, BOOT_ABI. see linux_boot.h in budboot */
#define BOOT_CPUS ((unsigned int *)((char *)empty_zero_page + 0x600))
#define BOOT_ABI 0x53504c01

#define REG_ID		0x020
#define REG_TPR		0x080
#define REG_EOI		0x0b0
#define REG_SPIV	0x0f0
#define REG_ESR		0x280
#define REG_ICR		0x300
#define REG_ICR2	0x310
#define REG_LVTT	0x320
#define REG_TMICT	0x380
#define REG_TMCCT	0x390
#define REG_TDCR	0x3e0

int smp_num_cpus = 1;
int smp_num_siblings = 1;
int cpu_sibling_map[NR_CPUS] __cacheline_aligned;
int phys_proc_id[NR_CPUS];
int smp_threads_ready;
unsigned int max_cpus = NR_CPUS;		/* nosmp, maxcpus= */
unsigned long cpu_online_map = 1;
struct cpuinfo_x86 cpu_data[NR_CPUS] __cacheline_aligned;
cycles_t cacheflush_time;

static unsigned int apic_ids[NR_CPUS];		/* by cpu number */
static unsigned int found_ids[NR_CPUS];		/* from budboot */
static int found_cpus;
static unsigned char *trampoline;
static volatile unsigned long cpu_callin_map;
static volatile int smp_commenced;

extern unsigned long cpu_initialized;
extern void cpu_idle(void);
extern struct {
	void *esp;
	unsigned short ss;
} stack_start;

BUILD_SMP_TIMER_INTERRUPT(apic_timer_interrupt, LOCAL_TIMER_VECTOR)
BUILD_SMP_INTERRUPT(spurious_interrupt, SPURIOUS_APIC_VECTOR)

/* APs start here in real mode, jumps to startup_32 with %bx = 1 */
static unsigned char trampoline_code[] __initdata = {
	0xfa,					/* cli */
	0x8c, 0xc8,				/* mov %cs, %ax */
	0x8e, 0xd8,				/* mov %ax, %ds */
	0x66, 0xb9, 0x80, 0x00, 0x00, 0xc0,	/* mov $IA32_EFER, %ecx */
	0x66, 0x31, 0xc0,			/* xor %eax, %eax */
	0x66, 0x31, 0xd2,			/* xor %edx, %edx */
	0x0f, 0x30,				/* wrmsr */
	0x66, 0x0f, 0x01, 0x16, 0x40, 0x00,	/* lgdtl 0x40 */
	0x0f, 0x20, 0xc0,			/* mov %cr0, %eax */
	0x0c, 0x01,				/* or $1, %al */
	0x0f, 0x22, 0xc0,			/* mov %eax, %cr0 */
	0xbb, 0x01, 0x00,			/* mov $1, %bx */
	0x66, 0xea, 0x00, 0x00, 0x10, 0x00,	/* ljmpl $__KERNEL_CS, $0x100000 */
	__KERNEL_CS, 0x00
};

void __init smp_alloc_memory(void)
{
	int i;

	trampoline = alloc_bootmem_low_pages(PAGE_SIZE);
	if (BOOT_CPUS[33] != BOOT_ABI) {
		printk(KERN_ERR "Loader interface %08x, expected %08x: using one CPU\n",
		       BOOT_CPUS[33], BOOT_ABI);
		return;
	}
	/* boot params get wiped later, grab it now */
	found_cpus = BOOT_CPUS[0];
	if (found_cpus > NR_CPUS)
		found_cpus = NR_CPUS;
	for (i = 0; i < found_cpus; i++)
		found_ids[i] = BOOT_CPUS[i + 1];
}

static void __init setup_trampoline(void)
{
	unsigned long base = __pa(trampoline);
	unsigned int *gdt = (unsigned int *)(trampoline + 0x48);

	memcpy(trampoline, trampoline_code, sizeof(trampoline_code));
	*(unsigned short *)(trampoline + 0x40) = 4 * 8 - 1;
	*(unsigned long *)(trampoline + 0x42) = base + 0x48;
	memset(gdt, 0, 16);
	gdt[4] = 0x0000ffff;			/* 0x10: flat code */
	gdt[5] = 0x00cf9a00;
	gdt[6] = 0x0000ffff;			/* 0x18: flat data */
	gdt[7] = 0x00cf9200;
}

static void send_ipi(unsigned int apic_id, unsigned int command)
{
	unsigned long flags;

	if (local_apic_x2) {
		/* x2apic wrmsr doesn't order memory, mmio does */
		mb();
		wrmsr(0x800 + REG_ICR / 16, command, apic_id);
		return;
	}
	__save_flags(flags);
	__cli();
	while (local_apic_read(REG_ICR) & 0x1000)
		rep_nop();
	local_apic_write(REG_ICR2, apic_id << 24);
	local_apic_write(REG_ICR, command);
	__restore_flags(flags);
}

void send_IPI_mask(int mask, int vector)
{
	int cpu;

	for (cpu = 0; cpu < smp_num_cpus; cpu++)
		if (mask & (1 << cpu))
			send_ipi(apic_ids[cpu], 0x4000 | vector);
}

void send_IPI_allbutself(int vector)
{
	send_IPI_mask(cpu_online_map & ~(1 << smp_processor_id()), vector);
}

void ack_APIC_irq(void)
{
	local_apic_write(REG_EOI, 0);
}

void disable_local_APIC(void)
{
	/* cpu 0 still needs its timer for delays */
	if (smp_processor_id())
		local_apic_write(REG_SPIV, SPURIOUS_APIC_VECTOR);
}

static void __init enable_local_APIC(void)
{
	local_apic_write(REG_TPR, 0);
	local_apic_write(REG_SPIV, 0x100 | SPURIOUS_APIC_VECTOR);
	local_apic_write(REG_ESR, 0);
}

asmlinkage void smp_spurious_interrupt(void)
{
	/* no EOI for these */
}

asmlinkage void smp_apic_timer_interrupt(struct pt_regs *regs)
{
	int cpu = smp_processor_id();

	ack_APIC_irq();
	irq_enter(cpu, 0);
	update_process_times(user_mode(regs));
	irq_exit(cpu, 0);
	if (softirq_pending(cpu))
		do_softirq();
}

/* calibrate against cpu 0's jiffies, then tick at HZ */
static void __init start_apic_timer(void)
{
	unsigned long start;
	unsigned int count;

	local_apic_write(REG_LVTT, 0x10000 | LOCAL_TIMER_VECTOR);
	local_apic_write(REG_TDCR, 3);		/* divide by 16 */
	start = jiffies;
	while (jiffies == start)
		rep_nop();
	start = jiffies;
	local_apic_write(REG_TMICT, 0xffffffff);
	while (jiffies - start < 5)
		rep_nop();
	count = (0xffffffff - local_apic_read(REG_TMCCT)) / 5;
	local_apic_write(REG_LVTT, 0x20000 | LOCAL_TIMER_VECTOR);
	local_apic_write(REG_TMICT, count);
}

static void __init store_cpu_info(int cpu)
{
	struct cpuinfo_x86 *c = cpu_data + cpu;

	*c = boot_cpu_data;
	c->loops_per_jiffy = loops_per_jiffy;
	c->pgd_quick = NULL;
	c->pmd_quick = NULL;
	c->pte_quick = NULL;
	c->pgtable_cache_sz = 0;
}

int __init start_secondary(void *unused)
{
	int cpu = smp_processor_id();
	unsigned int low, high;

	cpu_init();
	if (local_apic_x2) {
		rdmsr(0x1b, low, high);
		if (!(low & 0x400))
			wrmsr(0x1b, low | 0xc00, high);
	}
	enable_local_APIC();
	set_bit(cpu, &cpu_callin_map);
	__sti();
	while (!smp_commenced)
		rep_nop();
	/* identity map is gone by now */
	local_flush_tlb();
	start_apic_timer();
	cpu_idle();
	return 0;
}

/* from head.S, still on the temp stack */
void __init initialize_secondary(void)
{
	asm volatile("movl %0,%%esp\n\tjmp *%1"
		: : "r" (current->thread.esp), "r" (current->thread.eip));
}

static int __init boot_cpu(int cpu, unsigned int apic_id)
{
	struct task_struct *idle;
	struct pt_regs regs;
	unsigned long start;
	int i;

	memset(&regs, 0, sizeof(regs));
	if (do_fork(CLONE_VM | CLONE_PID, 0, &regs, 0) < 0)
		panic("No idle process for CPU %d", cpu);
	idle = init_task.prev_task;
	idle->processor = cpu;
	idle->cpus_runnable = 1 << cpu;
	idle->thread.eip = (unsigned long)start_secondary;
	del_from_runqueue(idle);
	unhash_process(idle);
	init_tasks[cpu] = idle;
	stack_start.esp = (void *)(1024 + PAGE_SIZE + (char *)idle);
	apic_ids[cpu] = apic_id;
	store_cpu_info(cpu);

	send_ipi(apic_id, 0xc500);		/* INIT, assert */
	mdelay(10);
	for (i = 0; i < 2; i++) {
		if (test_bit(cpu, &cpu_callin_map))
			break;
		send_ipi(apic_id, 0x4600 | (__pa(trampoline) >> 12));
		start = jiffies;
		while (!test_bit(cpu, &cpu_callin_map) && jiffies - start < HZ / 10)
			rep_nop();
	}
	if (test_bit(cpu, &cpu_callin_map))
		return 1;

	/* INIT it again so it can't wake up late on this stack */
	send_ipi(apic_id, 0xc500);
	mdelay(10);
	clear_bit(cpu, &cpu_initialized);
	clear_bit(cpu, &cpu_callin_map);
	init_tasks[cpu] = &init_task;
	printk("CPU with APIC ID %u did not start\n", apic_id);
	return 0;
}

void __init smp_boot_cpus(void)
{
	unsigned int self;
	int i;

	store_cpu_info(0);
	global_irq_holder = 0;
	current->processor = 0;
	init_idle();
	/* roughly a 1MB cache refill */
	cacheflush_time = (cpu_khz >> 10) * (1024 << 10) / 5000;

	if (found_cpus > 1 && max_cpus > 1 && local_apic_init()) {
		set_intr_gate(LOCAL_TIMER_VECTOR, apic_timer_interrupt);
		set_intr_gate(SPURIOUS_APIC_VECTOR, spurious_interrupt);
		enable_local_APIC();
		setup_trampoline();
		self = local_apic_read(REG_ID);
		if (!local_apic_x2)
			self >>= 24;
		apic_ids[0] = self;
		for (i = 0; i < found_cpus && smp_num_cpus < max_cpus; i++) {
			if (found_ids[i] == self)
				continue;
			if (boot_cpu(smp_num_cpus, found_ids[i])) {
				set_bit(smp_num_cpus, &cpu_online_map);
				smp_num_cpus++;
			}
		}
	}
	printk("Using %d of %d CPUs (%s mode)\n", smp_num_cpus,
	       found_cpus ? found_cpus : 1, local_apic_x2 ? "x2APIC" : "xAPIC");
	zap_low_mappings();
}

int setup_profiling_timer(unsigned int multiplier)
{
	return -EINVAL;
}

void __init smp_commence(void)
{
	wmb();
	smp_commenced = 1;
}
