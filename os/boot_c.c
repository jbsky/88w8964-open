/* boot_c.c - the part of the start-up and of the IRQ path that needs no assembler (stock 0x1FC, 0x248, 0x290, 0x3E4-0x458, 0x4E4-0x524). */
#include "map.h"
#include "firmware.h"

uint32_t os_periph_set(void);
uint32_t os_periph_put(uint32_t a, uint32_t b);
void os_actlr_smp_on(void);
void os_actlr_fw_on(void);
void os_ptimer_ack(void);
void os_irq_dispatch(void);

typedef void (*b0_t)(void);
typedef void (*b1_t)(uint32_t);
typedef void (*b2_t)(uint32_t, uint32_t);
#define GIC_DIST_ON()      STOCK(0xFFFF6AFC, b0_t)()
#define GIC_CPU_ON()       STOCK(0xFFFF6BC8, b0_t)()
#define GIC_PRIO_MASK(p)   STOCK(0xFFFF6BF0, b1_t)(p)
#define GIC_ENABLE(id)     STOCK(0xFFFF6B2C, b1_t)(id)
#define GIC_PRIO(id, p)    STOCK(0xFFFF6B84, b2_t)(id, p)
#define GIC_ACK()          STOCK(0xFFFF6C10, g0_t)()
#define GIC_END(id)        STOCK(0xFFFF6C1C, b1_t)(id)
#define TIMER_TICK()       STOCK(ROM_TIMER_INTERRUPT, b0_t)()

#define IRQ_PTIMER 0x1D         /* the private timer: the tick of the ROM kernel */
#define IRQ_FIRST  0x1F         /* the others go to the dispatcher */

/* stock 0x248: the MMU of the calling core on, first-level table at *(CORE_PAGE_TABLE), every domain a client; branch prediction on */
void os_mmu_on(void)
{
	uint32_t v;

	__asm__ volatile("mcr p15, 0, %0, c2, c0, 2" :: "r"(0));                 /* TTBCR */
	__asm__ volatile("mcr p15, 0, %0, c2, c0, 0" :: "r"(R32(CORE_PAGE_TABLE) | 2));  /* TTBR0 */
	__asm__ volatile("mcr p15, 0, %0, c3, c0, 0" :: "r"(0x55555555));        /* DACR */
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 1" : "=r"(v));                 /* ACTLR */
	__asm__ volatile("mcr p15, 0, %0, c1, c0, 1" :: "r"(v | 4));
	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(v));                 /* SCTLR: Z, M */
	v |= 0x801;
	__asm__ volatile("mcr p15, 0, %0, c1, c0, 0\n\tisb" :: "r"(v) : "memory");
}

/* stock 0x290: the caches of the calling core on */
void os_cache_on(void)
{
	uint32_t v;

	__asm__ volatile("mrc p15, 0, %0, c1, c0, 0" : "=r"(v));
	v |= 0x1004;                                                             /* I, C */
	__asm__ volatile("mcr p15, 0, %0, c1, c0, 0" :: "r"(v) : "memory");
}

static void core_regs(uint32_t core)
{
	os_periph_put(core, 0xF);
	os_actlr_smp_on();
	os_actlr_fw_on();
}

/* the interrupt controller and the control registers of one core; the second one turns its MMU and its caches on here, the first one in
 * os_app_define, once the table is built */
void os_boot_core(uint32_t core)
{
	if (core == 0) {
		os_periph_set();
		core_regs(core);
		GIC_DIST_ON();
	} else {
		os_mmu_on();
		os_cache_on();
	}
	GIC_CPU_ON();
	GIC_PRIO_MASK(0x1F);
	if (core == 0) {
		GIC_ENABLE(IRQ_PTIMER);
		GIC_PRIO(IRQ_PTIMER, 0);
		GIC_ENABLE(0x1C);
		GIC_ENABLE(0x1F);
	}
	GIC_ENABLE(0);
	GIC_PRIO(0, 0);
	if (core != 0)
		core_regs(core);
}

/* one IRQ, between the context save and the context restore of the ROM */
void os_irq_body(void)
{
	uint32_t id = GIC_ACK();

	if (id >= IRQ_FIRST) {
		os_irq_dispatch();
	} else if (id == IRQ_PTIMER) {
		os_ptimer_ack();
		__asm__ volatile("dsb" ::: "memory");
		TIMER_TICK();
	}
	GIC_END(id);
}
