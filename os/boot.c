/* boot.c - start of the firmware: threads, pools, state of the driver */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "bcn_host.h"
#include "../named/named.h"

/* ---- the start of the firmware once ThreadX is up, 0xC5C */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x56018, 48 B: RATE_BAD at the start */
const uint32_t init_c00011e8_56018[12] NAMED(0x56018) = {
	0x00000028, 0x0000003C, 0x00000064, 0x00000002, 0x00000003, 0x00000032, 0x00000050, 0x0000005A,
	0x0000005A, 0x00000050, 0x0000005A, 0x0000005A
};
/* 0xFD4, 12 B: name given by os_app_define */
const char s_fast_pool_fd4[12] NAMED(0xFD4) = "fast pool";
/* 0xFEC, 16 B: name given by os_app_define */
const char s_internal_pool_fec[16] NAMED(0xFEC) = "internal pool";
/* 0x1000, 24 B: name given by os_app_define */
const char s_internal_cached_pool_1000[24] NAMED(0x1000) = "internal cached pool";
/* 0x101C, 12 B: name given by os_app_define */
const char s_main_pool_101c[12] NAMED(0x101C) = "main pool";
/* 0x102C, 20 B: name given by os_app_define */
const char s_dram_cached_pool_102c[20] NAMED(0x102C) = "dram cached pool";
/* 0x1044, 4 B: name given by os_app_define */
const char s_ttb_1044[4] NAMED(0x1044) = "ttb";

void os_pins_start(void);
typedef void (*fn_t)(void);

void os_pmcr_set(void);
void os_pmuser_set(void);
uint32_t os_pmcnten_set(void);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_pair_set(uint32_t a, uint32_t b);
uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_ttb_init(void);
uint32_t os_memmap_init(void);
uint32_t os_bss_defaults(void);
void os_rate_memory_init(void);
uint32_t os_rate_lists_init(void);
uint32_t os_sta_records_init(void);
uint32_t os_power_codes_memory_get(void);
uint32_t os_chip_up(uint8_t *p);
uint32_t os_board_read(void);
uint32_t os_device_init(void);
uint32_t os_app_start(void);
void os_tick_init(void);
uint32_t os_drv_tables_init(void);


/* ThreadX byte pool (its control block is 0x34 bytes) */
static inline void pool_create(uint32_t pool, uint32_t name, uint32_t start, uint32_t size)
{
	ROM_TX(ROM_BYTE_POOL_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(pool, name, start, size, 0x34);
}

static inline void gpio_setup(void)
{
	R16(PIN_REGS) = 0x5555;
	R16(REG_PINS_MODE) = 0x5555;
	R16(REG_PINS_OUT) = 0x4008;
}

/* stock 0xC5C (): called by ThreadX at its start, before any task: interrupts masked, counters, pins, memory cleared, the trace area shared with the host, the five
 * byte pools, the MMU (and the second core released by the word CORE_STATE), the board and its defaults, the radio chip, the tasks; last, the ready code is given to
 * the host.  The names of the pools stay in the stock image. */
void os_app_define(void)
{
	uint32_t v, m;

	R32(REG_INTR_ENABLE) = 0;
	R32(REG_INTR_DISABLE) = 0xFFFFFFFF;
	R32(INTR_REGS + 0x208) = 0;
	R32(INTR_REGS + 0x20C) = 0xFFFFFFFF;
	os_memset_std(PTR(IRQ_COUNTS), 0, 0x108);
	os_pmcr_set();
	os_pmuser_set();
	os_pmcnten_set();
	R16(SYS_REGS + 0x30) = R16(SYS_REGS + 0x30) | 0x50;
	gpio_setup();
	R32(SYS_REGS + 0x48) = R32(SYS_REGS + 0x48) & ~0x2000000u;
	R16(REG_PINS_IN) = 0xFFFF;
	if (R8(START_LETTER) == 'a')
		R32(CORE_LETTER) = 1;

	os_memset_std(PTR(BSS_BEGIN), 0, BSS_END - BSS_BEGIN);
	os_memset_std(PTR(SHARED_ZONE), 0, 0xED0);
	os_pair_set(TRACE_MEMORY, KEPT_ZONE);
	R32(TX_WAIT_FIRST) = 1000;
	R32(TX_WAIT_LAST) = 1000;
	if (R32(KEPT_MARK) != 1)		/* kept over a restart */
		os_memset_std(PTR(KEPT_ZONE), 0, 0x30);
	R32(KEPT_MARK) = 1;
	os_memset_std(PTR(RATE_MAPS), 0, 0x218);
	os_memcpy(PTR(RATE_MAPS), PTR(RATE_MAPS_START), RATE_BAD - RATE_MAPS);
	os_memcpy(PTR(RATE_BAD), PTR(RATE_BAD_START), 0x30);
	os_bcn_init();
	R32(TASK_TRACE) = 0;
	R32(STARTED_MARK) = 0xFA1A1AFA;
	R32(TRACE_ON) = 1;

	pool_create(POOL_LOW, 0xFD4, 0x7D2D0, 0x7F590 - 0x7D2D0);
	pool_create(POOL_1, 0xFEC, 0xC0001300, 0xEED00);
	pool_create(POOL_3, 0x1000, 0xC00F0000, 0x90000);
	pool_create(POOL_0, 0x101C, 0xD2F00000, 0x1900000);
	pool_create(POOL_2, 0x102C, 0xD0000000, 0x2F00000);

	v = os_alloc_pool0(0x4000, 0x4000, PTR(0x1044));
	R32(CORE_PAGE_TABLE) = v;
	if (v != 0) {
		os_ttb_init();
		STOCK(AT_MMU_ON, fn_t)();		/* MMU on */
		R32(CORE_STATE) = 0x31323334;
		__asm__ volatile("dsb sy" : : : "memory");
		__asm__ volatile("sev" : : : "memory");
		STOCK(AT_CACHE_ON, fn_t)();		/* caches on */
	}

	v = R32(REG_CHIP_ID);
	R16(BOARD_CHIP) = v >> 16;
	R8(BOARD_CHIP_REVISION) = v;
	R8(BOARD_ONE_10) = 1;
	R32(BOARD_ADDR_FILTER) = 1;
	m = R16(REG_PINS) & 0x10 ? 1 : 2;
	R8(BOARD_BAND) = m;
	R16(CFG_BAND) = m;
	R32(BOARD_FUSES) = 0xFFFF;
	os_memmap_init();
	os_bss_defaults();
	R32(BF_TYPE) = 6;
	R32(RATE_LDPC) = 1;
	os_rate_memory_init();
	os_rate_lists_init();
	os_sta_records_init();
	os_power_codes_memory_get();
	os_chip_up(PTR(DEV_STATE));
	gpio_setup();
	R16(REG_PINS_IN) = 0xFFFF;
	if (R32(BOARD_NO_BAND) != 0 || R8(CHIP_KIND) == 0x91) {
		R32(REG_PINS_IN) = R32(REG_PINS_IN) & ~0x1000u;
		R32(REG_PINS_IN) = R32(REG_PINS_IN) & ~0x2000u;
	}
	os_pins_start();
	os_board_read();
	R8(BOARD_ONE_7) = 1;
	os_device_init();
	os_app_start();
	os_tick_init();
	R32(SYS_REGS + 0x2C) = 0xA0A0A0A0u & (uint32_t)((int32_t)0xA0A0A0A0u >> 10);
	R32(SYS_REGS + 0x24) = 0xF0000;
	R32(SYS_REGS + 0x28) = 0xA0A0A0A0;
	os_drv_tables_init();
	R32(REG_HOST_MASK) = R32(REG_HOST_MASK) | 0xB;
	R32(REG_HOST_SIGNATURE) = 0xF1F2F4A5;
	R32(SYS_REGS + 0x20) = 0x2222;
}

/* stock 0xD480B014 (D48 image): the number of the core */
__attribute__((noinline)) uint32_t os_cpu_id(void)
{
	uint32_t v;

	__asm__ volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(v));
	return v & 3;
}


/* stock 0x21798: the word COUNT_TIMER_IRQS + 4 * the CPU id raised, then 0xFFFFFFFE written to the register REG_TIMER_CAUSE and
 * returned. */
uint32_t os_timer0_ack(void)
{
	uint32_t a = COUNT_TIMER_IRQS + (os_cpu_id() << 2);

	R32(a) = R32(a) + 1;
	R32(REG_TIMER_CAUSE) = 0xFFFFFFFE;
	return 0xFFFFFFFE;
}

/* ---- the start-up sequence 0x20B4, one of the callees of the host-command dispatcher. Its callees that stay stock (the veneers of the D48 library,
 * 0x20F74) are reached through STOCK() */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x43F14, 8 B: name given by os_rate_memory_init */
const char s_linktbl_43f14[8] NAMED(0x43F14) = "LinkTbl";

/* stock 0x20B4 (no argument): the word STARTED (set up) non-zero returns it at once.  Else os_band_times(), the bare stock entries 0xD48004EC / FC / F4 /
 * F0 / F8, 0x20F74, 0xD4800500; with the word BOARD_KIND = 0xB0 os_hw_trim(byte FLASH_C); 0xD48069BC(DEV_STATE), os_mac_init(), 0xD4800414() (its answer
 * goes to 0xD4803D88, which hands nothing back), 0xD4804BF8(); the flag is looked at again (non-zero returns it), set, 0x216D0(1) runs, the word REG_NOTIFY
 * bit 16 goes to the word +8 and, when set, the words REG_NOTIFY_AT / REG_NOTIFY_VALUE to +0x18 / +0x1C; the result is os_timer_start() (tail call). */
uint32_t os_init(void)
{
	uint32_t x = R32(STARTED);

	if (x)
		return x;
	os_band_times();
	if (R32(BOARD_KIND) == 0xB0)
		os_hw_trim(R8(FLASH_C));
	os_phy_bringup(DEV_STATE);
	os_mac_init();
	os_blk_reset();
	os_cfg_init_flash();
	os_rm_start();
	x = R32(STARTED);
	if (x)
		return x;
	R32(STARTED) = 1;
	os_radio_first_start();
	x = R32(REG_NOTIFY) & 0x10000;
	R32(TASK_NOTIFY) = x;
	if (x) {
		R32(NOTIFY_AT) = R32(REG_NOTIFY_AT);
		R32(NOTIFY_VALUE) = R32(REG_NOTIFY_VALUE);
	}
	return os_timer_start();
}

/* stock 0x12098 (a, b, c, d, e): calls the stock D48 entry 0xD480204C (through the veneer 0x44170) with its own five arguments; when that answers 0 the word
 * CAL_LOADED is cleared, then (byte CHAN_BYTES set) os_hw_trim(0) when bit 0 of the byte CAL_HEADER_FLAGS is set, else os_hw_trim(byte CRYSTAL_SLOTS when bit 0
 * of the byte CRYSTAL_SLOTS_MASK is set, 0xA0 otherwise); the word CAL_LOADED ends at 1.  Returns 0. */
uint32_t os_cal_load_trim(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	if (os_boot_config_read(a, b, c, d, e) != 0)
		return 0;
	R32(CAL_LOADED) = 0;
	if (R8(CHAN_BYTES) != 0) {
		if (R8(CAL_HEADER_FLAGS) & 1)
			os_hw_trim(0);
		else
			os_hw_trim((R8(CRYSTAL_SLOTS_MASK) & 1) ? R8(CRYSTAL_SLOTS) : 0xA0);
	}
	R32(CAL_LOADED) = 1;
	return 0;
}

/* stock 0x21358 (no argument): os_acnt_note(6, 0); the CPSR is saved in the word QUIESCE_FLAGS and the IRQ / FIQ bits are masked (mrs, orr 0xC0, msr cpsr_c);
 * bit 3 of the word REG_RX_CTRL is cleared; the stock entries 0x27EB4(0), 0x2ADA0() and 0x32994(SPARE_UNIT_0, -1) / 0x32994(SPARE_UNIT_1, -1) run, the word
 * RX_LAST_OWN is cleared (before them), 0x27A84(0) runs when the word QUEUE_CURRENT is set, the word REG_IRQ_MASK_A is cleared and the CPSR comes back
 * from the word QUIESCE_FLAGS.  Returns that CPSR. */
uint32_t os_quiesce(void)
{
	uint32_t o, t, v;

	os_acnt_note(6, 0);
	__asm__ volatile("mrs %0, apsr\n\torr %1, %0, #0xC0\n\tmsr cpsr_c, %1" : "=&r"(o), "=&r"(t) : : "memory");
	R32(QUIESCE_FLAGS) = o;
	v = R32(REG_RX_CTRL);
	R32(REG_RX_CTRL) = v & ~8u;
	os_txq_events(0);
	os_rx_poll();
	R32(RX_LAST_OWN) = 0;
	os_unit_finish(SPARE_UNIT_0, 0xFFFFFFFFu);
	os_unit_finish(SPARE_UNIT_1, 0xFFFFFFFFu);
	if (R32(QUEUE_CURRENT) != 0)
		os_unit_answered(0, 0);
	R32(REG_IRQ_MASK_A) = 0;
	o = R32(QUIESCE_FLAGS);
	__asm__ volatile("msr cpsr_c, %0" : : "r"(o) : "memory", "cc");
	return o;
}

/* stock 0x43ED0: the memory of the rate control: a record of 1228 bytes for each of the 316 stations (RATE_RECORDS), cleared (the stock leaves memset's r0,
 * which no caller looks at) */
void os_rate_memory_init(void)
{
	uint32_t r = os_alloc_pool2(316 * 1228, 0x20, (const uint8_t *)0x43F14);

	R32(RATE_RECORDS) = r;
	if (r != 0)
		os_memset_std((uint8_t *)(uintptr_t)r, 0, 316 * 1228);
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x18C0, 16 B: name given by os_app_start */
const char s_cmd_semaphore_18c0[16] NAMED(0x18C0) = "cmd_semaphore";
/* 0x18D0, 24 B: name given by os_app_start */
const char s_cmd_suspend_semaphore_18d0[24] NAMED(0x18D0) = "cmd_suspend_semaphore";
/* 0x18EC, 12 B: name given by os_app_start */
const char s_host_stack_18ec[12] NAMED(0x18EC) = "host_stack";
/* 0x18FC, 12 B: name given by os_app_start */
const char s_cmd_process_18fc[12] NAMED(0x18FC) = "cmd_process";
/* 0x1914, 8 B: name given by os_app_start */
const char s_idle_1914[8] NAMED(0x1914) = "idle";
/* 0x1920, 8 B: name given by os_app_start */
const char s_allcmd_1920[8] NAMED(0x1920) = "allcmd";
/* 0x6EF0, 20 B: name given by os_chip_up */
const char s_hal_phy_cfg_mutex_6ef0[20] NAMED(0x6EF0) = "hal_phy_cfg mutex";

typedef uint32_t (*f0_t)(void);
typedef uint32_t (*f1_t)(uint32_t);
typedef uint32_t (*f2_t)(uint32_t, uint32_t);
typedef uint32_t (*f3_t)(uint32_t, uint32_t, uint32_t);
typedef uint32_t (*f4_t)(uint32_t, uint32_t, uint32_t, uint32_t);
typedef uint32_t (*f5_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

/* the error exits (0x16C: stock fatal-error dump of the live registers, never returns; the registers it dumps
 * are not reproduced, r1 = 1 is what a stubbed 0x1070 leaves) */
#define FATAL(r0, r1) STOCK(AT_GIVE_UP, f2_t)((r0), (r1))

/* ------------------------------------------------------------------ 0xC3B4 */
/* stock 0xC3B4: the mode flag f (low byte kept in the byte RADIO_IO).  f == 1: create the periodic timer WAKE_TIMER
 * (ROM_TIMER_CREATE, expiry 0xC26C) when the word +0x50 is 0, activate it (ROM_TIMER_ACTIVATE) when the word +0x54 is 0, then clear
 * the bits 0..1 of the registers 0x3087 | n << 8 and bit 0 of 0x3093 | n << 8 (n = 1..4).  f == 0: stop the timer
 * (ROM_TIMER_DEACTIVATE) when both words are set, set those register bits.  Other values: nothing, returns the word +0x50.
 * Returns what the last register write leaves in r0. */
uint32_t os_radio_timer_mode(uint32_t unused, uint32_t f)
{
	uint32_t n, a, r = 0, w50;

	(void)unused;
	R8(RADIO_IO) = (uint8_t)f;
	w50 = R32(WAKE_TIMER_MADE);
	if (f == 1) {
		if (w50 == 0) {
			ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(
				WAKE_TIMER, 0xC33C, AT_TEMP_PERIOD, 0, 0x419, 0x419, 1, 0x30);
			R32(WAKE_TIMER_MADE) = 1;
		}
		if (R32(WAKE_TIMER_ON) == 0) {
			TX1(ROM_TIMER_ACTIVATE)(WAKE_TIMER);
			R32(WAKE_TIMER_ON) = 1;
		}
		for (n = 1; n <= 4; n++) {
			a = 0x3087 | (n << 8);
			r = os_reg_write(a, os_reg_read(a) & ~3u);
			a = 0x3093 | (n << 8);
			r = os_reg_write(a, os_reg_read(a) & ~1u);
		}
		return r;
	}
	if (f != 0)
		return w50;
	if (w50 != 0 && R32(WAKE_TIMER_ON) != 0) {
		TX1(ROM_TIMER_DEACTIVATE)(WAKE_TIMER);
		R32(WAKE_TIMER_ON) = 0;
	}
	for (n = 1; n <= 4; n++) {
		a = 0x3087 | (n << 8);
		r = os_reg_write(a, os_reg_read(a) | 3);
		a = 0x3093 | (n << 8);
		r = os_reg_write(a, os_reg_read(a) | 1);
	}
	return r;
}

/* ------------------------------------------------------------------ 0x6DA0 */
/* stock 0x6DA0: bring the chip up for the driver record p: the clock / reset bits of the registers SYS_REGS + 0x40,
 * 0x48 (pulse of the bits 21 and 19), 0xBC, 0x1C, 0x8800, the flag word CLOCKS_DOWN cleared, the halfword +0x1C set when
 * the register 0xB0000418 reads 0xCC, the byte +0x20C cleared, then the initialisation callees in order (hooks
 * 0xECFC / 0x1D3D0, chip info 0xD780, 0xE358, 0x7A20, 0x12098, 0xBD94, 0xBE20, 0xBA68, 0x43FB8, 0xE44C), the ROM
 * object GAIN_MUTEX (ROM_MUTEX_CREATE) and the halfword +0x1E from bits 12..13 of REG_PINS (3 = none: the word BOARD_NO_BAND set),
 * then 0xCB78.  Returns 1. */
uint32_t os_chip_up(uint8_t *p)
{
	const uint32_t g = SYS_REGS;
	uint32_t v, r;

	R32(CLOCKS_DOWN) = 0;
	R32(g + 0x40) = R32(g + 0x40) | 0x80;
	R32(g + 0x48) = R32(g + 0x48) & ~0x200000u;
	R32(g + 0x48) = R32(g + 0x48) | 0x200000;
	R32(g + 0x48) = R32(g + 0x48) & ~0x80000u;
	R32(g + 0x48) = R32(g + 0x48) | 0x80000;
	R32(g + 0xBC) = R32(g + 0xBC) & ~0x1FFFFu;
	R32(g + 0xBC) = R32(g + 0xBC) | 0x1FD;
	R32(g + 0x1C) = R32(g + 0x1C) | 0x8000;
	R32(g + 0x8800) = 1;
	*(volatile uint16_t *)(p + DEV_ONE_RADIO) = (R32(PORT_REGS + 0x418) == 0xCC) ? 1 : 0;
	*(volatile uint8_t *)(p + DEV_KIND) = 0;
	r = (uint32_t)(uintptr_t)p;
	os_radio_hooks_2((uint32_t *)(uintptr_t)r);
	os_radio_hooks_cal((uint32_t *)(uintptr_t)r);
	r = os_chip_info((uint8_t *)(uintptr_t)r);
	os_hostcmd_buf();
	os_hw_init();
	os_cal_load_trim(0, 0, 0, 0, (uint32_t)(uintptr_t)p);
	os_hw_list_pick((const uint8_t *)p);
	os_reg_table_radio();
	os_blob_load_radio();
	os_phy_bringup((uint32_t)(uintptr_t)p);
	os_tab_init_regs();
	ROM_TX(ROM_MUTEX_CREATE, f4_t)(GAIN_MUTEX, 0x6EF0, 1, 0x34);
	v = (R32(REG_PINS) >> 12) & 3;
	*(volatile uint16_t *)(p + DEV_BANDS) = v;
	if (v == 3) {
		*(volatile uint16_t *)(p + DEV_BANDS) = 0;
		R32(BOARD_NO_BAND) = 1;
	}
	os_radio_up((uint32_t)(uintptr_t)p);
	return 1;
}

/* ------------------------------------------------------------------ 0x17B8 */
/* stock 0x17B8: create the ThreadX objects CMD_SEMAPHORE / CMD_SEMAPHORE_2 (ROM_SEMAPHORE_CREATE, names 0x18C0 / 0x18D0, size 0x20), allocate
 * 0x800 bytes (0x2478, tag 0x18EC; failure -> trace + fatal exit), point the register CMD_STACK_TOP at the end of the
 * block, create the thread CMD_THREAD (ROM_THREAD_CREATE, entry 0x1490, stack = the block, priority 2, preemption 1, time slice
 * 0xC0) and resume it (0xFFFF5980), create the thread IDLE_THREAD (entry 0x1480, stack IDLE_STACK, priority 0x1F) and
 * resume it (tail call of the ROM service). */
uint32_t os_app_start(void)
{
	uint32_t m;

	ROM_TX(ROM_SEMAPHORE_CREATE, f4_t)(CMD_SEMAPHORE, 0x18C0, 0, 0x20);
	ROM_TX(ROM_SEMAPHORE_CREATE, f4_t)(CMD_SEMAPHORE_2, 0x18D0, 0, 0x20);
	m = os_alloc_pool0(0x800, 8, (const uint8_t *)0x18EC);
	if (m == 0) {
		return FATAL(os_trace(0x1920, 1), 1);
	}
	R32(CMD_STACK_TOP) = m + 0x800;
	ROM_TX(ROM_THREAD_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
				      uint32_t, uint32_t, uint32_t))(CMD_THREAD, 0x18FC, AT_CMD_TASK, 0, m, 0x800, 2, 2, 0, 1, 0xC0);
	ROM_TX(0xFFFF5980, f2_t)(CMD_THREAD, 2);
	ROM_TX(ROM_THREAD_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t,
				      uint32_t, uint32_t, uint32_t))(IDLE_THREAD, 0x1914, AT_IDLE, 0, IDLE_STACK, 0x100, 0x1F, 0x1F,
								    0, 1, 0xC0);
	return ROM_TX(0xFFFF5980, f2_t)(IDLE_THREAD, 1);
}

/* stock 0x11F48: the byte at CHAN_BYTES. */
uint32_t os_cal_loaded_byte(void)
{
	return R8(CHAN_BYTES);
}

/* stock 0x11F54: the byte at CAL_CLASS1_LOADED. */
uint32_t os_cal_5ghz_loaded(void)
{
	return R8(CAL_CLASS1_LOADED);
}

/* stock 0x43D74: the map of the transmit chains in use (RATE_CHAINS) */
uint32_t os_tx_chains(void)
{
	return R8(RATE_CHAINS);
}

/* stock 0xD4805624: SPEC_RUNNING */
uint32_t os_spectral_running(void)
{
	return R32(SPEC_RUNNING);
}

/* stock 0xD48076B0 (D48 image): the word MAC_REGS + 0x2E4 gets b.  Returns MAC_REGS (r0 of the stock). */
uint32_t os_mac_reg_2e4_set(uint32_t a, uint32_t b)
{
	(void)a;
	R32(MAC_REGS + 0x2E4) = b;
	return MAC_REGS;
}

/* The registers of the processor (coprocessor 15): the emulator proves the value read and the memory around it, the write itself cannot be seen there. */
#define CP15_OR(r, bits) do {						\
	uint32_t v;							\
									\
	__asm__ volatile("mrc p15, 0, %0, " r : "=r"(v));		\
	v |= (bits);							\
	__asm__ volatile("mcr p15, 0, %0, " r : : "r"(v) : "memory");	\
} while (0)

/* stock 0x5B4: the cycle counter runs */
void os_pmcr_set(void)
{
	CP15_OR("c9, c12, 0", 1);
}

/* stock 0x5D4: programs may read it */
void os_pmuser_set(void)
{
	CP15_OR("c9, c14, 0", 1);
}

/* stock 0xD480B050 (D48 image): the caches of the core follow those of the other one */
void os_actlr_smp_on(void)
{
	CP15_OR("c1, c0, 1", 0x40);
}

/* stock 0xD480B084 (D48 image): so do the operations on them */
void os_actlr_fw_on(void)
{
	CP15_OR("c1, c0, 1", 1);
}

/* ---- the pool set-up 0x3DB24 */

/* stock 0x3DB24: the rings and the 32 records of the visits of another channel, all free; the powers of the frames sent off channel (number 10, four
 * antennas) */
void os_visit_init(void)
{
	uint32_t a, b, i, r, p, j;

	a = os_alloc_pool1(VRG_SIZE, 8);
	R32(OFFCHAN_SLOT) = a;
	b = os_alloc_pool1(0x20 * VIS_SIZE, 8);
	R32(OFFCHAN_NODES) = b;
	os_memset_std((uint8_t *)(uintptr_t)b, 0, 0x20 * VIS_SIZE);
	os_zero3((uint32_t *)OFFCHAN_FREE);
	for (i = 0; i < 0x20; i++) {
		r = R32(OFFCHAN_NODES);
		p = r + 4 * (i + (i << 4));
		R32(p + VIS_NEXT) = 0;
		R32(p + VIS_PREVIOUS) = 0;
		os_list_push_first(OFFCHAN_FREE, p);
	}
	os_memset_std((uint8_t *)(uintptr_t)R32(OFFCHAN_SLOT), 0, VRG_SIZE);
	os_memset_std((uint8_t *)OFFCHAN_QUEUES, 0, 4 + 6 * VQU_SIZE);
	a = R32(OFFCHAN_SLOT);
	R32(a + VRG_ON) = 0;
	R32(REG_OFFCHAN_HEAD) = 0;
	R32(REG_OFFCHAN_TAIL) = 0;
	os_memset_std((uint8_t *)OFFCHAN_STATE, 0, 0xC);
	for (j = 0; j < 55; j++) {
		R8(OFFCHAN_POWERS + 3 * j) = 0xA;
		R8(OFFCHAN_POWERS + 3 * j + 1) = 0xF;
		R8(OFFCHAN_POWERS + 3 * j + 2) = 0;
	}
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x5586C, 12 B: byte codes by h, first table */
const uint8_t code_5586c[12] NAMED(0x5586C) = {
	0x00, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x07, 0x07, 0x07, 0x00, 0x00
};
/* 0x489E4, 8 B: byte codes by h, second table */
const uint8_t code_489e4[8] NAMED(0x489E4) = {
	0x00, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x07
};
/* 0x48835, 11 B: eight codes: high nibble record index, low nibble bit mask */
const uint8_t codes_48835[11] NAMED(0x48835) = {
	0x71, 0x61, 0x52, 0x42, 0x38, 0x08, 0x24, 0x14, 0x00, 0x00, 0x00
};

uint32_t os_radio_hooks_2(uint32_t *p);

/* ------------------------------------------------------------------ 0x1F30 */
/* stock 0x1F30: check the CRC-32 (polynomial 0xEDB88320, initial value 0xFFFFFFFF, no final inversion) of the
 * h = halfword +2 bytes that end at the address held by the word CRC_COPY_AT (the table of 256 words at CRC_TABLE is built,
 * from the last entry down, when its word +4 is still 0) against the word +4 of the record p.  A mismatch sets the byte
 * +1 to 4 and moves the word CRC_COPY_AT back by h.  Returns p, or the new word CRC_COPY_AT. */
uint32_t os_cmd_download_end(uint8_t *p)
{
	const uint32_t t = CRC_TABLE;
	uint32_t fp = R32(CRC_COPY_AT), len = *(volatile uint16_t *)(p + 2), crc = 0xFFFFFFFFu, i, k, x;
	const volatile uint8_t *buf = (const volatile uint8_t *)(uintptr_t)(fp - len);

	if (R32(t + 4) == 0) {
		for (i = 0; i < 256; i++) {
			x = 0xFF - i;
			for (k = 0; k < 8; k++)
				x = (x & 1) ? (0xEDB88320u ^ (x >> 1)) : (x >> 1);
			R32(t + 4 * (0xFF - i)) = x;
		}
	}
	for (i = 0; i < len; i++)
		crc = R32(t + 4 * ((crc ^ buf[i]) & 0xFF)) ^ (crc >> 8);
	if (*(volatile uint32_t *)(p + 4) == crc)
		return (uint32_t)(uintptr_t)p;
	p[1] = 4;
	x = fp - *(volatile uint16_t *)(p + 2);
	R32(CRC_COPY_AT) = x;
	return x;
}

/* ------------------------------------------------------------------ 0x6BD0 */
/* stock 0x6BD0: the state of the device at the start: our address, all the antennas, the band of CFG_BAND with its first channel (6 or 36, 20
 * MHz), the functions that the
 * radio code calls. Returns what os_radio_hooks_2 does. */
uint32_t os_device_init(void)
{
	const uint32_t g = DEV_STATE;
	uint32_t i, channel, two;

	R32(DEV_FOUR) = 4;
	os_copy6((const uint8_t *)BOARD_STATE, (uint8_t *)MAC_ADDR);
	R8(STATS_ENABLED) = 0;
	R8(PREAMBLE_SHORT) = 0;
	R32(TEST_MODE) = 0;
	R32(TX_ANTENNAS_WANTED) = 0xF;
	R32(TX_ANTENNAS_WANTED_1) = 0xF;
	R32(TX_ANTENNAS_WANTED_2) = 0xF;
	R32(RX_ANTENNAS_WANTED) = 0xF;
	R8(ANTENNAS_KEPT) = 0xF;
	R32(DEV_CLEARED_58) = 0;
	for (i = 0; i < 8; i++) {
		R32(EDCA + EDC_SIZE * i + EDC_CW_MIN) = 0;
		R32(EDCA + EDC_SIZE * i + EDC_CW_MAX) = 0;
		R32(EDCA + EDC_SIZE * i + EDC_AIFSN) = 0;
		R32(EDCA + EDC_SIZE * i + EDC_TXOP) = 0;
	}
	R32(SLOT_US) = 0;
	two = *(volatile uint16_t *)(CFG_BAND) == 2;
	R32(CUR_BAND) = two ? 0 : 1;
	channel = two ? 6 : 36;
	R32(CUR_CHANNEL) = channel;
	*(volatile uint16_t *)(CFG_CHANNEL) = channel;
	R32(CUR_WIDTH) = 0;
	R8(CFG_WIDTH) = 0;
	R32(CUR_SECOND_ABOVE) = 0;
	R32(DEV_CLEARED_FC) = 0;
	R32(RADAR_CHECK) = 0;
	R32(HOOK_104) = AT_HOOK_NOTHING;
	R32(HOOK_BANK) = AT_RADIO_BANK_LOAD;
	R32(HOOK_120) = AT_HOOK_YES;
	R8(BSS_SLOTS_20) = 1;
	return os_radio_hooks_2((uint32_t *)g);
}

/* ------------------------------------------------------------------ 0x3F0C8 */
/* stock 0x3F0C8: the code for the reports (RTE_CODE) and the rate of the answers (RTE_ANSWER) of every rate the MAC can send at are made from their rate
 * words. The answer: the legacy rate that goes with the MCS (the two byte tables), 32 further with
 * beamforming, 8 further for each width. Returns 80. */
uint32_t os_desc_tables(void)
{
	uint32_t n, w, r, b, k, h;
	uint32_t a;

	for (n = 0, a = RATES_LEGACY; n < 80; n++, a += RTE_SIZE) {
		r = (n & 7) << 4;
		if (n >= 0x40)
			r += 0x80;
		w = R32(a + RTE_WORD);
		if (w & 0x800000)
			r += 0x400;
		r += 0xC & (w >> 2);
		R16(a + RTE_CODE) = (uint16_t)r;
		R8(a + RTE_ANSWER) = (uint8_t)n;
	}
	for (n = 0, a = RATES_HT; n < 452; n++, a += RTE_SIZE) {
		w = R32(a + RTE_WORD);
		h = (w >> 8) & 7;
		if (((w >> 8) & 0x20) == 0)
			r = 0x4000 + (h << 4);
		else
			r = 0x40A0;
		b = R8(RATE_ANSWERS_HT + h);
		if (w & 4)
			r += 0x800;
		if (w & 0x800000) {
			r += 0x400;
			b += 0x20;
		}
		if (w & 0x400000)
			r += 2;
		if (w & 0x40)
			r += 1;
		k = (w >> 4) & 3;
		R8(a + RTE_ANSWER) = (uint8_t)(b + (k << 3));
		R16(a + RTE_CODE) = (uint16_t)(r + (((w >> 11) & 3) << 8) + (k << 2));
	}
	for (n = 0, a = RATES_VHT; n < 1120; n++, a += RTE_SIZE) {
		w = R32(a + RTE_WORD);
		h = (w >> 8) & 0xF;
		r = 0x8000 + (h << 4);
		b = R8(RATE_ANSWERS_VHT + h);
		if (w & 4)
			r += 0x800;
		if (w & 0x800000) {
			r += 0x400;
			b += 0x20;
		}
		if (w & 0x400000)
			r += 2;
		if (w & 0x40)
			r += 1;
		k = (w >> 4) & 3;
		r += ((w >> 4) & 0x300) + (k << 2);
		R16(a + RTE_CODE) = (uint16_t)r;
		R8(a + RTE_ANSWER) = (uint8_t)(b + (k << 3));
	}
	return 0x50;
}

/* ------------------------------------------------------------------ 0x33294 */
/* stock 0x33294: for the eight codes of the byte table QUEUE_BITS (high nibble = record index, low nibble = bit mask): the
 * flag bit 3 of the byte +0x3D of the 1120-byte record b + index * 1120 follows the mask m2 & code, and the 8352-byte
 * record a + index * 8352 is pushed on the list +0x104 (m1 & code != 0, bit 2 of its byte +0x93 set the first time, the
 * counters +0x109 / +0x108 of p moved by its byte +0x8C) or on the list +0x100 (otherwise, the bit cleared and the counters
 * moved back); then the entry of p in the doubly linked chain of the owner (word +0x50) follows the counters: +0x10E set
 * and the state word +0xF0 (0 = on the chain, 1 = off).  p gets a at +0x60 and e at +0x10B.  Returns p. */
uint32_t os_uapsd_set(uint8_t *p, uint32_t a, uint32_t b, uint32_t m1, uint32_t m2, uint32_t e)
{
	uint32_t i, t, z, r, rec, rxq, own, st, nx;

	R8(p + STN_SERVICE_MAX) = (uint8_t)e;
	R32(p + STN_QUEUES) = a;
	R32(p + STN_POLL_QUEUES) = 0;
	R32(p + STN_TRIGGER_QUEUES) = 0;
	for (i = 0; i < 8; i++) {
		t = R8(QUEUE_BITS + 7 - i);
		z = (t & (m2 & 0xF)) != 0;
		rxq = b + (t >> 4) * 1120;
		r = R8(rxq + RXQ_FLAGS);
		R8(rxq + RXQ_FLAGS) = (uint8_t)(z ? (r | WINDOW_TRIGGERS) : (r & ~(uint32_t)WINDOW_TRIGGERS));
		t = R8(QUEUE_BITS + 7 - i);
		rec = a + (t >> 4) * TXQ_SIZE;
		if (t & (m1 & 0xF)) {
			R32(rec + TXQ_STA_NEXT) = R32(p + STN_TRIGGER_QUEUES);
			R32(p + STN_TRIGGER_QUEUES) = rec;
			r = R8(rec + TXQ_MODE);
			if (!(r & 4)) {
				R8(rec + TXQ_MODE) = (uint8_t)(r | 4);
				R8(p + STN_TRIGGER_LEVEL) = (uint8_t)(R8(rec + TXQ_LEVEL) + R8(p + STN_TRIGGER_LEVEL));
				R8(p + STN_POLL_LEVEL) = (uint8_t)(R8(p + STN_POLL_LEVEL) - R8(rec + TXQ_LEVEL));
			}
		} else {
			R32(rec + TXQ_STA_NEXT) = R32(p + STN_POLL_QUEUES);
			R32(p + STN_POLL_QUEUES) = rec;
			r = R8(rec + TXQ_MODE);
			if (r & 4) {
				R8(rec + TXQ_MODE) = (uint8_t)(r & ~4u);
				R8(p + STN_POLL_LEVEL) = (uint8_t)(R8(rec + TXQ_LEVEL) + R8(p + STN_POLL_LEVEL));
				R8(p + STN_TRIGGER_LEVEL) = (uint8_t)(R8(p + STN_TRIGGER_LEVEL) - R8(rec + TXQ_LEVEL));
			}
		}
	}
	if (R8(p + STN_SLEEP) == 0)
		return (uint32_t)(uintptr_t)p;
	st = R32(p + STN_HELD_NEXT);
	own = R32(p + STN_BSS);
	r = R32(p + STN_POLL_QUEUES) == 0;
	if (R8(p + r + 0x108) != 0) {
		if (st != 1)
			return (uint32_t)(uintptr_t)p;
		nx = R32(own + BSS_HELD_LAST);
		R32(p + STN_HELD_PREV) = nx;
		R32(p + STN_HELD_NEXT) = 0;
		if (nx != 0)
			R32(nx + STN_HELD_NEXT) = (uint32_t)(uintptr_t)p;
		else
			R32(own + BSS_HELD_FIRST) = (uint32_t)(uintptr_t)p;
		R32(own + BSS_HELD_LAST) = (uint32_t)(uintptr_t)p;
		return (uint32_t)(uintptr_t)p;
	}
	if (st == 1)
		return (uint32_t)(uintptr_t)p;
	nx = R32(p + STN_HELD_PREV);
	if (st == 0)
		R32(own + BSS_HELD_LAST) = nx;
	else
		R32(st + STN_HELD_PREV) = nx;
	if (nx != 0)
		R32(nx + STN_HELD_NEXT) = st;
	else
		R32(own + BSS_HELD_FIRST) = st;
	R32(p + STN_HELD_NEXT) = 1;
	return (uint32_t)(uintptr_t)p;
}

/* ------------------------------------------------------------------ 0xFE88 */
/* stock 0xFE88: record the arguments (index n, s0, s1, value v) in the words ENTER_RANGE.. and, for n < 7, enter the 16-bit
 * value v in the first free (0) or equal slot of the three slots t of the byte-pair table x + 432 * n + 144 * t + 36 * s0 + 6 * s1 +
 * 2 * s2 + 0x11B80 (setting the bit n of the byte x + 18 * s0 + 6 * s1 + s2 ... + 0x12D38), then count it in the byte
 * (x + 216 * n + 72 * t + 18 * s0 + 3 * s1 + s2 + 0x12750) and store the eight bytes of the pair pp (little endian) in the
 * slot of the record x + 10368 * n + 3456 * t + 864 * s0 + 144 * s1 + 8 * s2 + 24 * (count).  Returns 1, or 0 for n >= 7. */
uint32_t os_slot_enter_value(uint32_t x, uint32_t n, uint32_t v, const uint32_t *pp, uint32_t s0, uint32_t s1, uint32_t s2)
{
	uint32_t t, sb, r5, r4, base, lo, hi, c, q, w0, w1;

	R32(ENTER_RANGE) = n;
	R32(ENTER_S0) = s0;
	R32(ENTER_S1) = s1;
	R32(ENTER_VALUE) = v;
	if (n >= 7)
		return 0;
	r5 = s0 * 9;
	r4 = s1 * 3;
	sb = x + (r5 << 1) + r4 + s2 + 0x12D38;
	R8(sb) = (uint8_t)(R8(sb) | (1u << n));
	base = x + n * 432;
	for (t = 0; t < 3; t++) {
		q = base + t * 144 + (r5 << 2) + (r4 << 1) + (s2 << 1) + 0x11B80;
		hi = R8(q + 1);
		lo = R8(q);
		sb = lo | (hi << 8);
		if (sb == v)
			break;
		if (sb == 0) {
			q = base + t * 144 + (r5 << 2) + (r4 << 1) + (s2 << 1) + 0x11B80;
			R8(q) = (uint8_t)v;
			R8(q + 1) = (uint8_t)(v >> 8);
			break;
		}
	}
	w0 = pp[0];
	w1 = pp[1];
	q = x + n * 216 + t * 72 + (r5 << 1) + r4 + s2 + 0x12750;
	c = R8(q);
	R8(q) = (uint8_t)(c + 1);
	q = x + n * 10368 + t * 3456 + s0 * 864 + s1 * 144 + c * 24 + (s2 << 3);
	R8(q) = (uint8_t)w0;
	R8(q + 1) = (uint8_t)(w0 >> 8);
	R8(q + 2) = (uint8_t)(w0 >> 16);
	R8(q + 3) = (uint8_t)(w0 >> 24);
	R8(q + 4) = (uint8_t)w1;
	R8(q + 5) = (uint8_t)(w1 >> 8);
	R8(q + 6) = (uint8_t)(w1 >> 16);
	R8(q + 7) = (uint8_t)(w1 >> 24);
	return 1;
}
