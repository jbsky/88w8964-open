/* cmd_task.c - the task that takes the host commands */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the command task 0x1490, the debug access 0x1A20, the 0x33E68 power step and the start of the first BSS 0x216D0 */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x1774, 4 B: name given by os_cmd_task */
const char s_cmd_1774[4] NAMED(0x1774) = "cmd";
/* 0x177C, 12 B: name given by os_cmd_task */
const char s_keep_alive_177c[12] NAMED(0x177C) = "keep_alive";
/* 0x178C, 12 B: name given by os_cmd_task */
const char s_get_sema_178c[12] NAMED(0x178C) = "get_sema";
/* 0x1798, 12 B: name given by os_cmd_task */
const char s_allcmdbuf_1798[12] NAMED(0x1798) = "allcmdbuf";
/* 0x1BC0, 8 B: name given by os_dbg_access */
const char s_b0b0_1bc0[8] NAMED(0x1BC0) = "B0B0";

void os_pins_off(void);
void os_pins_low(void);
typedef void (*fn_t)(void);

uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_timer_core_exclude(uint32_t p, uint32_t v);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_clk_retune(void);
void os_sched(void);
void os_hcmd(void);
void os_once_cfg(void);
void os_ind_write(uint32_t x, uint32_t v);
uint32_t os_ind_read(uint32_t x);
uint32_t os_pair_reg_write(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_pair_reg_read(uint32_t a, uint32_t *b, uint32_t *c);
uint32_t os_flash_read_word(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_reg_read(uint32_t a);
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
uint32_t os_load_byte(const uint32_t *p);
uint32_t os_regs_set(void);
uint32_t os_edca_start(const uint8_t *p);
uint8_t *os_copy6(const uint8_t *src, uint8_t *dst);
uint32_t os_bss_start(uint32_t p);
uint32_t os_cmd_stats_on(const uint8_t *p);
uint32_t os_channel_note(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_cmd_radio_again(void);
uint32_t os_chan_switch(uint32_t a);
int32_t os_memcmp_i8(const uint8_t *a, const uint8_t *b, uint32_t n);


/* stock 0x33E68: the lights, when stations come or go: off without a station or without LED_ENABLED; else set up the first time (PINS_TO_SET), then on */
void os_power_step(void)
{
	if (R16(STA_COUNT) == 0 || R32(LED_ENABLED) == 0) {
		os_pins_off();
		return;
	}
	if (R32(PINS_TO_SET) != 0) {
		os_once_cfg();
		R32(PINS_TO_SET) = 0;
		return;
	}
	os_pins_low();
}

#define TICK_TIMER	0x584E0u
#define CMD_COUNT	0x58510u	/* one counter per command */
#define CMD_TABLE	0x562C4u	/* one handler per command */
#define CMD_MAX		0x3Bu
#define LAST		0xC00004E4u	/* causes, start and end time of the last turn */

/* the step of the command c noted in the trace block */
static inline void cmd_step(const volatile uint8_t *m, uint32_t step)
{
	uint32_t t = R32(TASK_TRACE);

	if (t != 0)
		R32(t + 16 * m[0] + TRB_STEP) = step;
}

/* one command of the host: copied from its mailbox to m (+0 code, +1 status, +2 length), run, and copied back; the status is written last.
 * Status: 1 done, 2 bad length, 3 unknown command, 4 the host had not cleared the status. */
static void cmd_run(uint32_t buf)
{
	volatile uint8_t *m = (volatile uint8_t *)(uintptr_t)buf;
	uint32_t st = 1, len = R32(REG_HOST_COMMAND_LEN), src, s, c, t;

	if (len - 4 > 0x3B0) {
		st = 2;
		len = 4;
	}
	src = R32(REG_HOST_COMMAND);
	os_memcpy(PTR(buf), PTR(src), len);
	if (m[1] != 0)
		st = 4;
	s = cpsr_read();
	cpsr_write_c(s | 0x80);
	if (st != 1) {
		m[1] = st;
	} else if (m[0] >= CMD_MAX) {
		m[1] = 3;
		len = 4;
	} else {
		c = m[0];
		m[1] = 1;
		R32(CMD_COUNT + 4 * c) = R32(CMD_COUNT + 4 * c) + 1;
		t = R32(TASK_TRACE);
		if (t != 0) {
			R32(t + TRB_COMMAND) = m[0];
			R32(t + 16 * m[0] + TRB_TIME) = R32(CLOCK_US);
			R32(t + 16 * m[0] + TRB_STEP) = 2;
		}
		((void (*)(uint32_t))(uintptr_t)R32(CMD_TABLE + 4 * m[0]))(buf);
		cmd_step(m, 3);
		len = *(volatile uint16_t *)(m + 2);
		if (len - 4 > 0x3B0) {
			m[1] = 2;
			len = 4;
		}
	}
	cpsr_write_c(s);
	st = m[1];
	m[1] = 0;
	cmd_step(m, 4);
	os_memcpy(PTR(src), PTR(buf), len);
	cmd_step(m, 5);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R8(src + 1) = st;
	R32(REG_HOST_IRQ) = 1;
	if (R32(TASK_NOTIFY) != 0)
		R32(R32(NOTIFY_AT)) = R32(NOTIFY_VALUE);
}

/* stock 0x1490 (a ThreadX task, never returns): the command buffer (0x3B4 bytes) and the timer 0x10FC (0x419 ticks, started), then for each post of the
 * semaphore the causes taken at once and served in order.  A failed allocation or wait is logged and stops the firmware. */
void os_cmd_task(void)
{
	uint32_t buf, ev, s, rc;

	buf = os_alloc_pool0(0x3B4, 0, PTR(0x1774));
	if (buf == 0) {
		os_trace(0x1798, 1);
		STOCK(AT_GIVE_UP, fn_t)();
		return;
	}
	ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))
		(TICK_TIMER, 0x177C, AT_EVENT_SET_80, 0, 0x419, 0x419, 1, 0x30);
	os_timer_core_exclude(TICK_TIMER, 2);
	for (;;) {
		rc = ROM_TX(ROM_SEMAPHORE_GET, uint32_t (*)(uint32_t, uint32_t))(CMD_SEMAPHORE, 0xFFFFFFFFu);
		if (rc != 0) {
			os_trace(0x178C, rc);
			STOCK(AT_GIVE_UP, fn_t)();
			return;
		}
		s = cpsr_read();
		cpsr_write_c(s | 0x80);
		ev = R32(TASK_PENDING);
		R32(TASK_PENDING) = 0;
		R32(TASK_FLAGS) = 0;
		cpsr_write_c(s);
		R32(LAST + 4) = R32(CLOCK_US);
		R32(LAST) = ev;
		if (ev & 0x80)
			os_power_step();
		if (ev & 1)
			cmd_run(buf);
		if (ev & 0x20)
			os_clk_retune();
		if (ev & 0x40)
			os_sched();
		if (ev & 0x400)
			os_hcmd();
		R32(LAST + 8) = R32(CLOCK_US);
	}
}

/* stock 0x1A20 (p = DBA): one access asked by the host. Returns 1, or 0 for an unknown space or no request.
 * Space 0: the address 0xFEEDB0B0..B3 stops the firmware, any other 0xFEEDxxxx returns its distance to it; 0xBF0Bxxxx is a register pair, 0xBF0Fxxxx an indirect register,
 * 0xAxxxxxxx the flash, which can only be read, and 0x7xxxxxxx is not read. */
uint32_t os_dbg_access(uint32_t p)
{
	uint32_t a, hi = 0, v;

	if (p == 0)
		return 0;
	switch (R32(p + DBA_SPACE)) {
	case 0:
		a = R32(p + DBA_ADDR);
		if (a >> 16 == 0xFEED) {
			v = (a & 0xFFFC) - 0xB0B0;
			if (v != 0)
				return v;
			os_trace(0x1BC0, 0xFEEDB0B0);
			return STOCK(AT_GIVE_UP, uint32_t (*)(void))();
		}
		if (R32(p + DBA_WRITE) != 0) {
			if (a >> 28 == 0xA)
				return 1;
			if (a >> 16 == 0xBF0B)
				os_pair_reg_write(a, R32(p + DBA_VALUE), 0);
			else if (a >> 16 == 0xBF0F)
				os_ind_write(a, R32(p + DBA_VALUE));
			else
				R32(a) = R32(p + DBA_VALUE);
			return 1;
		}
		if (a >> 28 == 7)
			return 1;
		if (a >> 16 == 0xBF0B) {
			os_pair_reg_read(a, (uint32_t *)(uintptr_t)(p + DBA_VALUE), &hi);
			return 1;
		}
		if (a >> 28 == 0xA)
			v = os_flash_read_word(a & 0x0FFFFFFF);
		else if (a >> 16 == 0xBF0F)
			v = os_ind_read(a);
		else
			v = R32(a);
		break;
	case 1:
		if (R32(p + DBA_WRITE) != 0) {
			os_bank_write(R32(p + DBA_ADDR), R32(p + DBA_VALUE));
			return 1;
		}
		v = os_bank_read(R32(p + DBA_ADDR));
		break;
	case 2:
		if (R32(p + DBA_WRITE) != 0) {
			os_reg_write(R32(p + DBA_ADDR), R32(p + DBA_VALUE));
			return 1;
		}
		v = os_reg_read(R32(p + DBA_ADDR));
		break;
	case 3:
		v = os_flash_read_word(R32(p + DBA_ADDR));
		break;
	case 4:
		if (R32(p + DBA_WRITE) != 0) {
			os_bank_write(R32(p + DBA_ADDR), R32(p + DBA_VALUE));
			return 1;
		}
		v = os_load_byte((const uint32_t *)(uintptr_t)R32(p + DBA_ADDR));
		break;
	default:
		return 0;
	}
	R32(p + DBA_VALUE) = v;
	return 1;
}

/* stock 0x216D0: the radio starts, the first time only: queues, radio (os_bss_start), channel. Then ADDR_IN_USE = the address that goes with ours in
 * ADDR_PAIRS, the first one of the table
 * if ours is not in it. */
void os_radio_first_start(void)
{
	uint32_t e, i;

	os_regs_set();
	if (R8(BSS_STARTED) == 0) {
		R8(BSS_STARTED) = 1;
		os_edca_start(PTR(START_EDCA));
		os_copy6(PTR(BOARD_STATE), PTR(START_RADIO + BSR_ADDR));
		os_bss_start(START_RADIO);
		os_cmd_stats_on(PTR(START_STATS));
		os_channel_note(R16(CFG_CHANNEL), R8(CFG_WIDTH), R16(CFG_FLAGS));
		os_cmd_radio_again();
		os_chan_switch(R16(CFG_CHANNEL));
	}
	R32(ADDR_IN_USE) = ADDR_PAIRS;
	e = ADDR_PAIRS + 6;
	for (i = 0; i < 4; i++) {
		if (os_memcmp_i8(PTR(e), PTR(CFG_ADDR), 6) == 0)
			R32(ADDR_IN_USE) = e + 6;
		if (os_memcmp_i8(PTR(e + 6), PTR(CFG_ADDR), 6) == 0)
			R32(ADDR_IN_USE) = e;
		e += 12;
	}
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x469B0, 8 B: low bytes of the four bank registers read into the record (+2 of each 10-byte row) */
const uint16_t bank_reg_lo_469b0[4] NAMED(0x469B0) = {
	0x001B, 0x0010, 0x0003, 0x0005
};

/* 0x469F4, 34 B: 0x11 register keys copied to +0xA4 of the record */
const uint16_t reg_keys_469f4[17] NAMED(0x469F4) = {
	0x1002, 0x1094, 0x1095, 0x1096, 0x1097, 0x20B4, 0x20B6, 0x20B7, 0x20CD, 0x20D2, 0x10A0, 0x10A1,
	0x10D4, 0x10DD, 0x10E0, 0x10E1, 0x10E3
};

/* 0x46A16, 66 B: 0x21 bank register keys copied to +0x20E of the record, then read back */
const uint16_t bank_keys_46a16[33] NAMED(0x46A16) = {
	0x0288, 0x028B, 0x028C, 0x0451, 0x0080, 0x00DD, 0x0137, 0x007F, 0x0580, 0x0632, 0x0802, 0x00FB,
	0x0179, 0x0051, 0x0045, 0x0764, 0x0120, 0x0153, 0x02D9, 0x0204, 0x005A, 0x028F, 0x08BA, 0x002D,
	0x002E, 0x0652, 0x004F, 0x010B, 0x03B8, 0x0030, 0x070B, 0x0803, 0x067E
};

#define H(a) (*(volatile uint16_t *)(uintptr_t)(a))

/* ------------------------------------------------------------------ 0x3554 */
/* stock 0x3554: the access to the channel of the four queues, from q (EDP, from + 4 on): AIR_TXOP, AIR_AIFSN and the registers of the windows; the fourth
 * queue gives its windows to two others.
 * TEST_EDCA: the second queue takes the windows of the test. Returns CFG_ACCESS_US. */
uint32_t os_edca_start(const uint8_t *q)
{
	const uint32_t air = AIR_STATE, p = (uint32_t)(uintptr_t)q, q1 = p + 4, q2 = q1 + EDP_SIZE, q3 = q2 + EDP_SIZE, q4 = q3 + EDP_SIZE;
	uint32_t slot, sifs, w;

	R32(air) = H(q1 + EDP_TXOP) >> 5;
	R32(REG_CW_MIN(1)) = H(q1 + EDP_CW_MIN);
	R32(REG_CW_MAX(1)) = H(q1 + EDP_CW_MAX);
	H(AIR_AIFSN) = H(q1 + EDP_AIFSN);
	R32(air + 4) = H(q2 + EDP_TXOP) >> 5;
	R32(REG_CW_MIN(2)) = H(q2 + EDP_CW_MIN);
	R32(REG_CW_MAX(2)) = H(q2 + EDP_CW_MAX);
	H(AIR_AIFSN + 2) = H(q2 + EDP_AIFSN);
	R32(air + 8) = H(q3 + EDP_TXOP) >> 5;
	R32(REG_CW_MIN(3)) = H(q3 + EDP_CW_MIN);
	R32(REG_CW_MAX(3)) = H(q3 + EDP_CW_MAX);
	H(AIR_AIFSN + 4) = H(q3 + EDP_AIFSN);
	R32(air + 0xC) = H(q4 + EDP_TXOP) >> 5;
	R32(REG_CW_MIN(4)) = H(q4 + EDP_CW_MIN);
	R32(REG_CW_MAX(4)) = H(q4 + EDP_CW_MAX);
	H(AIR_AIFSN + 6) = H(q4 + EDP_AIFSN);
	R32(REG_CW_MIN(7)) = R32(REG_CW_MIN(4));
	R32(REG_CW_MAX(7)) = R32(REG_CW_MAX(4));
	R32(REG_CW_MIN(5)) = R32(REG_CW_MIN(4));
	R32(REG_CW_MAX(5)) = R32(REG_CW_MAX(4));
	if (R32(TEST_EDCA) != 0) {
		R32(REG_CW_MIN(2)) = R32(TEST_CW_MIN);
		R32(REG_CW_MAX(2)) = R32(TEST_CW_MAX);
	}
	os_timing(-1);
	slot = H(AIR_SLOT_USED);
	w = R32(REG_CW_MIN(3));
	sifs = H(AIR_SIFS);
	w = ((w * slot) >> 1) + (slot << 1) + sifs;
	R32(CFG_ACCESS_US) = w;
	return w;
}

/* ------------------------------------------------------------------ 0x570C */
/* stock 0x570C: a < 0: the radio stops: no channel is set any more, CFG_OFFCHAN = 1; a > 0: before a visit to another channel, all its timers are masked; 0:
 * the radio of the
 * interfaces is back, STATS_ENABLED takes CFG_STATS. Returns the last register written. */
uint32_t os_radio_hold(int32_t a)
{
	const uint32_t r1 = MAC_REGS + 0x478, r5 = r1 + 0x3AC, r4 = r1 + 0x3B0, r2 = r1 | (r1 >> 29);
	const uint32_t r6 = r5 - (uint32_t)((int32_t)r1 >> 23), c = CFG_STATS;
	uint32_t v, w, x, y;

	if (a < 0) {
		os_clk_sync(0);
		R8(STATS_ENABLED) = 0;
		H(CFG_CHANNEL_SET) = 0;
		R8(CFG_OFFCHAN) = 1;
		R32(r4) = R32(r4) & ~3u;
		R32(r5) = R32(r5) | 0xC0;
		v = R32(r6) & ~0x1000u;
		R32(r6) = v;
		return v;
	}
	if (a > 0) {
		R8(CFG_OFFCHAN) = 0;
		x = R32(r5);
		y = R32(r4);
		R32(MAC_REGS + 0x46C) = 0xFFFFFFFFu;
		R32(MAC_REGS + 0x46C + 4) = 0xFFFFFFFFu;
		R32(r1) = 0xFFFFFFFFu;
		R32(r2) = 0xFFFFFFFFu;
		v = (y & ~3u) & ~0x404u;
		w = (R32(r6) | 0x30001000u) & ~0x2000u;
		R32(r6) = w;
		R32(r4) = v;
		R32(r5) = (x & ~0xC0u) | 0x80000100u;
		return v;
	}
	R32(r1) = 0;
	R32(r2) = 0;
	R8(STATS_ENABLED) = R8(c);
	R32(CUR_FREQUENCY) = 0;
	R32(r6) = R32(r6) & 0xCFFFCFFFu;
	R32(r5) = 0x7FFFFEFFu & R32(r5);
	v = R32(r4) & ~0x404u;
	R32(r4) = v;
	return v;
}

/* ------------------------------------------------------------------ 0xAB10 / 0xABA8 */
/* three rounds of the radio bandgap probe: each one writes the bus registers 0x26 (0x48, 0x40, 0x48 - or 0x50 / 0x58 after
 * register 0x23 = 0 / 1 for the second probe), clears bit 1 of register 0x17, reads the ten bit value (register 9 bits 0..1
 * high, register 0xA low) and sets bit 1 of register 0x17 again.  Returns the average (sum / 3) of the readings. */
static uint32_t probe_read(void)
{
	uint32_t v = os_hw_xfer_byte(0x17), hi, lo;

	os_hw_put(0x17, v & ~2u);
	hi = (os_hw_xfer_byte(9) & 3) << 8;
	lo = os_hw_xfer_byte(0xA);
	v = os_hw_xfer_byte(0x17);
	os_hw_put(0x17, v | 2);
	return hi + lo;
}

/* stock 0xAB10 (the sum of the three readings of the registers 0x26 = 0x48, 0x40, 0x48, divided by 3) */
uint32_t os_temp_base_read(void)
{
	uint32_t i, s = 0;

	for (i = 0; i < 3; i++) {
		os_hw_put(0x26, 0x48);
		os_hw_put(0x26, 0x40);
		os_hw_put(0x26, 0x48);
		s += probe_read();
	}
	return (uint32_t)(((uint64_t)0xAAAAAAABu * s) >> 33);
}

/* stock 0xABA8 (two probes per round, register 0x23 = 0 then 1, registers 0x26 = 0x50 / 0x58; the mean of each pair
 * is summed, the sum divided by 3) */
uint32_t os_temp_read(void)
{
	uint32_t i, s = 0, a, b;

	for (i = 0; i < 3; i++) {
		os_hw_put(0x23, 0);
		os_hw_put(0x26, 0x50);
		os_hw_put(0x26, 0x58);
		a = probe_read();
		os_hw_put(0x23, 1);
		os_hw_put(0x26, 0x50);
		os_hw_put(0x26, 0x58);
		b = probe_read();
		s += (a + b) >> 1;
	}
	return (uint32_t)(((uint64_t)0xAAAAAAABu * s) >> 33);
}

/* ------------------------------------------------------------------ 0xE3A0 */
/* stock 0xE3A0: pull a host command into the buffer whose pointer is the word HOST_CMD_BUFFER: from the host address in the
 * register REG_HOST_COMMAND (when it is at least 0xFFFF) first the 8-byte header (DMA channel 3, os_chan_cmd_bank0), then the
 * whole command (length = the upper halfword of the header) when it fits in 0x420 bytes; a longer command is refused
 * (the header becomes result 1, length 8).  Returns the buffer pointer. */
uint32_t os_cmd_pull(void)
{
	uint32_t host = R32(REG_HOST_COMMAND), buf, len;

	if (host >= 0xFFFF) {
		buf = R32(HOST_CMD_BUFFER);
		os_chan_cmd_bank0(3, buf, host, 8, 1);
		buf = R32(HOST_CMD_BUFFER);
		len = R32(buf + HCH_CODE_LENGTH) >> 16;
		if (len > 0x420) {
			os_chan_cmd_bank0(3, buf, host, 8, 1);
			buf = R32(HOST_CMD_BUFFER);
			R8(buf + HCH_RESULT) = 1;
			R8(buf + HCH_RESULT + 1) = 0;
			R8(buf + HCH_LENGTH) = 8;
			R8(buf + HCH_LENGTH + 1) = 0;
		} else {
			os_chan_cmd_bank0(3, buf, host, len, 1);
		}
	}
	return R32(HOST_CMD_BUFFER);
}

/* ------------------------------------------------------------------ 0x10E18 */
/* stock 0x10E18: os_slot_enter_value on the table CAL_RATES with the six arguments a..f */
uint32_t os_slot_enter_table(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f)
{
	return os_slot_enter_value(CAL_RATES, a, b, (const uint32_t *)(uintptr_t)c, d, e, f);
}

/* ------------------------------------------------------------------ 0x13F60 */
/* stock 0x13F60: update the register q by the mode m: with the halfword +0xA of the record p at least 3 the modes are
 * 0 clear 3 / 1 set 1 / 2 set 2 / 3 clear 1 (other values clear 3), below 3 they are 0 clear 3 / 1 set 1 / 2 clear 1 then set 2 / 3
 * set 1 (other values clear 3).  Returns the register routine's result. */
uint32_t os_reg_mode(const uint8_t *p, uint32_t q, uint32_t m)
{
	if (H((uintptr_t)p + DEV_REVISION) >= 3) {
		if (m == 1)
			return os_reg_or(q, 1);
		if (m == 2)
			return os_reg_or(q, 2);
		if (m == 3)
			return os_reg_bic(q, 1);
		return os_reg_bic(q, 3);
	}
	if (m == 1 || m == 3)
		return os_reg_or(q, 1);
	if (m == 2) {
		os_reg_bic(q, 1);
		return os_reg_or(q, 2);
	}
	return os_reg_bic(q, 3);
}

/* ------------------------------------------------------------------ 0xF304 */
/* stock 0xF304: program the four registers of the bank (0x3100 / 0x3200 / 0x3300 / 0x3400 for the mask 1 / 2 / 4 / 8) of
 * the slot i (<= 0x20) from the six bytes of the record p: the registers +0 / +1 / +2 get bits 3..10 of the halfword
 * +4 and bits 2..9 of the halfwords +0 / +2, the register +3 gets its own bit 7 plus the low bits of the three
 * halfwords (a 3-bit field of +4 at bits 4..6, 2 bits of +0 at bits 2..3, 2 bits of +2).  Returns what the last
 * register write returns, or i for an unknown slot / mask. */
uint32_t os_reg_slot(uint32_t i, uint32_t m, const uint8_t *p)
{
	uint32_t base, w4, w0, w2, r, x;

	if (i > 0x20 || m > 8)
		return i;
	if (m == 1)
		base = 0x3100;
	else if (m == 2)
		base = 0x3200;
	else if (m == 4)
		base = 0x3300;
	else if (m == 8)
		base = 0x3400;
	else
		return i;
	w4 = p[4] | (p[5] << 8);
	os_reg_write(base | (i << 2), (w4 >> 3) & 0xFF);
	w0 = p[0] | (p[1] << 8);
	os_reg_write(base | (1 + (i << 2)), (w0 >> 2) & 0xFF);
	w2 = p[2] | (p[3] << 8);
	os_reg_write(base | (2 + (i << 2)), (w2 >> 2) & 0xFF);
	r = base | (3 + (i << 2));
	x = os_reg_read(r) & 0x80;
	w0 = p[0] | (p[1] << 8);
	x |= ((w4 & 7) << 4) | ((w0 & 3) << 2) | (w2 & 3);
	return os_reg_write(r, x);
}

/* ------------------------------------------------------------------ 0x1381C / 0x139FC */
/* the radio setup block at SETUP_A_COUNT: [0] halfword = number of the 5-halfword rows (4 here), row k (10 bytes) at +10 k: [2]
 * = register low byte (table SETUP_REGS_A), [4..10] = the four read values; [0xA2] = 0x11 rows of 10 bytes at +0xA4 (table
 * SETUP_REGS_B: [0] key, [2..8] the four values); [0x20C] = 0x21 pairs (key at +0x20E + 4 k = table SETUP_REGS_BANK, value at +0x210) */

/* stock 0x1381C: build the setup block (the three key tables copied in), read the four-register banks 0xA00 / 0x100 +
 * (j << 8) of every row (os_reg_read), the bank registers of the third table (os_bank_read) and save the
 * registers REG_RADIO_CTRL_3 / A300 / A824 / A828 / A710 / A7E0 in the words KEPT_RADIO_CTRL_3..0x2C.  Returns 0. */
uint32_t os_setup_save(void)
{
	uint32_t i, j, k, v;

	H(SETUP_2CE) = 0;
	H(SETUP_2E0) = 0;
	H(SETUP_A_COUNT) = 4;
	for (k = 0; k < 4; k++)
		H(SETUP_A + 10 * k) = H(SETUP_REGS_A + 2 * k);
	H(SETUP_B_COUNT) = 0x11;
	for (k = 0; k < 0x11; k++)
		H(SETUP_B + 10 * k) = H(SETUP_REGS_B + 2 * k);
	H(SETUP_BANK_COUNT) = 0x21;
	for (k = 0; k < 0x21; k++)
		H(SETUP_BANK + 4 * k) = H(SETUP_REGS_BANK + 2 * k);
	for (i = 0; H(SETUP_A_COUNT) > i; i++) {
		for (j = 0; j < 4; j++) {
			v = os_reg_read(((j << 8) + 0xA00) | H(SETUP_REGS_A + 2 * i));
			H(SETUP_A + 10 * i + 2 + 2 * j) = (uint16_t)v;
		}
	}
	for (i = 0; H(SETUP_B_COUNT) > i; i++) {
		for (j = 0; j < 4; j++) {
			v = os_reg_read((j << 8) + 0x100 + H(SETUP_B + 10 * i));
			H(SETUP_B + 10 * i + 2 + 2 * j) = (uint16_t)v;
		}
	}
	for (i = 0; H(SETUP_BANK_COUNT) > i; i++) {
		v = os_bank_read(H(SETUP_REGS_BANK + 2 * i));
		H(SETUP_BANK + 4 * i + 2) = (uint16_t)v;
	}
	R32(KEPT_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3);
	R32(KEPT_RX_CTRL) = R32(REG_RX_CTRL);
	R32(KEPT_RADIO_CTRL) = R32(REG_RADIO_CTRL);
	R32(KEPT_RADIO_CTRL_2) = R32(REG_RADIO_CTRL_2);
	R32(KEPT_710) = R32(MAC_REGS + 0x710);
	R32(KEPT_7E0) = R32(MAC_REGS + 0x7E0);
	return 0;
}

/* stock 0x139FC: write back what os_setup_save read: the four-register banks (os_reg_write), the bank
 * registers (os_bank_write) and the six saved registers.  Returns 0. */
uint32_t os_setup_load(void)
{
	uint32_t i, j;

	for (i = 0; H(SETUP_A_COUNT) > i; i++)
		for (j = 0; j < 4; j++)
			os_reg_write(H(SETUP_A + 10 * i) | ((j << 8) + 0xA00), H(SETUP_A + 10 * i + 2 + 2 * j));
	for (i = 0; H(SETUP_B_COUNT) > i; i++)
		for (j = 0; j < 4; j++)
			os_reg_write(H(SETUP_B + 10 * i) + (j << 8) + 0x100, H(SETUP_B + 10 * i + 2 + 2 * j));
	for (i = 0; H(SETUP_BANK_COUNT) > i; i++)
		os_bank_write(H(SETUP_BANK + 4 * i), H(SETUP_BANK + 4 * i + 2));
	R32(REG_RADIO_CTRL_3) = R32(KEPT_RADIO_CTRL_3);
	R32(REG_RX_CTRL) = R32(KEPT_RX_CTRL);
	R32(REG_RADIO_CTRL) = R32(KEPT_RADIO_CTRL);
	R32(REG_RADIO_CTRL_2) = R32(KEPT_RADIO_CTRL_2);
	R32(MAC_REGS + 0x710) = R32(KEPT_710);
	R32(MAC_REGS + 0x7E0) = R32(KEPT_7E0);
	return 0;
}
