/* node_slots.c - small state: beacon slots, banks, protection, records put back to nothing */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "rate_record.h"
#include "open_calls.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x467F4, 64 B: 0x40 bytes copied to CODE_TABLE by stock 0xF040 (os_memmove_lib) */
const uint16_t copy_src_467f4[32] NAMED(0x467F4) = {
	0xFFFC, 0xFFFE, 0x0000, 0x0002, 0x0004, 0x0005, 0x0006, 0x0007, 0x0008, 0x0009, 0x000A, 0x000B,
	0x000C, 0x000D, 0x000E, 0x000F, 0x0010, 0x0011, 0x0012, 0x0013, 0x0014, 0x0015, 0x0016, 0x0017,
	0x0018, 0x0008, 0x0008, 0x0008, 0x0008, 0x0008, 0x0008, 0x0008
};
/* 0xE394, 8 B: name given by os_hostcmd_buf */
const char s_hostcmd_e394[8] NAMED(0xE394) = "hostcmd";
/* 0x3B128, 32 B: name given by os_beacon_memory_get */
const char s_txbcnbuf_or_trafficmap_or_tim_3b128[32] NAMED(0x3B128) = "txbcnbuf or TrafficMap or Tim";

/* ------------------------------------------------------------------ 0x1BC8 */
/* stock 0x1BC8: the mailbox command 3: the host gives its trace block at + 0x28; the mark says that it is in use. Returns the block. */
uint32_t os_cmd_trace_block(uint32_t p)
{
	uint32_t q;

	(void)p;
	q = R32(p + 0x28);
	R32(TASK_TRACE) = q;
	R32(q + TRB_MARK) = 0xFA1A1AFA;
	return q;
}

/* ------------------------------------------------------------------ 0xF040 */
/* stock 0xF040: when the word CODES_GIVEN is zero, the stock service 0x44148 (a copy: CODE_TABLE <- CODE_TABLE_FIRST, 0x40 bytes) runs and its result
 * is returned; else the word itself. */
uint32_t os_code_table_reset(void)
{
	uint32_t v = R32(CODES_GIVEN);

	if (v != 0)
		return v;
	return os_memmove_lib((uint8_t *)(uintptr_t)(CODE_TABLE), (const uint8_t *)(uintptr_t)(CODE_TABLE_FIRST), 0x40);
}

/* ------------------------------------------------------------------ 0x58DC */
/* stock 0x58DC: a command p: byte + 7 = CFG_MODE_RATE; then, when its byte + 6 is 0: byte + 4 = short slots (9 us, else 20), byte + 5 = long preamble.
 * Returns what the stock left in r0. */
uint32_t os_cmd_slot_preamble(const uint8_t *p)
{
	uint32_t b = p[7], r, t;

	R8(CFG_MODE_RATE) = (uint8_t)b;
	R8(CFG_MODE_RATE_NUMBER) = R8(LEGACY_NUMBERS + ((b >> 1) & 0x3F));
	os_mac_rates_set();
	r = p[6];
	if (r != 0)
		return r;
	t = p[4] != 0 ? 9 : 20;
	if (R16(AIR_SLOT) != t) {
		R16(AIR_SLOT) = (uint16_t)t;
		os_timing(-1);
	}
	R8(CFG_LONG_PREAMBLE_WANTED) = p[5];
	r = R8(CFG_LONG_PREAMBLE);
	if (p[5] == r)
		return r;
	R32(RADIO_AGAIN) = 1;
	return 0;
}

/* ------------------------------------------------------------------ 0x1F720 */
/* stock 0x1F720: the fourteen words RATE_ANSWERS_READ_AT + 4 * j are cleared, then the byte 0 of each takes the low byte of the register word
 * MAC_REGS + 0x100 + 4 * j; the stock service 0x1F5E4(0, 3) is the result. */
uint32_t os_answer_rates_read(void)
{
	uint32_t j;

	for (j = 0; j < 14; j++)
		R32(RATE_ANSWERS_READ_AT + 4 * j) = 0;
	for (j = 0; j < 14; j++)
		R8(RATE_ANSWERS_READ_AT + 4 * j) = (uint8_t)R32(REG_RATE(j));
	return os_answer_rates_write();
}

/* ------------------------------------------------------------------ 0x20434 */
/* stock 0x20434: the word COUNT_RADAR_POLLS counts; when the counter CLOCK_US passed the word +0x50 by more than the word +0x28 (unsigned) the stock
 * service 0x205A0(DEV_STATE) runs (r), the word REG_RADAR_WRITE goes to +0x1C and to REG_RADAR_READ, the counter to +0x50, and the callback in +0x5C (when set) gets r.
 * Returns r (0 when the service did not run). */
uint32_t os_radar_poll(void)
{
	uint32_t r = 0, v, cb;

	R32(COUNT_RADAR_POLLS) = R32(COUNT_RADAR_POLLS) + 1;
	if (R32(CLOCK_US) - R32(RADAR_LAST_LOOK) > R32(RADAR_PERIOD))
		r = os_radar_scan(DEV_STATE);
	v = R32(REG_RADAR_WRITE);
	R32(RADAR_WRITE) = v;
	R32(REG_RADAR_READ) = v;
	R32(RADAR_LAST_LOOK) = R32(CLOCK_US);
	cb = R32(RADAR_CALLBACK);
	if (cb != 0)
		STOCK(cb, g1_t)(r);
	return r;
}

/* ------------------------------------------------------------------ 0x28E58 */
/* stock 0x28E58: the beacon of the interface n has left: its TIM, then its next beacon are made. Returns 0. */
uint32_t os_beacon_next(uint32_t n)
{
	os_tim_build(R32(BSS_TABLE) + (n << 6), R32(BCN_TIMS) + (n << 8), n);
	return os_beacon_now(n);
}

/* ------------------------------------------------------------------ 0x29070 */
/* stock 0x29070 (a, n): when the stock comparison 0x44230(a, BOARD_ADDR, 6) returns 0 the byte +0x20 of the block pointed to by the word +0x2C of the
 * record STA_ROWS + 66816 * n (0x100 * 261 * n) is set to 0xFF; then os_hash_find_masked(1, a) is the result, its byte +0x20 set to 0xFF
 * when it is not 0. */
uint32_t os_key_mark_cmd(uint32_t a, uint32_t n)
{
	uint32_t r, q;

	r = os_memcmp_lib((const uint8_t *)(uintptr_t)(a), (const uint8_t *)(uintptr_t)(BOARD_STATE), 6);
	if (r == 0) {
		q = R32(R32(STA_ROWS) + (261 * n << 8) + 0x2C);
		R8(q + STN_KEY) = 0xFF;
	}
	r = os_hash_find_masked(1, (const uint16_t *)(uintptr_t)a);
	if (r != 0)
		R8(r + STN_KEY) = 0xFF;
	return r;
}

/* ------------------------------------------------------------------ 0x2B344 */
/* stock 0x2B344: the stamp that the frames received from now on carry (RXF_STAMP): its 28 low bits become `bits` (0 = no change) and its 4 high ones go up by one, so that
 * os_rx_task sees the change behind the frames received before.  quota (QUO) becomes, at that place, what the host asks of the frames that are for nobody; 0, or the quota in
 * force, is no change.  The host gets the record 6 with the new stamp.  Returns that of os_acnt_note_word, or the stamp when nothing changes. */
uint32_t os_rx_stamp_set(uint32_t bits, uint32_t quota)
{
	uint32_t old, stamp, irq, cur, now;

	if (quota != 0) {
		cur = R32(QUOTA_NEXT);
		if (cur == 0)
			cur = QUOTA;
		if (os_memcmp_lib((const uint8_t *)(uintptr_t)(cur), (const uint8_t *)(uintptr_t)(quota), QUO_STAMP) == 0)
			quota = 0;
	}
	if (bits == 0) {
		stamp = R32(RX_STAMP);
	} else {
		old = R32(RX_STAMP);
		stamp = (bits & ~0xF0000000u) | (old & 0xF0000000u);
	}
	if (R32(RX_STAMP) == stamp && quota == 0)
		return stamp;
	old = stamp + 0x10000000;
	irq = cpsr_read();
	cpsr_write_c(irq | 0xC0);
	R32(RX_STAMP) = old;
	if (quota != 0) {
		now = R32(REG_CLOCK_FREE);
		R32(quota + QUO_STAMP) = old;
		R32(quota + QUO_TIME) = now;
		R32(QUOTA_NEXT) = quota;
	}
	cpsr_write_c(irq);
	return os_acnt_note_word(6, old);
}

/* ------------------------------------------------------------------ 0x39E60 */
/* stock 0x39E60: the three bits v of the HT protection (IE_HT_PROTECTION) go to the elements of the interface n if they are not those put last. Returns
 * BSS_PARAMS(n), or the address of the elements
 * when nothing changes, as the stock. */
uint32_t os_ht_protection_set(uint32_t n, uint32_t v)
{
	uint32_t r = BEL_SIZE * n + R32(BCN_ELEMENTS);

	if (R32(BCN_HT_PROTECTION) == v)
		return r;
	os_ht_patch(r + BEL_HT, v);
	r = BSS_PARAMS(n);
	R32(BCN_CHANGED + 4 * n) = r;
	R32(BCN_HT_PROTECTION) = v;
	return r;
}

/* ------------------------------------------------------------------ 0x3C928 */
/* stock 0x3C928: the station n leaves: its record (ASSOC) is emptied; if it could be in a MU group it leaves the stations to be sounded too (os_mu_station_drop).
 * Returns 2. */
uint32_t os_sta_record_clear(uint32_t unused, uint32_t n)
{
	uint32_t q = STA(n), o;

	(void)unused;
	if ((R8(q + ASSOC_VHT_MU) & 0x10) != 0) {
		o = 0x1E00 + 480 * n;
		((g2_t)os_mu_station_drop)(R32(STA_NODES) + o, o);
	}
	R16(q + ASSOC_AID) = 0;
	R8(q + ASSOC_HT) = 0;
	R8(q + ASSOC_STATE) = 0;
	R16(q + ASSOC_ID) = 0;
	R32(q + ASSOC_STA) = 0;
	os_memset_std((uint8_t *)(q + ASSOC_HT_ELEMENT), 0, 28);
	os_memset_std((uint8_t *)(q + ASSOC_VHT_ELEMENT), 0, 14);
	return 2;
}

/* ------------------------------------------------------------------ 0x3CF74 */
/* stock 0x3CF74: the rates of every associated station are worked out again (os_rate_station_reset), interrupts masked for each one: for one stream when it saves power
 * with one chain. Returns what the stock leaves in r0. */
uint32_t os_rate_stations_reset(void)
{
	uint32_t i, q, r = 0, o, f;

	for (i = 0; i < 0x13C; i++) {
		q = STA(i);
		r = R16(q + ASSOC_AID);
		if (r == 0 || r == 0xFFFF)
			continue;
		r = R16(q + ASSOC_NUMBER);
		o = cpsr_read();
		cpsr_write_c(o | 0xC0);
		f = R8(q + ASSOC_PEER + PEER_HT_CAPS) & 0xC;
		r = os_rate_station_reset(r, f != 0);
		cpsr_write_c(o);
	}
	return r;
}

/* ------------------------------------------------------------------ 0xE358 */
/* stock 0xE358: the memory block of 0x420 bytes from the stock service 0x2478(0x420, 0, "hostcmd") is stored in the word HOST_CMD_BUFFER; when it is 0 the
 * error 0x1070("hostcmd", 1) / 0x16C exit is taken.  Returns the block (or the stock fatal-error result). */
uint32_t os_hostcmd_buf(void)
{
	uint32_t r = os_alloc_pool0(0x420, 0, (const uint8_t *)0xE394);

	R32(HOST_CMD_BUFFER) = r;
	if (r != 0)
		return r;
	r = os_trace(0xE394, 1);
	return STOCK(AT_GIVE_UP, g2_t)(r, 1);
}

/* ------------------------------------------------------------------ 0x19760 */
/* stock 0x19760 (record p, q): when the halfword +0xA of p is above 1 the bit 1 of the bank register 0xDD is cleared; the bit 4 of the registers
 * 0xA1F + 0x100 * k (k = 0..3) is set, os_bank_setup() runs, the stock service 0x191C4(p, 0, CAL_OFFSETS + 32 * word +0xE8 + 8 * q) and
 * 0x191C4(p, 1, CAL_OFFSETS_2 + ...) too, the bit 4 of the four registers is cleared again and the word OFFSETS_KNOWN is set.  Returns 0. */
uint32_t os_bank_mode(uint32_t p, uint32_t q)
{
	uint32_t k, a;

	if (R16(p + DEV_REVISION) > 1)
		os_bank_write(0xDD, os_bank_read(0xDD) & 0xFD);
	for (k = 0; k < 4; k++) {
		a = ((k << 8) + 0xA00) | 0x1F;
		os_reg_write(a, os_reg_read(a) | 0x10);
	}
	os_bank_setup();
	os_capture(p, 0, (uint16_t *)(uintptr_t)(CAL_OFFSETS + 32 * R32(p + DEV_BAND) + 8 * q));
	os_capture(p, 1, (uint16_t *)(uintptr_t)(CAL_OFFSETS_2 + 32 * R32(p + DEV_BAND) + 8 * q));
	for (k = 0; k < 4; k++) {
		a = ((k << 8) + 0xA00) | 0x1F;
		os_reg_write(a, os_reg_read(a) & 0xEF);
	}
	R32(OFFSETS_KNOWN) = 1;
	return 0;
}

/* ------------------------------------------------------------------ 0x3F344 */
/* stock 0x3F344: the block of 0x6A0 bytes (aligned 8) from the stock service 0x23A8 goes to the word HOST_BLOB and, when it exists, is zeroed (tail call
 * of the stock memset: its r0 is the address of the last byte).  Returns that address, 0 without a block. */
uint32_t os_power_codes_memory_get(void)
{
	uint32_t b = os_alloc_pool1(0x6A0, 8);

	R32(HOST_BLOB) = b;
	if (b == 0)
		return 0;
	os_memset_std((uint8_t *)b, 0, 0x6A0);
	return b + 0x69F;
}

/* ------------------------------------------------------------------ 0x3B038 */
/* stock 0x3B038: the memory of the beacons of the 16 interfaces, given to the MAC (REG_BEACON_MEMORY). Returns MAC_REGS. When there is not enough of it, the stock
 * leaves by its error exit
 * (0x1070("txbcnbuf or TrafficMap ..", 1), 0x16C). */
uint32_t os_beacon_memory_get(void)
{
	uint32_t a, r;

	if (R32(BCN_SLOTS_LOW) != 0)	/* written last, when nothing was missing */
		return MAC_REGS;
	R32(BCN_SLOTS) = os_alloc_pool1(16 * BCN_SLOT_SIZE, 0);
	R32(BCN_NOT_USED) = os_alloc_pool1(0xFB0, 0);
	R32(BCN_TIMS) = os_alloc_pool1(16 * TIM_SIZE, 0);
	R32(BCN_ELEMENTS) = os_alloc_pool1(16 * BEL_SIZE, 0);
	R32(BCN_LAST_ELEMENT) = os_alloc_pool1(16 * XEL_SIZE, 0);
	r = os_alloc_pool1(16 * 253, 0);
	R32(BCN_LAST_ELEMENT_PRB) = r;
	a = R32(BCN_SLOTS);
	if (a != 0 && R32(BCN_NOT_USED) != 0 && R32(BCN_TIMS) != 0 && R32(BCN_LAST_ELEMENT) != 0 && r != 0 &&
	    R32(BCN_ELEMENTS) != 0) {
		R32(BCN_SLOTS_LOW) = a;
		R32(BCN_SLOTS_HIGH) = a + 8 * BCN_SLOT_SIZE;
		R32(BCN_FRAME_0) = a + BCN_SLOT_FRAME;
		R32(REG_BEACON_MEMORY) = a;
		return MAC_REGS;
	}
	r = os_trace(0x3B128, 1);
	return STOCK(AT_GIVE_UP, g2_t)(r, 1);
}

/* ------------------------------------------------------------------ 0xD4800780 */
/* stock 0xD4800780 (D48 image, a, b, c): the word CAL_RATE_CODE = b; the base a is 0x96E (b = 0xE), 0x967 (b < 0xE and a = 0), 0x1388 (b <= 0x10 and
 * a = 1, or b < 0xB6) and else by b: 0xF61 (0xC9..0xD2), 0xF32 (0xD3..0xDB), 0xF0A (0xDC..0xE2), 0xFA0.  v = 5 * b + a goes to the word +0x10 and the
 * halfword +4; the record i = 0..6 (os_rec_get(i, buf, c)) is the answer when its two halfwords bracket v.  Returns i, 0xFF when none. */
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t v, i;
	uint8_t buf[0x18] __attribute__((aligned(4)));

	R32(CAL_RATE_CODE) = b;
	if (b == 0xE)
		a = 0x96E;
	else if (b < 0xE && a == 0)
		a = 0x967;
	else if (b <= 0x10 && a == 1)
		a = 0x1388;
	else if (b < 0xB6)
		a = 0x1388;
	else if (b - 0xC9 <= 9)
		a = 0xF61;
	else if (b - 0xD3 <= 8)
		a = 0xF32;
	else if (b - 0xDC <= 6)
		a = 0xF0A;
	else
		a = 0xFA0;
	v = 5 * b + a;
	R32(CAL_LIMIT) = v;
	R16(CHAN_BYTES + 4) = (uint16_t)v;
	for (i = 0; i < 7; i++) {
		if (os_rec_get(i, (uint32_t)(uintptr_t)buf, c) == 0)
			continue;
		if (*(volatile uint16_t *)buf > v)
			continue;
		if (v > *(volatile uint16_t *)(buf + 2))
			continue;
		return i;
	}
	return 0xFF;
}

/* ------------------------------------------------------------------ 0x41C90 */
/* stock 0x41C90: the rate control record p (RCT) of the station a is set up from nothing, d = 1 for the one of its MU group: its list of RATE_LISTS is
 * cleared and its rates are worked out (os_rate_record_plan, c = 0: for one stream). Returns 1. */
uint32_t os_rate_record_init(uint32_t p, uint32_t a, uint32_t c, uint32_t d)
{
	uint32_t list = R32(RATE_LISTS) + (a << 7) + (d != 0 ? 8 * RCE_SIZE : 0);

	os_memset_std((uint8_t *)(uintptr_t)list, 0, 8 * RCE_SIZE);
	rate_record_new(p, a);
	R8(p + RCT_MU) = (uint8_t)d;
	os_rate_record_plan(p, c);
	rate_failures_clear(p);
	return 1;
}
