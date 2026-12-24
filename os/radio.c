/* radio.c - the RF part: set-up, modes, pins, microcode */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "open_calls.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD480BB24, 11 B: the string "0x00000000" given to strtol */
const uint8_t hex_zero_d480bb24[11] NAMED(0xD480BB24) = {
	0x30, 0x78, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x00
};

/* ------------------------------------------------------------------ 0xF064 */
/* stock 0xF064 (dst d): d - CODE_TABLE is the halfword distance k; when 0 < k < 0x20 (d overlaps the table CODE_TABLE inside its first 0x40 bytes) the 32 halfwords
 * of the table are copied to d one by one, upwards (the stock does not use a memmove), and d is the result; else the stock Thumb copy 0xD480A678 (through
 * the veneer 0x44160) copies 0x40 bytes from the table to d and its result is returned (a tail call). */
uint32_t os_code_table_get(uint32_t d)
{
	int32_t k = (int32_t)(d - CODE_TABLE) >> 1;
	uint32_t i;

	if (k > 0 && k < 0x20) {
		for (i = 0; i < 32; i++)
			R16(d + 2 * i) = R16(CODE_TABLE + 2 * i);
		return d;
	}
	return os_memmove_lib((uint8_t *)(uintptr_t)(d), (const uint8_t *)(uintptr_t)(CODE_TABLE), 0x40);
}

/* ------------------------------------------------------------------ 0x192C */
/* stock 0x192C (p = INF): the mailbox command 6: what the firmware and the board are. The number of the version is read in VERSION_TEXT as hexadecimal digits. Returns the
 * end of the last copy, less one: what the stock leaves in r0. */
uint32_t os_cmd_firmware_info(uint8_t *p)
{
	uint32_t q = (uint32_t)(uintptr_t)p;

	R8(q + INF_VERSION) = 4;
	R8(q + INF_VERSION_1) = 0x18;
	R8(q + INF_VERSION_2) = 1;
	R32(q + INF_NUMBER) = os_strtol((const uint8_t *)(uintptr_t)(VERSION_TEXT), (uint32_t *)(uintptr_t)(0), 0x10);
	R16(q + INF_CHIP) = R16(BOARD_CHIP);
	R8(q + INF_REVISION) = R8(BOARD_CHIP_REVISION);
	R32(q + INF_ONE_10) = R8(BOARD_ONE_10);
	R8(q + INF_ONE_7) = R8(BOARD_ONE_7);
	R32(q + INF_KIND) = R32(BOARD_KIND_COPY);
	R8(q + INF_BAND) = R8(BOARD_BAND);
	R8(q + INF_FLASH_BITS) = R8(BOARD_FLASH_BITS);
	R16(q + INF_REGION) = R16(BOARD_REGION);
	R32(q + INF_MAC_BLOCK) = os_const_mac_block() + 0x3FFFFF00;
	R32(q + INF_226) = os_const_226();
	R32(q + INF_3C) = 0x19533;
	R16(q + INF_REGION_2) = R16(CFG_REGION_2);
	R32(q + INF_FLASH_BIT_2) = R8(BOARD_FLASH_BIT_2);
	os_memcpy(p + INF_ADDR, (const uint8_t *)BOARD_STATE, 6);
	os_memcpy(p + INF_TEXT_390, (const uint8_t *)(CFG_TEXT_390), 0xC);
	os_memcpy(p + INF_TEXT_39C, (const uint8_t *)(CFG_TEXT_39C), 0x14);
	os_memcpy(p + INF_TEXT_3B0, (const uint8_t *)(CFG_TEXT_3B0), 4);
	return q + 0x33;
}

/* ---- 0xD408, the radio blocks gated and started again */

uint32_t os_rx_enable(uint32_t x);
void os_spin(void);
void os_tx_reset(void);

typedef uint32_t (*rom1_t)(uint32_t);
typedef uint32_t (*rom8_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);


#define WAKE_NAME	0xC33Cu
#define WAKE_TICKS	0x419u

static void regs_stop(uint32_t all)
{
	uint32_t n = 10000;

	if (all != 0) {
		R32(REG_TX_CTRL) &= ~0x10000u;
		R32(REG_IRQ_MASK_A) &= ~0x80000u;
	}
	os_rx_enable(0);
	R32(TIMER_ON_KEPT) = R32(REG_TIMER_ON);
	R32(REG_TIMER_ON) &= ~1u;
	R32(REG_CTRL) |= 0x30;
	R32(REG_CTRL_BAND) |= 0x10000;
	R32(REG_CTRL_BAND) |= 0x500000;
	R32(REG_CTRL_BAND) &= ~0x280000u;
	R32(REG_CTRL_BAND) |= 0x70000;
	while ((R32(REG_BUSY) & 0x10000000) != 0 && n-- != 0)
		os_spin();
}

static void regs_start(uint32_t all)
{
	R32(REG_CTRL) &= ~0x30u;
	R32(REG_CTRL_BAND) &= ~0x70000u;
	R32(REG_CTRL_BAND) |= 0x280000;
	R32(REG_CTRL_BAND) &= ~0x500000u;
	R32(REG_CTRL_BAND) &= ~0x10000u;
	R32(REG_TIMER_ON) = R32(TIMER_ON_KEPT);
	os_rx_enable(1);
	if (all != 0) {
		R32(REG_TX_CTRL) |= 0x10000;
		R32(REG_IRQ_MASK_A) |= 0x80000;
		os_tx_reset();
	}
}

/* stock 0xD408 (stop, all): stop != 0: the periodic timer WAKE_TIMER is deactivated if it is active, the blocks are gated and the end of the activity (bit 28 of
 * SYS_8D8) waited for, 10000 short waits at most, no error reported.  stop = 0: the blocks are started again, in the reverse order, then the timer is
 * created at its first use (period 0x419 ticks, not started) and activated.  all != 0: two more blocks are included, and the transmitter is reset after the start. */
void os_radio_gate(uint32_t stop, uint32_t all)
{
	if (stop != 0) {
		if (R32(WAKE_TIMER_MADE) != 0 && R32(WAKE_TIMER_ON) != 0) {
			ROM_TX(ROM_TIMER_DEACTIVATE, rom1_t)(WAKE_TIMER);
			R32(WAKE_TIMER_ON) = 0;
		}
		regs_stop(all);
		return;
	}
	regs_start(all);
	if (R32(WAKE_TIMER_MADE) == 0) {
		ROM_TX(ROM_TIMER_CREATE, rom8_t)(WAKE_TIMER, WAKE_NAME, AT_TEMP_PERIOD, 0, WAKE_TICKS, WAKE_TICKS, 1, 0x30);
		R32(WAKE_TIMER_MADE) = 1;
	}
	if (R32(WAKE_TIMER_ON) == 0) {
		ROM_TX(ROM_TIMER_ACTIVATE, rom1_t)(WAKE_TIMER);
		R32(WAKE_TIMER_ON) = 1;
	}
}

void os_cal_probe_scan(uint32_t ctx, uint32_t ch);
uint32_t os_rate_entry(uint32_t x);
uint32_t os_req_code_kind0(uint32_t x);
uint32_t os_mac_rates_set(void);

/* stock 0x1F5E4 (no argument; the stock pushes r4-fp, ip, lr: r12 is kept).  Fills the 14 per-interface rate words.  For each i: the halfword h = 0x47B04[i] gives
 * the slot word h << 8 (0x434C8); its top byte t is copied into the control word RATE_ANSWERS_READ_AT[i] (bits 16-19 = h, bits 21-22 = t, bit 26 = t bit 2, bit 27
 * = t bit 3, bits
 * 23-25 cleared) and mirrored to 0x8000A100 + 4 * i.  The word 0x6FCC0[i] gets the request code 0xEDEC(i) in bits 0-5 and, under the radio mode word CUR_WIDTH
 * (5: 1B 1C 1D, 4: 1B 1C 1C, 1: 1B 1B 1B, else the code), the three upper 6-bit fields (8, 16, 24); with h < 5 those fields all take the fourth value (1F, or the code
 * in the else case).  It is mirrored to 0x8000B040 + 4 * i.  Then 0x38C4 and the radio timing words run; returns 1. */
#define RATE_TAB (RATE_ANSWERS_READ_AT + 0x38)
#define HALF_TAB 0x47B04u
#define RADIO_MODE (CUR_WIDTH)
#define MIRROR_CTRL (MAC_REGS + 0x100)
#define MIRROR_RATE (MAC_REGS + 0x1040)
#define NIFACE 14

/* bits [pos, pos + len) of v replaced by the low bits of x */
static inline uint32_t put_bits(uint32_t v, uint32_t x, uint32_t pos, uint32_t len)
{
	uint32_t m = ((1u << len) - 1) << pos;

	return (v & ~m) | (x << pos & m);
}

uint32_t os_answer_rates_write(void) __attribute__((used, noinline));
uint32_t os_answer_rates_write(void)
{
	uint32_t i;

	for (i = 0; i < NIFACE; i++) {
		uint32_t ctrl = RATE_ANSWERS_READ_AT + 4 * i, rate = RATE_TAB + 4 * i;
		uint32_t h = R16(HALF_TAB + 2 * i), t, v, code, mode, f1, f2, f3, f4;

		R32(ctrl) = put_bits(R32(ctrl), h, 16, 4) & ~0x3800000u;
		t = R32(os_rate_entry(h << 8)) >> 24;
		v = put_bits(R32(ctrl), t, 21, 2);
		R32(ctrl) = v;
		v = t & 4 ? v | 0x4000000 : v & ~0x4000000u;
		R32(ctrl) = v;
		v = t & 8 ? v | 0x8000000 : v & ~0x8000000u;
		R32(ctrl) = v;
		R32(MIRROR_CTRL + 4 * i) = v;

		code = os_req_code_kind0(i);
		v = put_bits(R32(rate), code, 0, 6);
		R32(rate) = v;
		mode = R32(RADIO_MODE);
		code = v & 0x3F;
		if (mode == 5) {
			f1 = 0x1D; f2 = 0x1C; f3 = 0x1B; f4 = 0x1F;
		} else if (mode == 4) {
			f1 = f2 = 0x1C; f3 = 0x1B; f4 = 0x1F;
		} else if (mode == 1) {
			f1 = f2 = f3 = 0x1B; f4 = 0x1F;
		} else {
			f1 = f2 = f3 = f4 = code;
		}
		if (h < 5)
			f1 = f2 = f3 = f4;
		v = put_bits(put_bits(put_bits(v, f3, 8, 6), f2, 16, 6), f1, 24, 6);
		R32(rate) = v;
		R32(MIRROR_RATE + 4 * i) = v;
	}
	os_mac_rates_set();
	os_chan_words();
	return 1;
}

#define CHAIN_MASK_ALL 0xF

uint32_t os_mu_rates_plan(uint32_t p, uint32_t b, uint32_t c);
uint32_t os_rates_plan(uint32_t p, uint32_t m);
uint32_t os_rate_trial_restart(uint32_t *p);
uint32_t os_tx_chains(void);

/* stock 0x41B40: the rates of the record p (RCT) are worked out again, for the chains in use (four count as three), or for one stream when full = 0:
 * os_mu_rates_plan for a MU group, os_rates_plan otherwise. Then its trial starts anew (os_rate_trial_restart). Returns 1. */
uint32_t os_rate_record_plan(uint32_t p, uint32_t full)
{
	uint32_t mask = os_tx_chains(), n = 0;

	if (mask == CHAIN_MASK_ALL)
		mask = 7;
	for (; mask; mask &= mask - 1)
		n++;
	if (!full)
		n = 1;
	R32(RATE_SETUP) = 1;
	if (R8(p + RCT_MU))
		os_mu_rates_plan(p, n & 0xFFFF, 0);
	else
		os_rates_plan(p, n & 0xFFFF);
	os_rate_trial_restart((uint32_t *)(uintptr_t)p);
	R32(RATE_SETUP) = 0;
	return 1;
}

uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_reg_or(uint32_t a, uint32_t b);
uint32_t os_reg_bic(uint32_t a, uint32_t b);
uint32_t os_delay(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);

#define PHY_CHAINS 4

/* read-modify-write of a MAC register word: bits in clear dropped, bits in set added */
static inline void mac_rmw(uint32_t off, uint32_t clear, uint32_t set)
{
	R32(MAC_REGS + off) = (R32(MAC_REGS + off) & ~clear) | set;
}

/* stock 0x1C108 (no argument).  Sets the MAC words 0xA300 (bit 3 cleared), 0xA924 (bit 28 set, then bit 12 cleared), 0xA824 (bits 9-10 set) and 0xA828 (bits 3-4 cleared).
 * When the word PHY_UP is non-zero the four chains are powered up too: for each chain c, the radio register 0xA10 + 0x100 * c gets bit 2; the bit 1 of 0xA03 is
 * cleared, the
 * delay 10 runs, the registers 0xA05 / 0xB05 / 0xC05 / 0xD05 are set to 0x38, the banked registers 0x288 / 0x28B / 0x28C to 0, 0, 0xC0, and the bits 4 and 1 of
 * 0xA03 are set.
 * In every case: delay 25, register 0xA05 = 0x3B.  Returns 0. */
uint32_t os_radio_init(void)
{
	uint32_t c;

	mac_rmw(0x300, 8, 0);
	mac_rmw(0x924, 0, 0x10000000);
	mac_rmw(0x924, 0x1000, 0);
	mac_rmw(0x824, 0, 0x600);
	mac_rmw(0x828, 0x18, 0);
	if (R32(PHY_UP)) {
		for (c = 0; c < PHY_CHAINS; c++) {
			uint32_t reg = 0xA10 + (c << 8);

			os_reg_write(reg, os_reg_read(reg) | 4);
		}
		os_reg_bic(0xA03, 2);
		os_delay(10);
		os_reg_write(0xA05, 0x38);
		os_reg_write(0xB05, 0x38);
		os_reg_write(0xC05, 0x38);
		os_reg_write(0xD05, 0x38);
		os_bank_write(0x288, 0);
		os_bank_write(0x28B, 0);
		os_bank_write(0x28C, 0xC0);
		os_reg_write(0xA03, os_reg_read(0xA03) | 0x10);
		os_reg_or(0xA03, 2);
	}
	os_delay(25);
	os_reg_write(0xA05, 0x3B);
	return 0;
}

uint32_t os_setup_save(void);
uint32_t os_reg_low2(uint32_t a);
uint32_t os_bank_read(uint32_t n);
void os_bank_or(uint32_t n, uint32_t v);
void os_bank_bic(uint32_t n, uint32_t v);

#define BANK_FLAGS 0x580
#define POLL_TRIES 1000

/* the radio register of the chain c: control 0xA20, status 0xA1B, ready 0xA0E, configuration 0x412C (+ 0x100 * c each) */
#define CHAIN_CTRL(c) (0xA20 + 0x100 * (c))
#define CHAIN_STATUS(c) (0xA1B + 0x100 * (c))
#define CHAIN_READY(c) (0xA0E + 0x100 * (c))
#define CHAIN_CFG(c) (0x412C + 0x100 * (c))

/* bit set in a banked register */
static inline void bank_set(uint32_t n, uint32_t bit)
{
	os_bank_write(n, os_bank_read(n) | bit);
}

/* strobe the control bit of a chain and wait for the status bit, without a limit, then release the control bit */
static inline void chain_pulse(uint32_t c, uint32_t bit)
{
	os_reg_or(CHAIN_CTRL(c), bit);
	while (!(os_reg_read(CHAIN_STATUS(c)) & bit))
		;
	os_reg_bic(CHAIN_CTRL(c), bit);
}

/* the same wait, at most POLL_TRIES + 1 reads of the status */
static inline void chain_pulse_bounded(uint32_t c, uint32_t bit)
{
	uint32_t tries = 0;

	os_reg_or(CHAIN_CTRL(c), bit);
	while (!(os_reg_read(CHAIN_STATUS(c)) & bit) && tries++ < POLL_TRIES)
		;
	os_reg_bic(CHAIN_CTRL(c), bit);
}

/* stock 0x1C244 (p = the radio context, r0).  Calibration of the four radio chains: the setup is saved (0x1381C), the MAC words 0xA710 (bits 10-17 = 0xBA) and 0xA7E0 (low
 * nibble 0xE) are set, 0x1C108 runs, the banked registers 0x451 / 0x80 / 0xDD get bits 0x38 / 0xC0 / 0x02, 0xA924 is set to 0x00F100F1, every chain waits for bit 3 of its
 * ready register.  Then, with the bank flags 0x580 (saved first, restored at the end): bit 0x80 set, each chain strobes bit 0x10 of its control register (waiting at
 * most 1001 reads for the status bit); the flag 0x80 is set when the halfword +0xA of p is above 1, else cleared; delay 2; each chain's bit 6 of 0x4x13 is set and
 * the stock 0x148A8(p, chain) runs; flag 0x40 set; the strobe again with bit 0x20; the flag 0x40 set when the halfword is above 1, else cleared.  Last, for the control bit
 * 0x80 and then 0x40, each chain has its configuration register 0x4x2C driven through the field 0x30 (0x10, 0x20, 0x30) with an unbounded strobe after each.  Returns 0. */
uint32_t os_radio_calib(uint32_t p)
{
	uint32_t saved, c, bit, step;

	os_setup_save();
	os_reg_low2(3);
	mac_rmw(0x710, 0x3FC00, 0x2E800);
	mac_rmw(0x7E0, 0xF, 0xE);
	os_radio_init();
	bank_set(0x451, 0x38);
	bank_set(0x80, 0xC0);
	bank_set(0xDD, 2);
	R32(REG_RADIO_CTRL_3) = 0x00F100F1;
	for (c = 0; c < PHY_CHAINS; c++)
		while (!(os_reg_read(CHAIN_READY(c)) & 8))
			;

	saved = os_bank_read(BANK_FLAGS);
	os_bank_or(BANK_FLAGS, 0x80);
	for (c = 0; c < PHY_CHAINS; c++)
		chain_pulse_bounded(c, 0x10);
	if (R16(p + DEV_REVISION) > 1)
		os_bank_or(BANK_FLAGS, 0x80);
	else
		os_bank_bic(BANK_FLAGS, 0x80);
	os_delay(2);
	for (c = 0; c < PHY_CHAINS; c++) {
		os_reg_or(0x4013 | (0x100 + (c << 8)), 0x40);
		os_cal_probe_scan(p, c);
	}
	os_bank_or(BANK_FLAGS, 0x40);
	for (c = 0; c < PHY_CHAINS; c++)
		chain_pulse_bounded(c, 0x20);
	if (R16(p + DEV_REVISION) > 1)
		os_bank_or(BANK_FLAGS, 0x40);
	else
		os_bank_bic(BANK_FLAGS, 0x40);

	for (bit = 0x80; bit >= 0x40; bit >>= 1) {
		for (c = 0; c < PHY_CHAINS; c++) {
			for (step = 0x10; step <= 0x30; step += 0x10) {
				if (step != 0x30)
					os_reg_bic(CHAIN_CFG(c), 0x30);
				os_reg_or(CHAIN_CFG(c), step);
				chain_pulse(c, bit);
			}
		}
	}
	os_bank_write(BANK_FLAGS, saved);
	return 0;
}

/* ---- 0x117FC (phase sets) and the three states of the power pins 0x1D410, 0x1D47C, 0x1D4B8 */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x46944, 12 B: pairs of bytes, the first one the column */
const uint8_t chan_map_46944[12] NAMED(0x46944) = {
	0x02, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x00, 0x05, 0x00
};

#define CHAN_MAP	0x46944u	/* pairs of bytes, the first one the column */

/* stock 0x117FC (record, out, map): the words of the column of map in the three rows of the record (0 for a word not valid or a record past 6) spread in eight bytes:
 * the bits 19, the bits 10..17 of each, the bits 9, the low byte of each.  Returns 1. */
uint32_t os_phase_sets(uint32_t rec, uint8_t *out, uint32_t map)
{
	const uint32_t col = R8(CHAN_MAP + 2 * map);
	uint32_t w[3], i;

	for (i = 0; i < 3; i++) {
		uint32_t p = CAL_4A + 0x40 * rec + 0x10 * i + 4 * col;

		w[i] = 0;
		if (rec < 7 && (R8(CAL_4A + 0x1C0 + 4 * i + col) >> rec & 1) != 0)
			w[i] = R8(p) | R8(p + 1) << 8 | R8(p + 2) << 16 | (uint32_t)R8(p + 3) << 24;
	}
	out[0] = (w[0] >> 19 & 1) | (w[1] >> 19 & 1) << 1 | (w[2] >> 19 & 1) << 2;
	out[4] = (w[0] >> 9 & 1) | (w[1] >> 9 & 1) << 1 | (w[2] >> 9 & 1) << 2;
	for (i = 0; i < 3; i++) {
		out[1 + i] = w[i] >> 10;
		out[5 + i] = w[i];
	}
	return 1;
}

/* stock 0x1D410 (): the power pins at the start, state 1 */
void os_pins_start(void)
{
	uint32_t sel = R16(PIN_REGS + 0x30);

	R32(REG_PINS_IN) &= ~0x800u;
	R8(ONCE_DONE) = 1;
	R32(REG_PINS_MODE) &= ~0xC0u;
	R32(PIN_REGS + 0x50) |= 0x10;
	R32(PIN_REGS + 0x40) &= ~0xF000u;
	R16(PIN_REGS + 0x30) = (sel & ~0xF000u) | 0x4000;
}

/* stock 0x1D47C (): the pins off, unless they are */
void os_pins_off(void)
{
	if (R8(ONCE_DONE) == 0)
		return;
	R32(REG_PINS_MODE) &= ~0xC0u;
	R32(REG_PINS_IN) |= 0x800;
	R8(ONCE_DONE) = 0;
}

/* stock 0x1D4B8 (): the pins in the state 2, unless they are */
void os_pins_low(void)
{
	if (R8(ONCE_DONE) == 2)
		return;
	R16(REG_PINS_MODE) = (R16(REG_PINS_MODE) & ~0xC0u) | 0x40;
	R32(REG_PINS_IN) &= ~0x800u;
	R32(REG_PINS_OUT) &= ~0x800u;
	R8(ONCE_DONE) = 2;
}

uint32_t os_timing(int32_t a);
uint32_t os_reg_table_play(const volatile uint16_t *t);

/* stock 0x58D4 (p): the timing of the halfword p + 4 */
uint32_t os_cmd_timing(const uint8_t *p)
{
	return os_timing(*(const volatile uint16_t *)(p + 4));
}

/* stock 0xBE20: plays the register table LIST_RADIO */
uint32_t os_reg_table_radio(void)
{
	return os_reg_table_play((const volatile uint16_t *)(uintptr_t)LIST_RADIO);
}

/* ---- the RF register sequence 0xCD5C */

/* ------------------------------------------------------------------ 0xCD5C */
#define RA (RADIO_REGS + 0x10B0)
#define RB (RA + 0x10)
#define RC (RADIO_REGS + 0x11F8)
#define RD (RADIO_REGS + 0x1210)
#define RE (RADIO_REGS + 0x18E4)
#define RF (RADIO_REGS + 0x11FC)

/* stock 0xCD5C (a, b, t): control block RADIO_IO: the word +0x10 (read enable) makes every register read below real (else it reads as 0), the word +0xC
 * (write enable) lets the writes happen.  Saves the bytes of the registers 0xA00050B0 / 0xA00050C0 (masked 0xFF), writes (their first, masked
 * without bits 0xC0, | 0x40) and 0x92, ORs 0x20 in 0xA00051F8 and 1 in 0xA0005210, merges b into the low 5 bits of 0xA00051F8, a << 5 into 0xA00058E4
 * (bits 5 / 6 kept clear), then fills the 6 triples of words from 0xA00050B0 & (0xA00050B0 >> 15 arithmetic) + 4 * 0x46C: t[i] bits 23..16 / 15..8 /
 * 7..0 (zeros when t is 0); sets bit 6 of 0xA00051F8, waits os_delay(1), then (read enable off: never) polls bit 7 of 0xA00051FC, clears bit 6
 * of 0xA00051F8 and bit 0 of 0xA0005210, restores the two saved registers and clears bit 5 of 0xA00051F8; returns that byte. */
uint32_t os_rf_cfg(uint32_t a, uint32_t b, const uint32_t *t)
{
	uint32_t rd = R32(IO_READ_ON), wr, r7 = 0, r6 = 0, ip = 0, r5, sb, sl, lr, k, i, w;
	uint32_t tab = RA & (uint32_t)((int32_t)RA >> 15);
	uint32_t tp = (uint32_t)(uintptr_t)t;

	if (rd) {
		r7 = R32(RA) & 0xFF;
		r6 = R32(RB) & 0xFF;
		ip = R32(RA) & 0xFF;
	}
	ip &= ~0xC0u;
	r5 = ip | 0x40;
	wr = R32(IO_WRITE_ON);
	if (wr)
		R32(RA) = r5;
	if (wr)
		R32(RB) = 0x92;
	sb = rd ? R32(RC) & 0xFF : 0;
	sb |= 0x20;
	if (wr)
		R32(RC) = sb;
	sl = rd ? R32(RD) & 0xFF : 0;
	sl |= 1;
	if (wr)
		R32(RD) = sl;
	sl = rd ? R32(RC) & 0xFF : 0;
	sl &= ~0x1Fu;
	b |= sl;
	if (wr)
		R32(RC) = b;
	lr = rd ? R32(RE) & 0xFF : 0;
	lr &= ~0x60u;
	a = (a << 5) | lr;
	if (wr)
		R32(RE) = a;
	for (i = 0, k = 0x46C; i < 6; i++, k += 3) {
		if (tp == 0) {
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * k) = 0;
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * (k + 1)) = 0;
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * (k + 2)) = 0;
		} else {
			w = R32(tp + 4 * i);
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * k) = (w >> 16) & 0xFF;
			w = R32(tp + 4 * i);
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * (k + 1)) = (w >> 8) & 0xFF;
			w = R32(tp + 4 * i) & 0xFF;
			if (R32(IO_WRITE_ON))
				R32(tab + 4 * (k + 2)) = w;
		}
	}
	a = rd ? R32(RC) & 0xFF : 0;
	a |= 0x40;
	if (R32(IO_WRITE_ON))
		R32(RC) = a;
	os_delay(1);
	rd = R32(IO_READ_ON);
	for (;;) {
		if (rd != 0 && (R32(RF) & 0x80))
			break;
	}
	a = R32(RC) & 0xFF;
	wr = R32(IO_WRITE_ON);
	a &= ~0x40u;
	if (wr)
		R32(RC) = a;
	a = R32(RD) & 0xFF;
	a &= ~1u;
	if (wr)
		R32(RD) = a;
	if (wr)
		R32(RA) = r7;
	if (wr)
		R32(RB) = r6;
	a = R32(RC) & 0xFF;
	a &= ~0x20u;
	if (wr)
		R32(RC) = a;
	return a;
}

/* ---- the RF byte-register mode switch 0xCF9C */

#define P_C0 (RADIO_REGS + 0x10C0)
#define P_48 (RADIO_REGS + 0x1148)
#define P_214 (RADIO_REGS + 0x1214)
#define P_B8 (RADIO_REGS + 0x10B8)
#define P_B4 (P_B8 - 4)
#define P_E8 (P_B8 + 0x830)
#define P_EC (RADIO_REGS + 0x18EC)
#define P_1F8 (RADIO_REGS + 0x11F8)
#define P_B0 (P_1F8 - 0x148)
#define P_A7C (RADIO_REGS + 0x1A7C)

#define RDB_ON(p) (rd ? R32(p) & 0xFF : 0)

/* the radio is ready for a command of os_rf_mode. IO_READ_ON is the read enable (a register reads as 0 without it), IO_WRITE_ON the write enable. */
static inline void rf_ready(uint32_t rd, uint32_t wr)
{
	uint32_t v = RDB_ON(P_C0) & ~0x20u;

	if (wr)
		R32(P_C0) = v;
	v = RDB_ON(P_48) & ~4u;
	if (wr)
		R32(P_48) = v;
	v = RDB_ON(P_214) | 0x20;
	if (wr)
		R32(P_214) = v;
}

/* the mode 1 of os_rf_mode: the 32 bits are set in the byte registers P_B8, P_B4, P_EC, P_E8 (low to high), which are read back for nothing */
void os_rf_bits_on(uint32_t bits)
{
	static const uint32_t reg[4] = {P_B8, P_B4, P_EC, P_E8};
	uint32_t rd = R32(IO_READ_ON), wr = R32(IO_WRITE_ON), v;
	int i;

	rf_ready(rd, wr);
	for (i = 0; i < 4; i++) {
		v = RDB_ON(reg[i]) | (bits >> 8 * i & 0xFF);
		if (wr)
			R32(reg[i]) = v;
	}
	if (rd)
		for (i = 3; i >= 0; i--)
			(void)R32(reg[i]);
}

/* stock 0xCF9C (m, a, b, c): the block RADIO_IO word +0x10 is the read enable (a register reads as 0 without it, the byte is masked 0xFF), the word
 * +0xC (read once, right after the first register) the write enable.  Whatever m: clears bit 5 of 0xA00050C0, bit 2 of 0xA0005148, sets bit 5 of
 * 0xA0005214.  m = 1: ORs the 4 bytes of a into the byte registers 0xA00050B8 / B4 / 0xA00058EC / E8 (low to high) and reads the four back (dummy);
 * m = 2 or 3: clears them (bits of a), and for m = 3 runs os_rf_cfg(i, j, 0) + os_delay(1) for j = 0..3 with bit j of a, i = 0..3; then,
 * the 4 registers all zero (m 2 or 3), clears bit 5 of 0xA0005214; m = 9: b one of 1 / 2 / 4 / 8 (index 0..3, else returns 2) and c 1 or 2 (else
 * returns 3) select the set (c = 2) or clear (c = 1) of bit 0 of 0xA0005A7C, the index in bits 3..4 of 0xA0005148, bit 5 of 0xA00051F8 and the
 * mode bits (0x80 / 0x40) of 0xA00050B0; any other m returns 1; every other path returns 0. */
uint32_t os_rf_mode(uint32_t m, uint32_t a, uint32_t b, uint32_t c)
{
	uint32_t rd = R32(IO_READ_ON), wr = R32(IO_WRITE_ON), v, idx, i, j;

	if (m == 1) {
		os_rf_bits_on(a);
		return 0;
	}
	rf_ready(rd, wr);
	if (m == 2 || m == 3) {
		v = RDB_ON(P_B8) & ~(a & 0xFF);
		if (wr)
			R32(P_B8) = v;
		v = RDB_ON(P_B4) & ~((a >> 8) & 0xFF);
		if (wr)
			R32(P_B4) = v;
		v = RDB_ON(P_EC) & ~((a >> 16) & 0xFF);
		if (wr)
			R32(P_EC) = v;
		v = RDB_ON(P_E8) & ~(a >> 24);
		if (wr)
			R32(P_E8) = v;
		if (m == 3) {
			for (j = 0; (uint16_t)j < 4; j = (uint16_t)(j + 1)) {
				if (a & (1u << j)) {
					for (i = 0; (uint16_t)i <= 3; i = (uint16_t)(i + 1)) {
						os_rf_cfg(i, j, 0);
						os_delay(1);
					}
				}
			}
		}
		rd = R32(IO_READ_ON);
		v = RDB_ON(P_E8) << 24;
		v |= RDB_ON(P_EC) << 16;
		v |= RDB_ON(P_B4) << 8;
		v |= RDB_ON(P_B8);
		if (v != 0)
			return 0;
		v = RDB_ON(P_214);
		wr = R32(IO_WRITE_ON);
		v &= ~0x20u;
		if (wr)
			R32(P_214) = v;
		return 0;
	}
	if (m == 9) {
		if (b == 1)
			idx = 0;
		else if (b == 2)
			idx = 1;
		else if (b == 4)
			idx = 2;
		else if (b == 8)
			idx = 3;
		else
			return 2;
		if (c == 1) {
			v = RDB_ON(P_A7C) & ~1u;
			if (wr)
				R32(P_A7C) = v;
			v = RDB_ON(P_48) & ~0x18u;
			v |= idx << 3;
			if (wr)
				R32(P_48) = v;
			v = RDB_ON(P_1F8) | 0x20;
			if (wr)
				R32(P_1F8) = v;
			v = (RDB_ON(P_B0) & ~0xC0u) | 0x40;
			if (wr)
				R32(P_B0) = v;
			return 0;
		}
		if (c != 2)
			return 3;
		v = RDB_ON(P_A7C) | 1;
		if (wr)
			R32(P_A7C) = v;
		v = RDB_ON(P_48) & ~0x18u;
		v |= idx << 3;
		if (wr)
			R32(P_48) = v;
		v = RDB_ON(P_1F8) & ~0x20u;
		if (wr)
			R32(P_1F8) = v;
		v = (RDB_ON(P_B0) & ~0xC0u) | 0x80;
		if (wr)
			R32(P_B0) = v;
		return 0;
	}
	return 1;
}

/* ---- the blob upload 0xBA68 */

#define R4 (RADIO_REGS + 0x374)

/* ------------------------------------------------------------------ 0xBA68 */
/* stock 0xBA68 (no argument): clears bit 5 of SYS_REGS + 0xB0, BUS_MAPPED = 0, clears bit 3 of REG_RX_CTRL, sets bit 28 / clears bit 12 of REG_RADIO_CTRL_3,
 * sets 0x600 in REG_RADIO_CTRL and clears 0x18 in REG_RADIO_CTRL_2.  With the block RADIO_IO (read enable +0x10 makes the register reads real, write enable +0xC the
 * writes happen): 0xA0005600 = 0xD4, bits 0x38 in 0xA0004114, 0xC0 in 0xA0004200, 2 in 0xA0004374.  The registers 0x10 and 4 of os_reg_read /
 * os_reg_write get bits 4 and 1.  Then the blob at RADIO_BLOB (a little-endian 16-bit length n and n + 2 bytes) is uploaded: after the busy byte
 * BUS_BUSY bit 0 clears, bit 14 of the halfword REG_BUS_MODE is set and REG_BUS_BLOCK = 7, os_reg_write(0, n) and the 16-bit words (os_reg_write(i, w)
 * for i = 0, 2, .. while n > i, then the last word at i with the index 0), the busy byte is awaited, bit 14 is cleared and REG_BUS_BLOCK = 0.  The status
 * register 0xE is polled for bit 2; bit 1 of register 0xB set makes the result 0 (else 1).  Then bit 5 of SYS_REGS + 0xB0 is set, BUS_MAPPED = 1, bits 0x38 are
 * set in the registers 0xA05 / 0xB05 / 0xC05 / 0xD05 and bit 4 in 3, and bit 1 of 0xA0004374 is cleared (read enable: its low byte).  Returns the result. */
uint32_t os_blob_load_radio(void)
{
	uint32_t rd, wr, r1, n, i, ptr, res = 1, v, o;

	R32(SYS_REGS + 0xB0) = R32(SYS_REGS + 0xB0) & ~0x20u;
	R32(BUS_MAPPED) = 0;
	R32(REG_RX_CTRL) = R32(REG_RX_CTRL) & ~8u;
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) | 0x10000000;
	R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) & ~0x1000u;
	R32(REG_RADIO_CTRL) = R32(REG_RADIO_CTRL) | 0x600;
	R32(REG_RADIO_CTRL_2) = R32(REG_RADIO_CTRL_2) & ~0x18u;
	wr = R32(IO_WRITE_ON);
	if (wr)
		R32(RADIO_REGS + 0x1600) = 0xD4;
	rd = R32(IO_READ_ON);
	r1 = rd ? R32(RADIO_REGS + 0x114) & 0xFF : 0;
	r1 |= 0x38;
	if (wr)
		R32(RADIO_REGS + 0x114) = r1;
	r1 = rd ? R32(RADIO_REGS + 0x200) & 0xFF : 0;
	r1 |= 0xC0;
	if (wr)
		R32(RADIO_REGS + 0x200) = r1;
	r1 = rd ? R32(R4) & 0xFF : 0;
	r1 |= 2;
	if (wr)
		R32(R4) = r1;
	os_reg_write(0x10, os_reg_read(0x10) | 4);
	os_reg_write(4, os_reg_read(4) | 1);
	n = R8(RADIO_BLOB) | (R8(RADIO_BLOB + 1) << 8);
	ptr = RADIO_BLOB + 2;
	while (R8(BUS_BUSY) & 1)
		;
	R16(REG_BUS_MODE) = R16(REG_BUS_MODE) | 0x4000;
	R16(REG_BUS_BLOCK) = 7;
	os_reg_write(0, n);
	i = 0;
	if (n != 0) {
		do {
			os_reg_write(i, R8(ptr + i) | (R8(ptr + i + 1) << 8));
			i = (i + 2) & 0xFFFF;
		} while (n > i);
	}
	os_reg_write(0, R8(ptr + i) | (R8(ptr + i + 1) << 8));
	while (R8(BUS_BUSY) & 1)
		;
	R16(REG_BUS_MODE) = R16(REG_BUS_MODE) & ~0x4000u;
	R16(REG_BUS_BLOCK) = 0;
	do {
		v = os_reg_read(0xE);
	} while (!(v & 4));
	v = os_reg_read(0xB);
	o = R32(SYS_REGS + 0xB0);
	if (v & 2)
		res = 0;
	R32(SYS_REGS + 0xB0) = o | 0x20;
	R32(BUS_MAPPED) = 1;
	for (i = 0xA05; i <= 0xD05; i += 0x100)
		os_reg_write(i, os_reg_read(i) | 0x38);
	os_reg_write(3, os_reg_read(3) | 0x10);
	rd = R32(IO_READ_ON);
	v = rd ? R32(R4) : rd;
	if (rd)
		v &= 0xFF;
	wr = R32(IO_WRITE_ON);
	v &= ~2u;
	if (wr)
		R32(R4) = v;
	return res;
}

/* ------------------------------------------------------------------ 0xB3E4 */
#define BR (RADIO_REGS + 0x664)
#define BZ (RADIO_REGS + 0x6B4)

/* a byte-masked register read as the stock does it: the read enable gives the register's low byte, else 0 */
#define RDB(rd, a) ((rd) ? R32(a) & 0xFF : 0u)

/* stock 0xB3E4 (p = DEV_STATE): out of the test tone, into the mode m of the block TON; 0 = nothing to do.
 * When the tone is there, bit 12 of REG_RADIO_CTRL_3 is off while the registers of the first set (TON_REG_94 to TON_6BC) get back what they held, and bit 7 of BR is
 * cleared.
 * Then for m = 2 the second set is kept (os_tone_save) and bit 7 of BZ set; for another mode the second set gets back what it held, and bit 7 of BZ is set for m = 1 only.
 * Returns the last value of BZ: what the stock leaves in r0; it is called through a pointer. */
uint32_t os_tone_mode(uint8_t *p, uint32_t m)
{
	uint32_t s = (uint32_t)(uintptr_t)p + DEV_TONE, rd, wr, r, i, r4;

	if (R32(s + TON_ON) == 0) {
		if (R32(s + TON_MODE) == m)
			return 0;
	}
	if (R32(s + TON_ON) != 0) {
		R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) & ~0x1000u;
		if (R32(s + TON_SAVED) != 0) {
			for (i = 0; i < 16; i++)
				os_reg_write(0x1194 + 0x100 * (i & 3) + (i >> 2), R8(s + ((i >> 2) == 0 ? TON_REG_94 : (i >> 2) == 1 ? TON_REG_95 : (i >> 2) == 2 ? TON_REG_96 : TON_REG_97) + (i & 3)));
			rd = R32(IO_READ_ON);
			wr = R32(IO_WRITE_ON);
			r = RDB(rd, RADIO_REGS + 0x1D88) & 0xC0;
			if (wr)
				R32(RADIO_REGS + 0x1D88) = r | R8(s + TON_1D88);
			r = RDB(rd, RADIO_REGS + 0x1D8C) & 0xC0;
			if (wr)
				R32(RADIO_REGS + 0x1D8C) = r | R8(s + TON_1D8C);
			r = RDB(rd, RADIO_REGS + 0x1D90) & 0xC0;
			if (wr)
				R32(RADIO_REGS + 0x1D90) = r | R8(s + TON_1D90);
			r = RDB(rd, RADIO_REGS + 0x6B8) & 0xF8;
			if (wr)
				R32(RADIO_REGS + 0x6B8) = r | R8(s + TON_6B8);
			if (wr)
				R32(RADIO_REGS + 0x6BC) = R8(s + TON_6BC);
			R32(s + TON_SAVED) = 0;
		}
		rd = R32(IO_READ_ON);
		wr = R32(IO_WRITE_ON);
		r = RDB(rd, BR) & ~0x80u;
		if (wr)
			R32(BR) = r;
		if (wr)
			R32(RADIO_REGS + 0x6D0) = 0;
		if (wr)
			R32(RADIO_REGS + 0x6CC) = 0;
		r = RDB(rd, RADIO_REGS + 0x13C) & ~0x80u;
		if (wr)
			R32(RADIO_REGS + 0x13C) = r;
		R32(REG_RADIO_CTRL_3) = R32(REG_RADIO_CTRL_3) | 0x1000;
		R32(s + TON_ON) = 0;
	}
	r4 = BZ;
	if (m == 2) {
		os_tone_save(s - DEV_TONE);
		rd = R32(IO_READ_ON);
		wr = R32(IO_WRITE_ON);
		r = RDB(rd, BR) & ~0x80u;
		if (wr)
			R32(BR) = r;
		r = RDB(rd, r4) | 0x80;
		if (wr)
			R32(r4) = r;
		R32(s + TON_MODE) = m;
		return r;
	}
	if (R32(s + TON_SAVED_2) != 0) {
		rd = R32(IO_READ_ON);
		r = RDB(rd, RADIO_REGS + 0x20);
		wr = R32(IO_WRITE_ON);
		r = (r & ~0x37u) | R8(s + TON_20);
		if (wr)
			R32(RADIO_REGS + 0x20) = r;
		if (wr)
			R32(RADIO_REGS + 0x1AC) = R8(s + TON_1AC);
		if (wr)
			R32(RADIO_REGS + 0x1B0) = R8(s + TON_1B0);
		if (wr)
			R32(RADIO_REGS + 0x560) = R8(s + TON_560);
		if (wr)
			R32(RADIO_REGS + 0x564) = R8(s + TON_564);
		if (wr)
			R32(RADIO_REGS + 0x1E8) = R8(s + TON_1E8);
		if (wr)
			R32(RADIO_REGS + 0x1EC) = R8(s + TON_1EC);
		if (wr)
			R32(RADIO_REGS + 0xC98) = R8(s + TON_C98);
		R32(s + TON_SAVED_2) = 0;
	}
	rd = R32(IO_READ_ON);
	r = RDB(rd, BR) & ~0x80u;
	wr = R32(IO_WRITE_ON);
	if (wr)
		R32(BR) = r;
	r = RDB(rd, r4);
	r = m == 1 ? r | 0x80 : r & ~0x80u;
	if (wr)
		R32(r4) = r;
	R32(s + TON_MODE) = m;
	return r;
}

/* ------------------------------------------------------------------ 0x1332C */
/* the write of 0x8000 | 0x1000 style registers: reg = base | (j << 8) */

/* stock 0x1332C (p, a, b, c, e; e = the stack word, no result: the callers ignore r0): the record p gives the mode word +0xE8 (m), the byte +0xE0, the halfword +0xA
 * and the word +0xEC; q = os_rec_find_freq(m, the byte, 0), 1 when it answers 0xFF; the word w = word[TEMP_LEVELS + 16 * q + 4 * halfword[COL_INDEX + 2 * the
 * word +0xEC]].  Case a = 0 or 1: v = 0x11 (halfword +0xA below 3, or c = 0) else 0x21; (m = 1: w below 0x1B2: x = 0x4A, y = 4; below 0x1DF: x = 0x4A,
 * y = 5; else x = 0x4E, y = 1; m other: x = 0x4E, y = 4); sb = 0x3F / 0x3D / 0x3C for b = 0 / 1 / 2 (else 0); for the 4 registers banks j = 1..4
 * (0x100 * j) the registers 0x1094 + 0x100 * j (0x1E), +1 (x), +2 (0), +3 (4), 0x10A0 (v), 0x10A1 (y), 0x20B4 (6), 0x20B6 (3), 0x20B7 (sb) are written by
 * os_reg_write and the registers 0x10D4 (low 7 bits kept bit 4 set..), 0x10DD, 0x10E0, 0x10E1, 0x10E3 are read-modified-written.  Other a: the byte
 * v0 = 0x4E (b = 0), 0x4A (b = 1), else 0; with the halfword +0xA at least 3 and c set the pair (r5, r6) comes from w (b = 1: w below 0x1B2: 0x12 / 3, below
 * 0x1DF: 0x12 / 4, else 0x13 / 0; b other: 0x11 / 3, 0x11 / 4, 0x12 / 0); else 0x21 (b = 1) or 0x11 with 4; then for j = 0..3 the registers 0x194 + 0x100 * j (0x1E),
 * 0x195 + (v0), 0x196 + (r5), 0x197 + (r6) are written and, when e is 0, 0x20B7 (0x3C), 0x20B4 (6), 0x20B6 (3) of the bank 0x100 * (j + 1).  The bank
 * writes 0x2D = 0x40 and 0x652 = 0x50 end the function. */
void os_pwr_tab(uint32_t p, uint32_t a, uint32_t b, uint32_t c, uint32_t e)
{
	uint32_t m = R32(p + DEV_BAND), q, w, x, y, v, sb, j, r4, fp, r5, r6, v0, h, r8;

	q = os_rec_find_freq(m, R8(p + DEV_CHANNEL), 0);
	if (q == 0xFF)
		q = 1;
	if (a == 0 || a == 1) {
		h = R16(p + DEV_REVISION);
		v = h < 3 || c == 0 ? 0x11 : 0x21;
		sb = 0;
		if (m != 1) {
			x = 0x4E;
			y = 4;
		} else {
			w = R32(TEMP_LEVELS + 16 * q + 4 * R16(COL_INDEX + 2 * R32(p + DEV_WIDTH)));
			if (w < 0x1B2) {
				x = 0x4A;
				y = 4;
			} else if (w < 0x1DF) {
				x = 0x4A;
				y = 5;
			} else {
				x = 0x4E;
				y = 1;
			}
		}
		if (b == 0)
			sb = 0x3F;
		else if (b == 1)
			sb = 0x3D;
		else if (b == 2)
			sb = 0x3C;
		for (j = 0; j <= 3; j++) {
			r4 = 0x100 + (j << 8);
			os_reg_write(0x1094 | r4, 0x1E);
			os_reg_write(0x1095 | r4, x);
			os_reg_write(0x1096 | r4, 0);
			os_reg_write(0x1097 | r4, 4);
			os_reg_write(0x10A0 | r4, v);
			os_reg_write(0x10A1 | r4, y);
			os_reg_write(0x20B4 | r4, 6);
			os_reg_write(0x20B6 | r4, 3);
			os_reg_write(0x20B7 | r4, sb);
			fp = 0x10D4 | r4;
			os_reg_write(fp, (os_reg_read(fp) & 0x8F) | 0x10);
			fp = 0x10DD | r4;
			os_reg_write(fp, (os_reg_read(fp) & 0xF8) | 6);
			fp = 0x10E0 | r4;
			os_reg_write(fp, (os_reg_read(fp) & 3) | 0x25);
			fp = 0x10E1 | r4;
			os_reg_write(fp, os_reg_read(fp) & 0xEF);
			fp = 0x10E3 | r4;
			os_reg_write(fp, os_reg_read(fp) | 8);
		}
	} else {
		v0 = b == 0 ? 0x4E : b == 1 ? 0x4A : 0;
		h = R16(p + DEV_REVISION);
		r6 = 0;
		if (h < 3 || c == 0) {
			r5 = b == 1 ? 0x21 : 0x11;
			r6 = 4;
		} else {
			w = R32(TEMP_LEVELS + 16 * q + 4 * R16(COL_INDEX + 2 * R32(p + DEV_WIDTH)));
			if (b != 1) {
				if (w < 0x1B2) {
					r5 = 0x11;
					r6 = 3;
				} else if (w < 0x1DF) {
					r5 = 0x11;
					r6 = 4;
				} else {
					r5 = 0x12;
					r6 = 0;
				}
			} else {
				if (w < 0x1B2) {
					r5 = 0x12;
					r6 = 3;
				} else if (0x1DF > w) {
					r5 = 0x12;
					r6 = 4;
				} else {
					r5 = 0x13;
					r6 = 0;
				}
			}
		}
		r8 = 0x194;
		for (j = 0; j <= 3; j++) {
			os_reg_write(r8 + (j << 8), 0x1E);
			os_reg_write(0x195 + (j << 8), v0);
			os_reg_write(0x196 + (j << 8), r5);
			os_reg_write(0x197 + (j << 8), r6);
			if (e == 0) {
				r4 = 0x100 + (j << 8);
				os_reg_write(r4 | 0x20B7, 0x3C);
				os_reg_write(0x20B4 | r4, 6);
				os_reg_write(0x20B6 | r4, 3);
			}
		}
	}
	os_bank_write(0x2D, 0x40);
	os_bank_write(0x652, 0x50);
}
