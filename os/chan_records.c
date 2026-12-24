/* chan_records.c - the records of a channel: gains, mode, power, register lists, and the first words of a rate and of a station */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ------------------------------------------------------------------ 0x1B174 */
/* stock 0x1B174: when the word OFFSETS_KNOWN is set, for the four chains k = 0..3 the registers 0x147 / 0x148 / 0x149 / 0x14A + 0x100 * k are
 * written (os_reg_write): 0x70, 0x40, 0x70, 0x40 when the halfword +0xA of p is <= 1 and the word +0xEC is 4 or 5; else from the
 * table CAL_OFFSETS (row w[+0xE8] * 0x20 + h[COL_INDEX + 2 * w[+0xEC]] * 8, entry k; the second pair from the half 0x40 further):
 * the halfword >> 2, then the byte's two low bits << 6.  Returns 4 (the loop counter), 0 without any write. */
uint32_t os_reg_cfg(const uint8_t *p)
{
	uint32_t k, b;
	uintptr_t q = (uintptr_t)p;

	if (R32(OFFSETS_KNOWN) == 0)
		return 0;
	if (R16(q + DEV_REVISION) <= 1 && (R32(q + DEV_WIDTH) == 4 || R32(q + DEV_WIDTH) == 5)) {
		for (k = 0; k < 4; k++) {
			os_reg_write(0x147 + (k << 8), 0x70);
			os_reg_write(0x148 + (k << 8), 0x40);
			os_reg_write(0x149 + (k << 8), 0x70);
			os_reg_write(0x14A + (k << 8), 0x40);
		}
		return 4;
	}
	for (k = 0; k < 4; k++) {
		b = CAL_OFFSETS + 32 * R32(q + DEV_BAND) + 8 * R16(COL_INDEX + 2 * R32(q + DEV_WIDTH)) + 2 * k;
		os_reg_write(0x147 + (k << 8), R16(b) >> 2);
		b = CAL_OFFSETS + 32 * R32(q + DEV_BAND) + 8 * R16(COL_INDEX + 2 * R32(q + DEV_WIDTH)) + 2 * k;
		os_reg_write(0x148 + (k << 8), (R8(b) & 3) << 6);
		b = CAL_OFFSETS + 0x40 + 32 * R32(q + DEV_BAND) + 8 * R16(COL_INDEX + 2 * R32(q + DEV_WIDTH)) + 2 * k;
		os_reg_write(0x149 + (k << 8), R16(b) >> 2);
		b = CAL_OFFSETS + 0x40 + 32 * R32(q + DEV_BAND) + 8 * R16(COL_INDEX + 2 * R32(q + DEV_WIDTH)) + 2 * k;
		os_reg_write(0x14A + (k << 8), (R8(b) & 3) << 6);
	}
	return 4;
}
/* ------------------------------------------------------------------ 0x29D94 */
/* stock 0x29D94: initialise the record r = *(STA_NODES) + 480 * n (a broadcast entry: address ffff:ffff:ffff, then the six bytes of
 * os_addr_get(.., 0, n), the bytes +0x1E = 2, +0x1F = 0, +0x20 = 0xFF, the halfwords +0x14 / +0x16 / +0x18 = 0, +0x1A = 0x3F, +0x1C = 0x200,
 * the words +0x50 = *(BSS_TABLE) + 64 * n, +0x54 = RATE_FIRST, +0x5C = *(TX_LIMITS) + 0x100) and the eight block records
 * *(STA_ROWS) + 8352 * j (j = 8 * n .. 8 * n + 7, +0x2C = r, +0x30 = r[+0x50], +0x34 = j & 7 ...).  Returns 0x200. */
uint32_t os_sta_init(uint32_t n)
{
	uint8_t m[6];
	uint32_t r, j, k, q, j0;

	os_addr_get(m, 0, n);
	r = R32(STA_NODES) + 480 * n;
	R16(r + STN_ADDR) = 0xFFFF;
	R16(r + STN_ADDR_1) = 0xFFFF;
	R16(r + STN_ADDR_2) = 0xFFFF;
	R16(r + STN_BSSID) = m[0] | (m[1] << 8);
	R16(r + STN_BSSID_1) = m[2] | (m[3] << 8);
	R16(r + STN_BSSID_2) = m[4] | (m[5] << 8);
	R8(r + STN_TX_DS) = 2;
	R8(r + STN_QOS) = 0;
	R8(r + STN_KEY) = 0xFF;
	R16(r + STN_SEQ) = 0;
	R32(r + STN_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
	R32(r + STN_BSS) = R32(BSS_TABLE) + (n << 6);
	R16(r + STN_VHT_ID) = 0x3F;
	R16(r + STN_NUMBER) = 0;
	R32(r + STN_RATE) = RATE_FIRST;
	j0 = n << 3;
	for (j = j0; j < j0 + 8; j++) {
		k = (j - j0) & 0xFF;
		q = R32(STA_ROWS) + TXQ_SIZE * j;
		R32(q + TXQ_STA) = r;
		R8(r + STN_KEY) = 0xFF;
		R32(q + TXQ_BSS) = R32(r + STN_BSS);
		R16(q + TXQ_SEQ) = 0;
		R8(q + TXQ_AMPDU_MAX) = 1;
		R8(q + TXQ_AMSDU_MAX) = 1;
		R32(q + TXQ_AMPDU_BYTES) = 0xFFFC;
		R16(q + TXQ_MPDU_BYTES) = 0xFFFF;
		R32(q + TXQ_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 8 + (j - j0));
		R8(q + TXQ_TID) = (uint8_t)k;
		R8(q + TXQ_DENSITY) = 0;
		R32(q + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * k;
	}
	R16(r + STN_AID) = 0;
	R16(r + STN_RX_FC) = 0x200;
	return 0x200;
}

/* ------------------------------------------------------------------ 0x1CD78 */
static void reg_wait_set(uint32_t a)
{
	if ((os_reg_read(a) & 1) == 0) {
		while ((os_reg_read(a) & 1) == 0)
			;
	}
}

/* stock 0x1CD78: reset of the four register banks: the low two bits of the registers 0xA1B.. set to 2 (os_reg_low2), 0x3FC00 cleared in
 * 0x8000A710, the low byte of 0x8000A7E0 cleared, the bit 4 of the registers 0x102 + 0x100 * k cleared (k = 0..3), the words REG_RADIO_CTRL_3 /
 * REG_RX_CTRL / REG_RADIO_CTRL_2 / REG_RADIO_CTRL reduced to their low byte (the second or-ed with 8, the third with 0x18), the registers 0x?05 (? = B, C,
 * D, A) set to 3 then 0 (os_reg_write), os_setup_load(), each register 0x?0E (? = A..D) awaited with its bit 0 set (the first reading
 * counts), then set to 0x80.  Returns 0. */
uint32_t os_reg_init(void)
{
	uint32_t k, v;

	os_reg_low2(2);
	R32(MAC_REGS + 0x710) = R32(MAC_REGS + 0x710) & ~0x3FC00u;
	R32(MAC_REGS + 0x7E0) = R32(MAC_REGS + 0x7E0) & ~0xFFu;
	for (k = 0; k < 4; k++) {
		v = os_reg_read(0x102 + (k << 8));
		os_reg_write(0x102 + (k << 8), v & 0xEF);
	}
	v = R32(REG_RADIO_CTRL_3);
	R32(REG_RADIO_CTRL_3) = v & 0xFF;
	v = R32(REG_RX_CTRL);
	R32(REG_RX_CTRL) = (v & 0xFF) | 8;
	v = R32(REG_RADIO_CTRL_2);
	R32(REG_RADIO_CTRL_2) = (v & 0xFF) | 0x18;
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v & 0xFF;
	os_reg_write(0xB05, 3);
	os_reg_write(0xC05, 3);
	os_reg_write(0xD05, 3);
	os_reg_write(0xA05, 3);
	os_reg_write(0xA05, 0);
	os_reg_write(0xB05, 0);
	os_reg_write(0xC05, 0);
	os_reg_write(0xD05, 0);
	os_setup_load();
	reg_wait_set(0xA0E);
	reg_wait_set(0xB0E);
	reg_wait_set(0xC0E);
	reg_wait_set(0xD0E);
	os_reg_write(0xA0E, 0x80);
	os_reg_write(0xB0E, 0x80);
	os_reg_write(0xC0E, 0x80);
	os_reg_write(0xD0E, 0x80);
	return 0;
}

/* ------------------------------------------------------------------ 0x19C8C */
/* count of the passes (n reads of the register r, bit 4 set; 1 unit of delay after each) */
static uint32_t reg_bit4_count(uint32_t r, uint32_t n)
{
	uint32_t i, c = 0;

	for (i = 0; (int32_t)i < (int32_t)n; i++) {
		if ((os_reg_read(r) & 0x10) != 0)
			c++;
		os_delay(1);
	}
	return c;
}

/* stock 0x19C8C: tune the mode of the register w = 0x4113 + 0x100 * q (q = the second argument) of the unit p: the banks 0x580 / 0x8BA are saved and
 * loaded with 0xD4 / 0xC0, w is or-ed with 4 (os_reg_or), its low two bits m give the first mode (the halfword +0xA of p is below 3: m, else
 * 0 / 1 / 3 / 2 for m = 0 / 1 / 2 / 3), os_reg_mode(p, w, mode), then up to 100 rounds of 255 readings of the register 0x4102 + 0x100 * q
 * (bit 4 counted): more than 126 hits steps the mode (+ 1, & 3); then up to 100 rounds checking the final mode the same way (more than 126 hits: the
 * mode is set once more and the tuning ends).  The banks are restored.  Returns 0x8BA. */
uint32_t os_mode_tune(const uint8_t *p, uint32_t q)
{
	uint32_t s580, s8ba, w, v, m, t, r, c;
	int32_t k;

	s580 = os_bank_read(0x580);
	s8ba = os_bank_read(0x8BA);
	os_bank_write(0x580, 0xD4);
	os_bank_write(0x8BA, 0xC0);
	w = 0x4013 | (0x100 + (q << 8));
	os_reg_or(w, 4);
	v = os_reg_read(w) & 3;
	if (R16((uintptr_t)p + DEV_REVISION) < 3)
		m = v;
	else if (v == 0)
		m = 0;
	else if (v == 1)
		m = 1;
	else if (v == 2)
		m = 3;
	else if (v == 3)
		m = 2;
	else
		m = 0;
	os_reg_mode(p, w, m);
	os_delay(10);
	r = (0x100 + (q << 8)) | 0x4002;
	t = 0x63;
	do {
		c = reg_bit4_count(r, 0xFF);
		if (c <= (0xFF >> 2) * 2)
			break;
		m++;
		os_reg_mode(p, w, m & 3);
		os_delay(10);
		k = (int32_t)t;
		t--;
	} while (k >= 1);
	os_delay(10);
	t = 0x63;
	for (;;) {
		c = reg_bit4_count(r, 0xFF);
		if (c > (0xFF >> 2) * 2) {
			os_reg_mode(p, w, m & 3);
			break;
		}
		os_delay(10);
		k = (int32_t)t;
		t--;
		if (k < 1)
			break;
	}
	os_bank_write(0x580, s580);
	os_bank_write(0x8BA, s8ba);
	return 0x8BA;
}

/* ------------------------------------------------------------------ 0x36130 */
/* stock 0x36130: the same as the host command 0x1196, from the worker. Returns the antennas. */
uint32_t os_offchan_power_set(const uint8_t *p)
{
	uint32_t i = 3 * os_chan_idx(R8((uintptr_t)p + 0xA)), r;
	uint32_t e = OFFCHAN_POWERS + i;
	uint16_t x;

	r = os_code_map_status(0, R8(e + OCP_CHANNEL) > 0xE ? 5 : 0, (uint32_t)(int32_t)(int8_t)R8((uintptr_t)p + 8), 0, (uint8_t *)&x);
	if (r != 0)
		x = 0x1A;
	R8(OFFCHAN_POWERS + i) = (uint8_t)x;
	R8(e + OCP_CHANNEL) = R8((uintptr_t)p + 0xA);
	R8(e + OCP_ANTENNAS) = R8((uintptr_t)p + 9);
	return R8((uintptr_t)p + 9);
}

/* ------------------------------------------------------------------ 0x4031C */
/* stock 0x4031C: a rate word is built at p for the station e: a = its kind, c = its number, b = its width (as CUR_WIDTH). The station and the settings of the
 * host give the rest: short guard interval (os_sta_short_gi; not when RATE_GUARD is 3: the caller adds the rate a second time with it), short
 * preamble for a legacy rate, LDPC (os_sta_ldpc), STBC for one stream when RATE_STBC allows it, more than one chain is in use and the station receives it,
 * number in the power tables, and the chains (os_chains_choose), which are returned. */
uint32_t os_rate_word_build(uint32_t p, uint32_t a, uint32_t c, uint32_t b, uint32_t e)
{
	uint32_t w, v, n, r8 = 0, fp = STA(e);
	int set2 = 0;

	v = os_tx_chains();
	for (n = 0; v != 0; n++)
		v &= v - 1;
	if (R32(RATE_STBC) == 1 && n > 1)
		r8 = 1;
	w = bfi(R32(p + RCE_WORD), a, 0, 2);
	R32(p + RCE_WORD) = w;
	if (a == 0) {
		w &= ~0x70u;
		R32(p + RCE_WORD) = w;
		v = os_sta_short_preamble(e);
		w = bfi(R32(p + RCE_WORD), v, 15, 1);
		R32(p + RCE_WORD) = w;
	} else if (a != 2) {
		w &= ~0x30u;
		if (b != 0)
			w += 0x10;
		R32(p + RCE_WORD) = w;
		v = os_sta_short_gi(e, b);
		w = bfi(R32(p + RCE_WORD), v, 6, 1);
		R32(p + RCE_WORD) = w;
		if (R32(RATE_GUARD) == 3) {
			w &= ~0x40u;
			R32(p + RCE_WORD) = w;
		}
		w = bfi(w, R8(RATE_BIT_15), 15, 1);
		R32(p + RCE_WORD) = w;
		if (((w >> 8) & 0x7F) < 8 && (R8(fp + ASSOC_PEER + PEER_HT_CAPS_1) & 3) != 0)
			set2 = 1;
	} else {
		if (b == 5) {
			w |= 0x30;
		} else if (b == 4) {
			w = (w & ~0x30u) + 0x20;
		} else {
			w = bfi(w, b, 4, 2);
		}
		R32(p + RCE_WORD) = w;
		v = os_sta_short_gi(e, b);
		w = bfi(R32(p + RCE_WORD), v, 6, 1);
		R32(p + RCE_WORD) = w;
		if (R32(RATE_GUARD) == 3) {
			w &= ~0x40u;
			R32(p + RCE_WORD) = w;
		}
		w = bfi(w, R8(RATE_BIT_15), 15, 1);
		R32(p + RCE_WORD) = w;
		v = os_sta_ldpc(e, a);
		w = bfi(R32(p + RCE_WORD), v, 22, 1);
		R32(p + RCE_WORD) = w;
		if ((w & 0x3000) == 0 && (R8(fp + ASSOC_PEER + PEER_VHT_CAPS_1) & 7) != 0)
			set2 = 1;
	}
	if (set2) {
		w = bfi(w, r8, 2, 1);
		R32(p + RCE_WORD) = w;
	}
	w = bfi(R32(p + RCE_WORD), c, 8, 7);
	R32(p + RCE_WORD) = w;
	v = R32(os_rate_entry(w));
	w = bfi(R32(p + RCE_WORD), (v >> 16) & 0x3F, 16, 6);
	R32(p + RCE_WORD) = w;
	v = os_sta_ldpc(e, a);
	w = bfi(R32(p + RCE_WORD), v, 22, 1);
	R32(p + RCE_WORD) = w;
	v = os_chains_choose(a, c);
	R8(p + RCE_CHAINS) = (uint8_t)v;
	return v;
}
/* stock 0x40518: a rate enters the table of the record p (RCT), at its place by the data it brings (RATE_GOODPUT_), then by its speed: m = its kind, x = its
 * number, y = its width (0 to 3), z = 1 with the short guard interval (for the comparison only: the caller sets the bit). Returns its index, 0xFF when the
 * table is full. */
uint32_t os_rate_enter_new(uint32_t p, uint32_t m, uint32_t x, uint32_t y, uint32_t z)
{
	uint32_t u, v = 0, k = 0, c, r0, n, f, e, w, c7, g, i, a, b, t;
	uint32_t y2 = y;

	k = 0;
	if (m == 0 && x < 0xE) {
		u = R32(RATE_GOODPUT_LEGACY + 4 * x);
	} else if (m == 2) {
		i = z + 2 * ((x & 0xF) + 10 * (3 * y + ((x >> 4) & 3)));
		u = R32(RATE_GOODPUT_VHT + 4 * i);
		k = R32(RATE_KBPS_VHT + 4 * i);
	} else {
		u = R32(RATE_GOODPUT_HT + 8 * x + 4 * y);
	}
	c = R8(p + RCT_LAST);
	if (c == 0x39)
		return 0xFF;
	n = c == 0xFF ? 0 : (c + 1) & 0xFF;
	if (y2 == 3)
		y2 = 5;
	else if (y2 == 2)
		y2 = 4;
	f = RCT_RATE(p, n);
	os_rate_word_build(f, m, x, y2, (uint16_t)R16(p + RCT_STATION));
	R8(f + RCE_NUMBER) = (uint8_t)n;
	r0 = n;
	if (n != 0) {
		do {
			e = RCT_RATE(p, r0);
			w = R32(e - RCE_SIZE + RCE_WORD);
			c7 = (w >> 8) & 0x7F;
			g = (w >> 4) & 3;
			if ((w & 3) == 1) {
				a = R32(RATE_GOODPUT_HT + 8 * c7 + 4 * g);
				v = 0;
			} else if ((w & 3) == 2) {
				i = ((w >> 6) & 1) + 2 * ((c7 & 0xF) + 10 * (3 * g + ((c7 >> 4) & 3)));
				v = R32(RATE_KBPS_VHT + 4 * i);
				a = R32(RATE_GOODPUT_VHT + 4 * i);
			} else {
				a = R32(RATE_GOODPUT_LEGACY + 4 * c7);
			}
			if (!(a > u) && k >= v)
				break;
			t = R32(e - RCE_SIZE + RCE_NUMBER);
			b = R32(e + RCE_WORD);
			c = R32(e + RCE_NUMBER);
			R32(e + RCE_WORD) = w;
			R32(e + RCE_NUMBER) = t;
			R32(e - RCE_SIZE + RCE_WORD) = b;
			R32(e - RCE_SIZE + RCE_NUMBER) = c;
			R8(e + RCE_NUMBER) = (uint8_t)r0;
			r0 = r0 - 1;
			R8(e - RCE_SIZE + RCE_NUMBER) = (uint8_t)r0;
			r0 &= 0xFF;
		} while (r0 != 0);
	}
	R32(p + RCT_LAST) = n;
	return r0;
}

/* ------------------------------------------------------------------ 0x1ACD4 */
/* stock 0x1ACD4: bring the four register banks to their run state for the unit p: os_blk_clear(), os_setup_load(), each register 0x?0E (? = A..D)
 * awaited with its bit 0 set (the first reading counts), the bits 0..1 of the registers 0x?1B cleared, then bit 1 set (os_reg_bic / os_reg_or), the bit 4 of
 * the registers 0x102 + 0x100 * k cleared, the bit 3 of REG_RX_CTRL set, the bit 28 of REG_RADIO_CTRL_3 and the bits 9..10 of REG_RADIO_CTRL cleared, the bits 3..4 of
 * REG_RADIO_CTRL_2 set, the bank 0x580 loaded with 0 (halfword +0xA of p <= 1) or 0x80, the registers 0xB05 / 0xC05 / 0xD05 / 0xA05 / 5 written
 * (3 / 3 / 3 / 3 / 0), the bits 6..7 of the bank 0x80 cleared and the registers 0x?0A read.  Returns 0. */
uint32_t os_banks_run(const uint8_t *p)
{
	uint32_t v;

	os_blk_clear();
	os_setup_load();
	reg_wait_set(0xA0E);
	reg_wait_set(0xB0E);
	reg_wait_set(0xC0E);
	reg_wait_set(0xD0E);
	os_reg_bic(0xA1B, 3);
	os_reg_bic(0xB1B, 3);
	os_reg_bic(0xC1B, 3);
	os_reg_bic(0xD1B, 3);
	os_reg_or(0xA1B, 2);
	os_reg_or(0xB1B, 2);
	os_reg_or(0xC1B, 2);
	os_reg_or(0xD1B, 2);
	os_reg_bic(0x102, 0x10);
	os_reg_bic(0x202, 0x10);
	os_reg_bic(0x302, 0x10);
	os_reg_bic(0x402, 0x10);
	v = R32(REG_RX_CTRL);
	R32(REG_RX_CTRL) = v | 8;
	v = R32(REG_RADIO_CTRL_3);
	R32(REG_RADIO_CTRL_3) = v & ~0x10000000u;
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v & ~0x600u;
	v = R32(REG_RADIO_CTRL_2);
	R32(REG_RADIO_CTRL_2) = v | 0x18;
	if (R16((uintptr_t)p + DEV_REVISION) <= 1)
		os_bank_write(0x580, 0);
	else
		os_bank_write(0x580, 0x80);
	os_reg_write(0xB05, 3);
	os_reg_write(0xC05, 3);
	os_reg_write(0xD05, 3);
	os_reg_write(0xA05, 3);
	os_reg_write(5, 0);
	os_bank_bic(0x80, 0xC0);
	os_reg_read(0xA0A);
	os_reg_read(0xB0A);
	os_reg_read(0xC0A);
	os_reg_read(0xD0A);
	return 0;
}

/* ------------------------------------------------------------------ 0x7FFC */
/* stock 0x7FFC: gain / offset word for the unit p (words +0xE4 / +0xE8 / +0xEC = h / g / m) and the index k: the key h (the halfword CHAN5_FREQUENCIES + 2 * byte
 * CHAN5_NUMBERS[k] when h = 0 and g != 0, or CHAN2_FREQUENCIES[k] when both are 0) selects, with the mode m, a step n (0x14 by default; 0xA, 0x28, 0x50, 0xA0, 5)
 * and, when the flag word IO_WRITE_ON is set and the key is one of the known ones (0x6090 / 0x602C / 0xCABC / 0xE0CE / 0xCB84 / 0xE196 / 0xCD14 / 0xE326
 * / 0xE132), the three registers 0xA0004978 (A), 0xA00058D0 (B) and 0xA0006278 (C) get the key's values.  The step n * 10 << 17 is divided by the word
 * GAIN_FREQUENCY (when the word +0x20 is set; else by the key), taken as sign and magnitude, divided by the ROM routine ROM_DIVIDE_SIGNED, rounded to
 * 3 bits (+1 when bit 2 is set) and cut to 10 bits (negated when the divisor was not negative); bits 8..10 go to 0xA0006008, the low byte to 0xA00043EC
 * (flag set).  Returns the low byte. */
static inline void gain_regs(uint32_t f, uint32_t a, uint32_t b, uint32_t c, int order)
{
	if (f == 0)
		return;
	if (order == 0) {		/* A, B, C */
		R32(RADIO_REGS + 0x978) = a;
		R32(RADIO_REGS + 0x18D0) = b;
		R32(RADIO_REGS + 0x2278) = c;
	} else if (order == 1) {	/* B, A, C */
		R32(RADIO_REGS + 0x18D0) = b;
		R32(RADIO_REGS + 0x978) = a;
		R32(RADIO_REGS + 0x2278) = c;
	} else {			/* B, C, A */
		R32(RADIO_REGS + 0x18D0) = b;
		R32(RADIO_REGS + 0x2278) = c;
		R32(RADIO_REGS + 0x978) = a;
	}
}

uint32_t os_gain_set(uint32_t p, uint32_t k)
{
	uint32_t h = R32(p + DEV_FREQUENCY), g = R32(p + DEV_BAND), n = 0x14, f, m, x, q, r, neg = 0;
	int idle = 0;

	f = R32(IO_WRITE_ON);
	m = R32(p + DEV_WIDTH);
	if (h == 0) {
		if (g == 0) {
			h = R16(CHAN2_FREQUENCIES + 2 * k);
			idle = 1;
		} else {
			h = R16(CHAN5_FREQUENCIES + 2 * R8(CHAN5_NUMBERS + k));
		}
	} else if (g == 0) {
		idle = 1;
	}
	if (idle) {
		if (m == 1) {
			if (h == 0x602C)
				gain_regs(f, 0x3A, 0, 0, 0);
			n = 0x28;
		} else if (h == 0x6090) {
			gain_regs(f, 0x1A, 0, 0, 0);
		}
	} else if (m == 1) {
		if (h == 0xCABC)
			gain_regs(f, 0x20, 0, 0, 0);
		else if (h == 0xE0CE)
			gain_regs(f, 0x10, 0, 0, 0);
		n = 0x28;
	} else if (m == 4) {
		if (h == 0xCB84)
			gain_regs(f, 0, 0xE0, 0, 1);
		else if (h == 0xE196)
			gain_regs(f, 0, 0x30, 0, 1);
		n = 0x50;
	} else if (m == 5) {
		if (h == 0xCD14)
			gain_regs(f, 0, 0x60, 0x60, 2);
		else if (h == 0xE326)
			gain_regs(f, 0, 0x50, 0, 1);
		n = 0xA0;
	} else if (m == 2) {
		n = 0xA;
	} else if (R32(WIDTH_10) != 0) {
		n = 0xA;
	} else if (m == 3 || R32(WIDTH_5) != 0) {
		n = 5;
	} else if (h == 0xE132) {
		gain_regs(f, 0x30, 0, 0, 0);
	}
	x = h;
	if (R32(GAIN_FORCED) != 0)
		x = R32(GAIN_FREQUENCY);
	if ((int32_t)x < 0) {
		neg = 1;
		x = 0 - x;
	}
	q = STOCK(ROM_DIVIDE_SIGNED, uint32_t (*)(uint32_t, uint32_t))((n * 10) << 17, x);
	r = (uint32_t)((int32_t)q >> 3);
	if ((q & 4) != 0)
		r += 1;
	r &= 0x3FF;
	if (neg == 0)
		r = 0 - r;
	if (f != 0)
		R32(RADIO_REGS + 0x2008) = (r >> 8) & 7;
	if (f != 0)
		R32(RADIO_REGS + 0x3EC) = r & 0xFF;
	return r & 0xFF;
}
