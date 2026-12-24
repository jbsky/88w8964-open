/* chan_switch.c - the channel switch and the clocks and timings that go with it */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "open_calls.h"

/* ---- 0x4C64, the channel switch (callee of the host-command dispatcher 0x36454) */

uint32_t os_spectral_running(void);
uint32_t os_answer_rates_set(void);
uint32_t os_regs_clr(void);
uint32_t os_zero4h(uint16_t *p);

/* the mode of the channel a: 2 when a is 1..0xE and the state byte CFG_WIDTH is not 3 (read only then), else 1 */
static inline uint32_t chan_mode(uint32_t a)
{
	return 1 + (a - 1 <= 0xD && R8(CFG_WIDTH) != 3);
}

/* stock 0x4C64 (a = the channel number; the stock pushes r4-fp, ip, lr: r12 is kept).  The three callers (0x21734, 0x37B00, 0x3DA14) overwrite r0 after the call,
 * so the result
 * is not meaningful (the equivalence case uses `void`; the C returns the value of the tail call 0x63A0 or whatever the last statement left).  a = 0 returns at once.
 * Else the word 0xD4805624 (veneer 0x44058) is read: negative returns; positive runs 0xD4808304 (veneer 0x44060) and then polls the word, the ROM thread sleep
 * ROM_THREAD_SLEEP(1)
 * between two reads, until it is 0.  The clock sync 0x63A0(0) and the empty function 0xF300 run.
 * The word CHAN_US_40 is set to 1 when a <= 0x1B, the halfword BOARD_REGION is not 0x23 and not (a = 1..0xE with the state byte CFG_WIDTH != 3), else cleared.
 * When the current channel CFG_CHANNEL_SET differs from a and the word BANK_TABLE_ON is 0, the 30 five-byte entries at CHAN_LINES (byte 0 = the channel low byte, bytes
 * 1..4 = sums of the
 * register reads 0x70A0(0x1BE / 0x2BE / 0x3BE / 0x4BE) when bit 0x10 / 0x20 / 0x40 / 0x80 of 0x70A0(3) is set, else 0) are searched for the current channel (an
 * empty entry takes its low
 * byte); the entry found is updated.  The new channel is stored, 0xD6E0(0x14) waits, and the status word REG_BUSY is polled for bit 29 to drop (1000 turns of
 * 0x2784(0x14), the
 * last turn counts STAT_SWITCH_STUCK and writes 2 to REG_RESTART).  The byte CFG_WIDTH_SET gets OFFCHAN_BUSY[3] (when the byte +0x386 is set) or the byte +0x62; the bits
 * 0..1 of REG_RADIO_CTRL_2 are
 * cleared, bits 6..7 of REG_RADIO_CTRL raised.  The word BOARD_KIND = 0x93 (a outside 0x95..0xAF raises bit 7 of the halfword REG_PINS_OUT, else clears it; bit 7
 * of +8 is cleared) is checked;
 * the mode 1 / 2 (2 when a is 1..0xE with the byte != 3) is compared with the halfword +0x60 and with 2 (word CUR_BAND = 0) or 1, and a difference stores the
 * mode and runs 0x326C.
 * Then bit 2 of REG_RADIO_CTRL is raised, bits 4 / 5 of REG_CTRL too, REG_BUSY is polled for bit 18 to drop (at most 0x3E8 turns of the stock delay loop 0xD73C),
 * 0x8B4C(DEV_STATE) runs,
 * the bits are restored, 0x44068 (a Thumb memclr) clears 0x10 bytes at CHAIN_GAINS, the table reader 0x12CFC(DEV_STATE[0xE8], [0x138], CHAIN_GAINS + 4 i, i)
 * refills the four
 * entries, the gains
 * (signed bytes +0 / +4 / +8 / +0xC and +1 / +5 / +9 / +0xD) are stored x 8 at GAINS_RSSI / GAINS_RSSI_2 after the two blocks are cleared by 0xD480B430; the sum of the
 * second ones, divided by 4,
 * is stored at RSSI_ON (x 8) and, when not 0, minus half of it is written to the register bank 0x57 (0x7C14).  Bits 6..7 of REG_RADIO_CTRL and bits 0..1 of
 * REG_RADIO_CTRL_2 are cleared, and when the
 * word RADIO_AGAIN is set 0x3A98, 0x62BC and 0xD4807F78 (veneer 0x44078) run; the word is cleared.  When the byte +0x386 is 0 the words NOISE_MIN_LEFT / 0x50,
 * byte +0x48 and
 * TRACE_NOISE / 0xC and the byte NOISE_LAST are reset.  0x63A0(1) runs when the
 * halfword CFG_STATS is set, bit 3 of REG_RADIO_CTRL is cleared, bit 6 of 0x8000A714 raised, 0x8000A2D8 / 0x8000A22C cleared and the byte CFG_CHANNEL_DONE set to 1. */
uint32_t os_chan_switch(uint32_t a)
{
	const uint32_t rg = MAC_REGS, st = DEV_STATE, cs = RADIO_CFG, gb = CHAIN_GAINS, tb = GAINS_RSSI, sb = GAINS_RSSI_2, ct = RSSI_ON, fl = RETUNE_STATE, tt = CHAN_LINES;
	uint32_t i, j, v, w, t, fp, e, r8, sl, r0, r1, r2, sum, h, base;

	if (a == 0)
		return 0;
	v = os_spectral_running();
	if (v != 0) {
		if ((int32_t)v < 0)
			return v;
		os_spectral_stop();
		for (;;) {
			v = os_spectral_running();
			if (v == 0)
				break;
			(void)TX1(ROM_THREAD_SLEEP)(1);
		}
	}
	(void)os_clk_sync(0);

	/* the word RETUNE_STOPPED + 4 */
	R32(CHAN_US_40) = chan_mode(a) == 1 && R16(BOARD_REGION) != 0x23 && a <= 0x1B;

	/* the 30-entry table of the current channel */
	if (R16(CFG_CHANNEL_SET) != a) {
		fp = os_reg_read(3);
		if (R32(BANK_TABLE_ON) == 0) {
			r0 = R16(CFG_CHANNEL_SET);
			r1 = r0;
			r2 = r1 & 0xFF;
			for (i = 0; i < 0x1E; i = (i + 1) & 0xFF) {
				e = tt + 5 * i;
				if (R8(e) == 0)
					R8(e) = r2;
				if (R8(e) != r1)
					continue;
				for (j = 1; j <= 4; j++) {
					v = 0;
					if (fp & 8u << j) {
						t = os_reg_read(j << 8 | 0xBE);
						v = (R8(e + j) + t) & 0x7F;
					}
					R8(e + j) = v;
				}
				break;
			}
		}
	}
	R16(CFG_CHANNEL_SET) = a;
	(void)os_delay(0x14);

	/* wait for bit 29 of REG_BUSY to drop */
	r8 = 0;
	for (;;) {
		v = R32(REG_BUSY);
		if ((v & 0x20000000) == 0)
			break;
		if (r8 == 0x3E7) {
			w = R32(STAT_SWITCH_STUCK);
			R32(STAT_SWITCH_STUCK) = w + 1;
			R32(REG_RESTART) = 2;
		}
		(void)os_tick_wait(0x14);
		r8++;
		if ((int32_t)r8 >= 0x3E8)
			break;
	}
	r0 = R8(CFG_OFFCHAN);
	if (r0 != 0)
		r1 = R8(OFFCHAN_WIDTH);
	else
		r1 = R8(CFG_WIDTH);
	R8(CFG_WIDTH_SET) = r1;
	v = R32(REG_RADIO_CTRL_2);
	R32(REG_RADIO_CTRL_2) = v & ~3u;
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v | 0xC0;
	if (R32(BOARD_KIND) == 0x93) {
		r1 = (a - 0x95 >= 0x1B) ? 1 : 0;
		v = R16(REG_PINS_IN);
		R16(REG_PINS_IN) = v & ~0x80u;
		w = R16(REG_PINS_OUT);
		if (r1 != 0)
			R16(REG_PINS_OUT) = w | 0x80;
		else
			R16(REG_PINS_OUT) = w & ~0x80u;
	}
	r0 = (R32(CUR_BAND) == 0) ? 2 : 1;
	r2 = chan_mode(a);
	if (r2 != R16(CFG_BAND) || chan_mode(a) != r0) {
		R16(CFG_BAND) = chan_mode(a);
		(void)os_band_times();
	}
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v | 4;
	v = R32(REG_CTRL);
	R32(REG_CTRL) = v | 0x30;
	sl = 0x3E8;
	for (;;) {
		if ((R32(REG_BUSY) & 0x40000) == 0)
			break;
		if (sl-- == 0)
			break;
		os_spin();
	}
	(void)os_chan_setup(st);
	v = R32(REG_CTRL);
	R32(REG_CTRL) = v & ~0x30u;
	(void)os_memset_lib((uint8_t *)(uintptr_t)gb, 0x10, 0);
	for (i = 0; i < 4; i++) {
		r0 = R32(CUR_BAND);
		r1 = R32(CUR_CHANNEL_SET);
		(void)os_tab4_get(r0, r1, (uint8_t *)(uintptr_t)(gb + CGN_SIZE * i), i & 0xFF);
	}
	(void)os_zero4h((uint16_t *)(uintptr_t)tb);
	(void)os_zero4h((uint16_t *)(uintptr_t)sb);
	r0 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(0));
	r2 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(1));
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(2));
	r0 = r0 + r2;
	r2 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(3));
	r0 = r0 + r1;
	sum = r0 + r2;
	R16(ct) = sum;
	if (sum != 0) {
		h = sum + (uint32_t)((int32_t)sum >> 31 & 3);
		h = (uint32_t)((int32_t)(h << 14) >> 16);
		R16(ct) = h;
		base = h + 1;
		base = (uint32_t)((int32_t)(base + (base >> 31)) >> 1);
		os_bank_write(0x57, 0 - base);
		v = R16(ct);
		R16(ct) = v << 3;
	}
	r0 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(0));
	R16(sb) = r0 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(0));
	R16(tb) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(1));
	R16(sb + 2) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(1));
	R16(tb + 2) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(2));
	R16(sb + 4) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(2));
	R16(tb + 4) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_2_OF(3));
	R16(sb + 6) = r1 << 3;
	r1 = (uint32_t)(int32_t)(int8_t)R8(gb + CGN_RSSI_OF(3));
	R16(tb + 6) = r1 << 3;
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v & ~0xC0u;
	v = R32(REG_RADIO_CTRL_2);
	R32(REG_RADIO_CTRL_2) = v & ~3u;
	if (R32(fl + 0xC) != 0) {
		(void)os_answer_rates_set();
		(void)os_regs_clr();
		(void)os_chan_words();
	}
	R32(fl + 0xC) = 0;
	if (R8(CFG_OFFCHAN) == 0) {
		R32(NOISE_MEAN) = 0;
		R8(NOISE_LAST) = 0;
		R32(NOISE_MIN_LEFT) = 0x3C;
		R8(NOISE_MIN) = 0xFF;
		R32(TRACE_NOISE_MEAN) = 0;
		R32(TRACE_NOISE) = 0;
	}

	if (R16(cs) != 0)
		(void)os_clk_sync(1);
	v = R32(REG_RADIO_CTRL);
	R32(REG_RADIO_CTRL) = v & ~8u;
	v = R32(rg + 0x714);
	R32(rg + 0x714) = v | 0x40;
	R32(rg + 0x2D8) = 0;
	R32(rg + 0x22C) = 0;
	R8(CFG_CHANNEL_DONE) = 1;
	return rg + 0x714;
}

/* ---- 0xD4807F78, called by the channel switch 0x4C64 (veneer 0x44078) */

uint32_t os_rate_entry(uint32_t x);
uint32_t os_req_code_kind0(uint32_t x);
uint32_t os_req_code_kind1(uint32_t x, uint32_t m);

/* stock 0xD4807F78 (no argument; the stock pushes r4-fp, ip, lr: r12 is kept).  Writes the rate words of the control frames for the radio mode word CUR_WIDTH (0, 1 = the
 * wide modes, 4 / 5 = the sub-modes coded 2 / 3 in bits 4-5).  Takes the ThreadX object BCN_LOCK (ROM ROM_MUTEX_GET(object, -1)).  First pair: r = the top byte of
 * the slot word
 * 0x500 (0x434C8) << 24 | mode << 4 | 0x8500, and w = the byte of the request code 0xEDEC(5) with three upper bytes picked by the mode (4: 1C 1C 1B, 5: 1D 1C 1B,
 * 1: 1B 1B 1B,
 * else the code itself); r goes to 0x8000AA48 / AB48 / BC48 / BD48, 0x8000B550..B55C, 0x8000A178 / A238, w to 0x8000B018..B024, 0x8000B5D0..B5DC, 0x8000B008 /
 * B00C.  Second
 * pair: the same with the slot word 0x101 and the code 0xEDFC(1, 0) (its byte is repeated only when the mode is now 0, else the upper bytes of the first pair stay), to
 * 0x8000A088 / A08C and 0x8000B010 / B014.  Gives the object back and returns what ROM ROM_MUTEX_PUT returned. */
uint32_t os_chan_words(void)
{
	const uint32_t obj = BCN_LOCK, a = MAC_REGS, b = MAC_REGS + 0x1000;
	uint32_t m = R8(CUR_WIDTH), c, h, r, w, mode, b1 = 0x1B, b2 = 0x1C, b3 = 0x1D, i;

	h = R32(os_rate_entry(0x500)) >> 24;
	(void)TX2(ROM_MUTEX_GET)(obj, 0xFFFFFFFFu);
	mode = R32(CUR_WIDTH);
	if (mode == 4)
		m = 2;
	else if (mode == 5)
		m = 3;
	r = m << 4 | h << 24 | 0x8500;
	c = os_req_code_kind0(5) & 0xFF;
	mode = R32(CUR_WIDTH);
	if (mode == 4)
		b3 = 0x1C;
	else if (mode == 1)
		b2 = b3 = 0x1B;
	else if (mode != 5)
		b1 = b2 = b3 = c;
	w = b3 << 24 | b2 << 16 | b1 << 8 | c;
	R32(a + 0xA48) = r;
	R32(a + 0xB48) = r;
	R32(b + 0xC48) = r;
	R32(b + 0xD48) = r;
	for (i = 0x18; i < 0x28; i += 4)
		R32(b + i) = w;
	for (i = 0x550; i < 0x560; i += 4)
		R32(b + i) = r;
	for (i = 0x5D0; i < 0x5E0; i += 4)
		R32(b + i) = w;
	R32(a + 0x178) = r;
	R32(b + 8) = w;
	R32(a + 0x238) = r;
	R32(b + 0xC) = w;
	r = 0x101 | R32(os_rate_entry(0x101)) >> 24 << 24;
	c = os_req_code_kind1(1, 0) & 0xFF;
	if (R32(CUR_WIDTH) == 0)
		b1 = b2 = b3 = c;
	w = b3 << 24 | b2 << 16 | b1 << 8 | c;
	R32(a + 0x88) = r;
	R32(b + 0x10) = w;
	R32(a + 0x8C) = r;
	R32(b + 0x14) = w;
	return TX1(ROM_MUTEX_PUT)(obj);
}

/* ---- the clock retune 0x419C */

/* stock 0x419C (no argument, nothing read from r0-r3; r1-r3 and r12 scratch).  Only when the byte RETUNE_ON is set, the halfword CFG_CHANNEL_WANTED equals the
 * halfword CFG_CHANNEL_SET,
 * the bytes CFG_WIDTH_WANTED / CFG_WIDTH_SET are equal, the byte CFG_OFFCHAN is 0 and bit 3 of the byte REG_RX_CTRL is set: the tick CLOCK_US goes to RETUNE_START;
 * a table of 8 byte
 * entries (RETUNE_5GHZ, 0x25 of them; RETUNE_2GHZ, 0xE when the halfword CFG_BAND is 2) is searched for the last entry whose first halfword is not above CFG_CHANNEL_WANTED
 * (binary search
 * on the halfword compared unsigned), and the mask m = word TX_ANTENNAS picks three of its halfwords (+2 / +4 / +6 for bits 0 / 1 / 2, packed, the rest 0) into h[0..2];
 * h[3] = bit 8 of h[0] + (2 & (h[1] >> 7)) + (4 & (h[2] >> 6)) (signed shifts).  When the byte RETUNE_STOPPED is set: IRQs masked (os_cpsr_mask_d4(0x80)), the bank
 * registers
 * 0x2B1 |= 1, 0x4F5 |= 7, 0x6AC = (& ~3) | 2, 0x37C |= 8, 0x4DF = 0xFF, 0x505 |= 3, 0x50A / 0x50B / 0x50C = h[0..2] (sign extended), 0x50D = (& ~0x87) | 0x80 | low
 * byte of h[3];
 * the words 0x8000A710 &= 0x0FFFFE7C, 0x8000AD74 |= 0x80, 0x8000A80C &= ~0x1000000, REG_BF_CTRL = 0x77, 0x8000A088 = 0x0F000101 | byte CFG_BANK_A088 << 28, 0x8000A9D4 =
 * 0x9D8, 0x8000ADD0 = 0,
 * 0x8000ADD4 = 0x01500240, the byte RETUNE_STOPPED = 0, the stock no-op 0x44048() and the saved mask is restored.  The tick then goes to RETUNE_END (also when the byte
 * RETUNE_STOPPED was clear). */
void os_clk_retune(void)
{
	uint16_t h[4];
	uint32_t ip, lo, hi, mid, tab, k, n, m, fb, v, e;
	int32_t s1, s2;

	if (R8(RETUNE_ON) == 0)
		return;
	ip = R16(CFG_CHANNEL_WANTED);
	if (ip != R16(CFG_CHANNEL_SET))
		return;
	if (R8(CFG_WIDTH_WANTED) != R8(CFG_WIDTH_SET))
		return;
	if (R8(CFG_OFFCHAN) != 0)
		return;
	if ((R8(REG_RX_CTRL) & 8) == 0)
		return;
	R32(RETUNE_START) = R32(CLOCK_US);
	if (R16(CFG_BAND) == 2) {
		tab = RETUNE_2GHZ;
		hi = 0xE;
	} else {
		tab = RETUNE_5GHZ;
		hi = 0x25;
	}
	lo = 1;
	while ((int32_t)lo < (int32_t)hi) {
		mid = ((int32_t)(lo + hi)) >> 1;
		if (R16(tab + mid * 8) > ip)
			hi = mid;
		else
			lo = mid + 1;
	}
	e = tab + (lo - 1) * 8;
	m = R32(TX_ANTENNAS);
	n = 0;
	if (m & 1)
		h[n++] = R16(e + 2);
	if (m & 2)
		h[n++] = R16(e + 4);
	if (m & 4)
		h[n++] = R16(e + 6);
	for (k = n; k < 3; k++)
		h[k] = 0;
	s1 = (int16_t)h[1];
	s2 = (int16_t)h[2];
	h[3] = ((h[0] >> 8) & 1) + (2 & (s1 >> 7)) + (4 & (s2 >> 6));
	if (R8(RETUNE_STATE) != 0) {
		fb = os_cpsr_mask_d4(0x80);
		v = os_bank_read(0x2B1);
		os_bank_write(0x2B1, v | 1);
		v = os_bank_read(0x4F5);
		os_bank_write(0x4F5, v | 7);
		v = os_bank_read(0x6AC);
		os_bank_write(0x6AC, (v & ~3u) | 2);
		v = os_bank_read(0x37C);
		os_bank_write(0x37C, v | 8);
		os_bank_write(0x4DF, 0xFF);
		v = os_bank_read(0x505);
		os_bank_write(0x505, v | 3);
		os_bank_write(0x50A, (uint32_t)(int32_t)(int16_t)h[0]);
		os_bank_write(0x50B, (uint32_t)(int32_t)(int16_t)h[1]);
		os_bank_write(0x50C, (uint32_t)(int32_t)(int16_t)h[2]);
		v = os_bank_read(0x50D);
		os_bank_write(0x50D, (v & ~0x87u) | (h[3] & 0xFF) | 0x80);
		R32(MAC_REGS + 0x710) = R32(MAC_REGS + 0x710) & 0x0FFFFE7C;
		R32(MAC_REGS + 0xD74) = R32(MAC_REGS + 0xD74) | 0x80;
		R32(MAC_REGS + 0x80C) = R32(MAC_REGS + 0x80C) & ~0x1000000u;
		R32(REG_BF_CTRL) = 0x77;
		R32(MAC_REGS + 0x88) = 0x0F000101 | ((uint32_t)R8(CFG_BANK_A088) << 28);
		R32(MAC_REGS + 0x9D4) = 0x9D8;
		R32(MAC_REGS + 0xDD0) = 0;
		R32(MAC_REGS + 0xDD4) = 0x01500240;
		R8(RETUNE_STATE) = 0;
		os_cpsr_mask_d4(fb);
	}
	R32(RETUNE_END) = R32(CLOCK_US);
}

/* ------------------------------------------------------------------ 0x201AC */
/* stock 0x201AC: clear bit 7 of the bank register 0x83, wait (0xD6E0, 1000), clear bit 0 of the register REG_RADAR_CTRL and
 * bits 3..4 of REG_IRQ_MASK_B, then clear the four bytes the pointer at RADAR_PULSES designates.  Returns that
 * pointer. */
uint32_t os_radar_stop(void)
{
	uint8_t *p;

	os_bank_write(0x83, os_bank_read(0x83) & ~0x80u);
	os_delay(0x3E8);
	R32(REG_RADAR_CTRL) = R32(REG_RADAR_CTRL) & ~1u;
	R32(REG_IRQ_MASK_B) = R32(REG_IRQ_MASK_B) & ~0x18u;
	p = (uint8_t *)(uintptr_t)R32(RADAR_PULSES);
	p[0] = 0;
	p[1] = 0;
	p[2] = 0;
	p[3] = 0;
	return (uint32_t)(uintptr_t)p;
}

typedef uint32_t (*f0_t)(void);

/* ------------------------------------------------------------------ 0x63A0 / 0x5820 / 0x5860 */
/* stock 0x63A0: the tick CLOCK_US to SYNC_START; a != 0: clear the registers REG_BEACON_NEXT_HIGH / REG_BEACON_NEXT, run 0x213E8 and
 * 0x419C, word CLOCK_US + 0x22C = 0x10064, 0x20F24(1) when the byte CFG_OFFCHAN is 0, 0x440B0(1); a == 0:
 * 0x440B0(0), 0x20F24(0), 0x21358 and 0x3FD4; at the end the tick goes to SYNC_END.
 * Returns SYNC_END (the stock leaves that address in r0). */
uint32_t os_clk_sync(uint32_t a)
{

	R32(SYNC_START) = R32(CLOCK_US);
	if (a != 0) {
		R32(REG_BEACON_NEXT_HIGH) = 0;
		R32(REG_BEACON_NEXT) = 0;
		os_rx_restart();
		os_clk_retune();
		R32(MAC_REGS + 0x82C) = 0x10064;
		(void)R8(CFG_OFFCHAN);
	} else {
		os_quiesce();
		os_radio_pause();
	}
	R32(SYNC_END) = R32(CLOCK_US);
	return SYNC_END;
}

/* stock 0x5820: the byte + 4 of the command p is CFG_STATS; when a channel is set and none is being set, STATS_ENABLED takes it at once. Returns what the
 * stock left in r0. */
uint32_t os_cmd_stats_on(const uint8_t *p)
{
	uint32_t r, h, b = p[4];

	R16(CFG_STATS) = b;
	r = os_spectral_running();
	if (r != 0)
		return r;
	r = R16(CFG_CHANNEL_SET);
	if (r == 0)
		return r;
	h = R16(CFG_STATS);
	R8(STATS_ENABLED) = (uint8_t)h;
	return os_clk_sync(h);
}
