/* beacon.c - start of a BSS, its beacons and its probe responses */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "bcn_host.h"

static inline void cp(uint32_t d, uint32_t s, uint32_t n)
{
	os_memcpy((uint8_t *)(uintptr_t)d, (const uint8_t *)(uintptr_t)s, n);
}

/* the same; returns what follows them */
static inline uint32_t put(uint32_t d, uint32_t s, uint32_t n)
{
	cp(d, s, n);
	return d + n;
}

static inline void mv(uint32_t d, uint32_t s, uint32_t n)
{
	os_memmove_lib((uint8_t *)(uintptr_t)d, (const uint8_t *)(uintptr_t)s, n);
}

/* the element (IE) s goes to d if it has a body; returns its size, else 0 */
static inline uint32_t put_ie(uint32_t d, uint32_t s)
{
	if (R8(s + IE_BYTES) == 0)
		return 0;
	cp(d, s, R8(s + IE_BYTES) + 2);
	return R8(s + IE_BYTES) + 2;
}

/* step erp1: the element ERP, then the rates that do not fit in the first element; returns what follows them. The host gives its own ERP among the elements of
 * the makers (n bytes at m), with the right value: then ours stays out. The stock puts its own all the same, and loses it when no rates follow */
static uint32_t put_erp(uint32_t p, uint32_t m, uint32_t n)
{
	uint32_t i = 0;

	while (i + 2 <= n && R8(m + i + IE_ID) != 0x2A)
		i += R8(m + i + IE_BYTES) + 2;
	if (i + 2 > n) {
		R8(p + IE_ID) = 0x2A;
		R8(p + IE_BYTES) = 1;
		R8(p + IE_BODY) = R8(BCN_ERP);
		p += 3;
	}
	return p + put_ie(p, BCN_RATES_MORE);
}

/* the options of the beacon desc: 0x08000000 alone, written as the stock does, field by field */
static inline void beacon_options(uint32_t desc)
{
	uint32_t x = R32(desc + MACD_OPTIONS);

	x &= ~0x3FFFu;
	x &= ~0xFC000u;
	x &= ~0x7F00000u;
	x &= ~0xF0000000u;
	x |= 0x8000000u;
	R32(desc + MACD_OPTIONS) = x;
}

/* stock 0x3A174: the beacon of the interface n, from its parameters b (APB): the frame behind its descriptor in BCN_SLOTS, then the descriptor (MACD). When
 * the host makes the beacons
 * (HOST_BEACONS) only the descriptor is filled. The stock changes r0 to r3 only.
 * The elements, in order: name (empty unless BSS_NAME_SHOWN), rates, channel, TIM (its period first if it changed; BCN_TIM_AT says where it is), country; if
 * the interface manages the spectrum
 * (APB_CAPABILITY_1, bit 0): power that the stations must leave, change of channel; if it makes radio measurements (bit 4): what it can measure, load of the
 * BSS, power to leave if it has not been
 * said yet; at 2.4 GHz with 802.11g: ERP, the rates that did not fit; RSN; HT; VHT; for 802.11ac with the spectrum managed: BCN_POWER_LIMITS, then the
 * element of os_csa_wrapper_build; those of the makers;
 * WPA; WMM; the last one of the host (XEL).
 * The rate is the slowest of the band, with one antenna: 1 Mbit/s, 6 at 5 GHz. MACD_TIM = the place of the TIM in the frame, less 8. With BCN_SPREAD each
 * beacon has its own delay, i intervals
 * for the slot i, in us. */
void os_beacon_build(uint32_t n, uint32_t b)
{
	uint32_t desc, other, f, own, tim, p, e, v, i, c, l, last, size, band, w, rate;

	desc = R32(BCN_SLOTS) + n * BCN_SLOT_SIZE;
	size = R32(BCN_ELEMENTS);
	own = n * BEL_SIZE + size;
	tim = R32(BCN_TIMS) + (n << 8);
	f = desc + BCN_SLOT_FRAME;
	R32(desc + MACD_FRAME) = f;
	os_mac_reg_2e4_set(n, BCN_SLOT_SIZE);
	R16(f + HDR_DURATION) = 0;
	if (R8(HOST_BEACONS) == 0) {
		R16(f + HDR_CONTROL) = 0x80;
		cp(f + HDR_ADDR1, BCN_GROUP_ADDR, 6);
		cp(f + HDR_ADDR2, b, 6);
		cp(f + HDR_ADDR3, b, 6);
		R16(f + HDR_SIZE + PRB_INTERVAL) = (R8(b + APB_INTERVAL_1) << 8) | R8(b + APB_INTERVAL);
		R16(BSS_INTERVALS + 2 * n) = (R8(b + APB_INTERVAL_1) << 8) | R8(b + APB_INTERVAL);
		R8(f + HDR_SIZE + PRB_CAPABILITY) = R8(b + APB_CAPABILITY);
		R8(f + HDR_SIZE + PRB_CAPABILITY + 1) = R8(b + APB_CAPABILITY_1);
		R8(f + HDR_SIZE + PRB_NAME_ID) = 0;
		if (n < 32 && ((R16(BSS_NAME_SHOWN) >> n) & 1)) {
			i = 0;
			for (;;) {
				c = R8(b + APB_NAME + i);
				if (c == 0) {
					if (i < 0x20)
						R8(f + HDR_SIZE + PRB_NAME + i) = 0;
					break;
				}
				R8(f + HDR_SIZE + PRB_NAME + i) = c;
				i = (i + 1) & 0xFF;
				if (i >= 0x20)
					break;
			}
			R8(f + HDR_SIZE + PRB_NAME_BYTES) = i;
		} else {
			R8(f + HDR_SIZE + PRB_NAME_BYTES) = 0;
		}
		e = f + HDR_SIZE + PRB_NAME + R8(f + HDR_SIZE + PRB_NAME_BYTES);
		R8(e + IE_ID) = 1;
		mv(e, BCN_RATES, 10);
		e = e + 2 + R8(BCN_RATES + IE_BYTES);
		c = R8(b + APB_PHY);
		if (c == 2) {
			mv(e, b + APB_PHY, 7);
			e += 7;
		} else if (c == 3) {
			R8(e + IE_ID) = c;
			R8(e + IE_BYTES) = R8(b + APB_PHY_BYTES);
			R8(e + IE_BODY) = R8(b + APB_CHANNEL);
			e += 3;
		}
		R32(BCN_TIM_AT + 4 * n) = e;
		if (R8(tim + TIM_ID) != 5 || R8(tim + TIM_PERIOD) != R8(b + APB_DTIM_PERIOD)) {
			R8(tim + TIM_ID) = 5;
			R8(tim + TIM_PERIOD) = R8(b + APB_DTIM_PERIOD);
			R8(tim + TIM_CONTROL) = 0;
			R8(tim + TIM_MAP) = 0;
			R8(tim + TIM_BYTES) = 4;
		}
		cp(R32(BCN_TIM_AT + 4 * n), tim, R8(tim + TIM_BYTES) + 2);
		p = e + R8(R32(BCN_TIM_AT + 4 * n) + IE_BYTES) + 2;
		p += put_ie(p, BCN_COUNTRY);
		if (R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1) {
			p += put_ie(p, BCN_POWER_LESS);
			if (R32(CSA_ON + 4 * n) == 1) {
				R8(BCN_CSA + IE_CSA_LEFT) = R8(CSA_LEFT + n);
				cp(p, BCN_CSA, R8(BCN_CSA + IE_BYTES) + 2);
				p += R8(BCN_CSA + IE_BYTES) + 2;
			}
		}
		if (R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 0x10) {
			size = put_ie(p, BCN_MEASURES);
			e = p + size;
			l = R8(BCN_BSS_LOAD + IE_BYTES);
			if (l == 0) {
				size = 0;
			} else {
				R16(BCN_BSS_LOAD + IE_STATIONS) = R16(STA_COUNT);
				R8(BCN_BSS_LOAD + IE_LOAD) = R8(BCN_LOAD);
				v = R16(BCN_ADMISSION);
				R8(BCN_BSS_LOAD + IE_ADMISSION) = v;
				R8(BCN_BSS_LOAD + IE_ADMISSION_1) = v >> 8;
				cp(e, BCN_BSS_LOAD, l + 2);
				size = R8(BCN_BSS_LOAD + IE_BYTES) + 2;
			}
			p = e + size;
			if ((R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1) == 0)
				p += put_ie(p, BCN_POWER_LESS);
		}
		if (R32(CUR_BAND) == 0 && R8(BCN_MODE) != 1) {
			p = put_erp(p, own + BEL_MAKER, R8(own + BEL_MAKER_BYTES));
		}
		if (R8(b + APB_RSN) == 0x30) {
			R8(f + HDR_SIZE + PRB_CAPABILITY) = R8(f + HDR_SIZE + PRB_CAPABILITY) | 0x10;
			cp(BCN_RSN_COPY, b + APB_RSN, 0x16);
			cp(p, BCN_RSN_COPY, R8(BCN_RSN_COPY + IE_BYTES) + 2);
			p += R8(BCN_RSN_COPY + IE_BYTES) + 2;
		}
		cp(p, own + BEL_HT, R8(own + BEL_HT_BYTES));
		p += R8(own + BEL_HT_BYTES);
		l = R8(own + BEL_VHT_BYTES);
		cp(p, own + BEL_VHT, l);
		p += R8(own + BEL_VHT_BYTES);
		if (R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1) {
			if ((uint32_t)R8(BCN_MODE) - 0x10 <= 0xC) {
				p += put_ie(p, BCN_POWER_LIMITS);
				p += os_csa_wrapper_build(n, (uint8_t *)(uintptr_t)p);
			}
		}
		cp(p, own + BEL_MAKER, R8(own + BEL_MAKER_BYTES));
		e = R8(own + BEL_MAKER_BYTES) + p;
		if (R8(b + APB_WPA) == 0xDD) {
			R8(f + HDR_SIZE + PRB_CAPABILITY) = R8(f + HDR_SIZE + PRB_CAPABILITY) | 0x10;
			cp(BCN_WPA_COPY, b + APB_WPA, 0x18);
			cp(e, BCN_WPA_COPY, 0x18);
			e += 0x18;
		}
		if (R8(BCN_WMM) != 0 && R8(b + APB_WMM) == 0xDD) {
			cp(BCN_WMM_COPY, b + APB_WMM, 0x1A);
			cp(e, BCN_WMM_COPY, 0x1A);
			e += 0x1A;
		}
		last = R32(BCN_LAST_ELEMENT) + n * XEL_SIZE;
		l = R8(last + XEL_BYTES) | (R8(last + XEL_BYTES_1) << 8);
		if (l == 0) {
			size = 0;
		} else {
			cp(e, last + XEL_DATA, l);
			size = R8(last + XEL_BYTES) | (R8(last + XEL_BYTES_1) << 8);
		}
		R16(f + HDR_BYTES) = size + e - f - HDR_SIZE;
		os_bcn_put(n, f);
	}
	R16(desc + MACD_CLEARED_22) = 0;
	R8(desc + MACD_RESULT) = 1;
	R8(desc + MACD_RESULT + 1) = 0;
	R16(desc + MACD_RESULT + 2) = 0;
	R32(desc + MACD_CONTROL) = 0x1100;
	band = R32(CUR_BAND);
	w = R32(desc + MACD_RATE) & ~0x7F00u;
	if (band == 1) {
		w = (w + 0x500) & ~0x33u & ~0x800000u;
	} else {
		w = w & ~0x33u & ~0x8000u & ~0x800000u;
	}
	R32(desc + MACD_RATE) = w;
	rate = os_rate_entry(w);
	v = R32(desc + MACD_RATE);
	l = (R32(rate + RTE_WORD) >> 16) & 0x3F;
	R32(desc + MACD_RATE) = (v & ~(0x3Fu << 16)) | (l << 16);
	R8(desc + MACD_RATE + 3) = R32(rate + RTE_WORD) >> 24;
	R32(desc + MACD_RATE) = R32(desc + MACD_RATE) & ~0x30u;
	beacon_options(desc);
	R8(desc + MACD_CLEARED_B) = 0;
	R32(desc + MACD_FRAME) = f;
	R32(REG_CTRL) = R32(REG_CTRL) | 4;
	R8(desc + MACD_TIM) = R8(BCN_TIM_AT + 4 * n) - f - 8;
	R32(desc + MACD_DELAY) = 0;
	R32(desc + MACD_CLEARED) = 0;
	if (R32(BCN_SPREAD) != 0) {
		for (i = 0; i < 0x10; i++) {
			v = R32(REG_BEACON_INTERVAL) * i;
			other = R32(BCN_SLOTS) + i * BCN_SLOT_SIZE;
			R32(other + MACD_DELAY) = v << 10;
			R16(other + MACD_RESULT + 2) = R16(other + MACD_RESULT + 2) | 0x8000;
		}
		R32(REG_CTRL) = R32(REG_CTRL) | 0x2000000;
	}
	beacon_options(desc);
}

void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_csa_wrapper_build(uint32_t a, uint8_t *out);

/* stock 0x3C1C0: the probe response of the interface n at f (HDR), from its parameters b (APB): the elements of the beacon (os_beacon_build) without the TIM and
 * with the name always, then the one that the
 * host gives for the probe responses (BCN_LAST_ELEMENT_PRB). The RSN element takes the length of the copy made before it, as in the stock. Returns the length
 * of the frame with its
 * header. */
uint32_t os_probe_resp_build(uint32_t n, uint32_t b, uint32_t f)
{
	uint32_t own = n * BEL_SIZE + R32(BCN_ELEMENTS), p, k, t, last, size;

	R16(f + HDR_DURATION) = 0;
	R16(f + HDR_CONTROL) = 0x50;
	cp(f + HDR_ADDR1, BCN_GROUP_ADDR, 6);
	cp(f + HDR_ADDR2, b, 6);
	cp(f + HDR_ADDR3, b, 6);
	R16(f + HDR_SIZE + PRB_INTERVAL) = R8(b + APB_INTERVAL) | R8(b + APB_INTERVAL_1) << 8;
	R8(f + HDR_SIZE + PRB_CAPABILITY) = R8(b + APB_CAPABILITY);
	R8(f + HDR_SIZE + PRB_CAPABILITY + 1) = R8(b + APB_CAPABILITY_1);
	R8(f + HDR_SIZE + PRB_NAME_ID) = 0;
	for (k = 0; k < 0x20; ) {
		t = R8(b + APB_NAME + k);
		if (t == 0)
			break;
		R8(f + HDR_SIZE + PRB_NAME + k) = t;
		k++;
	}
	if (k < 0x20)
		R8(f + HDR_SIZE + PRB_NAME + k) = 0;
	R8(f + HDR_SIZE + PRB_NAME_BYTES) = k;
	p = f + HDR_SIZE + PRB_NAME + k;
	R8(p + IE_ID) = 1;
	mv(p, BCN_RATES, 10);
	p += 2 + R8(BCN_RATES + IE_BYTES);
	t = R8(b + APB_PHY);
	if (t == 2) {
		mv(p, b + APB_PHY, 7);
		p += 7;
	} else if (t == 3) {
		R8(p + IE_ID) = t;
		p += 3;
		R8(p - 3 + IE_BYTES) = R8(b + APB_PHY_BYTES);
		R8(p - 3 + IE_BODY) = R8(b + APB_CHANNEL);
	}
	p += put_ie(p, BCN_COUNTRY);
	if (R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1) {
		p += put_ie(p, BCN_POWER_LESS);
		if (R32(CSA_ON + n * 4) == 1) {
			R8(BCN_CSA + IE_CSA_LEFT) = R8(CSA_LEFT + n);
			cp(p, BCN_CSA, R8(BCN_CSA + IE_BYTES) + 2);
			p += R8(BCN_CSA + IE_BYTES) + 2;
		}
	}
	if (R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 0x10) {
		p += put_ie(p, BCN_MEASURES);
		size = p;
		if (R8(BCN_BSS_LOAD + IE_BYTES) != 0) {
			R16(BCN_BSS_LOAD + IE_STATIONS) = R16(STA_COUNT);
			R8(BCN_BSS_LOAD + IE_LOAD) = R8(BCN_LOAD);
			t = R16(BCN_ADMISSION);
			R8(BCN_BSS_LOAD + IE_ADMISSION) = t;
			R8(BCN_BSS_LOAD + IE_ADMISSION_1) = t >> 8;
			cp(size, BCN_BSS_LOAD, R8(BCN_BSS_LOAD + IE_BYTES) + 2);
			p = size + R8(BCN_BSS_LOAD + IE_BYTES) + 2;
		}
		if (!(R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1))
			p += put_ie(p, BCN_POWER_LESS);
	}
	if (R32(CUR_BAND) == 0 && R8(BCN_MODE) != 1) {
		p = put_erp(p, own + BEL_MAKER, R8(own + BEL_MAKER_BYTES));
	}
	if (R8(b + APB_RSN) == 0x30) {
		R8(f + HDR_SIZE + PRB_CAPABILITY) |= 0x10;
		cp(BCN_RSN_COPY, b + APB_RSN, R8(BCN_RSN_COPY + IE_BYTES) + 2);
		cp(p, BCN_RSN_COPY, R8(BCN_RSN_COPY + IE_BYTES) + 2);
		p += R8(BCN_RSN_COPY + IE_BYTES) + 2;
	}
	p = put(p, own + BEL_HT, R8(own + BEL_HT_BYTES));
	p = put(p, own + BEL_VHT, R8(own + BEL_VHT_BYTES));
	if ((R8(f + HDR_SIZE + PRB_CAPABILITY + 1) & 1) && (uint32_t)(R8(BCN_MODE) - 0x10) <= 0xC) {
		p += put_ie(p, BCN_POWER_LIMITS);
		p += os_csa_wrapper_build(n, (uint8_t *)(uintptr_t)p);
	}
	p = put(p, own + BEL_MAKER, R8(own + BEL_MAKER_BYTES));
	if (R8(b + APB_WPA) == 0xDD) {
		R8(f + HDR_SIZE + PRB_CAPABILITY) |= 0x10;
		cp(BCN_WPA_COPY, b + APB_WPA, 0x18);
		cp(p, BCN_WPA_COPY, 0x18);
		p += 0x18;
	}
	if (R8(b + APB_WMM) == 0xDD) {
		cp(BCN_WMM_COPY, b + APB_WMM, 0x1A);
		cp(p, BCN_WMM_COPY, 0x1A);
		p += 0x1A;
	}
	last = R32(BCN_LAST_ELEMENT_PRB) + n * 253;
	k = R8(last + XEL_BYTES_1) << 8 | R8(last + XEL_BYTES);
	size = 0;
	if (k != 0) {
		cp(p, last + XEL_DATA, k);
		size = R8(last + XEL_BYTES) | R8(last + XEL_BYTES_1) << 8;
	}
	t = p + size - f - 0x20;
	R16(f + HDR_BYTES) = t;
	return (t + 0x1C) & 0xFFFF;
}

/* ---- the start of the radio */

uint32_t os_answer_rates_set(void);
uint32_t os_regs_clr(void);
uint32_t os_timing(int32_t a);
uint32_t os_delay(uint32_t n);


typedef void (*v1_t)(uint32_t);
typedef void (*v0_t)(void);

/* our address goes to the table of the receiver, a byte at a time, when it is the one of a board (BOARD_STATE + 0xC); else that table is not used. With the
 * interrupts masked, which stay so
 * as the caller had them. */
static void table_section(void)
{
	uint32_t cpsr, v, i;

	v = R16(CFG_BSSID_2);
	cpsr = cpsr_read();
	R32(REG_BSSID_2) = v;
	cpsr_write_c(cpsr | 0xC0);
	if (R32(BOARD_ADDR_FILTER) != 0) {
		R16(CFG_ADDR_LEARNT) = 1;
		R32(SYS_REGS + 0x64) = R32(SYS_REGS + 0x64) | 8;
		R32(REG_FILTER_1) = 0;
		R32(REG_FILTER_2) = 0;
		R32(REG_FILTER_3) = 0;
		i = 0;
		do {
			os_delay(10);
			v = R8(CFG_ADDR + i);
			R32(REG_FILTER_WRITE) = i | 0x208;
			R32(REG_FILTER_0) = v;
			i++;
		} while ((int32_t)i < 6);
		R32(REG_FILTER_ON) = 1;
		R32(REG_FILTER_CTRL) = 0x10004;
		R32(REG_BSS_MAP) = 1;
	} else {
		R16(CFG_ADDR_LEARNT) = 0;
		R32(SYS_REGS + 0x64) = R32(SYS_REGS + 0x64) & ~8u;
		R32(REG_FILTER_ON) = 0;
		R32(REG_BSS_MAP) = 0;
		R32(REG_FILTER_CTRL) = 0;
	}
	cpsr_write_c(cpsr);
}

/* the 192 register clears (counter 0x80 .. 0x13F): the control word loses its bit 12 once, then each turn writes the counter in CLR + 0x28 and zero in
 * CLR + 0x24 and at the address CLR | CLR >> 26 = REG_PAIRS_LOW, with the interrupts masked by os_cpsr_mask_d4(0xC0); the value that
 * service returns (the old CPSR without its low 6 bits) is handed back to it after the stores.  Ends with the control word set to 0x3300B000 and
 * the bit 1 of H + 0xE80 replaced by the bit 0. */
static void clear_section(void)
{
	uint32_t i = 0x80, o, v, fp = REG_PAIRS_CTRL | (REG_PAIRS_CTRL >> 26);

	R32(REG_PAIRS_CTRL) = R32(REG_PAIRS_CTRL) & ~0x1000u;
	do {
		o = os_cpsr_mask_d4(0xC0);
		R32(REG_PAIRS_INDEX) = i;
		R32(REG_PAIRS_HIGH) = 0;
		R32(fp) = 0;
		os_cpsr_mask_d4(o);
		i++;
	} while (i < 0x140);
	R32(REG_PAIRS_CTRL) = 0x3300B000;
	v = R32(MAC_REGS + 0xE80);
	R32(MAC_REGS + 0xE80) = (v & ~2u) | 1;
}

/* stock 0x471C: the radio starts from the data s (BSR): our address, the rates, the antennas, the distance go to RADIO_CFG and to the registers, the times on
 * the air are computed (os_answer_rates_set,
 * os_timing). Other antennas than those in use: the calibration is to be made again (word RADIO_AGAIN). Several copies are read by nobody: map.h says
 * which.
 * Returns CFG_TX_CHAINS. */
uint32_t os_bss_start(uint32_t s)
{
	uint32_t rx, tx, again = 0, n, x;

	os_copy6((const uint8_t *)(uintptr_t)(s + BSR_ADDR), (uint8_t *)(uintptr_t)CFG_ADDR);
	os_copy6((const uint8_t *)(uintptr_t)(s + BSR_ADDR), (uint8_t *)(uintptr_t)CFG_BSSID);
	R16(CFG_START_A) = R8(s + BSR_A);
	R16(CFG_START_28) = R16(s + BSR_28);
	R8(CFG_START_2C) = R8(s + BSR_2C);
	R16(CFG_START_AID) = R16(s + BSR_AID) & ~1u;
	R32(RX_ANTENNAS) = R16(s + BSR_RX_ANTENNAS);
	R8(CFG_START_B) = R8(s + BSR_B);
	R8(CFG_LONG_PREAMBLE_WANTED) = R8(s + BSR_LONG_PREAMBLE);
	R8(CFG_START_47) = R8(s + BSR_47);
	n = R8(s + BSR_NOISE_FIXED);
	R8(CFG_NOISE_FIXED) = n;
	R8(CFG_START_73) = R8(s + BSR_73);
	if (n != 0)
		R32(MAC_REGS + 0x80C) = R32(MAC_REGS + 0x80C) | 0x100;
	os_memcpy((uint8_t *)(uintptr_t)CFG_START_TABLE, (const uint8_t *)(uintptr_t)(s + BSR_TABLE), 0x10);
	rx = R8(s + BSR_RX_ANTENNAS) & 0xF;
	R32(RX_ANTENNAS) = rx;
	tx = R8(s + BSR_TX_ANTENNAS) & 0xF;
	R32(TX_ANTENNAS) = tx;
	R32(CFG_TX_ANTENNAS_2) = tx;
	R32(CFG_TX_ANTENNAS) = tx;
	R32(CFG_OFDM_ANTENNAS) = R32(s + BSR_OFDM_ANTENNAS);
	R32(CFG_START_3C) = R32(s + BSR_3C);
	R32(CFG_START_40) = R32(s + BSR_40);
	if (R32(RX_ANTENNAS_WANTED) != rx || R32(TX_ANTENNAS_WANTED_1) != tx || R32(TX_ANTENNAS_WANTED_2) != tx || R32(TX_ANTENNAS_WANTED) != tx)
		again = 1;
	R32(RX_ANTENNAS_WANTED) = rx;
	(void)R32(BOARD_KIND);
	R8(ANTENNAS_KEPT) = rx;
	R32(TX_ANTENNAS_WANTED_1) = tx;
	R32(TX_ANTENNAS_WANTED_2) = tx;
	R32(TX_ANTENNAS_WANTED) = tx;
	os_memcpy((uint8_t *)(uintptr_t)CFG_RATES, (const uint8_t *)(uintptr_t)(s + BSR_RATES), 0xC);
	os_memcpy((uint8_t *)(uintptr_t)CFG_HT_CAPS, (const uint8_t *)(uintptr_t)(s + BSR_HT_CAPS), 0x1C);
	R8(CFG_START_4A) = R8(s + BSR_4A);
	R32(REG_OWN_ADDR) = R32(CFG_ADDR);
	R32(REG_OWN_ADDR_2) = R16(CFG_ADDR_2);
	os_copy6((const uint8_t *)(uintptr_t)(s + BSR_ADDR), (uint8_t *)(uintptr_t)CFG_BSSID);
	R32(REG_BSSID) = R32(CFG_BSSID);
	table_section();
	(void)os_answer_rates_set();
	(void)os_regs_clr();
	(void)os_timing(R16(s + BSR_KM));
	if (R32(STAT_COUNT + 4) != 0)
		clear_section();
	if (again != 0) {
		R32(RADIO_AGAIN) = 1;
	}
	x = R32(TX_ANTENNAS);
	n = 0;
	if (x & 1)
		n = 1;
	if (x & 2)
		n++;
	if (x & 4)
		n++;
	if (x & 8)
		n++;
	if (n != 0)
		n--;
	R32(CFG_TX_CHAINS) = n;
	return n;
}
