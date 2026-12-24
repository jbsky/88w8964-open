/* obj.c - packet objects and their flags */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "rate_record.h"

/* stock 0x43EA0: station n, the bit b of RCT_SESSIONS set (b from 32 on: nothing). Returns 0 (the stock reads the word RATE_LAST_CLEARED and returns 0 either way). */
uint32_t os_rate_session_on(uint32_t n, uint32_t b)
{
	uint32_t o = RCT_OF(n), s = b & 0xFF;

	R8(o + RCT_SESSIONS) = (uint8_t)(R8(o + RCT_SESSIONS) | (s < 32 ? 1u << s : 0));
	return 0;
}

/* stock 0x43EB8: the same, the bit cleared; returns 1. */
uint32_t os_rate_session_off(uint32_t n, uint32_t b)
{
	uint32_t o = RCT_OF(n), s = b & 0xFF;

	R8(o + RCT_SESSIONS) = (uint8_t)(R8(o + RCT_SESSIONS) & ~(s < 32 ? 1u << s : 0));
	return 1;
}

/* ------------------------------------------------------------------ 0xD4808410 */
/* stock 0xD4808410 (D48 image): the byte G + 0x18 follows a (0 / 1): switching it from 0 to nonzero takes the ThreadX object
 * G + 0x120 (ROM ROM_TIMER_ACTIVATE), from nonzero to 0 releases it (ROM ROM_TIMER_DEACTIVATE).  Returns the stock r0 of each path (the ROM result,
 * or the old byte). */
uint32_t os_mu_timer_run(uint32_t a)
{
	uint32_t o = R8(MU_ON), r = o;

	if (a != 0) {
		if (o == 0)
			r = TX1(ROM_TIMER_ACTIVATE)(MU_TIMER);
	} else if (o != 0) {
		r = TX1(ROM_TIMER_DEACTIVATE)(MU_TIMER);
	}
	R8(MU_ON) = (uint8_t)a;
	return r;
}
/* ------------------------------------------------------------------ 0xD480980C */
/* stock 0xD480980C (D48 image): with the ThreadX object G + 0xEC taken (ROM ROM_MUTEX_GET(G + 0xEC, -1); a nonzero result is returned),
 * the byte SND_GROUP of the stations of the MU group p takes its number when f is set, else 0xFF; then the
 * object is given back (tail call of the ROM ROM_MUTEX_PUT).  p == 0 returns 0. */
uint32_t os_mu_group_mark(const uint32_t *p, uint32_t f)
{
	uint32_t b, i, r;

	if (p == 0)
		return 0;
	b = f != 0 ? R8((uintptr_t)p + MUG_ID) : 0xFF;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 0xFFFFFFFFu);
	if (r != 0)
		return r;
	for (i = 0; i < 3; i++) {
		r = R32((uintptr_t)p + MUG_STATIONS + 4 * i);
		if (r != 0)
			R8(r + STN_SOUNDING + SND_GROUP) = (uint8_t)b;
	}
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}
/* stock 0x1EFC: copy the payload of the record p (length = halfword at +2 minus 4, from +4) to the
 * write pointer CRC_COPY_AT and advance the pointer; returns the new pointer. */
uint32_t os_cmd_download_part(const uint8_t *p)
{
	uint32_t n = (uint16_t)(R16((uintptr_t)p + 2) - 4);
	uint32_t v;

	os_memcpy((uint8_t *)(uintptr_t)R32(CRC_COPY_AT), p + 4, n);
	v = R32(CRC_COPY_AT) + n;
	R32(CRC_COPY_AT) = v;
	return v;
}

/* stock 0x4A94: apply the request p (+4 = what to switch: bit 0 / bit 1, +5 = value).  Bit 0: set
 * or clear bit 0 of the flag byte ATTENUATION_ON; when set, snapshot the bank registers 0x77 / 0x5B..0x5E /
 * 0x2C9 / 0x326 into the list at LIST_ATTENUATION and reload the bank from it.  Bit 1: same for bit 1 and
 * the byte CFG_ATTENUATION.  Returns what the stock leaves in r0: ATTENUATION_ON, CFG_STATS, or the end of the
 * reloaded bank list. */
uint32_t os_cmd_attenuation(const uint8_t *p)
{
	const uint32_t flag = ATTENUATION_ON, t = LIST_ATTENUATION;
	uint32_t f = R8(flag), k = R8((uintptr_t)p + 4), v, r;

	if (k & 1) {
		if (R8((uintptr_t)p + 5) == 0) {
			R8(flag) = f & ~1u;
			return flag;
		}
		f |= 1;
		R8(flag) = f;
		R8(t + RVL_VALUE_OF(6)) = os_bank_read(0x77) & ~0x20u;
		R8(t + RVL_VALUE_OF(0)) = os_bank_read(0x5B) & 0x80;
		R8(t + RVL_VALUE_OF(1)) = os_bank_read(0x5C) & 0x80;
		R8(t + RVL_VALUE_OF(2)) = os_bank_read(0x5D) & 0x80;
		r = os_bank_read(0x5E) & 0x80;
		R8(t + RVL_VALUE_OF(3)) = r;
		v = R8(t + RVL_VALUE_OF(0)) | 0x80;
		R8(t + RVL_VALUE_OF(0)) = v;
		R8(t + RVL_VALUE_OF(0)) = v | (R8((uintptr_t)p + 5) & 0x7F);
		R8(t + RVL_VALUE_OF(1)) = R8(t + RVL_VALUE_OF(1)) | (R8((uintptr_t)p + 5) & 0x7F);
		R8(t + RVL_VALUE_OF(2)) = R8(t + RVL_VALUE_OF(2)) | (R8((uintptr_t)p + 5) & 0x7F);
		R8(t + RVL_VALUE_OF(3)) = r | (R8((uintptr_t)p + 5) & 0x7F);
		R8(t + RVL_VALUE_OF(4)) = 0;
		R8(t + RVL_VALUE_OF(5)) = 0;
		R8(t + RVL_VALUE_OF(8)) = (os_bank_read(0x2C9) & 0xF9) | 1;
		R8(t + RVL_VALUE_OF(9)) = (uint8_t)-(int32_t)R8((uintptr_t)p + 5);
		R8(t + RVL_VALUE_OF(7)) = os_bank_read(0x326) & 0x7F;
		return bank_load_ret((const uint16_t *)t);
	}
	if (k & 2) {
		uint32_t x = R8((uintptr_t)p + 5);

		if (x == 0) {
			R8(flag) = f & ~2u;
			return flag;
		}
		R8(flag) = f | 2;
		R8(CFG_ATTENUATION) = (uint8_t)x;
		return RADIO_CFG;
	}
	return flag;
}

/* stock 0xE970: when p[+0xE8] == 1, load the bank register lists LIST_5GHZ (always), then one list
 * chosen by the mode p[+0xEC] (1 / 4 / 5), and, for p[+0xF8] == 0x30 / 0x40, a second pair of lists
 * (a base list, then one per mode).  Returns what the stock leaves in r0: the last word tested, or
 * the end of the last list loaded. */
uint32_t os_bank_lists(const uint32_t *p)
{
	uint32_t m = R32((uintptr_t)p + DEV_BAND);

	if (m != 1)
		return m;
	os_bank_load((const uint16_t *)LIST_5GHZ);
	m = R32((uintptr_t)p + DEV_WIDTH);
	if (m == 1)
		os_bank_load((const uint16_t *)LIST_5GHZ_40);
	else if (m == 4)
		os_bank_load((const uint16_t *)LIST_5GHZ_80);
	else if (m == 5)
		os_bank_load((const uint16_t *)LIST_5GHZ_160);
	m = R32((uintptr_t)p + DEV_REGION);
	if (m == 0x30) {
		os_bank_load((const uint16_t *)LIST_REGION30);
		m = R32((uintptr_t)p + DEV_WIDTH);
		if (m == 1)
			return bank_load_ret((const uint16_t *)LIST_REGION30_40);
		if (m == 4)
			return bank_load_ret((const uint16_t *)LIST_REGION30_80);
		if (m == 5)
			return bank_load_ret((const uint16_t *)LIST_REGION30_160);
	} else if (m == 0x40) {
		os_bank_load((const uint16_t *)LIST_REGION40);
		m = R32((uintptr_t)p + DEV_WIDTH);
		if (m == 1)
			return bank_load_ret((const uint16_t *)LIST_REGION40_40);
		if (m == 4)
			return bank_load_ret((const uint16_t *)LIST_REGION40_80);
		if (m == 5)
			return bank_load_ret((const uint16_t *)LIST_REGION40_160);
	}
	return m;
}

/* stock 0x393AC: the element 0xC4 at `out`, which wraps BCN_CSA_WIDTH and BCN_POWER_LIMITS (those that have a body), while the interface n of 802.11ac
 * announces a change of channel.
 * Returns its size, 0 = none. */
uint32_t os_csa_wrapper_build(uint32_t n, uint8_t *out)
{
	const uint32_t wide = BCN_CSA_WIDTH, lim = BCN_POWER_LIMITS;
	uint8_t head[2];
	uint32_t size = 0, len, to;

	if (R32(CSA_ON + 4 * n) != 1)
		return 0;
	if (R8(BCN_MODE) - 0x10u > 0xC)
		return 0;
	if (R8(lim + IE_BYTES) == 0 && R8(wide + IE_BYTES) == 0)
		return 0;
	head[0] = 0xC4;
	head[1] = 0;
	os_memcpy(out, head, 2);
	to = (uintptr_t)out + 2;
	size = 2;
	len = R8(wide + IE_BYTES);
	if (len != 0) {
		os_memcpy((uint8_t *)to, (const uint8_t *)wide, len + 2);
		len = R8(wide + IE_BYTES);
		to += 2 + len;
		size = len + 4;
		head[1] = head[1] + len + 2;
	}
	len = R8(lim + IE_BYTES);
	if (len != 0) {
		os_memcpy((uint8_t *)to, (const uint8_t *)lim, len + 2);
		head[1] = head[1] + R8(lim + IE_BYTES) + 2;
		size = R8(lim + IE_BYTES) + size + 2;
	}
	R8((uintptr_t)out + IE_BYTES) = head[1];
	return size;
}

/* stock 0x3F790: every rate the MAC can send at (RATES_VHT, RATES_HT, RATES_LEGACY) gets its number in the power tables (os_code_find: bits 16..20 of its
 * rate word). Returns the last word stored. */
uint32_t os_power_codes_number(void)
{
	uint32_t p, i, w, r = 0;

	p = RATES_VHT;
	for (i = 0; i < 1120; i++, p += RTE_SIZE) {
		w = R32(p + RTE_WORD) & ~0x1F0000u;
		R32(p + RTE_WORD) = w;
		r = os_code_find(2, (w >> 8) & 0xF, 8);
		r = R32(p + RTE_WORD) | (r << 16);
		R32(p + RTE_WORD) = r;
	}
	p = RATES_HT;
	for (i = 0; i < 452; i++, p += RTE_SIZE) {
		w = R32(p + RTE_WORD) & ~0x1F0000u;
		R32(p + RTE_WORD) = w;
		r = os_code_find(1, (w >> 8) & 0x1F, 8);
		r = R32(p + RTE_WORD) | (r << 16);
		R32(p + RTE_WORD) = r;
	}
	p = RATES_LEGACY;
	for (i = 0; i < 80; i++, p += RTE_SIZE) {
		w = R32(p + RTE_WORD) & ~0x1F0000u;
		R32(p + RTE_WORD) = w;
		r = os_code_find(0, (w >> 8) & 0xF, 8);
		r = R32(p + RTE_WORD) | (r << 16);
		R32(p + RTE_WORD) = r;
	}
	return r;
}

/* ------------------------------------------------------------------ 0x3BE24 .. 0x3BEEC */
/* a host command has changed what the beacon of the interface n says: it is to be made again */
#define BEACON_AGAIN(n)							\
	do {								\
		R32(BCN_CHANGED + 4 * (n)) = BSS_PARAMS(n);		\
		return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);		\
	} while (0)

/* stock 0x3BE24: the element 0x07 of all the interfaces: the country, its channels and powers (125 bytes) */
uint32_t os_country_set(uint32_t n, const uint8_t *src)
{
	os_memcpy((uint8_t *)BCN_COUNTRY, src, 0x7D);
	BEACON_AGAIN(n);
}

/* stock 0x3BE60: no country any more */
uint32_t os_country_clear(uint32_t n)
{
	os_memset_std((uint8_t *)BCN_COUNTRY, 0, 0x7D);
	BEACON_AGAIN(n);
}

/* stock 0x3BEA0: what is put last in the beacons of the interface n (src: XEL) */
uint32_t os_beacon_tail_set(uint32_t n, const uint8_t *src)
{
	os_memcpy((uint8_t *)(uintptr_t)(R32(BCN_LAST_ELEMENT) + XEL_SIZE * n), src, XEL_SIZE);
	BEACON_AGAIN(n);
}

/* stock 0x3BEEC: what is put last in its probe responses (src: XEL, 253 bytes) */
uint32_t os_probe_tail_set(uint32_t n, const uint8_t *src)
{
	os_memcpy((uint8_t *)(uintptr_t)(R32(BCN_LAST_ELEMENT_PRB) + 253 * n), src, 0xFD);
	BEACON_AGAIN(n);
}

/* ------------------------------------------------------------------ 0x41D60 */
/* stock 0x41D60: the rate control record p (RCT) of the station v is emptied, with its two lists of RATE_LISTS: it has no rate yet. Returns 1. */
uint32_t os_rate_record_clear(uint8_t *p, uint32_t v)
{
	uint32_t q = (uint32_t)(uintptr_t)p;

	rate_record_new(q, v);
	rate_failures_clear(q);
	R32(q + RCT_LAST) = 0xFF;
	os_memset_std((uint8_t *)(uintptr_t)(R32(RATE_LISTS) + (v << 7)), 0, 16 * RCE_SIZE);
	return 1;
}

/* ------------------------------------------------------------------ 0x3A078 */
/* stock 0x3A078: the parameters of the 16 interfaces before the host gives any: our address, no name, a beacon each 100 units, the rates 6 to 54 Mbit/s (6,
 * 12 and 24 basic). Returns 0x24,
 * the last r0 of the stock. */
uint32_t os_bss_defaults(void)
{
	uint32_t i;

	for (i = 0; i < 16; i++) {
		uintptr_t b = BSS_PARAMS(i);

		R8(b + APB_INTERVAL) = 100;
		R8(b + APB_INTERVAL_1) = 0;
		R8(b + APB_TYPE) = 1;
		R8(b + APB_DTIM_PERIOD) = 1;
		R8(b + APB_NAME) = 0;
		os_memcpy((uint8_t *)b, (const uint8_t *)MAC_ADDR, 6);
		R8(b + APB_BASIC_RATES + 3) = 0;
		R8(b + APB_RATES + 1) = 18;
		R8(b + APB_RATES + 3) = 36;
		R8(b + APB_RATES + 5) = 72;
		R8(b + APB_RATES + 6) = 96;
		R8(b + APB_RATES + 7) = 108;
		R8(b + APB_RATES + 8) = 0;
		R8(b + APB_BASIC_RATES) = 12;
		R8(b + APB_BASIC_RATES + 1) = 24;
		R8(b + APB_BASIC_RATES + 2) = 48;
		R8(b + APB_RATES) = 12;
		R8(b + APB_RATES + 2) = 24;
		R8(b + APB_RATES + 4) = 48;
	}
	return 0x24;
}
