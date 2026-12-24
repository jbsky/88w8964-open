/* pkt_ctl.c - interfaces and keys at the packet level, quota and restart of the receiver, spectral scan */
#include "map.h"
#include "firmware.h"
#include "open_calls.h"
#include "../named/named.h"
#include "records.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD480BA94, 8 B: table for word +0x21 not 0 */
const uint32_t mode_d480ba94[2] NAMED(0xD480BA94) = {
	0x004AC4A0, 0x005A6888
};
/* 0xD480BA9C, 16 B: table for word +0x21 == 0 */
const uint32_t mode_d480ba9c[4] NAMED(0xD480BA9C) = {
	0x00249F00, 0x002625A0, 0x004AC4A0, 0x005A6888
};
/* 0xD48058C8, 8 B: name given by os_spectral_setup */
const char s_spec_d48058c8[8] NAMED(0xD48058C8) = "spec";

/* the interfaces that are on (BSS_ON) send their beacons (set = 1), or do not */
static inline __attribute__((always_inline)) void flag_bits(uint32_t set)
{
	uint32_t map = R32(REG_BEACON_MAP), k;

	for (k = 0; k < 16; k++) {
		if (R8(BSS_ON + k) != 0) {
			if (set)
				map |= 1u << k;
			else
				map &= ~(1u << k);
		}
	}
	R32(REG_BEACON_MAP) = map;
}

/* ------------------------------------------------------------------ 0x34FF0 */
/* stock 0x34FF0: the received frames that the host asks for: the byte + 8 of the command p = where: 0 = on the channel of the interfaces, 1 = while a frame
 * is sent off channel, any other =
 * during a visit. All the data, management and control frames on the channel of the interfaces: LISTEN_ONLY, the queues close and no beacon goes; anything
 * else ends it. The new quota
 * is used at once when it is for the present situation. Returns 1. */
uint32_t os_rx_quota_cmd(const uint8_t *p)
{
	uint32_t where = p[8], n, now = 0;

	if (where == 0) {
		os_rx_quota_set(0, p);
		if (R8(OFFCHAN_BUSY) != 0)
			return 1;
		if (R16(QUOTAS_ASKED + QUO_DATA) == 0xFFFF && R16(QUOTAS_ASKED + QUO_MANAGEMENT) == 0xFFFF && R16(QUOTAS_ASKED + QUO_CONTROL) == 0xFFFF) {
			R32(LISTEN_ONLY) = 1;
			os_queues_enabled_set(0);
			flag_bits(0);
		} else if (R32(LISTEN_ONLY) != 0) {
			R32(LISTEN_ONLY) = 0;
			os_queues_enabled_set(0x7F);
			flag_bits(1);
		}
		os_rx_stamp_set(0, QUOTAS_ASKED);
		return 1;
	}
	n = where == 1 ? 1 : 2;
	os_rx_quota_set(n, p);
	if (R8(OFFCHAN_BUSY) != 0 && R32(OFFCHAN_REQUEST) != 0 && R8(R32(OFFCHAN_REQUEST) + VIS_KIND) == (where == 1 ? 1 : 0))
		now = 1;
	if (R32(LISTEN_ONLY) != 0) {
		R32(LISTEN_ONLY) = 0;
		os_queues_enabled_set(0x7F);
		flag_bits(1);
	}
	if (now != 0)
		os_rx_stamp_set(0, QUOTAS_ASKED + (n << 5));
	return 1;
}
/* ------------------------------------------------------------------ 0xD48056A4 */
/* stock 0xD48056A4 (host command 0x1175, p = the command): the spectral measure is set up, once: its clocks and its control block (SPEC_CONTROL). The function
 * that would get the addresses and the mode is not in this firmware. Byte + 8 = 0: only a bit of the control block. Returns what the stock left in r0. */
uint32_t os_spectral_setup(uint8_t *p)
{
	uint32_t c = u32((uint32_t)(uintptr_t)p + 0x3D), b;

	if (p[8] == 0) {
		R32(SPEC_CONTROL) = c;
		R32(c + 4) = R32(c + 4) | 4;
		return c;
	}
	if (R32(SPEC_READY) != 0)
		return (uint32_t)(uintptr_t)p;
	R32(SPEC_READY) = 1;
	R32(SYS_REGS + 0xBC) = R32(SYS_REGS + 0xBC) | 2;
	R32(SYS_REGS) = R32(SYS_REGS) | 0x80000000;
	R32(SYS_REGS + 0x48) = R32(SYS_REGS + 0x48) | 0x240000;
	b = R8(BOARD_BAND);
	if (b != 2 && b != 1 && b != 3) {
		p[6] = 1;
		p[7] = 0;
		return (uint32_t)(uintptr_t)p;
	}
	R32(SPEC_CONTROL) = c;
	((g1_t)os_mask_or)(0x400000);
	R32(c + 4) = R32(c + 4) | 0xC;
	return c;
}

/* ------------------------------------------------------------------ 0x213E8 */
/* stock 0x213E8: the receiver starts again on the channel in use, with the interrupts masked: the frames received from now on carry the new channel
 * (os_rx_stamp_set, bits as in
 * os_channel_word). Returns the register 0x8000AE80. */
uint32_t os_rx_restart(void)
{
	uint32_t k, cpsr, v;

	k = ((R8(CUR_BAND) & 3) << 14) + ((R8(CUR_WIDTH) & 7) << 11) + ((R8(CUR_PRIMARY_POS) & 7) << 8) + R8(CUR_CHANNEL);
	if (R16(CFG_CHANNEL_WANTED) != R16(CFG_CHANNEL_SET) || R8(CFG_WIDTH_WANTED) != R8(CFG_WIDTH_SET))
		k |= 0x20000;
	cpsr = cpsr_read();
	cpsr_write_c(cpsr | 0xC0);
	R32(REG_RX_RESET) = 0x80000000;
	R32(MAC_REGS + 0x46C) = 0;
	R32(MAC_REGS + 0x470) = 0;
	os_bank_rmw(0x80, 0x1F, 1);
	os_bank_rmw(0x326, 0xC0, 0xC0);
	R32(MAC_REGS + 0xE80) = R32(MAC_REGS + 0xE80) & ~4u;
	R32(REG_RX_CTRL) = 0xC0723B76;
	os_tick_wait(0x10);
	R32(REG_RESTART) = 4;
	os_tick_wait(0x200);
	R32(REG_RX_POSTED) = 0;
	os_rx_ring_restart(k, 0);
	R32(REG_RX_RESET) = 0x80000000;
	R32(REG_RX_CTRL) = 0xC0723F6E;
	v = R32(MAC_REGS + 0xE80) | 4;
	R32(MAC_REGS + 0xE80) = v;
	R32(REG_IRQ_MASK_A) = 0x9C08A882;
	cpsr_write_c(cpsr);
	return v;
}

/* ------------------------------------------------------------------ 0xD48002B4 */
/* stock 0xD48002B4 (record p; the stock pushes r0, r4-fp, lr): with the IRQs masked (the stock service 0xD480B0FC(0x80), restored with its result) the words
 * STAT_REG_830 and + 0x20 get the words 0x8000A830 and 0x8000A834 added, and the 0x78-byte block STAT_TOTALS is copied to the local s.  After the restore,
 * for i = 1..n (n = the halfword STAT_COUNT) the word STAT_SINCE + 4 i = s[i] - the word STAT_COPY + 4 i.  Then the sum t = the words SINCE_REG_830 + 0x20 goes to
 * SINCE_REGS_SUM and is added to the word STAT_REGS_SUM; u = the words SINCE_58 - 0x14 - 0x1C - 0x5C goes to SINCE_REST and is added to the word
 * STAT_REST; s[6] = u and s[9] = t are copied, with s, to STAT_COPY (0x78 bytes), then the block STAT_SINCE is copied to p + 4.  n is at most 29. */
void os_cmd_stat_diff(uint8_t *p)
{
	uint32_t s[30], m, n, i, t, u;

	m = os_cpsr_mask_d4(0x80);
	R32(STAT_REG_830) = R32(MAC_REGS + 0x830) + R32(STAT_REG_830);
	R32(STAT_REG_834) = R32(MAC_REGS + 0x834) + R32(STAT_REG_834);
	os_memcpy((uint8_t *)s, (const uint8_t *)STAT_TOTALS, 0x78);
	os_cpsr_mask_d4(m);
	n = R16(STAT_COUNT);
	for (i = 1; i <= n; i++)
		R32(STAT_SINCE + 4 * i) = s[i] - R32(STAT_COPY + 4 * i);
	t = R32(SINCE_REG_834) + R32(SINCE_REG_830);
	R32(SINCE_REGS_SUM) = t;
	t += R32(STAT_REGS_SUM);
	R32(STAT_REGS_SUM) = t;
	u = R32(SINCE_58) - R32(SINCE_14) - R32(SINCE_REG_830) - R32(SINCE_5C);
	R32(SINCE_REST) = u;
	u += R32(STAT_REST);
	R32(STAT_REST) = u;
	s[6] = u;
	s[9] = t;
	os_memcpy((uint8_t *)STAT_COPY, (const uint8_t *)s, 0x78);
	os_memcpy(p + 4, (const uint8_t *)STAT_SINCE, 0x78);
}

/* ------------------------------------------------------------------ 0xD4807BF8 */
/* stock 0xD4807BF8 (record p, unit id a, flag f, address m; the stock pushes r4-r6, lr and uses r12): a zero word +0x30 of p gives 0xFFFFFFFF.  Else the bits of the
 * registers 0x8000AE84 (low 12 bits = 0x500) and 0x8000A868 (|= 0x10) are set, the six bytes OWN_ADDRS + a + 4 + 0x40 k / + 0x24 + 0x40 k (k = 0..2) are gathered in
 * a local and compared with the six bytes at m by the Thumb service 0xD480A6DC.  A difference: |= 0xC in the register SYS_REGS + 0x64; when f is set the byte
 * BSS_HIGHEST_16 (c) is the new id a = c + 0x10, the byte OWN_ADDR_OF + the old a gets it and c + 1 goes back; os_own_addr_put(0, m, 0, a) runs, and (f clear) the unit a is
 * switched off by os_iface_off; the word MAC_REGS + 0x37C is cleared.  In every case os_iface_on(a) runs and a is returned. */
uint32_t os_iface_add(const uint8_t *p, uint32_t a, uint32_t f, const uint8_t *m)
{
	uint8_t buf[8] __attribute__((aligned(4)));
	uint32_t base, k, c;

	if (R32((uintptr_t)p + 0x30) == 0)
		return 0xFFFFFFFF;
	R32(MAC_REGS + 0xE84) = (R32(MAC_REGS + 0xE84) & ~0xFFFu) | 0x500;
	R32(MAC_REGS + 0x868) = R32(MAC_REGS + 0x868) | 0x10;
	base = OWN_ADDRS + (a & 0xFF);
	for (k = 0; k < 3; k++) {
		R8((uintptr_t)buf + 2 * k) = R8(base + 4 + 0x40 * k);
		R8((uintptr_t)buf + 2 * k + 1) = R8(base + 0x24 + 0x40 * k);
	}
	if (THUMB(AT_MEMCMP_LIB, g3_t)((uint32_t)(uintptr_t)m, (uint32_t)(uintptr_t)buf, 6) != 0) {
		R32(SYS_REGS + 0x64) = R32(SYS_REGS + 0x64) | 0xC;
		if (f != 0) {
			c = R8(BSS_HIGHEST_16);
			R8(OWN_ADDR_OF + a) = (uint8_t)(c + 0x10);
			a = c + 0x10;
			R8(BSS_HIGHEST_16) = (uint8_t)(c + 1);
			os_own_addr_put(0, m, 0, a);
		} else {
			os_own_addr_put(0, m, 0, a);
			os_iface_off(a);
		}
		R32(REG_FILTER_ON) = 0;
	}
	os_iface_on(a);
	return a;
}

/* ------------------------------------------------------------------ 0x34D2C */
/* stock 0x34D2C (record p, e = p + 0x10; stock saves r4-r6, lr and uses r12): the byte +8 of p picks the case.  0: the byte +0x16 k (below 0xC) gives the code
 * 1, 0, 0, 0, 3, 0, 4, 4, 6, 5, 7, 8 and os_key_group_bind(e, code, the byte +5) is the result (a tail call; 0 for a k of 0xC or more).  2: os_key_mark_cmd(e + 0x3A, the
 * byte +5) (a tail call).  1 and 3: the stock service 0x29114(e + 0x3A, e + 0xE, the byte e[2], the byte e[8], the byte e[0xC], the byte +5, m) with m = 0 (1) or 1 (3) is
 * the result.  Any other value returns p.
 * Not in the stock: m = 2 when the word e[4] has KEY_RX_GROUP, a group key of somebody else (only a mesh neighbour makes a difference, see 0x29114). */
#define KEY_RX_GROUP 2
uint32_t os_key_cmd(uint8_t *p)
{
	uint32_t e = (uint32_t)(uintptr_t)p + 0x10, t = p[8], k, code = 0;

	if (t == 0) {
		k = p[0x16];
		if (k < 0xC)
			code = ((k == 0) ? 1 : (k == 4) ? 3 : (k == 6 || k == 7) ? 4 : (k == 8) ? 6 : (k == 9) ? 5 : (k == 10) ? 7 : (k == 11) ? 8 : 0);
		return os_key_group_bind((const uint16_t *)(uintptr_t)e, code, p[5]);
	}
	if (t == 1 || t == 3) {
		return os_key_station_bind(e + 0x3A, e + 0xE, R8(e + 2), R8(e + 8), R8(e + 0xC), p[5], t == 1 ? 0 : (R8(e + 4) & KEY_RX_GROUP) ? 2 : 1);
	}
	if (t == 2)
		return os_key_mark_cmd(e + 0x3A, p[5]);
	return (uint32_t)(uintptr_t)p;
}

/* ------------------------------------------------------------------ 0xD4809634 */
/* stock 0xD4809634: the station p is not measured any more: it leaves the report, whose next stations move down by one, then MU_STATE and MU_PENDING. Returns
 * 0 when it was not there, else the result of ThreadX for the mutex. */
uint32_t os_mu_station_drop(uint8_t *p)
{
	uint32_t n = (uint32_t)(uintptr_t)p + STN_SOUNDING, r4, r5, c, t, cnt, f = 0, r;

	if (R32(n + SND_NEXT) == 0)
		return 0;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 5);
	if (r != 0)
		return r;
	r4 = R32(MU_STATE);
	c = R32(MU_REPORT_BUF);
	for (r5 = 0; r5 < R32(MU_NODE_COUNT); r5++) {
		if (f != 0) {
			R16(r4 + SND_INDEX) = (uint16_t)(R16(r4 + SND_INDEX) - 1);
		} else if (r4 - STN_SOUNDING == (uint32_t)(uintptr_t)p) {
			R16(r4 + SND_INDEX) = 0xFFFF;
			cnt = R8(c + MRP_STATION_COUNT) | (R8(c + MRP_STATION_COUNT + 1) << 8);
			t = c + MRS_SIZE * r5;
			THUMB(AT_MEMMOVE_LIB, g3_t)(t + MRP_STATIONS, t + MRP_STATIONS + MRS_SIZE, (cnt - r5 - 1) * MRS_SIZE);
			cnt = R8(c + MRP_STATION_COUNT) | (R8(c + MRP_STATION_COUNT + 1) << 8);
			f = 1;
			R8(c + MRP_STATION_COUNT) = (uint8_t)(cnt - 1);
			R8(c + MRP_STATION_COUNT + 1) = (uint8_t)((cnt - 1) >> 8);
		}
		r4 = R32(r4 + SND_NEXT);
	}
	os_list_del((uint32_t *)MU_STATE, (uint32_t *)(uintptr_t)n);
	if (R32(n + SND_PENDING_NEXT) != 0)
		os_list_del((uint32_t *)(MU_PENDING), (uint32_t *)(uintptr_t)(n + SND_PENDING_NEXT));
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}
/* ------------------------------------------------------------------ 0xD4803AA8 */
/* stock 0xD4803AA8 (source bytes s, destination d; stock saves r4-r8, sb, sl, lr and uses r12): ten interpolated runs of ten bytes (100 bytes at d) from the ten steps
 * s[j] -> s[j + 1].  Per run: the base k (a signed halfword, 0 at first) and a = s[j]: d[0] = a + k; the slope q = floor(diff / 10) computed with the multiply by 0x6667
 * (as the stock does), diff = the signed halfword (s[j + 1] << 8) - (a << 8 as a signed halfword); then d[1 + p] = the byte ((x + q * (p + 1) + 0x80) >> 8) + k + 1 + p for
 * p = 0..8 (x = the signed halfword a << 8); k becomes the signed halfword k + 10.  After the last run the Thumb service 0xD480A6B8(d + 100, 0x1C, 0x63) runs.  Returns 1. */
uint32_t os_interp(const uint8_t *s, uint8_t *d)
{
	int32_t k = 0, x, y, diff, q, p, kk;
	uint32_t j, t;

	for (j = 0; j < 10; j++) {
		d[0] = (uint8_t)(s[j] + k);
		x = (int16_t)(s[j] << 8);
		y = s[j + 1] << 8;
		kk = (int16_t)(k + 1);
		diff = (int16_t)(y - x);
		t = (uint32_t)(diff < 0 ? ~diff : diff) * 0x6667;
		q = ((int32_t)t >> 18) - ((int32_t)t >> 31);
		if (diff < 0)
			q = ~q;
		for (p = 0; p < 9; p++)
			d[1 + p] = (uint8_t)((((x + q * (p + 1) + 0x80) >> 8) & 0xFF) + kk + p);
		k = (int16_t)(kk + 9);
		d += 10;
	}
	THUMB(AT_MEMSET_LIB, g3_t)((uint32_t)(uintptr_t)d, 0x1C, 0x63);
	return 1;
}

/* ------------------------------------------------------------------ 0xD4803BBC */
/* stock 0xD4803BBC (a = the channel): the settings of its range of channels (PRT, the first one whose PRT_CHANNEL is not below a): PROF_BYTES and the three next ones,
 * PROFILE_STATE from the width of the channel, the radio register 0x57, and the five curves of POWER_CURVES, 0x80 bytes each, drawn between their points.
 * Without one, each curve gives its index back and 0 is returned (the settings then come from the memory that follows the table, as in the stock); else 1. */
uint32_t os_port_settings_load(uint32_t a)
{
	uint32_t i = 0, n = R32(PROF_PORT_COUNT), e = R32(PROF_PORTS), b, v, k;

	if (n != 0) {
		while (a > R8(e + PRT_CHANNEL)) {
			i++;
			e += PRT_SIZE;
			if (n <= i)
				break;
		}
	}
	R8(PROF_BYTES) = R8(e + PRT_VALUES);
	R8(PROF_BYTE_1) = R8(e + PRT_VALUE_1);
	R8(PROF_BYTE_2) = R8(e + PRT_VALUE_2);
	R8(PROF_BYTE_3) = R8(e + PRT_VALUE_3);
	b = R8(CFG_WIDTH_SET);
	if (b == 4)
		v = R8(e + PRT_WIDTH_4);
	else if (b == 3)
		v = R8(e + PRT_WIDTH_3);
	else if (b == 0)
		v = R8(e + PRT_WIDTH_0);
	else
		v = R8(e + PRT_WIDTH_OTHER);
	R8(PROFILE_STATE) = (uint8_t)v;
	os_bank_write(0x57, R8(e + PRT_BANK_57));
	if (i >= R32(PROF_PORT_COUNT)) {
		for (i = 0; i < 0x80; i++)
			for (k = 0; k < 5; k++)
				R8(POWER_CURVES + 0x80 * k + i) = (uint8_t)i;
		return 0;
	}
	for (k = 0; k < 5; k++)
		os_interp((const uint8_t *)(e + PRT_CURVES + 0xC * k), (uint8_t *)(POWER_CURVES + 0x80 * k));
	return 1;
}
