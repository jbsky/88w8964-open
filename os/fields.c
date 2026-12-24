/* fields.c - one-line accesses: a word read, set or cleared for a caller of another domain */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "access.h"

/* ------------------------------------------------------------------ 0x4BF0 */
/* stock 0x4BF0: the place (0 to 7) of the 5 GHz channel x in its block of 160 MHz, 0 for any other number. The blocks follow each other from the channel 36,
 * and from 149 for the numbers that are one more than a multiple of 4. */
uint32_t os_chan_place(uint32_t x)
{
	uint32_t high = x & 1, d = x - (high ? 149 : 36), place = 0;

	if (!(x & 2) && d <= (high ? 199 - 149 : 144 - 36))
		place = (d & 31) >> 2;
	return place;
}

/* ------------------------------------------------------------------ 0x620C, 0x6288 */
/* stock 0x620C: indirect read through the window at MAC_REGS: select entry (x >> 3) & 0x1FF
 * (command 0x200 in reg 0x310) and return reg 0x318 (x & 4) or reg 0x314. */
uint32_t os_ind_read(uint32_t x)
{
	R32(REG_INDIRECT_ADDR) = ((x >> 3) & 0x1FF) | 0x200;
	if (x & 4)
		return R32(REG_INDIRECT_HIGH);
	return R32(REG_INDIRECT_LOW);
}

/* ------------------------------------------------------------------ 0x7BF0.. */
/* stock 0x7BF0: read byte-register n of the MMIO bank at RADIO_REGS (only when the enable
 * flag at IO_READ_ON is set, else 0). */
uint32_t os_bank_read(uint32_t n)
{
	if (R32(IO_READ_ON) == 0)
		return 0;
	return R32(RADIO_REGS + 4 * n) & 0xFF;
}

/* ------------------------------------------------------------------ 0x89E0 */
/* stock 0x89E0: clear bits 10..17 of reg 0x10 and the low byte of reg 0xE0 of the block at
 * PLL_REGS. */
void os_blk_clear(void)
{
	R32(PLL_REGS + 0x10) &= ~0x3FC00u;
	R32(PLL_REGS + 0xE0) &= ~0xFFu;
}

/* ------------------------------------------------------------------ 0x1D3D0, 0x1D508, 0x1D600 */
/* stock 0x1D3D0: the five functions HOOK_CAL_1 to HOOK_CAL_5 of the device state p */
void os_radio_hooks_cal(uint32_t *p)
{
	const uint32_t q = (uint32_t)(uintptr_t)p - DEV_STATE;

	R32(q + HOOK_CAL_1) = AT_CAL_NOTHING_1;
	R32(q + HOOK_CAL_4) = AT_CAL_NOTHING_2;
	R32(q + HOOK_CAL_2) = AT_CAL_NOTHING_3;
	R32(q + HOOK_CAL_3) = AT_CAL_NOTHING_4;
	R32(q + HOOK_CAL_5) = AT_CAL_NOTHING_5;
}

/* stock 0x1D600: write 0xFB to the register REG_BF_CTRL. */
void os_bf_ctrl_reset(void)
{
	R32(REG_BF_CTRL) = 0xFB;
}

/* stock 0x3CBF0: 1 = the station n can receive the short preamble */
uint32_t os_sta_short_preamble(uint32_t n)
{
	return (R8(STA(n) + ASSOC_PEER + PEER_CAPS) >> 5) & 1;
}

/* stock 0x3CC60: the map of the legacy rates of the station n (PEER_RATES) */
uint32_t os_sta_legacy_rates(uint32_t n)
{
	return (R8(STA(n) + ASSOC_PEER + PEER_RATES) | (uint32_t)R8(STA(n) + ASSOC_PEER + PEER_RATES_1) << 8) & 0xFFFF;
}

/* stock 0x3CC84: the map of its HT rates (PEER_HT_RATES) */
uint32_t os_sta_ht_rates(uint32_t n)
{
	return R8(STA(n) + ASSOC_PEER + PEER_HT_RATES) | R32(STA(n) + ASSOC_PEER + PEER_HT_RATES_1) << 8;
}

/* ------------------------------------------------------------------ 0x3D5F0, 0x3DC6C, 0x3DC0C */
/* stock 0x3D5F0: 1 while the visit under way is a spectral measure (VIS_KIND 2) */
uint32_t os_visit_is_spectral(void)
{
	if (R8(OFFCHAN_BUSY) == 0)
		return 0;
	return R8(R32(OFFCHAN_REQUEST) + VIS_KIND) == 2 ? 1 : 0;
}

/* stock 0xD48027D0 (D48 image): 1 when the byte at NODE_SCHED is zero, else 0. */
uint32_t os_nodes_quiet(void)
{
	return R8(NODE_SCHED) == 0;
}

/* stock 0x11F60: the byte at CAL_CLASS0_LOADED. */
uint32_t os_cal_2ghz_loaded(void)
{
	return R8(CAL_CLASS0_LOADED);
}

/* ------------------------------------------------------------------ 0x30CC */
/* stock 0x30CC: search the 56-record table of 16-bit pairs at KEY_PAIRS (record = {value, key},
 * 4 bytes) for key == x, two records per step; returns the matching record's value or 0. */
uint32_t os_key_lookup(uint32_t x)
{
	uint32_t i;

	for (i = 0; i < 0x38; i += 2) {
		uint32_t e = KEY_PAIRS + 4 * i;

		if (R16(e + 2) == x)
			return R16(e);
		if (R16(e + 6) == x)
			return R16(e + 4);
	}
	return 0;
}

/* stock 0x7C64: bank register n |= v (byte wide); current value read only if the read flag is
 * set, result written only if the write flag is set. */
void os_bank_or(uint32_t n, uint32_t v)
{
	uint32_t cur = 0;

	if (R32(IO_READ_ON) != 0)
		cur = R32(RADIO_REGS + 4 * n) & 0xFF;
	cur = (cur | v) & 0xFF;
	if (R32(IO_WRITE_ON) != 0)
		R32(RADIO_REGS + 4 * n) = cur;
}

/* stock 0x7C9C: bank register n &= ~v (byte wide), same flags as 0x7C64. */
void os_bank_bic(uint32_t n, uint32_t v)
{
	uint32_t cur = 0;

	if (R32(IO_READ_ON) != 0)
		cur = R32(RADIO_REGS + 4 * n) & 0xFF;
	cur &= ~v;
	if (R32(IO_WRITE_ON) != 0)
		R32(RADIO_REGS + 4 * n) = cur;
}

/* stock 0x6288: indirect write: select, wait for busy (bit 16 of reg 0x310) to drop, store v
 * in data reg 0x318 (x & 4) or 0x314, then commit with command 0x400. */
void os_ind_write(uint32_t x, uint32_t v)
{
	uint32_t ix = (x >> 3) & 0x1FF;

	R32(REG_INDIRECT_ADDR) = ix | 0x200;
	while (R32(REG_INDIRECT_ADDR) & 0x10000)
		;
	if (x & 4)
		R32(REG_INDIRECT_HIGH) = v;
	else
		R32(REG_INDIRECT_LOW) = v;
	R32(REG_INDIRECT_ADDR) = ix | 0x400;
}

/* ------------------------------------------------------------------ 0xC4EC */
/* stock 0xC4EC: walk the register-patch table at LIST_PATCH ({u16 off; u32 mask; u32 val}, 12 bytes
 * per record, ends at off == 0xFFFF) and apply *(base+off) = (*(base+off) & ~mask) | val.
 * Returns the number of records. */
uint32_t os_regs_patch(uint32_t base)
{
	uint32_t n = 0;
	uint32_t e = LIST_PATCH;

	while (R16(e) != 0xFFFF) {
		uint32_t off = R16(e);
		uint32_t mask = R32(e + 4);
		uint32_t val = R32(e + 8);
		uint32_t v = R32(base + off);

		v = (v & ~mask) | val;
		n++;
		e = LIST_PATCH + 12 * n;
		R32(base + off) = v;
	}
	return n;
}

/* ------------------------------------------------------------------ 0x2664 */
/* stock 0x2664: bounded byte compare; returns the first non-zero (int8) difference, else 0. */
int32_t os_memcmp_i8(const uint8_t *a, const uint8_t *b, uint32_t n)
{
	while (n--) {
		int8_t d = (int8_t)(*a++ - *b++);

		if (d)
			return d;
	}
	return 0;
}

/* ------------------------------------------------------------------ 0x2DB0 */
/* stock 0x2DB0: interrupt/timer block init sequence. */
void os_tick_init(void)
{
	uint32_t m;

	R32(TICK_START) = R32(CLOCK_US);
	R32(REG_INTR_DISABLE) = 0xFFFFFFFF;
	m = R32(TICK_STATE) | 0x120;
	R32(TICK_STATE) = m;
	R32(REG_INTR_ENABLE) = m & 0x4001A2;
	R32(WATCH_0) = 0;
	R32(WATCH_0 | (WATCH_0 >> 27)) = 0;
	R32(WATCH_0 + 4) = 0xA55A6996;
	R32(REG_TIMER_MATCH_1) = 0x226;
	R32(REG_TIMER_CTRL) = R32(REG_TIMER_CTRL) | 0xB0;
	R32(REG_TIMER_CAUSE) = 0xFFFFFFFD;
	R32(REG_TIMER_MASK) = R32(REG_TIMER_MASK) | 2;
}

/* ------------------------------------------------------------------ 0x1C14 */
/* stock 0x1C14: the memory at a, b bytes long, is added to MEMORY_MAP, unless there are 20 of them. */
void os_log_push(uint32_t a, uint32_t b)
{
	uint32_t q = R32(MEMORY_MAP);
	uint32_t n = R8(q + MML_COUNT);

	if (n >= 0x14)
		return;
	R32(q + MML_ADDR + 8 * n) = a;
	R32(q + MML_BYTES + 8 * n) = b;
	R8(R32(MEMORY_MAP) + MML_COUNT) = n + 1;
}

/* ------------------------------------------------------------------ 0x10640, 0x12CAC */
/* stock 0x10640: slot idx (0 or 1) of the byte table at CRYSTAL_SLOTS: flag it in tab[2], store *val;
 * returns 1, or 0 if idx (low byte) >= 2. */
uint32_t os_crystal_slot_set(uint32_t idx, const uint8_t *val)
{
	idx &= 0xFF;
	if (idx >= 2)
		return 0;
	R8(CRYSTAL_SLOTS_MASK) |= (uint8_t)(1u << idx);
	R8(CRYSTAL_SLOTS + idx) = *(volatile const uint8_t *)val;
	return 1;
}

/* stock 0x105BC: slot idx (0 or 1) of the byte table at BAND_SLOTS: flag bit idx in
 * tab[2] and store *val in tab[idx].  Returns 1, or 0 if idx (low byte) >= 2. */
uint32_t os_band_slot_set(uint32_t idx, const uint8_t *val)
{
	volatile uint8_t *tab = (volatile uint8_t *)BAND_SLOTS;

	idx &= 0xff;
	if (idx >= 2)
		return 0;
	tab[2] |= (uint8_t)(1u << idx);
	tab[idx] = *val;
	return 1;
}

/* stock 0x12CAC: if slot idx of the table at BAND_SLOTS is flagged, merge its low nibble into the
 * low nibble of *p and return 1; else 0. */
uint32_t os_band_slot_get(uint32_t idx, uint8_t *p)
{
	uint32_t t, v;

	idx &= 0xFF;
	if (idx >= 2)
		return 0;
	if (!(R8(BAND_SLOTS_MASK) & (1u << idx)))
		return 0;
	t = R8(BAND_SLOTS + idx);
	v = *(volatile uint8_t *)p;
	*(volatile uint8_t *)p = (uint8_t)((v & 0xF0) | (t & 0xF));
	return 1;
}

/* ------------------------------------------------------------------ 0x108B4 .. 0x11094 */
/* stock 0x108B4 / 0x109A4: matrix cell store.  a < 7 selects the row group, flag bit a of byte
 * b at base+0x540, cell at base + 192a + 48b + 12c + 4d receives *p as 4 little-endian bytes.
 * Returns 1, or 0 when a >= 7. */
static uint32_t cell4_put(uint32_t base, uint32_t a, const uint32_t *p, uint32_t b, uint32_t c,
			  uint32_t d)
{
	uint32_t cell, v;

	if (a >= 7)
		return 0;
	cell = base + 192 * a + 48 * b + 12 * c + 4 * d;
	R8(base + b + 0x540) |= (uint8_t)(1u << a);
	v = *(volatile const uint32_t *)p;
	R8(cell) = (uint8_t)v;
	R8(cell + 1) = (uint8_t)(v >> 8);
	R8(cell + 2) = (uint8_t)(v >> 16);
	R8(cell + 3) = (uint8_t)(v >> 24);
	return 1;
}

uint32_t os_cell_put_a(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c, uint32_t d)
{
	return cell4_put(CAL_47, a, p, b, c, d);
}

uint32_t os_cell_put_b(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c, uint32_t d)
{
	return cell4_put(CAL_48, a, p, b, c, d);
}

/* stock 0x10A94: cell at CAL_4A + 64a + 16b + 4c, flag bit a in byte (4b + c) at +0x1C0. */
uint32_t os_cell_put_64(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c)
{
	uint32_t base = CAL_4A, cell, v;

	if (a >= 7)
		return 0;
	R8(base + 4 * b + c + 0x1C0) |= (uint8_t)(1u << a);
	cell = base + 64 * a + 16 * b + 4 * c;
	v = *(volatile const uint32_t *)p;
	R8(cell) = (uint8_t)v;
	R8(cell + 1) = (uint8_t)(v >> 8);
	R8(cell + 2) = (uint8_t)(v >> 16);
	R8(cell + 3) = (uint8_t)(v >> 24);
	return 1;
}

/* stock 0x10B74: 8-byte cell at CAL_4B + 32a + 8b, flag bit a in byte b at +0xE0. */
uint32_t os_cell_put_32(uint32_t a, const uint32_t *p, uint32_t b)
{
	uint32_t base = CAL_4B, cell, lo, hi;

	if (a >= 7)
		return 0;
	R8(base + b + 0xE0) |= (uint8_t)(1u << a);
	cell = base + 32 * a + 8 * b;
	lo = *(volatile const uint32_t *)p;
	hi = *(volatile const uint32_t *)(p + 1);
	R8(cell) = (uint8_t)lo;
	R8(cell + 1) = (uint8_t)(lo >> 8);
	R8(cell + 2) = (uint8_t)(lo >> 16);
	R8(cell + 3) = (uint8_t)(lo >> 24);
	R8(cell + 4) = (uint8_t)hi;
	R8(cell + 5) = (uint8_t)(hi >> 8);
	R8(cell + 6) = (uint8_t)(hi >> 16);
	R8(cell + 7) = (uint8_t)(hi >> 24);
	return 1;
}

/* stock 0x11038: 4-byte cell at CAL_49 + 16a + 4b, flag bit a in byte b at +0x70. */
uint32_t os_cell_put_16(uint32_t a, const uint32_t *p, uint32_t b)
{
	uint32_t base = CAL_49, cell, v;

	if (a >= 7)
		return 0;
	R8(base + b + 0x70) |= (uint8_t)(1u << a);
	cell = base + 16 * a + 4 * b;
	v = *(volatile const uint32_t *)p;
	R8(cell) = (uint8_t)v;
	R8(cell + 1) = (uint8_t)(v >> 8);
	R8(cell + 2) = (uint8_t)(v >> 16);
	R8(cell + 3) = (uint8_t)(v >> 24);
	return 1;
}

/* stock 0x11094: read back the cell stored by 0x11038 into *p when its flag is set; 1/0. */
uint32_t os_cell_get(uint32_t a, uint32_t *p, uint32_t b)
{
	uint32_t base = CAL_49, cell;

	if (a >= 7)
		return 0;
	if (!(R8(base + b + 0x70) & (1u << a)))
		return 0;
	cell = base + 16 * a + 4 * b;
	*(volatile uint32_t *)p = (uint32_t)R8(cell) | (uint32_t)R8(cell + 1) << 8 |
				  (uint32_t)R8(cell + 2) << 16 | (uint32_t)R8(cell + 3) << 24;
	return 1;
}

/* stock 0x3CC0C: 1 = LDPC is used for the rates of the kind k of the station n (1 HT, 2 VHT): it has it, and RATE_LDPC allows it. (With RATE_LDPC at 0 the
 * answer is 0 too.) */
uint32_t os_sta_ldpc(uint32_t n, uint32_t k)
{
	uint32_t w = R32(RATE_LDPC);
	uint32_t r = w & 0xFF;
	uint32_t f = 0;

	if (k == 2)
		f = (R8(STA(n) + ASSOC_PEER + PEER_VHT_CAPS) >> 4) & 1;
	else if (k == 1)
		f = R8(STA(n) + ASSOC_PEER + PEER_HT_CAPS) & 1;
	if (w != f)
		r = 0;
	return r;
}

/* stock 0x3DC0C (host command 0x1171, a = its 7 words): the rings of the visits: the host gives the addresses of its two rings and of the two words of index
 * (a[6]), and gets those of four
 * words of ours. Both indexes of the answers start at 0. */
void os_visit_rings_set(volatile uint32_t *a)
{
	volatile uint32_t *q = (volatile uint32_t *)(uintptr_t)R32(OFFCHAN_SLOT);
	volatile uint32_t *c;

	q[VRG_REQUESTS / 4] = a[0];
	q[VRG_ANSWERS / 4] = a[1];
	a[2] = (uint32_t)(uintptr_t)&q[2];
	a[3] = (uint32_t)(uintptr_t)&q[VRG_READ_DONE / 4];
	a[4] = (uint32_t)(uintptr_t)&q[4];
	a[5] = (uint32_t)(uintptr_t)&q[5];
	q[VRG_ON / 4] = 1;
	c = (volatile uint32_t *)(uintptr_t)a[6];
	q[VRG_INDEX / 4] = (uint32_t)(uintptr_t)c;
	c[0] = 0;
	c = (volatile uint32_t *)(uintptr_t)((volatile uint32_t *)(uintptr_t)R32(OFFCHAN_SLOT))[VRG_INDEX / 4];
	c[1] = 0;
}

/* ------------------------------------------------------------------ 0x2A23C */
/* stock 0x2A23C: copy the 3 halfwords at p into slot idx (< 16) of the table at
 * (*(BSS_TABLE)) + 64 idx, into BOARD_ADDR, and mirror them at OWN_ADDR..OWN_ADDR_2. */
void os_addr_slot(uint32_t idx, volatile const uint16_t *p)
{
	uint32_t slot = R32(BSS_TABLE) + idx * 64;
	uint32_t h0;

	if (idx >= 0x10)
		return;
	R16(slot + BSS_ADDR) = p[0];
	R16(slot + BSS_ADDR_1) = p[1];
	R16(slot + BSS_ADDR_2) = p[2];
	h0 = p[0];
	R16(BOARD_STATE) = h0;
	R16(BOARD_ADDR_1) = p[1];
	R16(BOARD_ADDR_2) = p[2];
	R16(OWN_ADDR) = h0;
	R16(OWN_ADDR_1) = R16(BOARD_ADDR_1);
	R16(OWN_ADDR_2) = R16(BOARD_ADDR_2);
}

/* stock 0x20FE4: the constant 0xC0008100. */
uint32_t os_const_mac_block(void)
{
	return 0xC0008100u;
}

/* stock 0x2100C: 0x226. */
uint32_t os_const_226(void)
{
	return 0x226;
}

/* stock 0xD4808330 (D48 image): 0xFF. */
uint32_t os_const_ff(void)
{
	return 0xFF;
}

/* stock 0x43E10: the column of the maps of RATE_MAPS */
uint32_t os_rate_map_column(void)
{
	return R16(RATE_COLUMN);
}

/* stock 0x624: write 0x80000000 to the coprocessor 15 register c9, c12, 1 (performance monitor count enable set);
 * returns 0x80000000. */
uint32_t os_pmcnten_set(void)
{
	uint32_t v = 0x80000000u;

	__asm__ volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(v) : "memory");
	return v;
}

/* stock 0x777C: constant 0 (empty hook). */
uint32_t os_chan_hook_empty(void)
{
	return 0;
}

/* ------------------------------------------------------------------ small readers */
/* stock 0xD7E8: low byte of the word at *p. */
uint32_t os_load_byte(const uint32_t *p)
{
	return *p & 0xFF;
}

/* stock 0xE350: constant 2. */
uint32_t os_two(void)
{
	return 2;
}

/* stock 0xE43C: read the status register REG_HOST_COMMAND. */
uint32_t os_status_read(void)
{
	return R32(REG_HOST_COMMAND);
}

/* stock 0x3DC6C: 1 when there is no visit, or when it is over */
uint32_t os_visit_none(void)
{
	uint32_t o = R32(OFFCHAN_REQUEST);
	uint32_t s;

	if (o == 0)
		return 1;
	s = R8(o + VIS_STEP);
	return s <= 1 ? 1 : 0;
}

/* stock 0x3C6E4: clear the three words at p. */
uint32_t os_zero3(uint32_t *p)
{
	volatile uint32_t *q = p;

	q[0] = 0;
	q[1] = 0;
	q[2] = 0;
	return (uint32_t)(uintptr_t)p;
}

/* stock 0xECFC: the eight functions HOOK_104 to HOOK_120 of the device state p */
uint32_t os_radio_hooks_2(uint32_t *p)
{
	const uint32_t q = (uint32_t)(uintptr_t)p - DEV_STATE;

	R32(q + HOOK_104) = AT_BANK_REGS_SINGLE;
	R32(q + HOOK_10C) = AT_ONE;
	R32(q + HOOK_BANK) = AT_RATE_TAB;
	R32(q + HOOK_RADAR) = AT_BANK_LISTS;
	R32(q + HOOK_LIST_80) = AT_TAB_PICK_HALF;
	R32(q + HOOK_LIST) = AT_TAB_PICK_MODE;
	R32(q + HOOK_120) = AT_SLOT_MODE;
	R32(q + HOOK_108) = AT_BANK_REGS_PAIR;
	return (uint32_t)(uintptr_t)p;
}

/* ------------------------------------------------------------------ 0x3B380 */
/* stock 0x3B380: the centre of the block that holds the channel x, for the width m: 4 = 40 MHz, 5 = 80 MHz, 6 = 160 MHz. A number that is not a 5 GHz channel
 * of such a block comes back as it is, but for 160 MHz: 50. Any other m: x. */
uint32_t os_chan_map_code(uint32_t x, uint32_t m)
{
	if (m == 6)
		return chan_from_to(x, 100, 128) || chan_from_to(x, 149, 177) ? chan_centre(x, 32) : 50;
	if ((m == 4 || m == 5) && (chan_from_to(x, 36, 64) || chan_from_to(x, 100, 144) || chan_from_to(x, 149, 161)))
		return chan_centre(x, m == 4 ? 8 : 16);
	return x;
}

/* ------------------------------------------------------------------ D48 image */
/* stock 0xD4807678 / 0xD4806858: set (x != 0) or clear bit 2 / bit 3 of the register REG_RX_CTRL;
 * returns the value written. */
uint32_t os_rx_ctrl_bit2(uint32_t x)
{
	uint32_t v = R32(REG_RX_CTRL);

	v = x != 0 ? v | 4 : v & ~4u;
	R32(REG_RX_CTRL) = v;
	return v;
}

uint32_t os_rx_enable(uint32_t x)
{
	uint32_t v = R32(REG_RX_CTRL);

	v = x != 0 ? v | 8 : v & ~8u;
	R32(REG_RX_CTRL) = v;
	return v;
}

/* stock 0xD48078B4: register REG_TIMER_ON = its value | 1 when x != 0, else 0; returns it. */
uint32_t os_timer_run(uint32_t x)
{
	uint32_t v = 0;

	if (x != 0)
		v = R32(REG_TIMER_ON) | 1;
	R32(REG_TIMER_ON) = v;
	return v;
}

/* stock 0xD4809CF8: LINK_LEAK_MAX = x %, unless x is 0. Returns the new limit, or x. */
uint32_t os_mu_leak_max_set(uint32_t x)
{
	uint32_t v = x;

	if (x != 0) {
		v = (uint32_t)(((uint64_t)0x51EB851F * (x << 14)) >> 32) >> 5;
		R32(LINK_LEAK_MAX) = v;
	}
	return v;
}

/* stock 0xD480B430: clear the four halfwords at p; returns p. */
uint32_t os_zero4h(uint16_t *p)
{
	volatile uint16_t *q = p;

	q[0] = 0;
	q[1] = 0;
	q[2] = 0;
	q[3] = 0;
	return (uint32_t)(uintptr_t)p;
}

/* stock 0xD480B4E4: fill 5 bytes at p with the low byte of v (word store, then a byte store);
 * returns p. */
uint32_t os_fill5(uint8_t *p, uint32_t v)
{
	volatile uint32_t *w = (volatile uint32_t *)p;

	v &= 0xFF;
	v |= v << 8;
	v |= v << 16;
	*w = v;
	*(volatile uint8_t *)(p + 4) = (uint8_t)v;
	return (uint32_t)(uintptr_t)p;
}

/* stock 0x4323C: *out = the number of the legacy rate k (in units of 500 kbit/s) in RATE_NUMBERS; returns 1, or 0 when it is not there. */
uint32_t os_legacy_rate_number(uint32_t k, uint8_t *out)
{
	uint32_t i = 0;

	if (R8(RATE_NUMBERS) == 0xFF)
		return 0;
	do {
		if (R8(RATE_NUMBERS + 2 * i) == k) {
			*(volatile uint8_t *)out = R8(RATE_NUMBERS + 2 * i + 1);
			return 1;
		}
		i++;
	} while (R8(RATE_NUMBERS + 2 * i) != 0xFF);
	return 0;
}

/* stock 0x4017C: the rate a of the table of the record p (RCT) goes on trial: the list that the queues use gets it and the seven below it (the slowest one
 * again when there are none left), one try each but the last, which gets RATE_TRIES
 * less 8, all with the beamforming bit; what was counted for the rate before is forgotten. Returns a. */
uint32_t os_rate_trial_begin(uint32_t *p, uint32_t a)
{
	uint32_t pp = (uintptr_t)p;
	uint32_t base = R32(RATE_LISTS) + (R32(pp + RCT_STATION) << 7);
	uint32_t i, w, t;

	R32(pp + RCT_TRIAL) = a;
	if (R8(pp + RCT_MU) != 0)
		base += 8 * RCE_SIZE;
	for (i = 0; i < 8; i++) {
		uint32_t d = base + RCE_SIZE * i;
		uint32_t s = a - i;
		uint32_t sp = s >= 58 ? pp : pp + RCE_SIZE * s;		/* RCT_RATES is added below */

		R32(d + RCE_WORD) = R32(sp + RCT_RATES + RCE_WORD);
		R32(d + RCE_NUMBER) = R32(sp + RCT_RATES + RCE_NUMBER);
		w = R32(d + RCE_NUMBER);
		t = R32(d + RCE_WORD);
		R32(d + RCE_WORD) = t | 0x800000;
		R32(d + RCE_NUMBER) = (w & ~0xF0000u) + 0x10000;
	}
	w = R32(base + 7 * RCE_SIZE + RCE_NUMBER);
	w = (w & ~0xF0000u) | (((R8(RATE_TRIES) - 8u) & 0xF) << 16);
	R32(base + 7 * RCE_SIZE + RCE_NUMBER) = w;
	R32(pp + RCT_TRIES_ALL) = 0;
	R32(pp + RCT_TRIES) = 0;
	R32(pp + RCT_FAILED) = 0;
	R32(pp + RCT_CLEARED_10) = 0;
	R32(pp + RCT_TRIES_OUT) = 0;
	R32(pp + RCT_VERDICT_MS) = 0;
	R32(pp + RCT_USED) = 0;
	R32(pp + RCT_RATE_MS) = 0;
	R32(pp + RCT_MU_LOW_MS) = 0;
	return a;
}

/* stock 0x34EF0: the received frames that the host asks for, from the command p, go to the quota n of QUOTAS_ASKED: the subtypes and the bytes (2700 at most)
 * of four kinds of frames, then the period and the rate. Returns the quota. */
uint32_t os_rx_quota_set(uint32_t n, const uint8_t *p)
{
	uint32_t d = QUOTAS_ASKED + QUO_SIZE * n;
	uint32_t q = (uintptr_t)p;
	uint32_t v, k;

#define B(o) ((uint32_t)R8(q + (o)))
	R16(d + QUO_DATA) = B(9) | B(10) << 8;
	for (k = 0; k < 4; k++) {
		uint32_t o = 0xB + 4 * k;

		v = B(o) | B(o + 1) << 8;
		R16(d + QUO_DATA_BYTES + 4 * k) = v;
		if (v > 0xA8C)
			R16(d + QUO_DATA_BYTES + 4 * k) = 0xA8C;
		if (k < 3)
			R16(d + QUO_MANAGEMENT + 4 * k) = B(o + 2) | B(o + 3) << 8;
	}
	R32(d + QUO_PERIOD) = B(0x19) | B(0x1A) << 8 | B(0x1B) << 16 | B(0x1C) << 24;
	R32(d + QUO_RATE) = B(0x1D) | B(0x1E) << 8 | B(0x1F) << 16 | B(0x20) << 24;
#undef B
	return d;
}

/* stock 0x3FF24: the word TICKS. */
uint32_t os_ticks(void)
{
	return R32(TICKS);
}

/* ---- the flag stub 0xD480204C of the D48 image */

/* stock 0xD480204C (a, b, c, d, e; only d and e are read): r2 = (halfword e + 0xA > 1) goes to the word CAL_USABLE and the stock entry 0xD4801CD0 is entered
 * (branch) with r0 = e, r1 = CAL_USABLE, r2 = that flag, r3 = d and the same stack argument e: its result is the result.  The tail is a plain call here. */
uint32_t os_boot_config_read(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	uint32_t f = R16(e + DEV_REVISION) > 1 ? 1 : 0;

	(void)a;
	(void)b;
	(void)c;
	R32(CAL_USABLE) = f;
	return os_cfg_boot(e);
}

/* stock 0x1F468: when the byte 0x43D74 reads 7 (os_tx_chains), the word CHAINS_CHOSEN for the combinations of the
 * mode word CHAINS_CHOICE (a = 0: modes 1, 3, 5 with b >= 5; a != 0: modes 2, 3 with b in 5..7 or 0xD..0xF, modes 4, 5 with
 * b <= 0xF); returns 7 (the byte) otherwise. */
uint32_t os_chains_choose(uint32_t a, uint32_t b)
{
	uint32_t r = os_tx_chains(), m;

	if (r != 7)
		return r;
	m = R32(CHAINS_CHOICE);
	if (a == 0) {
		if ((m == 1 || m == 3 || m == 5) && b >= 5)
			return R32(CHAINS_CHOSEN);
		return r;
	}
	if (m == 2 || m == 3) {
		if (b - 0xD <= 2 || b - 5 <= 2)
			return R32(CHAINS_CHOSEN);
		return r;
	}
	if ((m == 4 || m == 5) && b <= 0xF)
		return R32(CHAINS_CHOSEN);
	return r;
}

/* stock 0x20FEC, 0x20FF4, 0x20FFC, 0x21004, 0x2101C, 0x210B8, 0x210C0, 0x20FD8, 0xD48082F4, 0xD480833C: what is left of functions that the vendor took out of this firmware. The
 * answer is always 0, so the C does not ask for it: only the entries are kept. */
uint32_t os_left_out(void)
{
	return 0;
}
