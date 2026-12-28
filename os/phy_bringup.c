/* phy_bringup.c - stock 88W8964 ARM functions rewritten in C. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD4806D34, 16 B: name given by os_phy_bringup */
const char s_hal_mac_mutex_d4806d34[16] NAMED(0xD4806D34) = "hal_mac mutex";

void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_rate_station_reset(uint32_t a, uint32_t b);
uint32_t os_mu_station_add(uint32_t p);
/* 0x3CFD4 (os/sta_cam_bss_step.c) reads a fourth argument from r3, which the stock leaves undefined here: declared with three, like the stock call */
void os_sta_filter(const uint8_t *rec, uint32_t mac, uint32_t sta);


/* stock 0x3CD88: the record of the station n (ASSOC) is filled when the host declares it: a = its interface, c = its association number, q = its station
 * (STN). With a peer record (PEER): it is copied, ASSOC_HT is 4 when it has HT rates, and the rates are
 * worked out (os_rate_station_reset), for one stream when it saves power with one chain. Its HT and VHT capabilities elements are copied; with the MU bit of the second
 * one it joins the stations to be sounded (os_mu_station_add). When HOOK_FLAG is set its address goes to the table of
 * the MAC (os_sta_filter). Returns 1. */
uint32_t os_sta_record_fill(uint32_t a, uint32_t b, uint32_t c, uint32_t n, const uint8_t *peer, uint32_t unused1, uint32_t unused2,
							uint32_t q, const uint8_t *rates, const uint8_t *caps)
{
	uint32_t e = STA(n);

	(void)unused1;
	(void)unused2;
	R8(e + ASSOC_HT) = 0;
	R16(e + ASSOC_AID) = c;
	R8(e + ASSOC_BSS) = a;
	R8(e + ASSOC_STATE) = 8;
	R16(e + ASSOC_ID) = n;
	R32(e + ASSOC_STA) = q;
	if (peer != 0) {
		uint32_t ht = peer[PEER_HT_RATES] | peer[PEER_HT_RATES + 1] << 8 | peer[PEER_HT_RATES + 2] << 16 | (uint32_t)peer[PEER_HT_RATES + 3] << 24;

		if (ht != 0)
			R8(e + ASSOC_HT) = 4;
		os_memcpy((uint8_t *)(uintptr_t)(e + ASSOC_PEER), peer, PEER_SIZE);
		os_rate_station_reset(n, (peer[PEER_HT_CAPS] & 0xC) != 0);
	}
	os_memcpy((uint8_t *)(uintptr_t)(e + ASSOC_HT_ELEMENT), rates, 0x1C);
	os_memcpy((uint8_t *)(uintptr_t)(e + ASSOC_VHT_ELEMENT), caps, 0x0E);
	if (R8(e + ASSOC_VHT_MU) & 0x10)
		os_mu_station_add(q);
	if (R32(BF_ON) != 0)
		os_sta_filter(peer, b, n);
	return 1;
}

/* ------------------------------------------------------------------ 0xD48069BC */
uint32_t os_phy_init(uint32_t p);
uint32_t os_pair_regs_clear(void);
uint32_t os_regs_patch(uint32_t base);
uint32_t os_sta_addr_regs_clear(void);
void os_bf_ctrl_reset(void);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);

#define RG_ENA (MAC_REGS + 0x714)
#define RG_AFA4 (MAC_REGS + 0xFA4)
#define RF_MUTEX_NAME 0xD4806D34u
#define D48_ZONE 0xD48112ACu	/* 0xC0 bytes cleared */

static inline void or32(uint32_t a, uint32_t m)
{
	R32(a) = R32(a) | m;
}

static inline void bic32(uint32_t a, uint32_t m)
{
	R32(a) = R32(a) & ~m;
}

static inline void zero32(uint32_t a, uint32_t first, uint32_t last)
{
	for (; first <= last; first += 4)
		R32(a + first) = 0;
}

/* stock 0xD48069BC (p = the chip description record, result 1): the bring-up of the radio register page MAC_REGS.  It clears the tables of the page (+0x40..+0x7C,
 * 0x8000A930..0x8000A96C and the groups +0x10..+0x2C, +0x260..+0x27C, REG_BEACON_MAP), sets the fixed values (+0x2A0 = 14, +0x2A4 = 4, REG_BEACON_INTERVAL = 100,
 * +0x2E0 = 19, +0xB8 = 3, +0xBC = 15),
 * clears the 0xC0 bytes at 0xD48112AC, loads REG_OWN_ADDR / REG_OWN_ADDR_2 from the halfwords +0x22 / +0x24 / +0x26 of p, sets a few control bits, runs os_phy_init(p),
 * os_pair_regs_clear() and the register patch os_regs_patch(page), sets the enable bit 24 of 0x8000A714 when the halfword +0xA of p is 2 or less (and a bit of 0x8000AFA4
 * when it is above 2, read again after the write, as the stock does), then os_sta_addr_regs_clear(), os_bf_ctrl_reset() and the ROM copy of 0x34 bytes from 0xD4806D34 to BCN_LOCK. */
uint32_t os_phy_bringup(uint32_t p)
{
	uint32_t g;

	R32(MAC_REGS + 0x53C) = 0x0C0C0C0C;
	zero32(MAC_REGS, 0x40, 0x7C);
	zero32(MAC_REGS + 0x930, 0, 0x3C);
	zero32(MAC_REGS, 0x18, 0x2C);
	R32(MAC_REGS + 0x18) = 0;
	R32(MAC_REGS + 0x1C) = 0;
	R32(MAC_REGS + 0x10) = 0;
	R32(MAC_REGS + 0x14) = 0;
	R32(MAC_REGS + 0x2A0) = 14;
	R32(MAC_REGS + 0x2A4) = 4;
	R32(REG_BEACON_INTERVAL) = 100;
	zero32(MAC_REGS, 0x260, 0x27C);
	R32(REG_BEACON_MAP) = 0;
	R32(REG_BSS_SLOTS) = 19;
	os_memset_lib((uint8_t *)(uintptr_t)D48_ZONE, 0xC0, 0);
	R32(REG_CW_MIN(3)) = 3;
	R32(REG_CW_MAX(3)) = 15;
	R32(REG_CW_MIN(8)) = 0;
	R32(REG_OWN_ADDR) = (uint32_t)R16(p + 0x24) << 16 | R16(p + 0x22);
	R32(REG_OWN_ADDR_2) = R16(p + 0x26);
	R32(MAC_REGS + 0x468) = 0x1E;
	R32(REG_EIFS) = 0x10;
	or32(REG_RADIO_CTRL, 4);
	or32(MAC_REGS + 0x650, 4);
	R32(REG_BEACON_GUARD) = 0x7E0;
	R32(MAC_REGS + 0x3C0) = 0;
	R32(MAC_REGS + 0x4C8) = 0;
	or32(REG_RX_CTRL, 0x80002642);
	bic32(REG_RX_CTRL, 0x800000);
	or32(REG_RADIO_CTRL, 0x20000000);
	bic32(REG_RADIO_CTRL, 0x40000000);
	bic32(REG_CTRL, 0x4000);
	os_phy_init(p);
	or32(REG_CTRL, 0x40);
	R32(REG_TIMER_LOAD) = 0x1FF;
	os_pair_regs_clear();
	or32(REG_RADIO_CTRL, 0x2000000);
	R32(MAC_REGS + 0xE00) = (R32(MAC_REGS + 0xE00) & 0xFFFF) | 0x40 | 0xB40000;
	or32(REG_RADIO_CTRL, 0x1000000);
	g = R32(MAC_REGS + 0x874);
	R32(MAC_REGS + 0x874) = g & ~0xEu;
	R32(REG_TX_CTRL) = 0x14000;
	bic32(MAC_REGS + 0x70C, 2);
	or32(MAC_REGS + 0x47C, 1);
	os_regs_patch(MAC_REGS);
	if (R16(p + DEV_REVISION) <= 2)
		or32(RG_ENA, 0x1000000);
	if (R16(p + DEV_REVISION) > 2)
		or32(RG_AFA4, 0x8000);
	os_sta_addr_regs_clear();
	os_bf_ctrl_reset();
	R8(CDD_MODE) = 19;
	ROM_TX(ROM_MUTEX_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t))(BCN_LOCK, RF_MUTEX_NAME, 1, 0x34);
	return 1;
}

/* ------------------------------------------------------------------ 0x295C0 */
uint32_t os_mac_copy(uint8_t *d, const uint8_t *s);
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d);
uint32_t os_slot_addr(uint32_t w);
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_hash_add(uint32_t a, const uint16_t *p, uint32_t v);
uint32_t os_uapsd_set(uint8_t *p, uint32_t a, uint32_t b, uint32_t m1, uint32_t m2, uint32_t e);

#define ROW_SIZE_UNITS (TXQ_SIZE / 32)
#define BLK_UNITS 35		/* block group of 8 = 35 * 32 bytes per index */
#define NODE_FREE 0xFFFF	/* halfword +0x16 of a free node */
#define LIM_RATE 0x2CBE
#define TYPE_MESH 7
#define MESH_BLK_LAST 18	/* 9 * 18 + 0xB54 + 8 = 0xBFE, the block 0xBFF is the one of the slow path */

/* the window b of the class tid: all 0, but WINDOW_CHECKS_PN */
static inline void blk_init(uint32_t b, uint32_t tid)
{
	os_memset_lib((uint8_t *)(uintptr_t)b, RXQ_SIZE, 0);
	R8(b + RXQ_TID) = tid;
	R8(b + RXQ_FLAGS) = WINDOW_CHECKS_PN;
	R16(b + RXQ_START) = 0;
	R16(b + RXQ_LAST_SEQ) = 0xFFFF;
	R32(b + RXQ_RECEIVED) = 0;
	R32(b + RXQ_RECEIVED + 4) = 0;
	R32(b + RXQ_PNS) = 0;
	R32(b + RXQ_PNS + 4) = 0;
	R32(b + RXQ_PNS + 8) = 0;
	R32(b + RXQ_PNS + 0xC) = 0;
	R32(b + RXQ_PNS + 0x10) = 0;
	R32(b + RXQ_PNS + 0x14) = 0;
	R32(b + RXQ_PNS + 0x18) = 0;
	R32(b + RXQ_PNS + 0x1C) = 0;
}

/* the nine windows of what the station nd of the number n sends to a group: one for each class, and the one of the frames without QoS */
static inline void grp_blocks(uint32_t nd, uint32_t n)
{
	uint32_t r = R32(UNIT_BLOCKS) + (((9 * n + 0xB54) * BLK_UNITS) << 5), i;

	for (i = 0; i < 8; i++) {
		blk_init(r, i);
		R32(nd + STN_RXQ_GROUP + 4 * i) = r;
		r += RXQ_SIZE;
	}
	os_memset_lib((uint8_t *)(uintptr_t)r, RXQ_SIZE, 0);
	R8(r + RXQ_TID) = 0;
	R8(r + RXQ_FLAGS) = WINDOW_CHECKS_PN;
	R16(r + RXQ_START) = 0;
	R32(r + RXQ_PNS) = 0;
	R32(r + RXQ_PNS + 4) = 0;
	R32(r + RXQ_PNS + 8) = 0;
	R32(r + RXQ_PNS + 0xC) = 0;
	R32(r + RXQ_PNS + 0x10) = 0;
	R32(r + RXQ_PNS + 0x14) = 0;
	R32(r + RXQ_PNS + 0x18) = 0;
	R32(r + RXQ_PNS + 0x1C) = 0;
	R32(r + RXQ_RECEIVED) = 0;
	R32(r + RXQ_RECEIVED + 4) = 0;
	R32(nd + STN_RXQ_GROUP_PLAIN) = r;
}

/* stock 0x295C0 (the arguments are r0-r3 then the 9 stack words): with IRQ/FIQ masked, allocate the node record n of the table STA_NODES (480 bytes, from +0x1E00) if its
 * halfword +0x16 is 0xFFFF (free), else do nothing.  addr = 6-byte address of the node; type 0..3 (4 is type 0 with the mode 4); seq = the halfword +0x16; idx = the
 * index of the entry of the table +0x21C (0x10 = the own station: type becomes 2 and the second address comes from the own address registers, else from the table
 * of os_addr_get); flag = nonzero: 8 block pointers; rate = a rate word (kept in the 8 rows as bits 6..13 and as halfword, limited by the word AMSDU_LIMIT);
 * cfg = a configuration record (byte +0x21 = flag, +0x22..+0x25 = the value per row pair, words +0x1C / +0xA); s6 = 1 sets bit 7 of byte +0x23; s7 nonzero keeps the
 * rate byte at 1.  The 8 rows (index first = 8n + 0x80 .. +7) of the table +0x208 are linked to the node; the blocks of the table +0x24C are cleared and linked
 * (the node's +0x64.. / +0xA4 / +0xA8.. / +0xE8 by the type); the node joins the hash (1) when its byte +0 bit 0 is clear and it is not found; type 0 then calls
 * os_uapsd_set (m1, m2, e = s0..s2).  Returns the CPSR it saved (the stock leaves it in r0 on every path).
 * Not in the stock, where type 7 sets nothing: TYPE_MESH = a neighbour of an 802.11s mesh, type 4 with its own address as the second one (a mesh frame carries it
 * in addr3) and with group blocks (it sends group frames, like an AP).  The table of the blocks has room for the stations 0 .. MESH_BLK_LAST: above, the group frames
 * take the slow path (no block). */
uint32_t os_node_alloc(const uint16_t *addr, uint32_t type, uint32_t n, uint32_t seq, uint32_t m1, uint32_t m2, uint32_t e, uint32_t idx, uint32_t flag,
			     uint32_t rate, uint32_t s6, uint32_t s7, const uint8_t *cfg)
{
	uint32_t o = cpsr_read(), mode = 0, nd, first, end, rows, r, i, k;
	uint8_t mac[6] = { 0, 0, 0, 0, 0, 0 };	/* the stock reads uninitialised stack here when the own address matches (idx 0x10): the stack word is taken as 0 */

	cpsr_write_c(o | 0xC0);
	nd = R32(STA_NODES) + 0x1E00 + 480 * n;
	first = 8 * n + 0x80;
	if (type == 4 || type == TYPE_MESH) {
		mode = type;
		type = 0;
	}
	if (R16(nd + STN_AID) != NODE_FREE)
		goto out;
	if (idx == 0x10) {
		type = 2;
		if (((R16(OWN_ADDR_2) & R16(DP_STATE)) != (R16(DP_STATE) & addr[2])) || R16(OWN_ADDR_1) != addr[1] || ((R16(OWN_ADDR) & ~2u) != (addr[0] & ~2u)))
			os_mac_copy(mac, (const uint8_t *)addr);
	} else {
		os_addr_get(mac, 1, idx);
	}
	if (mode == TYPE_MESH)
		os_mac_copy(mac, (const uint8_t *)addr);
	R16(nd + STN_ADDR) = addr[0];
	R16(nd + STN_ADDR_1) = addr[1];
	R16(nd + STN_ADDR_2) = addr[2];
	R16(nd + STN_BSSID) = mac[0] | mac[1] << 8;
	R16(nd + STN_BSSID_1) = mac[2] | mac[3] << 8;
	R16(nd + STN_BSSID_2) = mac[4] | mac[5] << 8;
	R8(nd + STN_QOS) = flag != 0 ? 2 : 0;
	R8(nd + STN_KEY) = 0xFF;
	R16(nd + STN_SEQ) = 0;
	R32(nd + STN_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
	R32(nd + STN_BSS) = R32(BSS_TABLE) + idx * 64;
	R16(nd + STN_VHT_ID) = 0x3F;
	R16(nd + STN_NUMBER) = n;
	R16(nd + STN_AID) = seq;
	R8(nd + STN_GROUP_COUNT) = 0;
	R8(nd + STN_GROUP_ID) = 0;
	R32(nd + STN_GROUP_LOW) = 0;
	R32(nd + STN_RATE) = os_slot_addr(R16(RATE_START));
	R32(nd + STN_HELD_NEXT) = 1;
	R32(nd + STN_READY_NEXT) = 1;
	R8(nd + STN_STREAMS) = 1;
	R32(nd + STN_QUEUES) = R32(STA_ROWS) + ((first * ROW_SIZE_UNITS) << 5);
	R8(nd + STN_NDPA_BUSY) = 0;
	end = first + 8;
	if (first < end) {
		uint32_t fb = (rate >> 6) & 0xFF, hw = rate & 0xFFFF;

		for (i = first; i < end; i++) {
			uint32_t row = R32(STA_ROWS) + ((i * ROW_SIZE_UNITS) << 5), sel;

			k = (i - first) & 0xFF;
			R32(row + TXQ_STA) = nd;
			R8(nd + STN_KEY) = 0xFF;
			R32(row + TXQ_BSS) = R32(nd + STN_BSS);
			R16(row + TXQ_SEQ) = 0;
			R8(row + TXQ_AMPDU_MAX) = 1;
			R32(row + TXQ_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), i - first);
			R32(row + TXQ_AMPDU_BYTES) = 0xFFFC;
			R16(row + TXQ_MPDU_BYTES) = hw;
			R8(row + TXQ_AMSDU_MAX) = fb;
			if (fb > R32(AMSDU_LIMIT))
				R8(row + TXQ_AMSDU_MAX) = R32(AMSDU_LIMIT);
			R8(row + TXQ_TID) = k;
			R8(row + TXQ_DENSITY) = 0;
			R32(row + TXQ_FILL_NEXT) = 1;
			R32(row + TXQ_READY_LIST) = 0x70C + DP_STATE + 20 * k;
			R32(row + TXQ_AGE_NEXT) = 1;
			R32(row + TXQ_LEVEL_NEXT) = 1;
			R32(row + TXQ_READY_NEXT) = 1;
			R32(row + TXQ_RECLAIM_NEXT) = 1;
			R16(row + TXQ_AGE_MAX) = 0;
			if (cfg[0x21] == 0) {
				R8(row + TXQ_TRIES_MAX) = 0x40;
			} else {
				if (k == 1 || k == 2)
					sel = cfg[0x22];
				else if (k == 0 || k == 3)
					sel = cfg[0x23];
				else if (k == 4 || k == 5)
					sel = cfg[0x24];
				else
					sel = cfg[0x25];	/* k = 6, 7: k is below 8 */
				R8(row + TXQ_TRIES_MAX) = sel;
			}
			R8(row + TXQ_MODE) = 1;
			if (type == 2)
				R8(row + TXQ_MODE) = 9;
			if (s7 != 0 || R8(BSS_AMSDU + idx) == 0) {
				R8(row + TXQ_AMSDU_MAX) = 1;
			} else if (R32((uintptr_t)cfg + 0x1C) != 0 || R32((uintptr_t)cfg + 0xA) != 0) {
				r = rate;
				if (r > LIM_RATE)
					r = LIM_RATE;
				R8(row + TXQ_AMSDU_MAX) = (r >> 6) & 0xFF;
			}
			if (k == 6 || k == 7)
				R8(row + TXQ_AMSDU_MAX) = 1;
		}
	}
	rows = R32(UNIT_BLOCKS) + ((first * BLK_UNITS) << 5);
	if (flag != 0) {
		for (i = 0; i < 8; i++) {
			blk_init(rows, i);
			R32(nd + 0x64 + 4 * i) = rows;
			rows += RXQ_SIZE;
		}
	} else {
		blk_init(rows, 0);
		R32(nd + STN_RXQ_PLAIN) = rows;
	}
	switch (type) {
	case 0:
		R8(nd + STN_TX_DS) = 2;
		R16(nd + STN_RX_FC) = 0x100;
		if (mode != 0) {
			R16(nd + STN_RX_FC) = 0x300;
			R8(nd + STN_TX_DS) = 3;
		}
		if (mode == TYPE_MESH && n <= MESH_BLK_LAST)
			grp_blocks(nd, n);
		break;
	case 1:
		R16(nd + STN_RX_FC) = 0x300;
		R8(nd + STN_TX_DS) = 3;
		break;
	case 2:
		grp_blocks(nd, n);
		R8(nd + STN_TX_DS) = 1;
		R16(nd + STN_RX_FC) = 0x200;
		if (mode == 4) {
			R16(nd + STN_RX_FC) = 0x300;
			R8(nd + STN_TX_DS) = 3;
		}
		break;
	case 3:
		R8(nd + STN_TX_DS) = 0;
		break;
	default:
		break;
	}
	if ((R8(nd + STN_ADDR) & 1) == 0 && os_hash_find_exact(1, (const uint16_t *)(uintptr_t)nd) == 0)
		os_hash_add(1, (const uint16_t *)(uintptr_t)nd, nd);
	if (type == 0) {
		os_uapsd_set((uint8_t *)(uintptr_t)nd, R32(STA_ROWS) + ((first * ROW_SIZE_UNITS) << 5), R32(UNIT_BLOCKS) + ((first * BLK_UNITS) << 5), m1, m2, e);
		if (s6 == 1)
			R8(nd + STN_FLAGS) = R8(nd + STN_FLAGS) | 0x80;
	}
out:
	cpsr_write_c(o);
	return o;
}
