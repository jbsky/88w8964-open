/* sta.c - stations: creation, records, slots */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"
#include "access.h"

/* ---- the NEW_STN request worker 0x3523C */

void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_sta_record_clear(uint32_t unused, uint32_t n);
uint32_t os_const_ff(void);
uint32_t os_node_alloc(const uint16_t *addr, uint32_t type, uint32_t n, uint32_t seq, uint32_t m1, uint32_t m2, uint32_t e, uint32_t idx, uint32_t flag,
			     uint32_t rate, uint32_t s6, uint32_t s7, const uint8_t *cfg);
uint32_t os_sta_record_fill(uint32_t a, uint32_t b, uint32_t c, uint32_t n, const uint8_t *peer, uint32_t unused1, uint32_t unused2,
			    uint32_t q, const uint8_t *rates, const uint8_t *caps);

/* the request q (command 0x1111 body), byte offsets */
#define Q_TYPE 0x05	/* byte: interface / type, 0x10 has its own slot in the table DEV_STATE */
#define Q_AID 0x08	/* halfword */
#define Q_MAC 0x0A	/* 6 bytes: the station address, hash key of the station table */
#define Q_IDX 0x10	/* halfword: station number, 1 .. 0x13B */
#define Q_ACT 0x12	/* halfword: 0 add, 1 activate, 2 delete */
#define Q_REC 0x16	/* what the host says of the station (PEER) */
#define Q_MODE 0x3D	/* byte: bits 0-3 and 5-6 */
#define Q_AUX 0x3E	/* byte */
#define Q_WORD 0x43	/* word: passed to the node allocator; for act 1 it must be 4 */
#define Q_RATES 0x47	/* its HT capabilities element, 28 bytes */
#define Q_CAPS 0x63	/* its VHT capabilities element, 14 bytes */


/* tables */

/* the node of the hash table HASH_BUCKETS, found by the station address */

static inline uint32_t umin(uint32_t a, uint32_t b)
{
	return a > b ? b : a;
}

static inline uint32_t node_find(const uint16_t *mac)
{
	return os_hash_find_exact(1, mac);
}

/* ceiling of the station rate field, from the record rec and the type: with the capability word 0xF37 / 0x1F37 / 0x2CBE by its class (1 / 2 take the wide value only when
 * the selector is 3 and the word CUR_WIDTH is 5 or more; class 3 gives 1), without it 0xEFE or 0x1EFF (bit 3 of the byte +0xB).  The class (or that bit) of the type
 * 0x10 is stored in the table byte of the type; the byte, whoever stored it, then caps the result again (class 2 / 3 or the bit: wide value). */
static uint32_t rate_limit(uint32_t rec, uint32_t type)
{
	uint32_t slot = BSS_AMSDU + type, lim, cls, t;

	if (u32(rec + PEER_VHT_CAPS) != 0) {
		uint32_t sel = R8(rec + PEER_WIDTH), w = R32(CUR_WIDTH);
		uint32_t wide = sel == 3 && w >= 5;

		cls = R8(rec + PEER_VHT_CAPS) & 3;
		if (type == 0x10)
			R8(slot) = cls;
		if (cls == 0)
			lim = 0xF37;
		else if (cls == 1)
			lim = wide ? 0x1F37 : 0xF37;
		else if (cls == 2)
			lim = wide ? 0x2CBE : 0xF37;
		else
			lim = 1;
		t = R8(slot);
		return umin(lim, t == 2 ? 0x1F37 : t == 3 ? 0x2CBE : 0xF37);
	}
	if (type == 0x10)
		R8(slot) = (R8(rec + PEER_HT_CAPS_1) >> 3) & 1;
	lim = (R8(rec + PEER_HT_CAPS_1) & 8) ? 0x1EFF : 0xEFE;
	t = R8(slot);
	return umin(lim, (t == 2 || t == 3) ? 0x1EFF : 0xEFE);
}

/* not in the stock: the node of a mesh neighbour mac (its second address is its own, see TYPE_MESH in os/phy_bringup.c) forgets its group keys and blocks, else the
 * next station of the same number would find them */
static inline void mesh_forget(uint32_t node, const uint16_t *mac)
{
	uint32_t i;

	if (mac[0] != R16(node + STN_BSSID) || mac[1] != R16(node + STN_BSSID_1) || mac[2] != R16(node + STN_BSSID_2))
		return;
	for (i = 0; i < 4; i++)
		R32(node + STN_RX_KEYS + 4 * i) = 0;
	for (i = 0; i < 8; i++)
		R32(node + STN_RXQ_GROUP + 4 * i) = 0;
	R32(node + STN_RXQ_GROUP_PLAIN) = 0;
}

/* stock 0x3523C (q): worker of the NEW_STN command 0x1111, q = the request.  The action (halfword +0x12):
 * 0 add: with the address +0xA copied aside, the station number n (halfword +0x10) must be 1 .. 0x13B (else returns n - 1); the stock node allocator 0x295C0 runs
 *   (13 words: address, word +0x43, n, aid, the nibble of +0x3D twice, the width code from bits 5-6 of +0x3D (2 / 4 / 6, else 0x10), type, byte +0x3E, the rate ceiling,
 *   bandwidth class, 1 when the record has no address, the record); the node is looked up (none: returns 0), the station record 0x3CD88 is set up from the request
 *   (returns its low byte unless it is 1); when the record flags have a bit in 0x1FE0 the node byte +0x22 becomes 0xFF; the station count (halfword STA_COUNT) goes up.
 * 1 activate: when the word +0x43 is 4 the node of the address gets state 3 and the bits 0x300 in its halfword +0x1C, unless it is in state 3 already.
 * 2 delete: the node of the address gets +0x22 = 0xFF, 0x2959C (free the address) and 0x3C928 (clear the station record) run, the count goes down (not below 0).
 * Other actions do nothing.  The stock leaves in r0 the last value it computed on every exit, the worker thread stores it: kept here. */
uint32_t os_sta_work(uint32_t q)
{
	uint16_t mac[3];
	uint32_t act = u16le(q + Q_ACT), rec = q + Q_REC, n, node, cnt, w, nib, wcode, type, lim, r;

	if (act == 1) {
		w = u32(q + Q_WORD);
		if (w != 4)
			return w;
		os_memcpy((uint8_t *)mac, (const uint8_t *)(q + Q_MAC), 6);
		node = node_find(mac);
		if (node == 0 || R8(node + STN_TX_DS) == 3)
			return node;
		R8(node + STN_TX_DS) = 3;
		w = R16(node + STN_RX_FC);
		R16(node + STN_RX_FC) = w | 0x300;
		return node;
	}
	if (act == 2) {
		os_memcpy((uint8_t *)mac, (const uint8_t *)(q + Q_MAC), 6);
		node = node_find(mac);
		if (node == 0)
			return 0;
		n = R16(node + STN_NUMBER);
		/* 0xD4808338(node byte +0x22): empty in stock */
		R8(node + STN_STEERING) = 0xFF;
		mesh_forget(node, mac);
		os_sta_drop(mac);
		os_sta_record_clear((uint32_t)mac, n);
		cnt = R16(STA_COUNT);
		if (cnt == 0)
			return 0;
		R16(STA_COUNT) = cnt - 1;
		return cnt - 1;
	}
	if (act != 0)
		return act;

	os_memcpy((uint8_t *)mac, (const uint8_t *)(q + Q_MAC), 6);
	n = u16le(q + Q_IDX);
	if (n - 1 >= 0x13B)
		return n - 1;
	type = R8(q + Q_TYPE);
	lim = rate_limit(rec, type);
	nib = R8(q + Q_MODE) & 0xF;
	wcode = (R8(q + Q_MODE) >> 5) & 3;
	wcode = wcode == 0 ? 0x10 : 2 * wcode;
	os_node_alloc(mac, u32(q + Q_WORD), n, u16le(q + Q_AID), nib, nib, wcode, type, R8(q + Q_AUX), lim, (R8(rec + PEER_HT_CAPS) >> 2) & 3,
			    u32(rec + PEER_HT_RATES) == 0, (const uint8_t *)(uintptr_t)rec);
	node = node_find(mac);
	if (node == 0)
		return 0;
	r = os_sta_record_fill(type, q + Q_MAC, u16le(q + Q_AID), n, (const uint8_t *)(uintptr_t)rec, q + Q_MODE, R8(q + Q_AUX), node,
			       (const uint8_t *)(uintptr_t)(q + Q_RATES), (const uint8_t *)(uintptr_t)(q + Q_CAPS));
	r &= 0xFF;
	if (r != 1)
		return r;
	if ((u32(rec + PEER_RATES) & 0x1FE0) != 0)
		R8(node + STN_STEERING) = os_const_ff();	/* stock passes (0xFF, q+0xA, q+0x47, flags >> 5, q+0x65): the service takes none and returns 0xFF */
	cnt = R16(STA_COUNT) + 1;
	R16(STA_COUNT) = cnt;
	return cnt;
}

/* ---- callees of the host-command dispatcher */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x3BB7C, 12 B: name given by os_load_timer_start */
const char s_rrm_proc_3bb7c[12] NAMED(0x3BB7C) = "rrm_proc";

/* stock 0x3B884: the interface n makes no radio measurement any more (os_radio_measure_on): the two elements that go with them, BCN_MEASURES and BCN_BSS_LOAD,
 * are emptied. */
uint32_t os_radio_measure_off(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n);

	R8(b + APB_CAPABILITY_1) = R8(b + APB_CAPABILITY_1) & ~0x10u;
	R32(BCN_CHANGED + 4 * n) = b;
	os_memset_std((uint8_t *)(uintptr_t)BCN_MEASURES, 0, 7);
	os_memset_std((uint8_t *)(uintptr_t)BCN_BSS_LOAD, 0, 7);
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* stock 0x3BC3C: the interface n does not manage the spectrum any more (os_spectrum_mgmt_on): BCN_POWER_LESS and BCN_POWER_LIMITS are emptied. */
uint32_t os_spectrum_mgmt_off(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n);

	R8(b + APB_CAPABILITY_1) = R8(b + APB_CAPABILITY_1) & ~0x1u;
	R32(BCN_CHANGED + 4 * n) = b;
	os_memset_std((uint8_t *)(uintptr_t)BCN_POWER_LESS, 0, 3);
	os_memset_std((uint8_t *)(uintptr_t)BCN_POWER_LIMITS, 0, 7);
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* stock 0x3BB88 (+ body 0x3BB8C): every ms / 1000 seconds, the load of the channel is computed for the element BSS load (0x3B988, os_load_timer_body):
 * BCN_LOAD_TIMER is made if it does not exist,
 * then started if it does not run. The stock multiplies the seconds by 0x10CCC8 and divides by 1048576 to have ticks: 1.05 a second.
 * Returns BCN_LOAD_RUNS as it was, or the result of the ROM. */
uint32_t os_load_timer_start(uint32_t a)
{
	const uint32_t obj = BCN_LOAD_TIMER;
	uint32_t t = (uint32_t)(((uint64_t)a * 0x10624DD3u) >> 32) >> 6, r;

	if (R32(BCN_LOAD_READY) == 0) {
		uint32_t d = (t * 0x10CCC8u) >> 20;

		ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(
			obj, 0x3BB7C, AT_LOAD_TIMER_BODY, 0, d, d, 0, 0x30);
		R32(BCN_LOAD_READY) = 1;
	}
	r = R32(BCN_LOAD_RUNS);
	if (r == 0) {
		r = TX1(ROM_TIMER_ACTIVATE)(obj);
		R32(BCN_LOAD_RUNS) = 1;
	}
	return r;
}

/* stock 0x3BC94: the power that the stations must leave (el, an element 0x20, in dB; 0 = nothing to do, n comes back) goes to BCN_POWER_LESS of all the
 * interfaces; for 802.11ac, BCN_POWER_LIMITS
 * gets 9 dBm for each width up to the one in use. The beacon of the interface n is to be made again. Returns what os_irq_mask_a_set gives. */
uint32_t os_power_constraint_set(uint32_t n, const uint8_t *el)
{
	const uint32_t less = BCN_POWER_LESS, lim = BCN_POWER_LIMITS;
	uint32_t db = R8((uintptr_t)el + IE_BODY), v, x, width;

	if (db == 0)
		return n;
	R8(less + IE_ID) = 0x20;
	R8(less + IE_BODY) = R8((uintptr_t)el + IE_BODY);
	R8(less + IE_BYTES) = 1;
	if ((uint32_t)R8(BCN_MODE) - 0x10 <= 0xC) {
		R8(lim + IE_ID) = 0xC3;
		width = R32(CUR_WIDTH);
		v = R8(lim + IE_LIMIT_COUNT) & ~7u;
		if (width == 0) {
			R8(lim + IE_LIMIT_COUNT) = v & ~0x38u;
			R8(lim + IE_LIMIT_20) = 0x12;
			R8(lim + IE_BYTES) = 2;
		} else if (width == 1) {
			x = (v + 1) & ~0x38u;
			R8(lim + IE_LIMIT_COUNT) = x;
			R8(lim + IE_LIMIT_20) = 0x12;
			R8(lim + IE_LIMIT_40) = 0x12;
			R8(lim + IE_BYTES) = 3;
		} else if (width == 4) {
			x = (v + 2) & ~0x38u;
			R8(lim + IE_LIMIT_COUNT) = x;
			R8(lim + IE_LIMIT_20) = 0x12;
			R8(lim + IE_LIMIT_40) = 0x12;
			R8(lim + IE_LIMIT_80) = 0x12;
			R8(lim + IE_BYTES) = 4;
		} else if (width == 5) {
			x = (v + 3) & ~0x38u;
			R8(lim + IE_LIMIT_COUNT) = x;
			R8(lim + IE_LIMIT_20) = 0x12;
			R8(lim + IE_LIMIT_40) = 0x12;
			R8(lim + IE_LIMIT_80) = 0x12;
			R8(lim + IE_LIMIT_160) = 0;
			R8(lim + IE_BYTES) = 5;
		} else {
			R8(lim + IE_LIMIT_COUNT) = v & ~0x38u;
			R8(lim + IE_LIMIT_20) = 0x12;
			R8(lim + IE_BYTES) = 2;
		}
	}
	R32(BCN_CHANGED + 4 * n) = BSS_PARAMS(n);
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
}

/* stock 0xF2DC (+ body 0xF2E4; a = a source of 0x40 bytes): copy it to CODE_TABLE_ASKED, clear the word CODES_GIVEN, returns 0. */
uint32_t os_code_table_ask(const uint8_t *a)
{
	os_memmove_lib((uint8_t *)(uintptr_t)CODE_TABLE_ASKED, a, 0x40);
	R32(CODES_GIVEN) = 0;
	return 0;
}

/* stock 0xF194 (+ body 0xF198; a = a source of 0x40 bytes): copy it to CODE_TABLE.  When the destination lies 2 .. 0x3E bytes above the source (the signed halfword
 * distance
 * (CODE_TABLE - a) >> 1 in 1 .. 0x1F) the copy is the stock forward halfword loop (an overlapping source is read as it is rewritten), else os_memmove.  Sets the
 * word CODES_GIVEN
 * to 1, returns 1. */
uint32_t os_code_table_put(const uint8_t *a)
{
	const uint32_t d = CODE_TABLE;
	int32_t k = (int32_t)(d - (uint32_t)(uintptr_t)a) >> 1;
	uint32_t i;

	if (k > 0 && k < 0x20) {
		for (i = 0; i < 0x40; i += 2)
			R16(d + i) = R16((uintptr_t)a + i);
	} else {
		os_memmove_lib((uint8_t *)(uintptr_t)d, a, 0x40);
	}
	R32(CODES_GIVEN) = 1;
	return 1;
}

/* stock 0xD4807E38 (D48 image): the beacons go out again, those that os_beacons_hold stopped. Returns what the mutex gives. */
uint32_t os_beacons_release(void)
{
	const uint32_t lock = BCN_LOCK;

	(void)TX2(ROM_MUTEX_GET)(lock, 0xFFFFFFFFu);
	if (R32(BCN_STOPPED) != 0) {
		R32(REG_BEACON_MAP) = R32(BCN_MAP_KEPT);
		R32(BCN_STOPPED) = 0;
	}
	return TX1(ROM_MUTEX_PUT)(lock);
}

uint32_t os_chan_note_freq(void);	/* os/chan_state.c */

/* stock 0xD4805458: with SPEC_CENTER, the centre of the new channel is given (os_chan_note_freq, which does nothing in the end); else 0 */
uint32_t os_spectral_channel_note(void)
{
	if (R8(SPEC_CENTER) == 0)
		return 0;
	return os_chan_note_freq();
}

/* stock 0x3D61C: the class (0..3) of the code x: the multiples of 4 from 0x24 to 0x70 follow the pattern 0 1 2 3 0 1 2 3
 * (0x24..0x40), 0 (0x44..0x64), 1 2 3 (0x68..0x70); above 0x74 the codes 0x78 1, 0x7C 2, 0x80 3, 0x84 0, 0x88 1, 0x8C 2,
 * 0x90 3, 0x99 1, 0x9D 2, 0xA1 3; every other code, 0x74 included, gives 0. */
uint32_t os_class(int32_t x)
{
	int32_t k;

	if (x == 0x74)
		return 0;
	if (x < 0x74) {
		if (x & 3)
			return 0;
		k = (x >> 2) - 9;
		if ((uint32_t)k >= 0x14)
			return 0;
		if (k <= 7 || k >= 17)
			return (uint32_t)k & 3;
		return 0;
	}
	switch (x) {
	case 0x78: case 0x88: case 0x99:
		return 1;
	case 0x7C: case 0x8C: case 0x9D:
		return 2;
	case 0x80: case 0x90: case 0xA1:
		return 3;
	default:
		return 0;
	}
}

/* ---- 0xEE78 (the slot code of a mode and a value, with the bits of the word p + 0xEC), 0x3E630 (the channel switch finished or its wait undone),
 * 0x129A0 (the 8 bytes of a rate set copied when the record found has its bit) and 0x2A174 (the record of a station set up) */

uint32_t os_rate_code(uint32_t w, uint16_t *o1, uint16_t *o2);
uint32_t os_visit_give_up(void);
uint32_t os_radio_channel_set(uint32_t chan, uint32_t mode, uint32_t ref);
uint32_t os_queues_enabled_set(uint32_t a);
uint32_t os_beacons_release(void);
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_copy8(uint8_t *d, const uint8_t *s);
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d);

/* stock 0xEE78: mode 1: 1 | v << 8; mode 2: 2 | (v & 0xF) << 8 | (v >> 4 & 3) << 14; both with 0x10, 0x20 or 0x30 when
 * the word p + 0xEC is 1, 4 or 5; other modes: v << 8.  The code goes to os_rate_code(code, 0, 0). */
uint32_t os_slot_mode(const uint8_t *p, uint32_t m, uint32_t v)
{
	uint32_t r;

	if (m == 1)
		r = 1 | v << 8;
	else if (m == 2)
		r = 2 | (v & 0xF) << 8 | ((v >> 4) & 3) << 14;
	else
		return os_rate_code(v << 8, 0, 0);
	switch (*(const volatile uint32_t *)(p + DEV_WIDTH)) {
	case 1:
		r |= 0x10;
		break;
	case 4:
		r |= 0x20;
		break;
	case 5:
		r |= 0x30;
		break;
	}
	return os_rate_code(r, 0, 0);
}
/* stock 0x3E630: the spectral measure is over: the end of its visit, as in os_visit_spectral_turn */
void os_visit_spectral_end(void)
{
	uint32_t rings, write, read;

	R8(R32(OFFCHAN_REQUEST) + VIS_STEP) = 1;
	if (R32(TX_RESET_ON) != 0) {
		os_visit_give_up();
		return;
	}
	if (R8(OFFCHAN_BUSY) == 0)
		return;
	rings = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
	write = R32(rings);
	read = R32(rings + 4);
	if (write + 1 == read)
		return;
	if (write == 0x7F && read == 0)
		return;
	if (os_radio_channel_set(R16(CFG_CHANNEL_WANTED), R8(CFG_WIDTH_WANTED), 0) == 0)
		return;
	R8(OFFCHAN_QUEUES_HELD) = 0;
	os_queues_enabled_set(0x7F);
	os_beacons_release();
	R32(OFFCHAN_ENDED) = 1;
	R8(OFFCHAN_BUSY) = 0;
}
/* stock 0x129A0: the record k = os_rec_find_freq(word p + 0xE8, byte p + 0xE0, i); when k < 7 and the bit k of the
 * byte CAL_4B + 0xE0 + i is set, the 8 bytes CAL_4B + 32 k + 8 i copied to d (os_copy8, through the stack)
 * and 1 returned; else 0. */
uint32_t os_rate_copy(const uint8_t *p, uint8_t *d, uint32_t i)
{
	uint32_t k = os_rec_find_freq(*(const volatile uint32_t *)(p + DEV_BAND), *(const volatile uint8_t *)(p + DEV_CHANNEL), i);
	uint32_t w[2], a;

	if (k >= 7)
		return 0;
	if ((R8(CAL_4B + i + 0xE0) & (1u << k)) == 0)
		return 0;
	a = CAL_4B + (k << 5) + (i << 3);
	w[0] = R8(a) | R8(a + 1) << 8 | R8(a + 2) << 16 | R8(a + 3) << 24;
	w[1] = R8(a + 4) | R8(a + 5) << 8 | R8(a + 6) << 16 | R8(a + 7) << 24;
	os_copy8(d, (const uint8_t *)w);
	return 1;
}
/* stock 0x2A174: the station 0 of STA_NODES gets the address and the record of the interface n; its queue, the row 0x143B380 of STA_ROWS, is set up for frames without a
 * station: one try, no A-MPDU, no A-MSDU, the last line of TX_LIMITS. Returns the queue. */
uint32_t os_sta_rec(uint32_t n)
{
	uint16_t b[3];
	uint32_t ds, r;

	os_addr_get((uint8_t *)b, 1, n);
	ds = R32(STA_NODES);
	R16(ds + STN_BSSID) = b[0];
	R16(ds + STN_BSSID_1) = b[1];
	R16(ds + STN_BSSID_2) = b[2];
	R32(ds + STN_BSS) = R32(BSS_TABLE) + (n << 6);
	r = 0x143B380 + R32(STA_ROWS);
	R32(r + TXQ_STA) = ds;
	R32(r + TXQ_BSS) = R32(ds + STN_BSS);
	R8(r + TXQ_TRIES_MAX) = 1;
	R16(r + TXQ_SEQ) = 0;
	R8(r + TXQ_AMPDU_MAX) = 1;
	R8(r + TXQ_AMSDU_MAX) = 1;
	R32(r + TXQ_AMPDU_BYTES) = 0xFFFC;
	R16(r + TXQ_MPDU_BYTES) = 0xFFFF;
	R8(r + TXQ_DENSITY) = 0;
	R32(r + TXQ_LIMITS) = R32(TX_LIMITS) + 0x100;
	R8(r + TXQ_TID) = 0;
	R16(r + TXQ_AGE_MAX) = 0x30;
	R32(r + TXQ_READY_LIST) = READY_LISTS;
	R8(r + TXQ_MODE) = (R8(r + TXQ_MODE) & ~1u) | 8;
	return r;
}
/* ------------------------------------------------------------------ 0x28E8C */
/* stock 0x28E8C: byte 0x2A of the 64-byte record n of the table *BSS_TABLE (BSS_TABLE)
 * receives v; returns the record address. */
uint32_t os_bss_dtim_set(uint32_t n, uint32_t v)
{
	uint32_t r = R32(BSS_TABLE) + 64 * n;

	R8(r + BSS_DTIM_PERIOD) = (uint8_t)v;
	return r;
}

/* stock 0xD480771C (D48 image): the DTIM period (and its count left) of the interface n: to the registers too when it is below 8; from 8 up the interface
 * takes the period of the
 * one 8 below. Returns n, or that period. */
uint32_t os_dtim_set(uint32_t n, uint32_t period, uint32_t count)
{
	const uint32_t g = DEV_STATE + n;

	if (n > 7) {
		uint32_t v = R8(g - 8 + (BSS_DTIM - DEV_STATE));

		R8(g + (BSS_DTIM - DEV_STATE)) = (uint8_t)v;
		R8(g + (BSS_DTIM_LAST - DEV_STATE)) = (uint8_t)(v - 1);
		return v;
	}
	R8(g + (BSS_DTIM - DEV_STATE)) = (uint8_t)period;
	R8(g + (BSS_DTIM_LAST - DEV_STATE)) = (uint8_t)(count - 1);
	if (R8(BSS_HIGHEST) == 0) {
		R32(REG_DTIM_PERIOD) = period;
	} else {
		R32(REG_DTIM_BSS) = n;
		R32(REG_DTIM_PERIOD) = period;
		R32(REG_DTIM_COUNT) = count;
	}
	return n;
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x28F40, 20 B: name given by os_cont_tx_memory_get */
const char s_txdesc_or_ndpbuf_28f40[20] NAMED(0x28F40) = "txdesc or ndpbuf";

/* ------------------------------------------------------------------ 0x21070 */
/* stock 0x21070: the same for its bit 19, without the register. Returns 0. */
uint32_t os_tx_restart_irq_b(void)
{
	uint32_t c = R32(TX_RESETS_B);

	R32(TX_RESET_ON) = 1;
	R32(TX_RESETS_B) = c + 1;
	os_visit_give_up();
	os_tx_reset();
	R32(TX_RESET_ON) = 0;
	return 0;
}

/* ------------------------------------------------------------------ 0x3BFC4 */
/* stock 0x3BFC4: the beacon of the interface n is made now. Returns 0. */
uint32_t os_beacon_now(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n);

	R32(BCN_CHANGED + 4 * n) = b;
	os_beacon_build(n, b);
	R32(BCN_CHANGED + 4 * n) = 0;
	return 0;
}

/* ------------------------------------------------------------------ 0x28ECC */
/* stock 0x28ECC: two blocks a (0x400 bytes) and b (0x1900) from the stock service 0x23A8(size, 0, "txdesc or ndpbuf"); when both are 0 the error exit
 * 0x1070 / 0x16C is taken (and, as in the stock when it returns, the code goes on); then 0x23A0(a) and 0x23A0(b) release them (the last is the result). */
uint32_t os_cont_tx_memory_get(void)
{
	uint32_t a, b, r;

	a = os_alloc_pool1(0x400, 0);
	b = os_alloc_pool1(0x1900, 0);
	if ((a | b) == 0) {
		r = os_trace(0x28F40, 1);
		STOCK(AT_GIVE_UP, g2_t)(r, 1);
	}
	os_sem_put((const uint32_t *)(uintptr_t)a);
	return os_sem_put((const uint32_t *)(uintptr_t)b);
}

/* ------------------------------------------------------------------ 0x361A8 */
/* stock 0x361A8 (record p): for each of the 16 bits set in the register word MAC_REGS + 0x380 the stock service 0x3A020(bit, byte +8 of p) runs; then
 * the word CUR_WIDTH takes 1 when the byte +8 is not 0 (else 0) and os_rate_stations_reset() is the result. */
uint32_t os_beacon_width_cmd(const uint8_t *p)
{
	uint32_t m = R32(REG_BSS_MAP), i, f;

	for (i = 0; i < 16; i++) {
		if ((m >> i) & 1)
			os_ht_second_set(i & 0xFF, p[8]);
	}
	f = p[8];
	R32(CUR_WIDTH) = f != 0;
	return os_rate_stations_reset();
}

/* ------------------------------------------------------------------ 0x3C6F8 */
/* stock 0x3C6F8: the last record of the list l (LST) is taken from it. Returns it, 0 when the list is empty. */
uint32_t os_list_pop(uint32_t l)
{
	uint32_t n, x;

	if (R32(l + LST_COUNT) == 0)
		return 0;
	n = R32(l + LST_LAST);
	x = R32(n + 4);
	if (x == 0) {
		R32(l + LST_LAST) = 0;
		R32(l + LST_FIRST) = 0;
	} else {
		R32(l + LST_LAST) = x;
		R32(x) = 0;
	}
	R32(n + 4) = 0;
	R32(n) = 0;
	x = R32(l + LST_COUNT) - 1;
	R32(l + LST_COUNT) = x;
	return n;
}
