/* sec.c - security engine: keys, ciphers, frames submitted */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- two callees of the host-command dispatcher 0x36454: the cipher engine run 0x2A910 (CCM / GCM on one short buffer) and the station table
 * set-up 0x2A29C */

uint32_t os_delay(uint32_t n);
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d);
uint32_t os_uapsd_set(uint8_t *p, uint32_t a, uint32_t b, uint32_t m1, uint32_t m2, uint32_t e);
uint32_t os_sta_init(uint32_t n);
uint32_t os_hash_add(uint32_t a, const uint16_t *p, uint32_t v);
uint32_t os_power_codes_number(void);

#define P8(a) ((uint8_t *)(uintptr_t)(a))

/* ------------------------------------------------------------------ 0x2A910 */
/* four words of the local block to the descriptor */
static void put4(uint32_t d, const uint32_t *s)
{
	R32(d) = s[0];
	R32(d + 4) = s[1];
	R32(d + 8) = s[2];
	R32(d + 0xC) = s[3];
}

/* stock 0x2A910 (enc = 1 encrypt / 0 decrypt, mode, klen, key, nlen, nonce, alen, aad, plen = pointer to the halfword length, data; ten arguments, six on the
 * stack): one run of
 * the cipher engine at DMA_REGS on the data, in place.  mode 4 / 5 = CCM with an 8 / 16-byte tag (first block: the flags byte 0x59 / 0x79, the nonce, the big-endian
 * length at +0xE; then the block 0, alen, aad), mode 7 / 8 = GCM (the nonce and the aad without a header).  The descriptor *(G + 0x968) takes the source /
 * destination buffers
 * *(G + 0x96C) / *(G + 0x970) (0x128 bytes, cleared first), the control word (bit 28 = enc), the lengths, the first block (+0x18) and 32 bytes of aad (+0x28); the
 * key goes to
 * *(G + 0xD8) + 0x3780, the data to the source buffer + 0x28.  The engine is started (REG_ECU_TEST_START), then the low half of REG_ECU_TEST_DONE is awaited (at
 * most 0x1000 turns, with
 * the delay 0xD6E0(1)), acknowledged in REG_ECU_TEST_ACK, and the length grows / shrinks by the tag; the result is copied from the destination buffer + 0x20.
 * Returns 0, 1 (mode), 2 (klen > 0x20), 3 (nlen > 0xD), 4 (alen > 0x30), 5 (length > 0x128), 6 (decrypt status word != 0x80000400), 7 (0x500 turns or more), 0xFF
 * (a null pointer). */
uint32_t os_cipher_run(uint32_t enc, uint32_t mode, uint32_t klen, uint32_t key, uint32_t nlen, uint32_t nonce, uint32_t alen, uint32_t aad, uint32_t plen, uint32_t data)
{
	uint32_t b[16], *pb = b, d, tag, c, v, n, st = 0, flags = 0x59, i;

	if (klen > 0x20)
		return 2;
	if (nlen > 0xD)
		return 3;
	if (alen > 0x30)
		return 4;
	if (R16(plen) > 0x128)
		return 5;
	if (key == 0 || nonce == 0 || aad == 0 || data == 0)
		return 0xFF;
	d = R32(ECU_TEST_DESC);
	if (d == 0)
		return 0xFF;
	for (i = 0; i < 0x1C; i += 4)
		R32(d + i) = 0;
	c = (enc & 1) << 28;
	tag = 0x10;
	if (mode == 4) {
		tag = 8;
		R32(d + ECT_KEY) = 0x1BC;
		R32(d + ECT_COMMAND) = c + 0x84020008;
	} else if (mode == 5) {
		flags = 0x79;
		R32(d + ECT_KEY) = 0x81BC;
		R32(d + ECT_COMMAND) = c + 0x8C020008;
	} else if (mode == 7) {
		R32(d + ECT_LENGTHS) = alen << 16;
		R32(d + ECT_COMMAND) = c + 0x8C420008;
		R32(d + ECT_KEY) = 0x1BC;
	} else if (mode == 8) {
		R32(d + ECT_LENGTHS) = alen << 16;
		R32(d + ECT_COMMAND) = c + 0x8C420008;
		R32(d + ECT_KEY) = 0x81BC;
	} else {
		return 1;
	}
	os_memset_lib(P8(R32(ECU_TEST_SOURCE)), 0x128, 0);
	os_memset_lib(P8(R32(ECU_TEST_RESULT)), 0x128, 0);
	R32(d + ECT_FROM) = R32(ECU_TEST_SOURCE);
	R32(d + ECT_TO) = R32(ECU_TEST_RESULT);
	n = R16(plen);
	v = R32(d + ECT_LENGTHS);
	R32(d + ECT_LENGTHS) = v + n + 8 + (enc != 0 ? tag : 0);

	for (i = 0; i < 16; i++)
		b[i] = 0;
	__asm__ volatile("" : "+r"(pb) : : "memory");
	if (mode == 7 || mode == 8) {
		if (nlen != 0)
			os_memmove_lib((uint8_t *)pb, P8(nonce), nlen);
		put4(d + ECT_NONCE, pb);
		for (i = 0; i < 16; i++)
			pb[i] = 0;
		if (alen != 0)
			os_memmove_lib((uint8_t *)pb, P8(aad), alen);
	} else {
		((uint8_t *)pb)[0] = flags;
		if (nlen != 0)
			os_memmove_lib((uint8_t *)pb + 1, P8(nonce), nlen);
		n = R16(plen);
		if (enc == 0)
			n -= tag;
		((uint8_t *)pb)[0xE] = n >> 8;
		((uint8_t *)pb)[0xF] = n | n >> 16;	/* the stock's signed byte swap: 0xFF when the length is below the tag */
		put4(d + ECT_NONCE, pb);
		for (i = 0; i < 16; i++)
			pb[i] = 0;
		((uint8_t *)pb)[1] = alen;
		if (alen != 0)
			os_memmove_lib((uint8_t *)pb + 2, P8(aad), alen);
	}
	put4(d + ECT_AAD, pb);
	put4(d + ECT_AAD + 0x10, pb + ECT_FROM);
	os_memmove_lib(P8(R32(KEY_MEMORY) + 0x3780), P8(key), klen);
	n = R16(plen);
	if (n != 0)
		os_memmove_lib(P8(R32(d + ECT_FROM) + 0x28), P8(data), n);

	R32(REG_ECU_TEST_START) = 0x80000001;
	i = 0;
	do {
		os_delay(1);
		v = R32(REG_ECU_TEST_DONE) & 0xFFFF;
		i++;
	} while (v == 0 && i < 0x1000);
	if (i >= 0x500)
		st = 7;
	R32(REG_ECU_TEST_ACK) = v + 0x80000000;
	if (enc != 0) {
		R16(plen) = R16(plen) + tag;
	} else {
		if ((R32(R32(ECU_TEST_STATUS)) & ~0x1FFFE000u) != 0x80000400)
			st = 6;
		R16(plen) = R16(plen) - tag;
	}
	v = R32(d + ECT_TO);
	os_memmove_lib(P8(data), P8(v + 0x20), R16(plen));
	return st;
}

/* ------------------------------------------------------------------ 0x2A29C */
/* the fields common to the block records: owner r, its word +0x50, no traffic, window 0xFFFC / 0xFFFF, the timer word *t + 0x100 */
static void blk_own(uint32_t q, uint32_t r)
{
	R32(q + TXQ_STA) = r;
	R32(q + TXQ_BSS) = R32(r + STN_BSS);
}

static void blk_set(uint32_t q, uint32_t t)
{
	R16(q + TXQ_SEQ) = 0;
	R8(q + TXQ_AMPDU_MAX) = 1;
	R8(q + TXQ_AMSDU_MAX) = 1;
	R32(q + TXQ_AMPDU_BYTES) = 0xFFFC;
	R16(q + TXQ_MPDU_BYTES) = 0xFFFF;
	R32(q + TXQ_LIMITS) = R32(t) + 0x100;
}

static void mac_copy(uint32_t d)	/* the base address BOARD_ADDR, three halfwords */
{
	R16(d + BSS_ADDR) = R16(BOARD_STATE);
	R16(d + BSS_ADDR_1) = R16(BOARD_ADDR_1);
	R16(d + BSS_ADDR_2) = R16(BOARD_ADDR_2);
}

/* stock 0x2A29C (mode): set-up of the station tables.  The header G gets 0xF0FF, the base address BOARD_ADDR and four constants (+0x228, +0x22A, +0x238, +0x23C). 
 * mode 0: the sixteen
 * 64-byte entries *(G + 0x21C) (address + index, owner word, index), then the sixteen 480-byte broadcast records *(G + 0x218) with their eight block records each (as in
 * os_sta_init, but the timer word is *(G + 0x614) + 0x100 for all eight), linked by os_uapsd_set; mode 1: the entry 16 only, with os_sta_init(0x10); then, for
 * modes 0 and 1,
 * the three fixed block records *(G + 0x208) + 0x1433100 / 0x14351A0 / 0x14392E0 (owner = the first record); other modes skip all that.  Always: the timer G + 0xE8, the
 * length G + 0x814 = min(h(TX_DURATION_GIVEN), 0x156C), and once (flag STATIONS_READY) the group address 01:0b:85:00:00:00 is put in the hash (key and value at
 * BRIDGE_ADDR), the slot codes are built
 * (os_power_codes_number) and, when the byte CAL_BLOB_TYPE is set, the table os_power_codes_channel.  Returns 1. */
uint32_t os_sta_tab_init(uint32_t mode)
{
	uint32_t i, j, j0, k, bss, r, q, v;

	R16(OWN_ADDR) = R16(BOARD_STATE);
	R16(OWN_ADDR_1) = R16(BOARD_ADDR_1);
	R16(OWN_ADDR_2) = R16(BOARD_ADDR_2);
	R16(DP_STATE) = 0xF0FF;
	R16(BF_REPORT_BYTES) = 0xA8C;
	R16(QUOTA) = 0xFFFF;
	R32(QUOTA_PERIOD) = 0x1F4;
	R32(QUOTA_RATE) = 0x1999;
	if (mode == 0) {
		bss = R32(BSS_TABLE);
		for (i = 0; i < 0x10; i++) {
			mac_copy(bss);
			R8(bss + BSS_ADDR + 5) = R8(bss + BSS_ADDR + 5) + (i & 0xF);
			R32(bss + BSS_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
			R8(bss + BSS_NUMBER) = i;
			bss += 0x40;
		}
		for (i = 0; i < 0x10; i++) {
			uint8_t m[6];

			os_addr_get(m, 1, i);
			r = R32(STA_NODES) + 480 * i;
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
			R32(r + STN_BSS) = R32(BSS_TABLE) + (i << 6);
			R16(r + STN_VHT_ID) = 0x3F;
			R16(r + STN_NUMBER) = 0;
			R32(r + STN_RATE) = RATE_FIRST;
			j0 = i << 3;
			for (j = j0; j < j0 + 8; j++) {
				k = (j - j0) & 0xFF;
				q = R32(STA_ROWS) + TXQ_SIZE * j;
				R32(q + TXQ_STA) = r;
				R8(r + STN_KEY) = 0xFF;
				R32(q + TXQ_BSS) = R32(r + STN_BSS);
				blk_set(q, TX_LIMITS_FIXED);
				R8(q + TXQ_TID) = k;
				R8(q + TXQ_DENSITY) = 0;
				R32(q + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * k;
			}
			R16(r + STN_AID) = 0;
			R32(R32(r + STN_BSS) + BSS_GROUP_STA) = r;
			R16(r + STN_RX_FC) = 0x100;
			q = R32(STA_ROWS) + TXQ_SIZE * j0;
			v = R32(UNIT_BLOCKS) + 32 * (j0 * 35);
			os_uapsd_set(P8(r), q, v, 0, 0, 0x64);
		}
	} else if (mode == 1) {
		bss = R32(BSS_TABLE) + 0x400;
		R32(bss + BSS_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
		mac_copy(bss);
		os_sta_init(0x10);
		R8(bss + BSS_NUMBER) = 0x10;
	}
	if (mode < 2) {
		r = R32(STA_NODES);
		R32(r + STN_BSS) = R32(BSS_TABLE);
		q = R32(STA_ROWS) + 0x01433100;
		blk_own(q, r);
		R8(q + TXQ_TRIES_MAX) = 4;
		blk_set(q, TX_LIMITS);
		R8(q + TXQ_TID) = 0;
		R8(q + TXQ_MODE) = 8;
		R32(q + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * 6;

		r = R32(STA_NODES);
		R16(r + STN_ADDR) = 0xFFFF;
		R16(r + STN_ADDR_1) = 0xFFFF;
		R16(r + STN_ADDR_2) = 0xFFFF;
		R32(r + STN_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
		R32(r + STN_BSS) = R32(BSS_TABLE);
		q = R32(STA_ROWS) + 0x014351A0;
		blk_own(q, r);
		R8(q + TXQ_TRIES_MAX) = 8;
		blk_set(q, TX_LIMITS);
		R8(q + TXQ_TID) = 0;
		R8(q + TXQ_DENSITY) = 0;
		R8(q + TXQ_MODE) = 8;
		R32(q + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * 6;

		r = R32(STA_NODES);
		R32(r + STN_BSS) = R32(BSS_TABLE);
		q = R32(STA_ROWS) + 0x014392E0;
		blk_own(q, r);
		R8(q + TXQ_TRIES_MAX) = 4;
		blk_set(q, TX_LIMITS);
		R8(q + TXQ_TID) = 0;
		R8(q + TXQ_MODE) = 8;
		R32(q + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * 6;
	}
	R32(TX_TOTAL_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
	v = R16(TX_DURATION_GIVEN);
	if (v >= 0x156C)
		v = 0x156C;
	R16(TX_DURATION_MAX) = v;
	if (R32(STATIONS_READY) == 0) {
		R16(BRIDGE_ADDR + 6) = 0;
		R16(BRIDGE_ADDR) = 0x0B01;
		R16(BRIDGE_ADDR + 2) = 0x0085;
		R16(BRIDGE_ADDR + 4) = 0;
		os_hash_add(2, (const uint16_t *)(uintptr_t)BRIDGE_ADDR, BRIDGE_ADDR);
		os_power_codes_number();
		if (R8(CAL_BLOB_TYPE) != 0)
			os_power_codes_channel();
	}
	R32(STATIONS_READY) = 1;
	return 1;
}

/* ---- a received frame goes to the cipher unit */

uint32_t os_chan_cmd_bank1(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_sec_load(uint32_t h, uint32_t b, uint32_t k, uint32_t m);
uint32_t os_sec_hdr(uint32_t h, uint32_t b, uint32_t c, uint32_t mic);
uint32_t os_sec_key(uint32_t c, uint32_t k);
uint32_t os_key_get(uint32_t i, uint32_t n, uint32_t d);
uint32_t os_key_get2(uint32_t i, uint32_t o, uint32_t d);

/* the 64-bit counter at p, one more (the stock stores the high word first for the frame counter, the low one first for the other) */
static inline void inc64(uint32_t p, int hifirst)
{
	uint32_t lo = R32(p), hi = R32(p + 4);

	lo++;
	if (lo == 0)
		hi++;
	if (hifirst) {
		R32(p + 4) = hi;
		R32(p) = lo;
	} else {
		R32(p) = lo;
		R32(p + 4) = hi;
	}
}

/* stock 0x2CB60: the received frame of the entry f (ROF) goes to the cipher unit, even without a key, and the unit puts it at another place, ROF_CLEAR.
 * Returns 1 when there is no such place (RX_COPY_BLOCKED = f, tried again first by os_rx_task), else 0.
 * - The place: the buffer of the entry with SPECIAL_BUFFER, otherwise in the memory of the decrypted frames, used as a ring in the same way as in
 *   os_tx_copy_place: the frames at RX_COPY_READ whose length has bit 15 have given theirs back. It takes the length of the body + 0x3F bytes, rounded down to
 *   32.
 * - The key: its cipher goes in the bits 18 and above of ROF_CTRL. WEP and TKIP are decrypted here by the engine at SEC_REGS, in the memory ECU_WORK; a wrong
 *   ICV or MIC raises the interrupt 8 of the host. The other ciphers are left to the unit (ECUD_COMMAND, ECUD_KEY).
 * - A frame shorter than the header of its cipher, wrong, of an unknown cipher, or protected without a key (but for CASE_OTHER, which the host gets as it is)
 *   has failed: the same marks as in os_ecu_rx_done, and it is copied as it is. */
uint32_t os_sec_frame(uint32_t f)
{
	/* ECUD_COMMAND, and what goes with the number of the key in ECUD_KEY, for the ciphers 4 to 8 */
	static const struct {
		uint32_t command, key;
	} of_unit[] = {
		{0x44020008, 0x80000}, {0x4C020008, 0x88000}, {0x4C120012, 0x128000}, {0x4C420008, 0x80000}, {0x4C420008, 0x88000},
	};
	uint32_t d, k, s, e, w, t, flags, need, cur, fail, w0, w12, x, p, i;
	uint32_t o[4], nb[4];
	uint8_t kb[16] __attribute__((aligned(8)));

	d = R32(f + ROF_FRAME);
	k = R32(f + ROF_KEY);
	flags = 0x59;
	if (R8(f + ROF_SPECIAL) == SPECIAL_BUFFER) {
		s = R32(f + ROF_BUFFER) + ROB_CLEAR;
	} else {
		cur = R32(RX_COPY_READ);
		s = R32(RX_COPY_WRITE);
		while (cur != s) {
			w = R16(cur);
			if (!(w & 0x8000))
				break;
			dc_inval(cur);
			cur += ((w & 0x7FFF) + 0x3F) & ~0x1Fu;
			if (R32(RX_COPY_END) <= cur)
				cur = R32(RX_COPY_START);
		}
		R32(RX_COPY_READ) = cur;
		need = (R16(d + RXF_BYTES) + 0x3F) & 0xFFFEFFE0;
		e = s + need;
		if (s < cur) {
			if (e >= cur) {
				R32(STAT_COPY_FULL) = R32(STAT_COPY_FULL) + 1;
				R32(RX_COPY_BLOCKED) = f;
				return 1;
			}
		} else if (e >= R32(RX_COPY_END)) {
			R16(s) = 0xFFFF;
			s = R32(RX_COPY_START);
			e = s + need;
			if (e >= cur) {
				R32(STAT_COPY_FULL_WRAP) = R32(STAT_COPY_FULL_WRAP) + 1;
				R32(RX_COPY_BLOCKED) = f;
				return 1;
			}
		}
		R32(RX_COPY_WRITE) = e;
	}
	dc_clean(d);
	dc_clean(d + RXF_BYTES);
	R16(s) = R16(d + RXF_BYTES);
	dc_clean(s);
	R32(f + ROF_CLEAR) = s;
	inc64(COUNT_FRAMES, 1);
	if (R16(d + RXF_CONTROL) & FC_RETRY)
		inc64(COUNT_FAILED, 0);
	{
		uint32_t lo = R16(d + RXF_BYTES), a = R32(COUNT_ECU_BYTES), hi = R32(COUNT_ECU_BYTES + 4);

		lo += a;
		hi += lo < a;
		R32(COUNT_ECU_BYTES + 4) = hi;
		R32(COUNT_ECU_BYTES) = lo;
	}
	e = R32(ECU_RX_RING) + ECUD_SIZE * R16(ECU_RX_WRITE);
	fail = 0;
	w0 = 0x40320000;
	w12 = 0;
	if (k != 0) {
		R32(f + ROF_CTRL) = R32(f + ROF_CTRL) | R8(k + KEYR_CIPHER) << 18;
		t = R8(k + KEYR_CIPHER);
		if (R16(d + RXF_BYTES) < R8(0x487A9 + t)) {
			fail = 1;
		} else if (t == 1 || t == 2) {
			os_key_get(R16(k + KEYR_NUMBER), t == 2 ? 0xD : 5, (uint32_t)(uintptr_t)kb + 3);
			os_chan_cmd_bank1(1, R32(ECU_WORK), d + RXF_BYTES, R16(d + RXF_BYTES) + HDR_SIZE, 0);
			p = os_sec_load(R32(ECU_WORK), d + RXF_BYTES, (uint32_t)(uintptr_t)kb, t == 2);
			if (p & 4) {
				R32(REG_HOST_IRQ) = 0x100;
				fail = 1;
			}
		} else if (t == 3) {
			i = R8(d + RXF_CONTROL) & 0x80 ? R8(d + RXF_QOS) & 0xF : 0;
			os_key_get2(R16(k + KEYR_NUMBER), (uint32_t)(uintptr_t)o, (uint32_t)(uintptr_t)nb);
			os_sec_key((uint32_t)(uintptr_t)o + 8, (uint32_t)(uintptr_t)nb);
			os_chan_cmd_bank1(1, R32(ECU_WORK), d + RXF_BYTES, R16(d + RXF_BYTES) + HDR_SIZE, 0);
			p = os_sec_hdr(R32(ECU_WORK), d + RXF_BYTES, i, R32(f + ROF_STA) + STN_MIC);
			if (p & 0xC) {
				R32(REG_HOST_IRQ) = 0x100;
				fail = 1;
			} else if (p & 2) {
				fail = 1;
			}
		} else if (t >= 4 && t <= 8) {
			if (t == 5)
				flags = 0x79;
			w0 = of_unit[t - 4].command;
			w12 = R16(k + KEYR_NUMBER) + of_unit[t - 4].key;
		} else {
			fail = 1;
		}
	} else if (R16(d + RXF_CONTROL) & FC_PROTECTED) {
		w = R32(f + ROF_CTRL) | 0x240000;
		R32(f + ROF_CTRL) = w;
		if ((w & 0x1F) == CASE_OTHER)
			R16(f + ROF_BYTES_MAX) = 0xA0;
		else
			fail = 1;
	}
	if (fail) {
		w = R32(f + ROF_CTRL);
		t = R8(f + ROF_FORM);
		R32(f + ROF_CTRL) = (w & ~0x1Fu) | CASE_BAD_MIC;
		R32(f + ROF_KEY) = 0;
		if (t != FORM_NOTHING) {
			if (t == FORM_DELETED)
				R32(STAT_DELETED_NO_KEY) = R32(STAT_DELETED_NO_KEY) + 1;
			else
				R8(f + ROF_FORM) = FORM_FRAME;
		}
		R8(f + ROF_SPECIAL) = 0;
		R16(f + ROF_BYTES_MAX) = 0xA0;
		w0 = 0x40320000;
		w12 = 0;
	}
	R32(e + ECUD_COMMAND) = w0;
	R32(e + ECUD_KEY) = w12;
	R32(e + ECUD_FROM) = d + RXF_BYTES;
	R32(e + ECUD_TO) = s;
	x = R16(d + RXF_CONTROL);
	if ((x & 0x88) == 0x88) {
		R32(e + ECUD_AAD) = 0x478F + ((R8(d + RXF_QOS) & 0xF) << 16);
		R32(e + ECUD_NONCE) = (R8(d + RXF_QOS) & 0xF) + (flags << 8) + 0xF0000;
	} else if (x & 8) {
		R32(e + ECUD_AAD) = 0xC78F;
		R32(e + ECUD_NONCE) = 0xF0000 + (flags << 8);
	} else {
		R32(e + ECUD_AAD) = 0xC7FF;
		R32(e + ECUD_NONCE) = (R8(k + KEYR_PRIORITY) ? 0xFF : 0x10) + (flags << 8) + 0xF0000;
	}
	for (w = e & ~0x1Fu; w < e + ECUD_SIZE; w += 0x20)
		dc_clean(w);
	barriers();
	w = R32(e + ECUD_NONCE);
	(void)w;
	R32(REG_ECU_RX_START) = 0x80000001;
	R32(STAT_DECRYPT_ASKED) = R32(STAT_DECRYPT_ASKED) + 1;
	t = R16(ECU_RX_WRITE);
	R16(ECU_RX_WRITE) = t + 1;
	R32(R32(ECU_RX_FRAMES) + 4 * t) = f;
	if (R16(ECU_RX_WRITE) == 0x64)
		R16(ECU_RX_WRITE) = 0;
	return 0;
}

/* ---- the three key copies that 0x2CB60 makes through the Thumb memmove 0xD480A678 (veneer 0x44148, in the forbidden island: called at its stock
 * address): 0xDFB8 (a 16-byte key and an 8-byte counter to the security engine), 0x29410 and 0x2942C (the key slot i of the table *(DP + 0xD8), 32
 * bytes a slot) */

static inline uint32_t mv(uint32_t d, uint32_t s, uint32_t n)
{
	return os_memmove_lib((uint8_t *)(uintptr_t)d, (const uint8_t *)(uintptr_t)s, n);
}

/* ------------------------------------------------------------------ 0xDFB8 */
/* stock 0xDFB8 (c, k): the 16 bytes at k moved to a stack buffer, its words to SEC + 0x00..0x0C; SEC + 0x104 / 0x108 = the
 * words c[0] / c[1], SEC + 0x100 = 0.  Returns SEC + 0x108. */
uint32_t os_sec_key(uint32_t c, uint32_t k)
{
	uint32_t w[4];

	mv((uint32_t)(uintptr_t)w, k, 0x10);
	R32(REG_KEY) = w[0];
	R32(REG_KEY + 4) = w[1];
	R32(REG_KEY + 8) = w[2];
	R32(REG_KEY + 0xC) = w[3];
	R32(SEC_REGS + 0x104) = R32(c);
	R32(SEC_REGS + 0x108) = R32(c + 4);
	R32(REG_SEC_START) = 0;
	return SEC_REGS + 0x108;
}

/* stock 0x29410 (i, n, d): moves the n first bytes of the key of number i (KEYR_NUMBER) to d; returns what the memmove returns. */
uint32_t os_key_get(uint32_t i, uint32_t n, uint32_t d)
{
	return mv(d, R32(KEY_MEMORY) + (i << 5), n);
}

/* stock 0x2942C (i, o, d): the same for a key of TKIP: its 16 first bytes, the key, to d, and the 16 others, the ones of the MIC, to o.  Returns the first word of these. */
uint32_t os_key_get2(uint32_t i, uint32_t o, uint32_t d)
{
	uint32_t s = R32(KEY_MEMORY) + (i << 5), a, b, c, e;

	mv(d, s, 0x10);
	a = R32(s + 0x10);
	b = R32(s + 0x14);
	c = R32(s + 0x18);
	e = R32(s + 0x1C);
	R32(o) = a;
	R32(o + 4) = b;
	R32(o + 8) = c;
	R32(o + 0xC) = e;
	return a;
}

/* ---- the three register drivers of the security engine (SEC_REGS..) and of the command channels (0x8000F800..) that 0x2CB60 calls: 0xE5A4 (a
 * command to a channel of the second bank), 0xE224 (a key / counter block load) and 0xDC3C (the load of the header fields and of the MIC of a frame) */

/* the stock's busy wait between two reads of the engine status: ip counts from 2 to 0x1E */
static inline void spin(void)
{
	uint32_t i;

	for (i = 2; i < 0x1E; i++)
		__asm__ volatile ("");
}

/* ------------------------------------------------------------------ 0xE5A4 */
/* stock 0xE5A4 (a, b, c, d, e): the second channel bank at 0x8000F800 (the twin of 0xE504 at COPY_REGS).  d = 0 only counts
 * the word 0x46778 and returns COUNT_COPY_EMPTY.  Else 0x8000F810 + 4a = c, +0x10 = b, -0x10 = d, +0x30 = 0x841300 | e << 24, waits for
 * bit 0 of 0x8000F8A0 + 4a, clears it and returns that address. */
uint32_t os_chan_cmd_bank1(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e)
{
	const uint32_t g = 0x8000F810;

	if (d == 0) {
		R32(COUNT_COPY_EMPTY + 4) = R32(COUNT_COPY_EMPTY + 4) + 1;
		return COUNT_COPY_EMPTY;
	}
	R32(g + 4 * a) = c;
	R32(g + 0x10 + 4 * a) = b;
	R32(g - 0x10 + 4 * a) = d;
	R32(g + 0x30 + 4 * a) = 0x841300 | (e << 24);
	while (!(R32(g + 0x90 + 4 * a) & 1))
		;
	R32(g + 0x90 + 4 * a) = 0;
	return g + 0x90 + 4 * a;
}

/* ------------------------------------------------------------------ 0xE224 */
/* stock 0xE224 (h = the frame, HDR; b = where it goes; k = the key; m = 1 for a key of 16 bytes, 0 for 8): the frame is decrypted by WEP: the IV, the 3 bytes after its
 * header, becomes the start of the key. Returns bit 2 of REG_SEC_STATE: the ICV is wrong. */
uint32_t os_sec_load(uint32_t h, uint32_t b, uint32_t k, uint32_t m)
{
	uint32_t n, v, r;

	while (R32(REG_SEC_STATE) & 1)
		spin();
	n = R16(h + HDR_BYTES);
	(void)R32(SEC_REGS + 0x12C);
	R32(REG_SEC_START) = 0x100000;
	R8(k) = R8(h + HDR_SIZE);
	R8(k + 1) = R8(h + HDR_SIZE + 1);
	R8(k + 2) = R8(h + HDR_SIZE + 2);
	R32(SEC_REGS + 0x118) = R32(k);
	R32(SEC_REGS + 0x11C) = R32(k + 4);
	if (m == 1) {
		R32(SEC_REGS + 0x120) = R32(k + 8);
		R32(SEC_REGS + 0x124) = R32(k + 0xC);
	}
	R32(REG_SEC_FROM) = h + HDR_SIZE + 4;
	R32(REG_SEC_TO) = b + 0x24;
	R32(REG_SEC_BYTES) = n - 4;
	v = 1 | m << 6;
	if (!(R16(h + HDR_CONTROL) & 0x400))
		v |= 8;
	R32(REG_SEC_START) = v | 0x100000;
	os_delay(0x14);
	do
		spin();
	while (R32(REG_SEC_STATE) & 1);
	r = R32(REG_SEC_STATE) & 4;
	if (r)
		(void)R32(SEC_REGS + 0x12C);
	R32(REG_SEC_ACK) = 1;
	os_delay(0x14);
	return r;
}

/* ------------------------------------------------------------------ 0xDC3C */
/* stock 0xDC3C (h = the frame, HDR; b = where it goes; mic = the five words of the MIC): the frame through the TKIP unit, its MIC with it; 0 = no frame: returns -1.
 * The source and the destination of the MIC come from the header, by its two DS bits: both set: ADDR4 and ADDR3; only the one from the AP (0x200): ADDR3 and ADDR1; else
 * ADDR2 and ADDR3. A fragment that is not the first one goes on with the MIC given in mic; when more fragments follow (0x400), the MIC so far comes back there, else the
 * unit ends it (8).
 * Returns bits 1..3 of REG_SEC_STATE. */
uint32_t os_sec_hdr(uint32_t h, uint32_t b, uint32_t c, uint32_t mic)
{
	uint32_t f, mode, r, i, o1, o2;

	if (h == 0)
		return 0xFFFFFFFF;
	mode = 0x20000;
	R32(REG_SEC_START) = 0x100000;
	(void)R32(SEC_REGS + 0x12C);
	(void)R32(SEC_REGS + 0x128);
	(void)R32(SEC_REGS + 0x130);
	R32(REG_SEC_FROM) = h + HDR_SIZE;
	R32(REG_SEC_BYTES) = (R16(h + HDR_BYTES) - 8) & 0xFFFF;
	R32(REG_SEC_TO) = b + 0x28;
	f = R16(h + HDR_CONTROL);
	if (f & 0x200) {
		if (f & 0x100) {
			o1 = HDR_ADDR4;
			o2 = HDR_ADDR3;
		} else {
			o1 = HDR_ADDR3;
			o2 = HDR_ADDR1;
		}
	} else {
		o1 = HDR_ADDR2;
		o2 = HDR_ADDR3;
	}
	R32(REG_SEC_SOURCE) = u32(h + o1);
	R32(REG_SEC_SOURCE + 4) = R16(h + o1 + 4);
	R32(REG_SEC_DEST) = u32(h + o2);
	R32(REG_SEC_DEST + 4) = R16(h + o2 + 4);
	R32(REG_SEC_ADDR2) = u32(h + HDR_ADDR2);
	R32(REG_SEC_ADDR2 + 4) = R16(h + HDR_ADDR2_2);
	R32(SEC_REGS + 0x34) = c;
	if (!(R16(h + HDR_CONTROL) & 0x400))
		mode = 0x20008;
	if (R8(h + HDR_SEQ) & 0xF) {
		for (i = 0; i < 5; i++)
			R32(REG_SEC_MIC + 4 * i) = R32(mic + 4 * i);
	} else {
		mode |= 0x10000;
		for (i = 0; i < 5; i++)
			R32(REG_SEC_MIC + 4 * i) = 0;
	}
	R32(REG_SEC_START) = R32(REG_SEC_START) | mode | 0x100043;
	do
		spin();
	while (R32(REG_SEC_STATE) & 1);
	r = R32(REG_SEC_STATE) & 0xE;
	if (R16(h + HDR_CONTROL) & 0x400) {
		R32(mic) = R32(SEC_REGS + 0x90);
		R32(mic + 4) = R32(SEC_REGS + 0x94);
		R32(mic + 8) = R32(SEC_REGS + 0xAC);
		R32(mic + 0xC) = R32(SEC_REGS + 0xB0);
		R32(mic + 0x10) = R32(SEC_REGS + 0xB4);
	}
	R32(REG_SEC_ACK) = 1;
	os_delay(0x14);
	return r;
}
