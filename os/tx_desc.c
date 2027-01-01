/* tx_desc.c - transmit descriptors and the completion of a frame */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

#define RETRY_BIT 0x800

/* ---- the header of a frame that came without one */

/* stock 0x24004 (d = the slot): the 802.11 header of the frame and the one of its cipher are written in the packet memory (TXB_CLEAR; TXB_FRAME for a key
 * whose cipher is 0). Returns the address where the data go.
 * The first time (SLOT_STATE 0) the frame takes its sequence number, of its queue with QoS, else of its station, and its packet number: the next one of the
 * key, or the next IV for WEP. A frame sent before has the retry bit. The addresses follow STN_TX_DS; an A-MSDU, whose frames each have their own, takes
 * STN_BSSID as the third and the fourth.
 * The header of the cipher has 4 bytes for WEP, 8 for TKIP, CCMP and GCMP, 18 for WAPI, which takes 20. */
uint32_t os_tx_desc(uint32_t d)
{
	uint32_t a, b, ip, q, r1, r4, v, e, c3, w;
	int32_t k;

	a = R32(d + SLOT_TXQ);
	k = (int8_t)R8(d + SLOT_KEY);
	b = R32(a + TXQ_STA);
	ip = k >= 0 ? R32(b + STN_TX_KEYS + 4 * k) : 0;
	if (R8(d + SLOT_STATE) == 0) {
		e = R8(b + STN_QOS) ? a + TXQ_SEQ : b + STN_SEQ;
		R16(d + SLOT_SEQ) = R16(e);
		R8(d + SLOT_STATE) = 1;
		R16(e) = R16(e) + 0x10;
		if (ip != 0) {
			if (R8(ip + KEYR_CIPHER) <= 2) {
				v = R32(WEP_IV);
				R32(d + SLOT_PN_HIGH) = (v & 0xFE7F7F) | 0x20;
				R32(WEP_IV) = ((v & 0x800000) ? 0x100001A : 1) ^ (v << 1);
			} else {
				R16(ip + KEYR_PN_LOW) = R16(ip + KEYR_PN_LOW) + 1;
				if (R16(ip + KEYR_PN_LOW) == 0)
					R32(ip + KEYR_PN_HIGH) = R32(ip + KEYR_PN_HIGH) + 1;
				R16(d + SLOT_PN_LOW) = R16(ip + KEYR_PN_LOW);
				R32(d + SLOT_PN_HIGH) = R32(ip + KEYR_PN_HIGH);
			}
		}
	}
	if (ip != 0 && R8(ip + KEYR_CIPHER) == 0)
		q = R32(R32(d + SLOT_BUFFER) + TXB_FRAME);
	else
		q = R32(R32(d + SLOT_BUFFER) + TXB_CLEAR);
	R16(q + HDR_BYTES) = R16(d + SLOT_BYTES);
	r4 = R8(b + STN_QOS) ? 0x80 : 0;
	r4 += (uint32_t)R8(b + STN_TX_DS) << 8;
	if (R8(d + SLOT_STATE) == 2)
		r4 += RETRY_BIT;
	if (ip != 0)
		r4 += 0x4000;
	R16(q + HDR_CONTROL) = (r4 + 8) & 0xFFFF;
	R16(d + SLOT_FC_BITS) = 0;
	R16(q + HDR_SEQ) = R16(d + SLOT_SEQ);
	w = R32(a + TXQ_BSS);
	R16(q + HDR_ADDR2) = R16(w + BSS_ADDR);
	R16(q + HDR_ADDR2_1) = R16(w + BSS_ADDR_1);
	R16(q + HDR_ADDR2_2) = R16(w + BSS_ADDR_2);
	if (R8(d + SLOT_FRAMES) > 1) {
		R16(q + HDR_ADDR1) = R16(b + STN_ADDR);
		R16(q + HDR_ADDR1_1) = R16(b + STN_ADDR_1);
		R16(q + HDR_ADDR1_2) = R16(b + STN_ADDR_2);
		R16(q + HDR_ADDR3) = R16(b + STN_BSSID);
		R16(q + HDR_ADDR3_1) = R16(b + STN_BSSID_1);
		R16(q + HDR_ADDR3_2) = R16(b + STN_BSSID_2);
		R16(q + HDR_ADDR4) = R16(b + STN_BSSID);
		R16(q + HDR_ADDR4_1) = R16(b + STN_BSSID_1);
		R16(q + HDR_ADDR4_2) = R16(b + STN_BSSID_2);
	} else {
		c3 = R32(d + SLOT_FIRST);
		switch (R8(b + STN_TX_DS)) {
		case 0:
			R16(q + HDR_ADDR1) = R16(c3 + CELL_DST);
			R16(q + HDR_ADDR1_1) = R16(c3 + CELL_DST_1);
			R16(q + HDR_ADDR1_2) = R16(c3 + CELL_DST_2);
			R16(q + HDR_ADDR3) = R16(b + STN_BSSID);
			R16(q + HDR_ADDR3_1) = R16(b + STN_BSSID_1);
			R16(q + HDR_ADDR3_2) = R16(b + STN_BSSID_2);
			break;
		case 1:
			R16(q + HDR_ADDR1) = R16(b + STN_ADDR);
			R16(q + HDR_ADDR1_1) = R16(b + STN_ADDR_1);
			R16(q + HDR_ADDR1_2) = R16(b + STN_ADDR_2);
			R16(q + HDR_ADDR3) = R16(c3 + CELL_DST);
			R16(q + HDR_ADDR3_1) = R16(c3 + CELL_DST_1);
			R16(q + HDR_ADDR3_2) = R16(c3 + CELL_DST_2);
			break;
		case 2:
			R16(q + HDR_ADDR1) = R16(c3 + CELL_DST);
			R16(q + HDR_ADDR1_1) = R16(c3 + CELL_DST_1);
			R16(q + HDR_ADDR1_2) = R16(c3 + CELL_DST_2);
			R16(q + HDR_ADDR3) = R16(c3 + CELL_SRC);
			R16(q + HDR_ADDR3_1) = R16(c3 + CELL_SRC_1);
			R16(q + HDR_ADDR3_2) = R16(c3 + CELL_SRC_2);
			break;
		case 3:
			R16(q + HDR_ADDR1) = R16(b + STN_ADDR);
			R16(q + HDR_ADDR1_1) = R16(b + STN_ADDR_1);
			R16(q + HDR_ADDR1_2) = R16(b + STN_ADDR_2);
			R16(q + HDR_ADDR3) = R16(c3 + CELL_DST);
			R16(q + HDR_ADDR3_1) = R16(c3 + CELL_DST_1);
			R16(q + HDR_ADDR3_2) = R16(c3 + CELL_DST_2);
			R16(q + HDR_ADDR4) = R16(c3 + CELL_SRC);
			R16(q + HDR_ADDR4_1) = R16(c3 + CELL_SRC_1);
			R16(q + HDR_ADDR4_2) = R16(c3 + CELL_SRC_2);
			break;
		default:
			break;
		}
	}
	r1 = q + HDR_SIZE;
	if (ip == 0 || R8(ip + KEYR_CIPHER) >= 9)
		return r1;
	switch (R8(ip + KEYR_CIPHER)) {
	case 1:
	case 2:
		R32(r1) = R32(d + SLOT_PN_HIGH) + ((uint32_t)R8(d + SLOT_KEY) << 30);
		return r1 + 4;
	case 3:
		R32(r1) = R8(d + SLOT_PN_LOW + 1) + ((uint32_t)R8(d + SLOT_KEY) << 30) + ((uint32_t)R8(d + SLOT_PN_LOW) << 16)
			+ ((((uint32_t)R8(d + SLOT_PN_LOW + 1) & 0x7F) | 0x20) << 8) + 0x20000000;
		R32(r1 + 4) = R32(d + SLOT_PN_HIGH);
		return r1 + 8;
	case 4:
	case 5:
	case 7:
	case 8:
		R32(r1) = R16(d + SLOT_PN_LOW) + 0x20000000 + ((uint32_t)R8(d + SLOT_KEY) << 30);
		R32(r1 + 4) = R32(d + SLOT_PN_HIGH);
		return r1 + 8;
	case 6:
		R32(r1) = (R8(d + SLOT_KEY) & 3) + ((uint32_t)R16(d + SLOT_PN_LOW) << 16);
		R32(r1 + 4) = R32(d + SLOT_PN_HIGH);
		R32(r1 + 8) = 0;
		R32(r1 + 0xC) = 0;
		R16(r1 + 0x10) = 0;
		return r1 + 0x14;
	default:
		return r1;
	}
}

/* ---- the frame goes to the cipher unit; before that, the header of a frame that came with one is completed */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x23FB0, 20 B: name given by os_tx_desc_post */
const char s_idma_pull_data_done_23fb0[20] NAMED(0x23FB0) = "idma_pull_data_done";

uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_sec_key(uint32_t c, uint32_t k);
uint32_t os_key_get(uint32_t i, uint32_t n, uint32_t d);
uint32_t os_key_get2(uint32_t i, uint32_t o, uint32_t d);
uint32_t os_dma_post_long(uint32_t a, uint32_t b, uint32_t c, uint32_t d);
uint32_t os_dma_post_short(uint32_t e, uint32_t dst, uint32_t m, uint32_t a, uint32_t d);

#define STR_NOT_DONE	0x23FB0u	/* "idma_pull_data_done" */

/* entries of ECU_TX_RING */
#define TX_SLOTS	25

/* ECUD_COMMAND */
#define CMD_COPY	0x50320000u	/* no cipher, or encrypted already */
#define CMD_CCMP	0x54020008u
#define CMD_CCMP256	0x5C020008u
#define CMD_WAPI	0x5C120014u
#define CMD_GCMP	0x5C420008u

static inline uint32_t addr(const void *p)
{
	return (uint32_t)(uintptr_t)p;
}

/* clean the data cache lines of [p, end), p rounded down to its line, then wait */
static inline void dc_clean_range(uint32_t p, uint32_t end)
{
	for (p &= ~0x1Fu; p < end; p += 0x20)
		__asm__ volatile("mcr p15, 0, %0, c7, c10, 1" : : "r"(p) : "memory");
	__asm__ volatile("dsb\n\tdmb" : : : "memory");
}

/* The command and the key of the descriptor e, for the key k. A frame for WEP or TKIP is encrypted here, from TXB_CLEAR to TXB_FRAME, by the engine at
 * SEC_REGS, and the cipher unit only passes it on; the other ciphers are left to the cipher unit. Returns the flags of the nonce: 0x79 for a MIC of 16 bytes
 * (CCMP 256 bits), else 0x59. */
static uint32_t tx_key_setup(uint32_t u, uint32_t txq, uint32_t k, uint32_t e)
{
	uint32_t type = R8(k + KEYR_CIPHER), f;
	uint32_t o[4], nb[4];
	uint8_t kb[16] __attribute__((aligned(4)));

	switch (type) {
	case 1:
	case 2:
		f = R32(u + SLOT_BUFFER);
		dc_clean_range(R32(f + TXB_CLEAR), R32(f + TXB_CLEAR) + 0x27);
		os_key_get(R16(k + KEYR_NUMBER), type == 2 ? 13 : 5, addr(kb) + 3);
		f = R32(u + SLOT_BUFFER);
		os_dma_post_long(R32(f + TXB_CLEAR), R32(f + TXB_FRAME), addr(kb), type == 2);
		R32(e + ECUD_KEY) = 0;
		R32(e + ECUD_COMMAND) = CMD_COPY;
		break;
	case 3:
		os_key_get2(R16(k + KEYR_NUMBER), addr(o), addr(nb));
		f = R32(u + SLOT_BUFFER);
		dc_clean_range(R32(f + TXB_CLEAR), R32(f + TXB_CLEAR) + 0x27);
		os_sec_key(addr(o), addr(nb));
		f = R32(u + SLOT_BUFFER);
		os_dma_post_short(R32(f + TXB_CLEAR), R32(f + TXB_FRAME), u + SLOT_PN_LOW, R8(txq + TXQ_TID), (uint32_t)(int8_t)R8(u + SLOT_KEY));
		R32(e + ECUD_KEY) = 0;
		R32(e + ECUD_COMMAND) = CMD_COPY;
		break;
	case 4:
		R32(e + ECUD_COMMAND) = CMD_CCMP;
		R32(e + ECUD_KEY) = R16(k + KEYR_NUMBER) + 0x80000;
		break;
	case 5:
		R32(e + ECUD_COMMAND) = CMD_CCMP256;
		R32(e + ECUD_KEY) = R16(k + KEYR_NUMBER) + 0x88000;
		return 0x79;
	case 6:
		R32(e + ECUD_COMMAND) = CMD_WAPI;
		R32(e + ECUD_KEY) = R16(k + KEYR_NUMBER) + 0x128000;
		break;
	case 7:
		R32(e + ECUD_COMMAND) = CMD_GCMP;
		R32(e + ECUD_KEY) = R16(k + KEYR_NUMBER) + 0x80000;
		break;
	case 8:
		R32(e + ECUD_COMMAND) = CMD_GCMP;
		R32(e + ECUD_KEY) = R16(k + KEYR_NUMBER) + 0x88000;
		break;
	}
	return 0x59;
}

/* stock 0x23C28 (u = the slot): the frame is in the packet memory (SLOT_POST 3, otherwise the stock traces and stops) and goes to the cipher unit, even
 * without a key: the next descriptor of its ring is filled, cleaned from the cache and started, and the slot is noted beside it for os_ecu_tx_done. What the
 * MIC covers depends on the frame: data with QoS, other data, management.
 * Quirks of the stock: a slot without buffer is only counted (STAT_ENCRYPT_NO_BUFFER) and the code goes on with the address 0; so does a management frame without
 * key when KEYR_PRIORITY is read. */
void os_tx_desc_post(uint32_t u)
{
	uint32_t e, txq, k, f, w, lo, hi, a, flags = 0x59;
	int32_t id;

	if (R8(u + SLOT_POST) != 3) {
		os_trace(STR_NOT_DONE, u);
		STOCK(AT_GIVE_UP, void (*)(void))();
	}
	lo = R32(COUNT_ECU_TX);
	hi = R32(COUNT_ECU_TX + 4);
	R32(COUNT_ECU_TX + 4) = hi + (lo == 0xFFFFFFFF);
	R32(COUNT_ECU_TX) = lo + 1;
	a = R8(u + SLOT_FRAMES);
	lo = R32(COUNT_ECU_TX_CELLS);
	hi = R32(COUNT_ECU_TX_CELLS + 4);
	R32(COUNT_ECU_TX_CELLS) = lo + a;
	R32(COUNT_ECU_TX_CELLS + 4) = hi + (lo + a < lo);
	a = R16(u + SLOT_BYTES);
	lo = R32(COUNT_ECU_BYTES);
	hi = R32(COUNT_ECU_BYTES + 4);
	R32(COUNT_ECU_BYTES) = lo + a;
	R32(COUNT_ECU_BYTES + 4) = hi + (lo + a < lo);
	R8(u + SLOT_POST) = 4;

	e = R16(ECU_TX_WRITE);
	id = (int8_t)R8(u + SLOT_KEY);
	e = R32(ECU_TX_RING) + ECUD_SIZE * e;
	txq = R32(u + SLOT_TXQ);
	if (id < 0) {
		k = 0;
		R32(e + ECUD_KEY) = 0;
		R32(e + ECUD_COMMAND) = CMD_COPY;
	} else {
		k = R32(R32(txq + TXQ_STA) + STN_TX_KEYS + 4 * (uint32_t)id);
		flags = tx_key_setup(u, txq, k, e);
	}

	f = R32(u + SLOT_BUFFER);
	if (f == 0)
		R32(STAT_ENCRYPT_NO_BUFFER) = R32(STAT_ENCRYPT_NO_BUFFER) + 1;
	if (k != 0 && (a = R8(k + KEYR_CIPHER), a == 1 || a == 2 || a == 3))
		R32(e + ECUD_FROM) = R32(f + TXB_FRAME);
	else
		R32(e + ECUD_FROM) = R32(f + TXB_CLEAR);
	R32(e + ECUD_TO) = R32(f + TXB_FRAME);

	w = R16(R32(f + TXB_CLEAR) + HDR_CONTROL);
	if ((w & 0x88) == 0x88) {
		R32(e + ECUD_AAD) = 0x478F + (R8(txq + TXQ_TID) << 16);
		R32(e + ECUD_NONCE) = 0xF0000 + (flags << 8) + R8(txq + TXQ_TID);
	} else if (w & 8) {
		R32(e + ECUD_AAD) = 0xC78F;
		R32(e + ECUD_NONCE) = 0xF0000 + (flags << 8);
	} else {
		R32(e + ECUD_AAD) = 0xC7FF;
		R32(e + ECUD_NONCE) = 0xF0000 + (flags << 8) + (R8(k + KEYR_PRIORITY) != 0 ? 0xFF : 0x10);
	}
	dc_clean_range(e, e + ECUD_SIZE);
	(void)R32(e + ECUD_NONCE);			/* read back before the doorbell */
	R32(REG_ECU_TX_START) = 0x80000001;
	R32(STAT_ENCRYPT_ASKED) = R32(STAT_ENCRYPT_ASKED) + 1;

	a = R16(ECU_TX_WRITE);
	lo = R32(ECU_TX_UNITS);
	R16(ECU_TX_WRITE) = a + 1;
	R32(lo + 4 * a) = u;
	if (R16(ECU_TX_WRITE) == TX_SLOTS)
		R16(ECU_TX_WRITE) = 0;
}

/* the sequence counter (halfword) of the frame of header halfword w in the queue txq: the management one, the one of a data frame without QoS from or
 * to the station (bit 7: the QoS one); 0 = none (control frame, or a null-function frame) */
static inline uint32_t seq_counter(uint32_t w, uint32_t txq)
{
	if ((w & 0xF) == 0)
		return R32(txq + TXQ_BSS) + BSS_SEQ;
	if ((w & 0xF) != 8 || (w & 0x40))
		return 0;
	return (w & 0x80) ? txq + TXQ_SEQ : R32(txq + TXQ_STA) + STN_SEQ;
}

/* the next IV of the key k to the unit: a shift register (24 bits, weak IVs avoided by the mask) for the types 0 .. 2, a 48-bit counter otherwise */
static inline void iv_next(uint32_t u, uint32_t k)
{
	uint32_t x;

	if (R8(k + KEYR_CIPHER) <= 2) {
		x = R32(WEP_IV);
		R32(u + SLOT_PN_HIGH) = (x & 0xFE7F7F) | 0x20;
		R32(WEP_IV) = (x << 1) ^ ((x & 0x800000) ? 0x100001A : 1);
		return;
	}
	x = (R16(k + KEYR_PN_LOW) + 1) & 0xFFFF;
	R16(k + KEYR_PN_LOW) = x;
	if (x == 0)
		R32(k + KEYR_PN_HIGH) = R32(k + KEYR_PN_HIGH) + 1;
	R16(u + SLOT_PN_LOW) = R16(k + KEYR_PN_LOW);
	R32(u + SLOT_PN_HIGH) = R32(k + KEYR_PN_HIGH);
}

/* stock 0x245CC (u = the slot): what the firmware decides is written in the header of a frame that came with it (os_raw_frame_post), then os_tx_desc_post goes on.
 * The bits 10..13 of its frame control (more fragments, retry, power management, more data) are cleared, the retry bit is set again when it was sent before.
 * When it is protected, its key is the one whose index is in the header of its cipher; except on the fixed queue at 0x14351A0, which encrypts nothing. The
 * first time the frame takes its sequence number and its packet number. */
void os_tx_hdr_fill(uint32_t u)
{
	uint32_t h = R32(R32(u + SLOT_BUFFER) + TXB_CLEAR);
	uint32_t again = R8(u + SLOT_STATE), txq = R32(u + SLOT_TXQ);
	uint32_t w = R16(h + HDR_CONTROL) & ~0x3C00u, k = 0, id, p, b;

	if (again == 2)
		w |= RETRY_BIT;
	R16(h + HDR_CONTROL) = w;
	if (!(w & 0x4000) || R32(STA_ROWS) + 0x14351A0 == txq) {
		R8(u + SLOT_KEY) = 0xFF;
	} else {
		id = R8(h + HDR_SIZE + 3) >> 6;
		R8(u + SLOT_KEY) = id;
		k = R32(R32(txq + TXQ_STA) + STN_TX_KEYS + 4 * id);
	}
	if (R8(u + SLOT_STATE) == 0) {
		p = seq_counter(w, txq);
		if (p != 0) {
			R16(u + SLOT_SEQ) = R16(p);
			R16(p) = R16(p) + 0x10;
		} else {
			R16(u + SLOT_SEQ) = 0;
		}
		R8(u + SLOT_STATE) = 1;
		if (k != 0)
			iv_next(u, k);
	}
	R16(h + HDR_SEQ) = R16(u + SLOT_SEQ);
	if (k != 0) {
		switch (R8(k + KEYR_CIPHER)) {
		case 1:
		case 2:
			id = R8(u + SLOT_KEY);
			R32(h + HDR_SIZE) = R32(u + SLOT_PN_HIGH) + (id << 30);
			break;
		case 3:			/* TKIP: IV high byte, WEP seed, IV low byte, extended IV and key index */
			b = R8(u + SLOT_PN_LOW + 1);
			p = R8(u + SLOT_PN_LOW);
			id = R8(u + SLOT_KEY);
			R32(h + HDR_SIZE) = b + (id << 30) + (p << 16) + (((b & 0x7F) | 0x20) << 8) + 0x20000000;
			R32(h + HDR_SIZE + 4) = R32(u + SLOT_PN_HIGH);
			break;
		case 4:
		case 5:
		case 7:
		case 8:
			id = R8(u + SLOT_KEY);
			R32(h + HDR_SIZE) = 0x20000000 + (id << 30) + R16(u + SLOT_PN_LOW);
			R32(h + HDR_SIZE + 4) = R32(u + SLOT_PN_HIGH);
			break;
		}
	}
	R16(u + SLOT_FC_BITS) = 0;
	os_tx_desc_post(u);
}

/* ---- the frames that leave the cipher unit; a probe response is built again on the way */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x25C54, 12 B: name given by os_ecu_tx_done */
const char s_ecu_txdone_25c54[12] NAMED(0x25C54) = "ecu_txdone";

void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_slot_posted(uint32_t u);
uint32_t os_probe_resp_build(uint32_t a, uint32_t b, uint32_t f);

#define DONE_MSG 0x25C54u       /* stock string just past 0x25ABC */

/* stock 0x396BC (a = the interface, b): its probe response is built at b behind a header (os_probe_resp_build), then moved down over that header. Returns its
 * length. */
uint32_t os_probe_resp(uint32_t a, uint32_t b)
{
	uint32_t n;

	os_probe_resp_build(a, BSS_PARAMS(a), b);
	n = R16(b + HDR_BYTES);
	os_memcpy((uint8_t *)b, (const uint8_t *)(b + HDR_SIZE), n);
	return n;
}

/* stock 0x25ABC: the frames that the cipher unit has finished since the last pass (REG_ECU_TX_DONE, and those whose end os_ecu_check found) leave its ring of
 * 25 in order: the place of their clear copy is free (HDR_BYTES bit 15), their slot is ready (SLOT_POST 2; when it was not 4 the stock traces and stops) and
 * os_slot_posted tells the hardware queues that wait for it. A probe response is built again here, just before it goes. ECU_TX_ACTIVE_TIME is the clock of the
 * pass when there was one, or when the ring is empty. */
void os_ecu_tx_done(void)
{
	uint32_t d = R32(ECU_TX_FOUND) - R32(ECU_TX_FOUND_DONE), v, n, w, i, u, f, h;
	int32_t k;

	if (d != 0)
		R32(COUNT_ECU_TX_LATE) += 1;
	v = R32(REG_ECU_TX_DONE);
	n = v & 0xFFFF;
	R32(STAT_ENCRYPT_DONE) += n;
	w = R32(TASK_CLOCK);
	if (n == 0 && d == 0) {
		if (R16(ECU_TX_READ) == R16(ECU_TX_WRITE))
			R32(ECU_TX_ACTIVE_TIME) = w;
		return;
	}
	R32(ECU_TX_ACTIVE_TIME) = w;
	R32(REG_ECU_TX_ACK) = n + 0x80000000;
	R32(STAT_ENCRYPT_DONE) += d;
	k = (int32_t)(n + d - 1);
	R32(ECU_TX_FOUND_DONE) += d;
	i = R16(ECU_TX_READ);
	for (; k >= 0; k--) {
		u = R32(R32(ECU_TX_UNITS) + (i << 2));
		if (R8(u + SLOT_POST) != 4) {
			os_trace(DONE_MSG, u);
			STOCK(AT_GIVE_UP, void (*)(void))();
		}
		R8(u + SLOT_POST) = 2;
		i++;
		if (i == 0x19)
			i = 0;
		h = R32(R32(u + SLOT_BUFFER) + TXB_CLEAR);
		R16(h + HDR_BYTES) |= 0x8000;
		f = R32(R32(u + SLOT_BUFFER) + TXB_FRAME);
		if ((R16(f + HDR_CONTROL) & 0xFF) == 0x50)
			R16(f + HDR_BYTES) = os_probe_resp(os_addr_find((const uint8_t *)(uintptr_t)(f + HDR_ADDR3)) & 0xFF, f + HDR_SIZE);
		R32(TX_REQUESTS_LEFT) += 1;
		os_slot_posted(u);
	}
	R16(ECU_TX_READ) = i;
}

/* ---- the end of the frames of the firmware: continuous transmission, null data packet (CELL_CALL; the argument is the frame descriptor, HTX, that the
 * firmware had queued) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x33F08, 20 B: name given by os_ndp_done */
const char s_callback_ndp_data_33f08[20] NAMED(0x33F08) = "callback_ndp_data";
/* 0x33F1C, 20 B: name given by os_ndp_done */
const char s_callback_ndp_desc_33f1c[20] NAMED(0x33F1C) = "callback_ndp_desc";
/* 0x343FC, 24 B: name given by os_txcont_done */
const char s_callback_txcont_data_343fc[24] NAMED(0x343FC) = "callback_txcont_data";
/* 0x34414, 24 B: name given by os_txcont_done */
const char s_callback_txcont_desc_34414[24] NAMED(0x34414) = "callback_txcont_desc";

uint32_t os_sta_rec(uint32_t i);
void os_frames_post_run(uint32_t f, uint32_t n);
uint32_t os_tone_set(uint32_t p, uint32_t on, uint32_t mode, uint32_t n, uint32_t arg);
void os_radio_gate(uint32_t stop, uint32_t all);

#define SYS_714		(MAC_REGS + 0x714)

/* traces the text s and stops the system; a function apart, so that gcc does not load r1 before it is known to be needed (the stock leaves it alone) */
static __attribute__((noinline, cold)) void trace_stop(uint32_t s)
{
	os_trace(s, 1);
	STOCK(AT_GIVE_UP, void (*)(void))();
}

/* frees the buffer p; a failure is traced (text s) and stops the system */
static inline __attribute__((always_inline)) void put_or_stop(uint32_t p, uint32_t s)
{
	if (os_sem_put((const uint32_t *)(uintptr_t)p) != 0)
		trace_stop(s);
}

#define CT_STR_DATA	0x343FCu	/* "callback_txcont_data" */
#define CT_STR_UNIT	0x34414u
#define NDP_STR_DATA	0x33F08u	/* "callback_ndp_data" */
#define NDP_STR_UNIT	0x33F1Cu

/* stock 0x342C0 (u), done callback of a unit of the continuous transmission.  State 1 and the word +8 set: the unit is posted again.  State 0: its two buffers are freed and the entry of its queue (bits 28-29 of the
 * HTX_CONTROL) is cleared; with the four entries free, the power and the registers changed for the test are put back and the radio is started (0xD408). */
void os_txcont_done(uint32_t u)
{
	uint32_t st = R32(CONT_TX), q, e, w;

	if (st != 0) {
		if (R32(CONT_TX_ON) == 0 || u == 0 || st != 1)
			return;
		os_sta_rec(0);
		os_frames_post_run(u, 1);
		return;
	}
	q = (R32(u + HTX_CONTROL) >> 28) & 3;
	put_or_stop(R32(u + HTX_DATA), CT_STR_DATA);
	put_or_stop(u, CT_STR_UNIT);
	e = CONT_TX_QUEUES + 12 * q;
	R32(e + 8) = 0;
	R32(e + 4) = 0;
	R8(e) = 0;
	if (R8(CONT_TX_QUEUES) != 0 || R8(CONT_TX_QUEUES + 12) != 0 || R8(CONT_TX_QUEUES + 24) != 0 || R8(CONT_TX_QUEUES + 36) != 0)
		return;
	w = R8(TONE_BAND_BIT);
	R32(REG_CTRL_BAND) = (R32(REG_CTRL_BAND) & ~1u) | w;
	w = R16(TONE_RATE);
	os_tone_set(DEV_STATE, 0, w & 3, (w >> 8) & 0x7F, 0xB496DEB6);
	R32(SYS_714) &= ~0x100000u;
	os_radio_gate(0, 0);
}

/* stock 0x33EB4 (u), done callback of a null data packet: its data and its descriptor are freed */
void os_ndp_done(uint32_t u)
{
	put_or_stop(R32(u + HTX_DATA), NDP_STR_DATA);
	put_or_stop(u, NDP_STR_UNIT);
}
