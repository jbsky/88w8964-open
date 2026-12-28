/* rx_task.c - the received frames (stock 88W8964 function 0x2D6C8 rewritten in C): each frame that the MAC wrote in the memory of the blocks is sorted, noted in the
 * record of its PPDU and given an entry, which goes to the cipher unit. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* OFDM_NUMBERS: the index of an OFDM rate from the 3 low bits of its code in the signal field */
const uint8_t idx_4881c[8] NAMED(0x4881C) = {
	0x06, 0x04, 0x02, 0x00, 0x07, 0x05, 0x03, 0x01
};

uint32_t os_sec_frame(uint32_t f);
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_hash_find_masked(uint32_t a, const uint16_t *p);
uint32_t os_acnt_alloc(uint32_t n);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_copy8(uint8_t *d, const uint8_t *s);
uint32_t os_clear6(uint8_t *p);
uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n);
uint32_t os_alloc_pool3(uint32_t size, uint32_t align);
uint32_t os_bf_feedback(uint32_t p, uint32_t d);
uint32_t os_sta_find_first(uint32_t a, int32_t n);
uint32_t os_bank_read(uint32_t n);
uint32_t os_popcount(uint32_t x);
void os_sta_sleep(uint32_t sta, uint32_t peer, uint32_t cur);
void os_rx_copy(uint32_t c, uint32_t f);
void os_sta_smps_apply(const uint8_t *p, uint32_t f);
uint32_t os_ticks(void);


#define P8(a)   ((uint8_t *)(uintptr_t)(a))
#define CP8(a)  ((const uint8_t *)(uintptr_t)(a))
#define CP16(a) ((const uint16_t *)(uintptr_t)(a))

static inline uint32_t ror(uint32_t x, uint32_t n)
{
	return (x >> n) | (x << (32 - n));
}

/* the cache lines of [a, a + n), the loop of the stock (none when the first line is not below the end) */
static void inval_range(uint32_t a, uint32_t n)
{
	uint32_t e = a + n, l = a & ~0x1Fu;

	if (l < e)
		do {
			dc_inval(l);
			l += 0x20;
		} while (l < e);
}

static void clean_range(uint32_t a, uint32_t n)
{
	uint32_t e = a + n, l = a & ~0x1Fu;

	if (l < e)
		do {
			dc_clean(l);
			l += 0x20;
		} while (l < e);
}

#define OTHER_INTERFACE(f)	os_rx_for_interface(f)

/* the frame f is for us: OWN_ADDR, without its bit 1 and under the mask DP_STATE for the last halfword */
static int dst_is_us(uint32_t f)
{
	uint32_t a = R16(OWN_ADDR_2), b = R16(DP_STATE), c = R16(f + RXF_ADDR1_2);

	if ((a & b) != (b & c))
		return OTHER_INTERFACE(f);
	if (R16(OWN_ADDR_1) != R16(f + RXF_ADDR1_1))
		return OTHER_INTERFACE(f);
	return (R16(OWN_ADDR) & ~2u) == (R16(f + RXF_ADDR1) & ~2u) || OTHER_INTERFACE(f);
}

/* the frame f is for the interface bss */
static int bssid_eq(uint32_t f, uint32_t bss)
{
	if (R16(f + RXF_ADDR1_2) != R16(bss + BSS_ADDR_2))
		return 0;
	if (R16(f + RXF_ADDR1_1) != R16(bss + BSS_ADDR_1))
		return 0;
	return R16(f + RXF_ADDR1) == R16(bss + BSS_ADDR);
}

/* step addr1, not in the stock: the frame f is for one of our interfaces, 0 to 15 an access point or a mesh, 16 a client. The stock only knows OWN_ADDR, the address of the
 * one that started last, and its 15 neighbours: an interface with another address was deaf, or made all the others so; one that starts before the host gave its address
 * (the driver did that at each new one) too. */
int os_rx_for_interface(uint32_t f)
{
	uint32_t a = R16(f + RXF_ADDR1), b = R16(f + RXF_ADDR1_1), c = R16(f + RXF_ADDR1_2), bss = R32(BSS_TABLE), end = bss + 17 * BSS_SIZE;

	for (; bss < end; bss += BSS_SIZE)
		if (R16(bss + BSS_ADDR_2) == c && R16(bss + BSS_ADDR_1) == b && R16(bss + BSS_ADDR) == a)
			return 1;
	return 0;
}

/* the time on the air of the PPDU of f, us: 11b: its preamble (96 or 192) and the length, which is a time; greenfield: 1000; otherwise 20 and 4 for each symbol, counted with
 * the OFDM rate of the legacy signal field, which covers the whole PPDU whatever its format */
static uint32_t air_time(uint32_t f)
{
	uint32_t b = R8(f + RXF_FORMAT), k = (b >> 3) & 7, t;
	uint64_t a;

	if (k == 1)
		return (uint16_t)(((b & 1) ? 0x60 : 0xC0) + R16(f + RXF_PLCP_LENGTH));
	if (k == 3)
		return 0x3E8;
	t = RATES_LEGACY + ((uint32_t)R8(OFDM_NUMBERS + ((R32(f + RXF_SIG_2) >> 24) & 7)) << 5);
	a = (uint64_t)R32(t + RTE_TAIL) + (uint64_t)R16(f + RXF_PLCP_LENGTH) * R32(t + RTE_SYMBOLS);
	return (uint16_t)(0x14 + (((uint32_t)(a >> 32) + 1) << 2));
}

/* the rate code of f (RATECODE_* in the driver): 0xFFFF for an unknown format, one of the 11b codes, the one of an OFDM rate, else made from the HT or VHT signal field:
 * the format, the streams, the MCS, the width, LDPC, STBC, the beamforming and the short guard interval */
static uint32_t rate_code(uint32_t f)
{
	uint32_t b = R8(f + RXF_FORMAT), k = (b >> 3) & 7, r, r1, r3, x, ip, sb, sl, s;
	int bump;

	switch (k) {
	case 0:			/* OFDM */
		return R16(RATES_LEGACY + ((uint32_t)R8(OFDM_NUMBERS + ((R32(f + RXF_SIG_2) >> 24) & 7)) << 5) + RTE_CODE);
	case 1:			/* 11b: 2, 5.5, 11 or 1 Mbit/s */
		r1 = R32(f + RXF_SIG_2) >> 24;
		r = (b & 1) ? 0x80 : 0x90;
		if (r1 == 0x14)
			return r + 0xA0;
		if (r1 == 0x37)
			return r + 0xC0;
		return r + (r1 == 0x6E ? 0xE0 : 0x80);
	case 2:			/* HT */
	case 3:
		r3 = R8(f + RXF_SIG_1);
		r1 = R32(f + RXF_SIG_2);
		r = (r3 & 0x80) ? 0x4004 : 0x4000;
		if (r1 & 0x80)
			r += 1;
		if (r1 & 0x40)
			r = (uint16_t)(r + 2);
		if (r1 & 0x30)
			r = (uint16_t)(r + 0x800);
		r1 = r3 & 0x7F;
		if ((int32_t)r1 >= 0x20)
			return r | 0xA4;
		return (uint16_t)(r + ((r1 & 7) << 4) + ((r1 >> 3) << 8));
	case 4:			/* VHT */
		r = R8(f + RXF_SIG_1);
		r1 = (uint16_t)(0x8000 + ((r & 3) << 2));
		if (r & 8)
			r1 = (uint16_t)(r1 + 0x800);
		r3 = R32(f + RXF_SIG_2);
		if (r3 & 1)
			r1 = (uint16_t)(r1 + 1);
		/* the group ID: 1 to 62 = a MU transmission, up to 4 streams for each of its 4 stations */
		x = (R16(f + RXF_SIG_1) >> 4) & 0x3F;
		if (x != 0 && x != 0x3F) {
			r1 = (uint16_t)(r1 + 0x1000);
			ip = R8(f + RXF_SIG_1 + 1);
			sl = R8(f + RXF_SIG_1 + 2);
			r = sl & 7;
			sb = (ip >> 2) & 7;
			sl = (sl >> 3) & 7;
			ip >>= 5;
			bump = (sb != 0 && (r3 & 4)) || (ip != 0 && (r3 & 0x10)) || (r != 0 && (r3 & 0x20)) ||
			       (sl != 0 && (r3 & 0x40));
			if (bump)
				r1 = (uint16_t)(r1 + 2);
			s = r + sb + ip + sl;
			r = s != 0 ? s - 1 : 0;
			if ((int32_t)r >= 4)
				r = 3;
			return (uint16_t)(r1 + (r << 8));
		}
		sb = R8(f + RXF_SIG_1 + 1);
		ip = (r3 >> 4) & 0xF;
		r = (sb >> 2) & 7;
		if (r3 & 4)
			r1 = (uint16_t)(r1 + 2);
		if (r3 & 0x100)
			r1 = (uint16_t)(r1 + 0x400);
		if ((int32_t)r >= 4)
			r = 3;
		return (uint16_t)(r1 + (r << 8) + (ip << 4));
	default:
		return 0xFFFF;
	}
}

/* a and b are added to the two signed fields of 12 bits of the word w (bits 12..23 and 0..11) */
static uint32_t rssi_word(uint32_t w, uint32_t a, uint32_t b)
{
	w = ror(w, 24) + (a << 20);
	w = ror(w, 20) + (b << 20);
	return ror(w, 20);
}

/* the signal of each antenna of f is corrected by two tables of offsets: the first one, less the halfword RSSI_ON, depends on the bits 16..17 of RXF_WIDTH and on
 * the bit 3 of
 * the register 0x1BE of the baseband, the second one is always the same */
static void rssi_adjust(uint32_t f)
{
	uint32_t v = os_bank_read(0x1BE), t, b;

	if ((v & 8) == 0 && ((R32(f + RXF_WIDTH) >> 16) & 3) >= 3)
		t = GAINS_RSSI_2;
	else
		t = GAINS_RSSI;
	b = R16(RSSI_ON);
	R32(f + RXF_RSSI_AB) = rssi_word(R32(f + RXF_RSSI_AB), R16(t) - b, R16(t + 2) - b);
	R32(f + RXF_RSSI_CD) = rssi_word(R32(f + RXF_RSSI_CD), R16(t + 4) - b, R16(t + 6) - b);
	R32(f + RXF_RSSI_AB) = rssi_word(R32(f + RXF_RSSI_AB), R16(SLOPES_RSSI), R16(SLOPES_RSSI + 2));
	R32(f + RXF_RSSI_CD) = rssi_word(R32(f + RXF_RSSI_CD), R16(SLOPES_RSSI + 4), R16(SLOPES_RSSI + 6));
}

/* The frames that are for no station of ours are counted: each one adds 64 to QUOTA_USED, and each period of 1024 us takes QUOTA_RATE off.  Here n periods went by.
 * late = 1: the order in which the stock writes the words at 0x2E394; it differs in its five other copies */
static void quota_give_back(uint32_t n, int late)
{
	uint32_t t = R32(QUOTA_CLOCK), u = R32(QUOTA_USED), r = R32(QUOTA_RATE);
	int32_t x = u - n * r;

	if (late)
		R32(QUOTA_CLOCK) = t + (n << 10);
	R32(QUOTA_USED) = x;
	if (!late)
		R32(QUOTA_CLOCK) = t + (n << 10);
	R32(QUOTA_USED) = x <= 0 ? 0 : x;
}

/* long enough went by for all of it to be forgotten.  first = 1: the clock is written first, as the stock does at 0x2DFB4 and 0x2DF20 */
static void quota_forget(uint32_t now, int first)
{
	if (first) {
		R32(QUOTA_CLOCK) = now;
		R32(QUOTA_USED) = 0;
	} else {
		R32(QUOTA_USED) = 0;
		R32(QUOTA_CLOCK) = now;
	}
}

/* the quota QUOTA_NEXT takes the place of the one in force.  When its rate is lower, what the old rate gave back until it was asked for is counted first.
 * first: see quota_forget */
static void quota_replace(int first)
{
	uint32_t r = R32(QUOTA_NEXT), t, u, w0, w1, w2, w3;
	int32_t x;

	R32(QUOTA_NEXT) = 0;
	if (R32(QUOTA_RATE) > R32(r + QUO_RATE)) {
		t = R32(r + QUO_TIME);
		u = R32(QUOTA_CLOCK);
		x = t - u;
		if (x >= 0x400) {
			if (R32(QUOTA_PERIOD) > (uint32_t)(x >> 10)) {
				quota_give_back((uint32_t)(x >> 10), 0);
			} else {
				quota_forget(t, first);
			}
		}
	}
	w0 = R32(r + QUO_KINDS);
	w1 = R32(r + QUO_KINDS + 4);
	w2 = R32(r + QUO_KINDS + 8);
	w3 = R32(r + QUO_KINDS + 0xC);
	R32(QUOTA) = w0;
	R32(QUOTA_MANAGEMENT) = w1;
	R32(QUOTA_CONTROL) = w2;
	R32(QUOTA_OTHER) = w3;
	w0 = R32(r + QUO_PERIOD);
	w1 = R32(r + QUO_RATE);
	w2 = R32(r + QUO_STAMP);
	w3 = R32(r + QUO_TIME);
	R32(QUOTA_PERIOD) = w0;
	R32(QUOTA_RATE) = w1;
	R32(QUOTA_STAMP) = w2;
	R32(QUOTA_TIME) = w3;
}

/* the entry d is for a frame that the quota asks for, and no more: it goes as it is, without a key, by the window of the frames of nobody (returned).
 * at = the place of its QUO_*_BYTES, counted from TX_ON_AIR_OWNER, the address that the stock has at hand */
#define QUOTA_AT(field)	(QUOTA + (field) - (TX_ON_AIR_OWNER))
static uint32_t quota_entry(uint32_t d, uint32_t at)
{
	uint32_t win;

	R32(d + ROF_CTRL) = CASE_OTHER + STA_UNKNOWN;
	R32(d + ROF_KEY) = 0;
	R8(d + ROF_FORM) = FORM_FRAME;
	win = R32(RX_QUEUE_UNKNOWN);
	R16(d + ROF_BYTES_MAX) = R16(TX_ON_AIR_OWNER + at);
	return win;
}

/* the report f of a station of the MU group sounded last: the MIMO control and all that follows are kept at the offset at of BF_REPORTS, its bit is set, and the host gets a
 * record of it.  mac, ptr = the offsets in BF_STATIONS of the address of the station and of the pointer to its report */
static void report_keep(uint32_t f, uint32_t at, uint32_t mac, uint32_t ptr, uint32_t bit)
{
	uint32_t b, i;

	os_memset_lib(P8(R32(BF_REPORTS) + at), 0xA8C, 0);
	os_memmove_lib(P8(R32(BF_REPORTS) + at), CP8(f + RXF_ACTION_DATA), R16(f + RXF_BYTES) - 2);
	R32(BF_STATIONS + ptr) = R32(BF_REPORTS) + at;
	R8(BF_STATIONS + BFS_CAME) = R8(BF_STATIONS + BFS_CAME) | bit;
	b = os_acnt_alloc(ACB_SIZE / 4);
	R8(b + ACB_MU) = 1;
	for (i = 0; i < 6; i++)
		R8(b + ACB_ADDR + i) = R8(BF_STATIONS + mac + i);
	R8(b + ACB_CONTROL) = R8(f + RXF_ACTION_DATA);
	R8(b + ACB_CONTROL + 1) = R8(f + RXF_ACTION_DATA + 1);
	R8(b + ACB_CONTROL + 2) = R8(f + RXF_ACTION_DATA + 2);
	os_copy8(P8(b + ACB_REPORT), CP8(f + RXF_ACTION_DATA + 3));
	R16(b + ACB_CODE) = 0xC;
}

/* f is a VHT beamforming report for a MU group (stock 0x2E6C8-0x2ECE8).  It is kept if its station is one of those sounded; when all of them have answered, os_bf_feedback
 * reads the angles and makes the matrices of the group in BF_MATRIX, which the unit at MAC_REGS takes: it has 20 ticks for that (os_ticks), otherwise it is
 * stopped and
 * counted in BF_TIMEOUTS.  Reports that do not fit together are counted in BF_REFUSED.  Then the three addresses are forgotten.  The memories are taken at the
 * first report. */
static void mu_report(uint32_t f, uint32_t sta)
{
	uint32_t w, bu, r1, ip, one, fp, t0;

	if (R32(BF_REPORTS) == 0)
		R32(BF_REPORTS) = os_alloc_pool3(0x1FA4, 0x20);
	if (R32(BF_ANGLES) == 0) {
		w = os_alloc_pool3(0x100, 0x20);
		R32(BF_ANGLES) = w;
		R8(BF_STATIONS + BFS_CLEARED) = 0;
		R8(BF_STATIONS + BFS_CLEARED + 1) = 0;
	}
	if (R32(BF_MATRIX) == 0) {
		w = os_alloc_pool3(BFM_SIZE, 0x20);
		R32(BF_MATRIX) = w;
	}
	r1 = R16(f + RXF_ADDR2_2);
	if (r1 == R16(BF_STATIONS + BFS_ADDR_2) && R16(f + RXF_ADDR2_1) == R16(BF_STATIONS + BFS_ADDR_1) && R16(f + RXF_ADDR2) == R16(BF_STATIONS + BFS_ADDR))
		report_keep(f, 0, BFS_ADDR, BFS_REPORTS, 1);
	else if (r1 == R16(BF_STATIONS + BFS_ADDR_2 + 6) && R16(f + RXF_ADDR2_1) == R16(BF_STATIONS + BFS_ADDR_1 + 6) && R16(f + RXF_ADDR2) == R16(BF_STATIONS + BFS_ADDR + 6))
		report_keep(f, 0xA8C, BFS_ADDR + 6, BFS_REPORTS + 4, 2);
	else if (r1 == R16(BF_STATIONS + BFS_ADDR_2 + 12) && R16(f + RXF_ADDR2_1) == R16(BF_STATIONS + BFS_ADDR_1 + 12) && R16(f + RXF_ADDR2) == R16(BF_STATIONS + BFS_ADDR + 12))
		report_keep(f, 0x1518, BFS_ADDR + 12, BFS_REPORTS + 8, 4);
	w = os_popcount(R8(BF_STATIONS + BFS_CAME));
	if (w != R8(BF_STATIONS + BFS_COUNT))
		return;
	os_memset_lib(P8(R32(BF_ANGLES)), 0x100, 0);
	R32(BF_STATIONS + BFS_ANGLES) = R32(BF_ANGLES);
	if (os_bf_feedback(BF_STATIONS, R32(BF_MATRIX)) == 0) {
		bu = R32(BF_MATRIX);
		R32(bu + BFM_CLEARED) = 0;
		R16(bu + BFM_PORT) = 0;
		w = R32(bu + BFM_PORT) & 0x1FFFFF;
		R32(bu + BFM_PORT) = w;
		r1 = R32(bu + BFM_SHAPE);
		ip = r1 & ~0x30000u;
		R32(bu + BFM_SHAPE) = ip;
		r1 = (((ip & ~4u) & ~0xC00u & ~0x1C0000u) | 3) + 0x80000;
		r1 &= 0x1FFFFF;
		w = (w & ~(0x1Fu << 16)) | ((uint32_t)(R8(BF_STATIONS + BFS_PORT) & 0x1F) << 16);
		R32(bu + BFM_PORT) = w;
		R32(bu + BFM_SHAPE) = r1;
		w = R32(bu + BFM_GROUP) & ~0x80u;
		R32(bu + BFM_GROUP) = w;
		w = (w & ~(0x3Fu << 25)) | ((uint32_t)(R8(sta + STN_GROUP_ID) & 0x3F) << 25);
		w |= 0x80000000u;
		R32(bu + BFM_GROUP) = w;
		w = R8(bu + BFM_MATRICES);
		if ((w & 7) == 0)
			R8(bu + BFM_MATRICES) = w + 1;
		clean_range(bu, BFM_SIZE);
		clean_range(R32(BF_ANGLES), 0x100);
		clean_range(R32(BF_REPORTS), 0x1FA4);
		__asm__ volatile("dsb sy" : : : "memory");
		__asm__ volatile("dmb sy" : : : "memory");
		one = R8(BF_STATIONS + BFS_PORT) == 1;
		w = R32(REG_REQUEST);
		if (!one)
			w |= 0x2000;
		else
			w |= 0x1000;
		R32(REG_REQUEST) = w;
		if (!one) {
			while (!(R32(REG_REQUEST_ACK) & 0x2000))
				;
		} else {
			while (!(R32(REG_REQUEST_ACK) & 0x1000))
				;
		}
		w = R32(REG_IRQ_MASK_C);
		R32(REG_IRQ_MASK_C) = w | 0x80;
		while (((R32(REG_BF_REPORT_CTRL) >> 4) & 0xF) != 0)
			;
		R32(REG_BF_REPORT) = bu;
		w = R32(REG_BF_REPORT_CTRL);
		R32(REG_BF_REPORT_CTRL) = w | 1;
		t0 = os_ticks();
		for (;;) {
			fp = (R32(REG_BF_REPORT_CTRL) >> 4) & 1;
			if (os_ticks() - t0 > 0x14) {
				w = R32(REG_RESTART);
				R32(REG_RESTART) = w | 0x200;
				R32(BF_TIMEOUTS) = R32(BF_TIMEOUTS) + 1;
				break;
			}
			if (fp == 0)
				break;
		}
		one = R8(BF_STATIONS + BFS_PORT) == 1;
		w = R32(REG_REQUEST);
		if (!one)
			w &= ~0x2000u;
		else
			w &= ~0x1000u;
		R32(REG_REQUEST) = w;
		if (!one) {
			while (R32(REG_REQUEST_ACK) & 0x2000)
				;
		} else {
			while (R32(REG_REQUEST_ACK) & 0x1000)
				;
		}
	} else {
		R32(BF_REFUSED) = R32(BF_REFUSED) + 1;
	}
	R8(BF_STATIONS + BFS_CAME) = 0;
	os_clear6(P8(BF_STATIONS + BFS_ADDR));
	os_clear6(P8(BF_STATIONS + BFS_ADDR + 6));
	os_clear6(P8(BF_STATIONS + BFS_ADDR + 12));
	inval_range(R32(BF_MATRIX), BFM_SIZE);
	inval_range(R32(BF_ANGLES), 0x100);
	inval_range(R32(BF_REPORTS), 0x1FA4);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
}

/* f is a VHT beamforming report for one station: the host gets a record of it, the MAC has used it */
static void su_report(uint32_t f)
{
	uint32_t b;

	b = os_acnt_alloc(ACB_SIZE / 4);
	R8(b + ACB_MU) = 0;
	R16(b + ACB_ADDR) = R16(f + RXF_ADDR2);
	R16(b + ACB_ADDR_1) = R16(f + RXF_ADDR2_1);
	R16(b + ACB_ADDR_2) = R16(f + RXF_ADDR2_2);
	R8(b + ACB_CONTROL) = R8(f + RXF_ACTION_DATA);
	R8(b + ACB_CONTROL + 1) = R8(f + RXF_ACTION_DATA + 1);
	R8(b + ACB_CONTROL + 2) = R8(f + RXF_ACTION_DATA + 2);
	os_copy8(P8(b + ACB_REPORT), CP8(f + RXF_ACTION_DATA + 3));
	R16(b + ACB_CODE) = 0xC;
}

/* stock 0x2D6C8: the received frames, from RX_FREE_FRAME to RX_CURRENT, as long as there are free entries (ROF).
 * First, the entry that found no room behind the cipher unit (RX_COPY_BLOCKED) is given to it again; while it finds none, nothing else is done.  Then, when a deleted station
 * has no frame left in the firmware, the empty frame RX_DEL_FRAME goes the same way as the others, behind all that was received from it: the host learns it by CASE_DELETED.
 * For each frame:
 * - a new RXF_START begins another PPDU (RX_PPDU).  It gets a record for the host, made of its first frame with a right FCS, or of a wrong one if there is no other; the others
 *   only set their bit in it.  An ACK or a CTS does not say who sent it: it is found from the PPDU before it, or the one behind it, when they are close enough (its length and 24 us).
 *   A CTS to us (RX_LAST_OWN) is kept 20 ms at most for os_txq_events, which knows the RTS it answers;
 * - a frame with a wrong FCS goes no further;
 * - data for us, or for a group: the key and the window come from the station, the first frame of a PPDU gives the sleep state of its station (os_sta_sleep);
 * - management for us or for a group: to the host as it is, but a sounding report without acknowledgment is first used here; the SM power save field sets STN_FLAGS;
 * - a block ack request for us moves the window of its class, a PS-Poll changes the sleep state;
 * - all the others are given to the host if the quota asks for them (QUO).
 * A frame of 0 or of more than 11 500 bytes is dropped, and one of more than 2 000 that only the quota asks for; STAT_EMPTY and STAT_LONG count them.
 * At the end of the ring, a quota or a PPDU older than 32 ms is not kept waiting for the next frame.
 * As in the stock: a block ack request that is dropped still gets its entry (FORM_NOTHING), to move the window; QUOTA_USED is only looked at for data frames, even in the
 * copies of this code for the other kinds; the record before the one of the fourth PPDU is looked for at the address 8, PPDU_PREV being 0 there. */
void os_rx_task(void)
{
	uint32_t sta, d = 0, f = 0, c = 0, next = 0, win = 0, acr = 0, w = 0, r = 0, n = 0, now = 0, last = 0, end = 0, tm = 0;

	w = R32(RX_COPY_BLOCKED);
	if (w != 0) {
		if (os_sec_frame(w) != 0) {
			R32(STAT_RX_STILL_BLOCKED) = R32(STAT_RX_STILL_BLOCKED) + 1;
			return;
		}
		w = R32(STAT_RX_FREED);
		R32(STAT_RX_FREED) = w + 1;
		R32(RX_COPY_BLOCKED) = 0;
	}
	sta = R32(STA_DEL_DONE);
	if (sta != 0 && R32(sta + STN_FRAMES) == 0 && R8(sta + STN_AIR) == 0) {
		uint32_t del = R32(RX_DEL_FRAME);

		if (R16(del + RXF_BYTES) != 0) {		/* 0: it is still on its way for another station */
			d = R32(RO_FRAME_FREE);
			if (d == 0)
				return;
			R16(del + RXF_BYTES) = 0;
			R32(STA_DEL_DONE) = R32(sta + STN_DEL_NEXT);
			R16(d + ROF_BYTES_MAX) = R16(RX_BYTES_MAX);
			R32(RO_FRAME_FREE) = R32(d + ROF_NEXT);
			R32(d + ROF_FRAME) = del;
			R32(d + ROF_KEY) = 0;
			R32(d + ROF_WINDOW) = R32(RX_QUEUE_UNKNOWN);
			R32(d + ROF_CTRL) = CASE_DELETED + ((uint32_t)R16(sta + STN_NUMBER) << 5);
			R8(d + ROF_FORM) = FORM_DELETED;
			R32(d + ROF_STA) = sta;
			if (os_sec_frame(d) != 0)
				return;
		}
	}
	last = R32(RX_CURRENT);
	f = R32(RX_FREE_FRAME);
	end = R32(RX_BUF_END);
	c = R32(RX_PPDU);
	if (f == last)
		goto ring_end;

next_frame:
	d = R32(RO_FRAME_FREE);
	if (d == 0)
		goto ring_end;
	next = f + RXF_SPAN(R16(f + RXF_BYTES));
	if (next > end)
		next = R32(RX_BUF_START);
	if (R8(f + RXF_MARKS) & 1)
		goto drop;
	if (c != 0) {
		if (R32(c + PPDU_START) == R32(f + RXF_START))
			goto same_ppdu;
		w = (R8(c + PPDU_USED) - 1) & 0xFF;		/* the PPDU before is over */
		R8(c + PPDU_USED) = w;
		if (w == 0) {
			if (R32(c + PPDU_RECORD) == 0)
				os_rx_copy(c, R32(c + PPDU_BAD));
			R16(R32(c + PPDU_RECORD) + ACR_CODE) = 4;
		}
	}
	if (R32(RX_LAST_OWN) == f) {
		w = R32(f + RXF_START);
		tm = R32(REG_CLOCK_FREE);
		if (tm - w < 0x4E20) {
			c = 0;
			goto ring_end;
		}
		w = cpsr_read();
		cpsr_write_c(w | 0xC0);
		R32(RX_LAST_OWN) = 0;
		cpsr_write_c(w);
	}
	c = R32(RX_PPDU_NEXT);
	if (R8(c + PPDU_USED) != 0) {
		c = 0;
		goto ring_end;
	}
	R32(RX_PPDU_NEXT) = R32(c + PPDU_NEXT);
	R32(c + PPDU_START) = R32(f + RXF_START);
	R8(c + PPDU_USED) = 1;
	R16(c + PPDU_AIR_TIME) = air_time(f);
	R16(c + PPDU_RATE) = rate_code(f);
	R8(c + PPDU_FIRST) = 1;
	R32(c + PPDU_RECORD) = 0;
	rssi_adjust(f);

same_ppdu:
	if (!(R8(f + RXF_FORMAT) & 0x40))
		goto bad_fcs;
	acr = R32(c + PPDU_RECORD);
	if (acr != 0) {						/* one more frame for its record */
		r = (uint16_t)(R16(f + RXF_SEQ) - R16(acr + ACR_FRAME + RXF_SEQ));
		if ((r & 0xF) == 0 && (r >> 4) < 0x40) {
			uint64_t m;
			uint32_t hi = R32(acr + ACR_MAP + 4), lo = R32(acr + ACR_MAP);

			m = os_lsl64(1, 0, r >> 4);
			if (((lo & (uint32_t)m) | (hi & (uint32_t)(m >> 32))) == 0) {
				R32(acr + ACR_MAP) = (uint32_t)m | lo;
				R32(acr + ACR_MAP + 4) = (uint32_t)(m >> 32) | hi;
				goto noted;
			}
		}
		R8(acr + ACR_FLAGS) = R8(acr + ACR_FLAGS) | 1;
		goto noted;
	}
	if (!(R8(f + RXF_CONTROL) & 7)) {			/* data or management behind a CTS: it was sent by the receiver of this frame */
		uint32_t cts = R32(R32(c + PPDU_PREV) + PPDU_RECORD);

		if (cts != 0 && R8(cts + ACR_FRAME + RXF_ADDR2) == 0xFF && R8(cts + ACR_FRAME + RXF_CONTROL) == FC_CTS &&
		    R32(f + RXF_START) - R32(cts + ACR_FRAME + RXF_START) <= (uint32_t)R16(cts + ACR_AIR_TIME) + 0x18 && R16(cts + ACR_FRAME + RXF_ADDR1_2) == R16(f + RXF_ADDR2_2) &&
		    R16(cts + ACR_FRAME + RXF_ADDR1_1) == R16(f + RXF_ADDR2_1) && R16(cts + ACR_FRAME + RXF_ADDR1) == R16(f + RXF_ADDR2)) {
			R16(cts + ACR_FRAME + RXF_ADDR2) = R16(f + RXF_ADDR1);
			R16(cts + ACR_FRAME + RXF_ADDR2_1) = R16(f + RXF_ADDR1_1);
			R16(cts + ACR_FRAME + RXF_ADDR2_2) = R16(f + RXF_ADDR1_2);
		}
	}
	w = R16(f + RXF_CONTROL);				/* a new record, with this much of the body: the header of the cipher for data, 0x100 bytes at most of the others */
	if ((w & 0xC) == 8) {
		if (!(w & FC_PROTECTED))
			n = 0;
		else
			n = (R8(f + RXF_KEY_INDEX) & 0x20) ? 8 : 4;
	} else {
		n = R16(f + RXF_BYTES);
		if ((int32_t)n > 0x100)
			n = 0x100;
	}
	{
		int32_t x = (int32_t)(n + ACR_SIZE + 3);

		x += (int32_t)((uint32_t)(x >> 31) >> 30);
		acr = os_acnt_alloc(((uint32_t)x >> 2) & 0xFF);
	}
	R32(c + PPDU_RECORD) = acr;
	os_memmove_lib(P8(acr + ACR_FRAME), CP8(f), n + RXF_BODY);
	R16(acr + ACR_AIR_TIME) = R16(c + PPDU_AIR_TIME);
	R16(acr + ACR_RATE) = R16(c + PPDU_RATE);
	R32(acr + ACR_MAP) = 1;
	R32(acr + ACR_MAP + 4) = 0;
	R8(acr + ACR_FLAGS) = 0;
	w = R32(c + PPDU_BAD);
	if (w != 0) {
		R8(acr + ACR_FLAGS) = 2;
		R32(c + PPDU_BAD) = 0;
		R16(w + RXF_BYTES) = R16(w + RXF_BYTES) | 0x8000;
	}

noted:
	w = R32(f + RXF_STAMP);
	if (w != R32(QUOTA_STAMP)) {
		if (R32(QUOTA_NEXT) == 0)
			R32(QUOTA_STAMP) = w;
		else
			quota_replace(1);
	}

	w = R16(f + RXF_CONTROL);
	r = w & 0xF;
	if (r == 8)
		goto data;
	if ((w & 0xF) == 0)
		goto management;
	if (r == 4)
		goto control;
	if (!(R16(QUOTA_OTHER) & (1u << ((w >> 4) & 0xF))))
		goto drop;
	now = R32(f + RXF_START);
	r = now - R32(QUOTA_CLOCK);
	if (r < 0x400)
		goto other;
	n = r >> 10;
	if (R32(QUOTA_PERIOD) > n)
		quota_give_back(n, 0);
	else
		quota_forget(now, 1);
	if ((R8(f + RXF_CONTROL) & 0xF) != 8)
		goto other;
	if (R32(QUOTA_PERIOD) * R32(QUOTA_RATE) < R32(QUOTA_USED))
		goto drop;
other:
	R32(QUOTA_USED) = R32(QUOTA_USED) + 0x40;
	win = quota_entry(d, QUOTA_AT(QUO_OTHER_BYTES));
	goto post;

data:
	if (R8(f + RXF_MARKS) & 2)
		goto data_other;
	if (R8(f + RXF_ADDR1) & 1) {
		uint32_t grp = os_hash_find_exact(2, CP16(f + RXF_ADDR1));		/* always 0: see there */

		if (grp == 0)
			goto data_group;
		R32(d + ROF_CTRL) = CASE_GROUP + ((uint32_t)R16(grp + RXG_NUMBER) << 5);
		w = R16(f + RXF_CONTROL) & FC_PROTECTED;
		if (w != 0)
			w = R32(grp + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + RXG_KEYS);
		R32(d + ROF_KEY) = w;
		R8(d + ROF_FORM) = FORM_FRAME;
		goto no_window;
	}
	if (!dst_is_us(f))
		goto data_other;
	R32(RX_LAST_LEVELS) = R32(f + RXF_POWER);
	R32(RX_LAST_LEVELS + 4) = R32(f + RXF_RSSI_AB) >> 24;
	R32(RX_LAST_LEVELS + 8) = R32(f + RXF_RSSI_CD) >> 24;
	R32(RX_LAST_LEVELS + 0xC) = R32(f + RXF_NOISE_AB) >> 24;
	sta = os_hash_find_exact(1, CP16(f + RXF_ADDR2));
	if (sta == 0)
		goto data_other;
	w = R32(sta + STN_BSS);
	if (!bssid_eq(f, w))
		goto data_other;
	w = R16(f + RXF_CONTROL) & FC_PROTECTED;
	if (w != 0)
		w = R32(sta + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + STN_TX_KEYS);	/* the key of a pair is the same both ways */
	R32(d + ROF_KEY) = w;
	if (R8(f + RXF_CONTROL) & 0x80) {
		R8(d + ROF_FORM) = (R8(f + RXF_QOS) & 0x80) ? FORM_AMSDU : FORM_ETHERNET;
		win = R32(sta + ((R8(f + RXF_QOS) & 0xF) << 2) + STN_RXQ);
	} else {
		R8(d + ROF_FORM) = FORM_ETHERNET;
		win = R32(sta + STN_RXQ_PLAIN);
	}
	if (R8(c + PPDU_FIRST) != 0) {
		R8(c + PPDU_FIRST) = 0;
		if (!(R8(f + RXF_CONTROL) & 0x80) || (R8(f + RXF_QOS) & 0x60) != 0x20)
			os_sta_sleep(sta, win, f);
	}
	w = R16(f + RXF_CONTROL);
	if (w & 0x40)						/* a frame without data */
		goto data_other;
	if (win == 0) {
		win = R32(RX_QUEUE_UNKNOWN);
		R32(d + ROF_CTRL) = CASE_NO_WINDOW;
		R8(d + ROF_FORM) = FORM_FRAME;
	} else if ((w & (FC_PROTECTED | FC_FROM_DS | FC_TO_DS)) != R16(sta + STN_RX_FC) || (w & FC_MORE_FRAGMENTS) || (R8(f + RXF_SEQ) & 0xF)) {
		R32(d + ROF_CTRL) = CASE_NOT_READY;
		R8(d + ROF_FORM) = FORM_FRAME;
	} else {
		R32(d + ROF_CTRL) = CASE_DATA;
	}
	if (((R16(f + RXF_CONTROL) >> 8) & 3) == 2) {
		w = R32(d + ROF_CTRL) + STA_FROM_DS + ((uint32_t)R8(win + RXQ_TID) << 14);
	} else {
		w = ((uint32_t)R16(sta + STN_NUMBER) << 5) + ((uint32_t)R8(win + RXQ_TID) << 14) + R32(d + ROF_CTRL);
	}
	goto told;

data_other:
	if (!(R16(QUOTA) & (1u << ((R8(f + RXF_CONTROL) >> 4) & 0xF))))
		goto drop;
	now = R32(f + RXF_START);
	r = now - R32(QUOTA_CLOCK);
	if (r >= 0x400) {
		n = r >> 10;
		if (R32(QUOTA_PERIOD) > n)
			quota_give_back(n, 1);
		else
			quota_forget(now, 0);
	}
	if ((R8(f + RXF_CONTROL) & 0xF) == 8 && R32(QUOTA_PERIOD) * R32(QUOTA_RATE) < R32(QUOTA_USED))
		goto drop;
	R32(QUOTA_USED) = R32(QUOTA_USED) + 0x40;
	w = R16(f + RXF_BYTES);
	if (w == 0) {
		R32(STAT_EMPTY(1)) = R32(STAT_EMPTY(1)) + 1;
		goto drop;
	}
	if (w > 0x7D0) {
		R32(STAT_LONG(1)) = R32(STAT_LONG(1)) + 1;
		goto drop;
	}
	win = quota_entry(d, QUOTA_AT(QUO_DATA_BYTES));

post:
	w = R16(f + RXF_BYTES);
	if (w == 0) {
		R32(STAT_EMPTY(0)) = R32(STAT_EMPTY(0)) + 1;
		goto drop;
	}
	if (w > 0x2CEC) {
		R32(STAT_LONG(0)) = R32(STAT_LONG(0)) + 1;
		goto drop;
	}
	R32(RO_FRAME_FREE) = R32(d + ROF_NEXT);
	R32(d + ROF_FRAME) = f;
	f = next;
	R32(d + ROF_WINDOW) = win;
	if (os_sec_frame(d) != 0)
		goto ring_end;
	R32(STAT_RX_BLOCKED) = R32(STAT_RX_BLOCKED) + 1;
	goto more;

data_group:						/* data to a group, from a station of ours: the AP of an interface that is a client, or a mesh neighbour */
	sta = os_hash_find_exact(1, CP16(f + RXF_ADDR2));
	if (sta == 0)
		goto data_other;
	r = 0;
	w = R16(f + RXF_CONTROL);
	if (w & 0x40)
		goto data_other;
	n = (w >> 8) & 3;
	if (n == 0) {
		if (R16(f + RXF_ADDR3_2) != R16(sta + STN_BSSID_2) || R16(f + RXF_ADDR3_1) != R16(sta + STN_BSSID_1) || R16(f + RXF_ADDR3) != R16(sta + STN_BSSID) ||
		    R8(sta + STN_TX_DS) != 0)
			goto data_other;
	} else if (n == 1 || n == 3) {
		goto data_other;
	} else if (n == 2) {
		uint32_t bss = R32(sta + STN_BSS);

		if (R16(f + RXF_ADDR3_2) == R16(bss + BSS_ADDR_2) && R16(f + RXF_ADDR3_1) == R16(bss + BSS_ADDR_1) && R16(f + RXF_ADDR3) == R16(bss + BSS_ADDR))
			goto data_other;		/* one of ours that the AP sends again */
		if (!(R8(sta + STN_TX_DS) & 1))
			goto data_other;
		/* not in the stock: a mesh neighbour (its BSSID is its own address, TYPE_MESH in os/phy_bringup.c) keeps its station number, the host needs the sender */
		if (R16(f + RXF_ADDR2_2) != R16(sta + STN_BSSID_2) || R16(f + RXF_ADDR2_1) != R16(sta + STN_BSSID_1) || R16(f + RXF_ADDR2) != R16(sta + STN_BSSID))
			r = STA_FROM_DS;
		/* the AP of the interface that is a client has its own address there too, but the host knows it by STA_FROM_DS alone, as in the stock */
		if (bss == R32(BSS_TABLE) + CLIENT_BSS * BSS_SIZE)
			r = STA_FROM_DS;
	}
	n = w & FC_PROTECTED;
	if (n != 0)
		n = R32(sta + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + STN_RX_KEYS);
	R32(d + ROF_KEY) = n;
	if (R8(f + RXF_CONTROL) & 0x80) {
		R8(d + ROF_FORM) = (R8(f + RXF_QOS) & 0x80) ? FORM_AMSDU : FORM_ETHERNET;
		win = R32(sta + ((R8(f + RXF_QOS) & 0xF) << 2) + STN_RXQ_GROUP);
	} else {
		R8(d + ROF_FORM) = FORM_ETHERNET;
		win = R32(sta + STN_RXQ_GROUP_PLAIN);
	}
	if (win == 0) {
		win = R32(RX_QUEUE_UNKNOWN);
		R32(d + ROF_CTRL) = CASE_NO_WINDOW;
		R8(d + ROF_FORM) = FORM_FRAME;
	} else if (((R16(f + RXF_CONTROL) & R16(sta + STN_RX_FC)) & (FC_PROTECTED | FC_FROM_DS | FC_TO_DS)) == 0) {
		R32(d + ROF_CTRL) = CASE_NOT_READY;
		R8(d + ROF_FORM) = FORM_FRAME;
	} else {
		R32(d + ROF_CTRL) = CASE_DATA;
	}
	if (r == 0)
		w = ((uint32_t)R16(sta + STN_NUMBER) << 5) + ((uint32_t)R8(win + RXQ_TID) << 14) + R32(d + ROF_CTRL);
	else
		w = R32(d + ROF_CTRL) + r + ((uint32_t)R8(win + RXQ_TID) << 14);
told:
	R32(d + ROF_CTRL) = w;
	goto whole;

management:
	if (!(R8(f + RXF_ADDR1) & 1) && !dst_is_us(f))
		goto management_host;
	sta = os_hash_find_exact(1, CP16(f + RXF_ADDR2));
	if (sta == 0)
		goto management_host;
	w = R32(sta + STN_BSS);
	if (!bssid_eq(f, w))
		goto management_host;
	if (R8(f + RXF_CONTROL) != FC_ACTION_NO_ACK || R8(f + RXF_CATEGORY) != 0x15 || R8(f + RXF_ACTION) != 0)
		goto management_host;				/* 0x15, 0: a VHT compressed beamforming report */
	if (R8(f + RXF_ACTION_DATA + 1) & 8)
		mu_report(f, sta);
	else
		su_report(f);

management_host:
	if ((R8(f + RXF_MARKS) & 2) || (R16(f + RXF_CONTROL) & FC_MORE_FRAGMENTS) || (R8(f + RXF_SEQ) & 0xF))
		goto management_other;
	if (!(R8(f + RXF_ADDR1) & 1) && !dst_is_us(f))
		goto management_other;
	R32(d + ROF_CALL) = 0;
	sta = os_hash_find_exact(1, CP16(f + RXF_ADDR2));
	if (sta == 0 || R16(f + RXF_ADDR3_2) != R16(sta + STN_BSSID_2) || R16(f + RXF_ADDR3_1) != R16(sta + STN_BSSID_1) || R16(f + RXF_ADDR3) != R16(sta + STN_BSSID))
		goto management_unknown;
	if (R8(f + RXF_ADDR1) & 1) {
		w = R16(f + RXF_CONTROL) & FC_PROTECTED;
		if (w != 0)
			w = R32(sta + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + STN_RX_KEYS);
		R32(d + ROF_KEY) = w;
		goto management_known;
	}
	w = R32(sta + STN_BSS);
	if (!bssid_eq(f, w)) {
		R32(d + ROF_KEY) = 0;
		goto management_known;
	}
	w = R16(f + RXF_CONTROL) & FC_PROTECTED;
	if (w != 0)
		w = R32(sta + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + STN_TX_KEYS);
	R32(d + ROF_KEY) = w;
	if (R8(c + PPDU_FIRST) != 0) {
		R8(c + PPDU_FIRST) = 0;
		if (R8(f + RXF_CONTROL) != FC_ACTION_NO_ACK)
			os_sta_sleep(sta, 0, f);
	}
	if (R8(f + RXF_CONTROL) == FC_ACTION) {
		w = R8(f + RXF_CATEGORY);
		if (w == 7) {
			w = R8(f + RXF_ACTION);
			if (w == 0) {
				/* the notice of another channel width: nothing, as the stock */
			} else if (w == 1) {			/* SM power save: bits 0 and 1 set = one stream but for a frame behind an RTS */
				if (R16(f + RXF_BYTES) >= 3) {
					w = (3 & ~(uint32_t)R8(f + RXF_ACTION_DATA));
					r = R8(sta + STN_FLAGS);
					if (w != 0)
						r &= ~0x80u;
					else
						r |= 0x80;
					R8(sta + STN_FLAGS) = r;
					os_sta_smps_apply(CP8(sta), R8(f + RXF_ACTION_DATA));
				}
			}
		}
	}
management_known:
	R32(d + ROF_CTRL) = CASE_MANAGEMENT + ((uint32_t)R16(sta + STN_NUMBER) << 5);
	R8(d + ROF_FORM) = FORM_FRAME;
	goto no_window;

management_unknown:
	w = R16(f + RXF_CONTROL);
	if ((w & 0xF0) == FC_AUTHENTICATION && (w & FC_PROTECTED) && (sta = os_sta_find_first(f + RXF_ADDR1, 0x10)) != 0) {
		R32(d + ROF_KEY) = R32(sta + ((R8(f + RXF_KEY_INDEX) >> 6) << 2) + STN_TX_KEYS);		/* shared key authentication: the key of the interface */
		w = CASE_MANAGEMENT + ((uint32_t)R16(sta + STN_NUMBER) << 5);
	} else {
		w = CASE_MANAGEMENT + STA_UNKNOWN;
		R32(d + ROF_KEY) = 0;
	}
	R32(d + ROF_CTRL) = w;
	R8(d + ROF_FORM) = FORM_FRAME;
no_window:
	win = R32(RX_QUEUE_UNKNOWN);
whole:
	w = R16(RX_BYTES_MAX);
	R16(d + ROF_BYTES_MAX) = w;
	goto post;

management_other:
	if (!(R16(QUOTA_MANAGEMENT) & (1u << ((R8(f + RXF_CONTROL) >> 4) & 0xF))))
		goto drop;
	now = R32(f + RXF_START);
	r = now - R32(QUOTA_CLOCK);
	if (r >= 0x400) {
		n = r >> 10;
		if (R32(QUOTA_PERIOD) > n)
			quota_give_back(n, 0);
		else
			quota_forget(now, 0);
	}
	if ((R8(f + RXF_CONTROL) & 0xF) == 8 && R32(QUOTA_PERIOD) * R32(QUOTA_RATE) < R32(QUOTA_USED))
		goto drop;
	R32(QUOTA_USED) = R32(QUOTA_USED) + 0x40;
	w = R16(f + RXF_BYTES);
	if (w == 0) {
		R32(STAT_EMPTY(2)) = R32(STAT_EMPTY(2)) + 1;
		goto drop;
	}
	if (w > 0x7D0) {
		R32(STAT_LONG(2)) = R32(STAT_LONG(2)) + 1;
		goto drop;
	}
	win = quota_entry(d, QUOTA_AT(QUO_MANAGEMENT_BYTES));
	goto post;

control:
	w = R16(f + RXF_CONTROL);
	if ((w & 0xEF) == FC_CTS && R8(f + RXF_ADDR2) == 0xFF) {	/* an ACK behind data, management, a request or a PS-Poll, or a CTS behind an RTS: from their receiver */
		uint32_t before = R32(R32(c + PPDU_PREV) + PPDU_RECORD);

		if ((w & 0xFF) == FC_ACK) {
			if (before != 0 && R32(f + RXF_START) - R32(before + ACR_FRAME + RXF_START) <= (uint32_t)R16(before + ACR_AIR_TIME) + 0x18 && (R8(before + ACR_FRAME + RXF_FORMAT) & 0x40)) {
				r = R16(before + ACR_FRAME + RXF_CONTROL);
				if (((r & 7) == 0 || (r & 0xDF) == FC_BAR) && R16(f + RXF_ADDR1_2) == R16(before + ACR_FRAME + RXF_ADDR2_2) &&
				    R16(f + RXF_ADDR1_1) == R16(before + ACR_FRAME + RXF_ADDR2_1) && R16(f + RXF_ADDR1) == R16(before + ACR_FRAME + RXF_ADDR2))
					goto answers;
			}
		} else if (before != 0 && R32(f + RXF_START) - R32(before + ACR_FRAME + RXF_START) <= (uint32_t)R16(before + ACR_AIR_TIME) + 0x18 &&
			   (R8(before + ACR_FRAME + RXF_FORMAT) & 0x40) && R8(before + ACR_FRAME + RXF_CONTROL) == FC_RTS && R16(f + RXF_ADDR1_2) == R16(before + ACR_FRAME + RXF_ADDR2_2) &&
			   R16(f + RXF_ADDR1_1) == R16(before + ACR_FRAME + RXF_ADDR2_1) && R16(f + RXF_ADDR1) == (R16(before + ACR_FRAME + RXF_ADDR2) & ~1u)) {
answers:
			R16(f + RXF_ADDR2) = R16(before + ACR_FRAME + RXF_ADDR1);
			R16(f + RXF_ADDR2_1) = R16(before + ACR_FRAME + RXF_ADDR1_1);
			R16(f + RXF_ADDR2_2) = R16(before + ACR_FRAME + RXF_ADDR1_2);
			acr = R32(c + PPDU_RECORD);
			R16(acr + ACR_FRAME + RXF_ADDR2) = R16(before + ACR_FRAME + RXF_ADDR1);
			R16(acr + ACR_FRAME + RXF_ADDR2_1) = R16(before + ACR_FRAME + RXF_ADDR1_1);
			R16(acr + ACR_FRAME + RXF_ADDR2_2) = R16(before + ACR_FRAME + RXF_ADDR1_2);
		}
	}
	if (!(R8(f + RXF_MARKS) & 2) && dst_is_us(f)) {
		w = R8(f + RXF_CONTROL);
		if (w == FC_BAR) {
			sta = os_hash_find_masked(1, CP16(f + RXF_ADDR2));
			if (sta != 0 && bssid_eq(f, R32(sta + STN_BSS))) {
				r = R16(f + RXF_BA_CONTROL);
				win = R32(sta + ((r >> 12) << 2) + STN_RXQ);
				if (win != 0 && (r & 6) == 4 && (R8(win + RXQ_FLAGS) & WINDOW_WAITS) && R16(f + RXF_BYTES) >= 4 && (R8(f + RXF_BA_SEQ) & 0xF) == 0) {
					R32(d + ROF_STA) = sta;
					R8(d + ROF_SPECIAL) = SPECIAL_BAR;
				}
			}
		} else if (w == FC_PS_POLL) {
			sta = os_hash_find_masked(1, CP16(f + RXF_ADDR2));
			if (sta != 0 && R16(f + RXF_DURATION) == R16(sta + STN_AID) + 0xC000u && R8(c + PPDU_FIRST) != 0 &&
			    bssid_eq(f, R32(sta + STN_BSS))) {
				R8(c + PPDU_FIRST) = 0;
				os_sta_sleep(sta, 0, f);
			}
		}
	}
	if (!(R16(QUOTA_CONTROL) & (1u << ((R8(f + RXF_CONTROL) >> 4) & 0xF))))
		goto drop;
	now = R32(f + RXF_START);
	r = now - R32(QUOTA_CLOCK);
	if (r >= 0x400) {
		n = r >> 10;
		if (R32(QUOTA_PERIOD) > n)
			quota_give_back(n, 0);
		else
			quota_forget(now, 0);
	}
	if ((R8(f + RXF_CONTROL) & 0xF) == 8 && R32(QUOTA_PERIOD) * R32(QUOTA_RATE) < R32(QUOTA_USED))
		goto drop;
	R32(QUOTA_USED) = R32(QUOTA_USED) + 0x40;
	w = R16(f + RXF_BYTES);
	if (w == 0) {
		R32(STAT_EMPTY(3)) = R32(STAT_EMPTY(3)) + 1;
		goto drop;
	}
	if (w > 0x7D0) {
		R32(STAT_LONG(3)) = R32(STAT_LONG(3)) + 1;
		goto drop;
	}
	win = quota_entry(d, QUOTA_AT(QUO_CONTROL_BYTES));
	goto post;

bad_fcs:						/* the last one is kept as long as the PPDU has no record */
	acr = R32(c + PPDU_RECORD);
	if (acr == 0) {
		w = R32(c + PPDU_BAD);
		if (w != 0)
			R16(w + RXF_BYTES) = R16(w + RXF_BYTES) | 0x8000;
		R32(c + PPDU_BAD) = f;
		goto passed;
	}
	R8(acr + ACR_FLAGS) = R8(acr + ACR_FLAGS) | 2;
drop:
	if (R8(d + ROF_SPECIAL) == 0) {
		R16(f + RXF_BYTES) = R16(f + RXF_BYTES) | 0x8000;
		goto passed;
	}
	R32(d + ROF_KEY) = 0;
	R32(d + ROF_CTRL) = CASE_OTHER;
	R8(d + ROF_FORM) = FORM_NOTHING;
	win = R32(RX_QUEUE_UNKNOWN);
	R16(d + ROF_BYTES_MAX) = 0;
	goto post;
passed:
	f = next;
more:
	if (f != last)
		goto next_frame;

ring_end:
	w = R32(RX_CURRENT);
	tm = R32(REG_CLOCK_FREE);
	if (w == f) {
		if (R32(QUOTA_NEXT) != 0 && tm - R32(R32(QUOTA_NEXT) + QUO_TIME) > 0x8000)
			quota_replace(0);
		if (c != 0 && tm - R32(c + PPDU_START) > 0x8000) {
			w = (R8(c + PPDU_USED) - 1) & 0xFF;
			R8(c + PPDU_USED) = w;
			if (w == 0) {
				if (R32(c + PPDU_RECORD) == 0)
					os_rx_copy(c, R32(c + PPDU_BAD));
				R16(R32(c + PPDU_RECORD) + ACR_CODE) = 4;
			}
			c = 0;
		}
	}
	R32(RX_PPDU) = c;
	R32(RX_FREE_FRAME) = f;
}
