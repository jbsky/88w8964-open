/* mu.c - multi-user: soundings, entries, NDP announcements, task */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- 0xD4808B48 (the energies of the four 4-point transforms of a sounding record, per receive chain, queued in the list of pending soundings of a
 * context) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD480B978, 8 B: 2 rows of 4 signed bytes, the row is bit 7 of the word +0x20 */
const uint8_t level_rows_d480b978[8] NAMED(0xD480B978) = {
	0x1E, 0x3A, 0xFF, 0xFF, 0x10, 0x1E, 0x3E, 0x7C
};

uint32_t os_list_has(uint32_t l, uint32_t x);
uint32_t os_list_push_head(uint32_t l, uint32_t n);
uint32_t os_list_insert(uint32_t l, uint32_t a, uint32_t n);

/* the signed division of the ROM */
static inline uint32_t os_energy_div(uint32_t a, uint32_t b)
{
	return STOCK(ROM_DIVIDE_SIGNED, uint32_t (*)(uint32_t, uint32_t))(a, b);
}

#define TAB     0xD480B978              /* the tones of each width: 2 lines of 4 signed bytes, chosen by bit 7 of CSI_FORMAT */

static inline __attribute__((always_inline)) uint32_t rbit32(uint32_t x)
{
	uint32_t r;

	__asm__("rbit %0, %1" : "=r"(r) : "r"(x));
	return r;
}

/* stock 0xD4808B48: the station c is measured with the sounding report p (CSI): the energy of each of its streams in 4 directions (SND_ENERGY), in proportion
 * to that of the stream: the four beams that our antennas make. It then goes to MU_PENDING, sorted by SND_INDEX, as measured at this pass. Returns 0, or -1
 * when the report is refused: - f = 1 and another width than that of the station: it is kept (SND_REPORT) in case no other comes; - an unknown preamble,
 * fewer streams than SND_STREAMS, a length that is not the one of its tones, antennas and streams. */
uint32_t os_sounding_energy(uint32_t p, uint32_t c, uint32_t f)
{
	uint32_t a = rbit32(R32(p + CSI_SIGNAL_1) & 0xFFFFFF) >> 8;
	uint32_t b = rbit32(R32(p + CSI_SIGNAL_2) & 0xFFFFFF) >> 8;
	uint32_t w, k, d, data, antennas, streams, tones, want, t, prod, i, j, m, sum, e0, e1, e2, e3, node, h, prev;
	/* KNOWN DIVERGENCE: the stock fills 2 * antennas words of its buffer (0xD4808D90) but the first two energies always read
	 * 8 (0xD4808DBC..0xD4808E3C): for antennas < 4 it reads what its caller left on the stack.  Zero here (the emulator stack
	 * page, so the grid is equivalent); on the router the open code gives zero where the stock gives stack garbage.
	 * Likewise nothing bounds the streams above 3 (the four lines of SND_ENERGY overlap beyond): trusted record. */
	uint32_t x[16];

	for (i = 0; i < 16; i++)
		x[i] = 0;
	if (f && ((R8(p + CSI_FORMAT) >> 5) & 3) != R8(STA(R16(c + STN_NUMBER)) + ASSOC_PEER + PEER_WIDTH)) {
		if (R32(c + STN_SOUNDING + SND_REPORT) == 0)
			R32(c + STN_SOUNDING + SND_REPORT) = p;
		return -1;
	}
	k = (R16(p + CSI_MARK) & 0x2000) ? R8(p + CSI_SKIP) : 0;
	w = R32(p + CSI_FORMAT);
	d = p + 4 * k;
	data = d + CSI_VALUES;
	antennas = ((w >> 11) & 7) + 1;
	want = (uint16_t)((R16(d + CSI_LENGTH) & 0x1FF) - 1);
	t = (int8_t)R8(TAB + 4 * ((w >> 7) & 1) + ((w >> 5) & 3));
	switch (w & 3) {
	case 0:
		t = (int8_t)R8(TAB + 4 * ((w >> 7) & 1) + ((w >> 14) & 3));
		streams = 1;
		break;
	case 1:
		m = a & 0x7F;
		streams = (m <= 7 ? 1 : m <= 0xF ? 2 : m <= 0x17 ? 3 : 4) + (((b >> 4) & 3) ? 1 : 0) + ((b >> 8) & 3);
		break;
	case 3:
		streams = ((a >> 10) & 7) + 1;
		break;
	default:
		return -1;
	}
	if (R16(c + STN_SOUNDING + SND_STREAMS) > streams)
		return -1;
	prod = (t << 1) * antennas * streams;
	if (((prod & 3) ? 1 : 0) + (prod >> 2) != want)
		return -1;
	tones = t & 0xFF;
	for (i = 0; i < 12; i++)
		R32(c + STN_SOUNDING + SND_ENERGY + 4 * i) = 0;
	for (i = 0; (int32_t)i < (int32_t)streams; i++) {
		sum = e0 = e1 = e2 = e3 = 0;
		for (j = 0; j < tones; j++) {
			for (m = 0; m < antennas; m++) {
				uint32_t o = data + 2 * (i + j * streams * antennas + m * streams);

				x[2 * m] = (int8_t)R8(o);
				x[2 * m + 1] = (int8_t)R8(o + 1);
				sum += x[2 * m] * x[2 * m] + x[2 * m + 1] * x[2 * m + 1];
			}
			e0 += (x[0] + x[2] + x[4] + x[6]) * (x[0] + x[2] + x[4] + x[6]) +
			      (x[1] + x[3] + x[5] + x[7]) * (x[1] + x[3] + x[5] + x[7]);
			e1 += (x[0] + x[3] - x[4] - x[7]) * (x[0] + x[3] - x[4] - x[7]) +
			      (x[1] - x[2] - x[5] + x[6]) * (x[1] - x[2] - x[5] + x[6]);
			if (antennas > 2)
				e2 += (x[0] - x[2] + x[4] - x[6]) * (x[0] - x[2] + x[4] - x[6]) +
				      (x[1] - x[3] + x[5] - x[7]) * (x[1] - x[3] + x[5] - x[7]);
			if (antennas > 3)
				e3 += (x[0] - x[3] - x[4] + x[7]) * (x[0] - x[3] - x[4] + x[7]) +
				      (x[1] + x[2] - x[5] - x[6]) * (x[1] + x[2] - x[5] - x[6]);
		}
		R32(c + STN_SOUNDING + SND_ENERGY + 4 * i) = os_energy_div(e0 << 5, sum);
		R32(c + STN_SOUNDING + SND_ENERGY + 12 + 4 * i) = os_energy_div(e1 << 5, sum);
		R32(c + STN_SOUNDING + SND_ENERGY + 24 + 4 * i) = os_energy_div(e2 << 5, sum);
		R32(c + STN_SOUNDING + SND_ENERGY + 36 + 4 * i) = os_energy_div(e3 << 5, sum);
	}
	node = c + STN_SOUNDING + SND_PENDING_NEXT;
	if (!os_list_has(MU_PENDING, node)) {
		m = R32(MU_PENDING_COUNT);
		h = R32(MU_PENDING);
		prev = 0;
		if (m) {
			for (j = 0; j < m; j++) {
				if (R16(c + STN_SOUNDING + SND_INDEX) < R16(h - SND_PENDING_NEXT + SND_INDEX)) {
					if (prev)
						os_list_insert(MU_PENDING, prev, node);
					else
						os_list_push_head(MU_PENDING, node);
					goto done;
				}
				prev = h;
				h = R32(h);
			}
		}
		os_list_add((uint32_t *)(MU_PENDING), (uint32_t *)node);
	}
done:
	R16(c + STN_SOUNDING + SND_AGE) = 0;
	R32(c + STN_SOUNDING + SND_PASS) = R32(MU_PASS) + 1;
	R16(c + STN_SOUNDING + SND_COUNT) = R16(c + STN_SOUNDING + SND_COUNT) + 1;
	return 0;
}

/* ---- 0x28DD4 (the 0xC00 entries of 0x20A0 bytes from the word STA_ROWS scanned for the key [BSS_TABLE] + (a << 6): a matching entry
 * in state 0 or 1 with a non-zero word +0x1C is queued on the list TX_REAP_LIST when in state 0, and set to state 2) */

/* stock 0x28DD4: returns 0 (r0 is only the key index). Interrupts masked around the queueing of an entry. */
uint32_t os_iface_queues_empty(uint32_t a)
{
	uint32_t key = R32(BSS_TABLE) + (a << 6);
	uint32_t e = R32(STA_ROWS);
	int32_t n;

	for (n = 0xBFF; n >= 0; n--, e += TXQ_SIZE) {
		uint32_t st;
		uint32_t s;

		if (R32(e + TXQ_BSS) != key)
			continue;
		if (R32(e + TXQ_FRAMES) == 0)
			continue;
		st = R8(e + TXQ_REAP);
		if (st >= 2)
			continue;
		s = cpsr_read();
		cpsr_write_c(s | 0xC0);
		if (st == 0) {
			R32(e + TXQ_REAP_NEXT) = R32(TX_REAP_LIST);
			R32(TX_REAP_LIST) = e;
		}
		R8(e + TXQ_REAP) = 2;
		cpsr_write_c(s);
	}
	return 0;
}
/* ---- small ones: the streams of a station, one byte of its record cleared, a word of the host */

/* stock 0x3CEB8: 1 = the station k listens with one chain (ASSOC_ONE_STREAM) */
uint32_t os_sta_one_stream(uint32_t k)
{
	return R8(STA(k) + ASSOC_ONE_STREAM);
}

/* stock 0x33F30: the announcement of the station k was sent. Returns its record. */
uint32_t os_ndpa_sent(uint32_t k)
{
	uint32_t e = 0x1E00 + 480 * k + R32(STA_NODES);

	R8(e + STN_NDPA_BUSY) = 0;
	return e;
}

/* stock 0x361FC (host command 0x1197, p = the command): NDPA_RATE_MODE. Returns its word + 8. */
uint32_t os_ndpa_rate_mode_set(uint32_t p)
{
	uint32_t w = R8(p + HCH_DATA) | R8(p + HCH_DATA + 1) << 8 | R8(p + HCH_DATA + 2) << 16 | (uint32_t)R8(p + HCH_DATA + 3) << 24;

	R8(NDPA_RATE_MODE) = (uint8_t)w;
	return w;
}

/* ---- 0xD4808450 (two stations that may go together), 0xD480A530 (a node looked for among the count
 * first nodes of a list) and 0xD480A40C (a node linked after another one of a list) */

/* stock 0xD4808450: 1 when the stations a and b (MRS) may be in the same group: same MRS_WIDE, same interface, three spatial streams at most; else 0. */
uint32_t os_mu_may_group(uint32_t a, uint32_t b)
{
	if (R8(a + MRS_WIDE) != R8(b + MRS_WIDE))
		return 0;
	if (R8(a + MRS_STREAMS) + R8(b + MRS_STREAMS) > 3)
		return 0;
	return R8(a + MRS_BSS) == R8(b + MRS_BSS);
}

/* stock 0xD480A530: 1 when x (not 0) is one of the first *(l + 8) nodes from the head *l, following +0; else 0. */
uint32_t os_list_has(uint32_t l, uint32_t x)
{
	uint32_t n, p, i, r = 0;

	if (x) {
		n = R32(l + LST_COUNT);
		p = R32(l + LST_FIRST);
		for (i = 0; i < n; i++) {
			if (p == x) {
				r = 1;
				break;
			}
			p = R32(p);
		}
	}
	return r;
}

/* stock 0xD480A40C: n linked after the node a of the list l (n->next = a->next, a->next = n); the tail n when it was a;
 * the count counted.  Returns l. */
uint32_t os_list_insert(uint32_t l, uint32_t a, uint32_t n)
{
	R32(l + LST_COUNT) = R32(l + LST_COUNT) + 1;
	R32(n) = R32(a);
	if (R32(l + LST_LAST) == a)
		R32(l + LST_LAST) = n;
	R32(a) = n;
	return l;
}

/* ---- of the newdp_dma_process task 0x220B8, 0x34110 (a control frame of type 1 subtype 5, a VHT NDP announcement by its frame control, built once
 * for station s and posted as one frame by 0x24E18) and 0x3CEE8 (its gate: the station's state and flags) */

void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
uint32_t os_sta_width(uint32_t n);
void os_frames_post_run(uint32_t f, uint32_t n);


/* stock 0x34110: the station s is sounded alone: its announcement, a control frame (VHT NDP Announcement) with a token (SOUNDING_COUNT) and its AID, is built
 * in STN_NDPA_FRAME and queued as the request STN_NDPA for the queue 0x9EB, at the legacy rate of the kind of the station (os_sta_width). Nothing for
 * ourselves, or while the last one is not sent: os_ndpa_sent is called when it is. */
void os_ndpa_send(uint32_t s)
{
	uint32_t u = R32(STA_NODES) + 0x1E00 + s * 480, p = R32(u + STN_BSS), a, b, t, h, c, l;

	if (same_addr(u + STN_ADDR, p))
		return;
	if (R8(u + STN_NDPA_BUSY) != 0)
		return;
	a = u + STN_NDPA;
	b = u + STN_NDPA_FRAME;
	R8(u + STN_NDPA_BUSY) = 1;
	os_memset_std((uint8_t *)a, 0, HTX_SIZE);
	os_memset_std((uint8_t *)b, 0, 0x30);
	t = os_sta_width(s);
	switch (t) {
	case 0: case 2: t = 0; break;
	case 1: case 3: t = 4; break;
	case 4: t = 8; break;
	case 5: t = 12; break;
	default: break;
	}
	R16(b + HDR_SEQ) = 0;
	h = ((R16(b + HDR_CONTROL) & ~0xFu) + 4) & 0xFFFF;
	R16(b + HDR_CONTROL) = (h & ~0xF0u) + 0x50;
	R16(b + HDR_ADDR1) = R16(u + STN_ADDR);
	R16(b + HDR_ADDR1_1) = R16(u + STN_ADDR_1);
	R16(b + HDR_ADDR1_2) = R16(u + STN_ADDR_2);
	R16(b + HDR_ADDR2) = R16(R32(u + STN_BSS) + BSS_ADDR);
	R16(b + HDR_ADDR2_1) = R16(R32(u + STN_BSS) + BSS_ADDR_1);
	R16(b + HDR_ADDR2_2) = R16(R32(u + STN_BSS) + BSS_ADDR_2);
	R16(b + HDR_CONTROL) = R16(b + HDR_CONTROL) & ~0x4300u;
	R16(b + HDR_BYTES) = 3;
	c = R32(SOUNDING_COUNT);
	R8(b + HDR_SIZE) = (c << 2) & 0xFF;
	R32(SOUNDING_COUNT) = c + 1;
	R8(b + HDR_SIZE + 1) = R8(u + STN_AID);
	R8(b + HDR_SIZE + 2) = 0;
	R16(a + HTX_RATE_CODE) = t;
	R32(a + HTX_CALL) = AT_NDPA_SENT;
	R8(a + HTX_RATE_CODE + 2) = 1;
	for (l = b & ~0x1Fu; l < b + 0x30; l += 0x20)
		__asm__ volatile("mcr p15, 0, %0, c7, c14, 1" : : "r"(l) : "memory");
	R32(a + HTX_CONTROL) = 0x067AC003;
	R32(a + HTX_DATA) = b;
	R32(a + HTX_USER) = s;
	os_frames_post_run(a, 1);
}

/* stock 0x3CEE8 (station s): it is sounded alone (os_ndpa_send) if it is associated, has no entry of another kind in the address table (ASSOC_FILTER 0 or 8),
 * has VHT and answers a sounding (bit 12 of its VHT capabilities), while no MU group is
 * being set up (TX_PAIR) and STA_DELETE_HOST is 0. */
void os_ndpa_gate(uint32_t s)
{
	uint32_t u = R32(STA_NODES) + 0x1E00 + s * 480, e = STA(s), h = R16(u + STN_AID), w;

	if (h == 0 || h >= 0xFFFE)
		return;
	w = R32(e + ASSOC_FILTER);
	if (w != 0 && w != 8)
		return;
	if ((R8(e + ASSOC_PEER + PEER_VHT_CAPS) | R8(e + ASSOC_PEER + PEER_VHT_CAPS_1) | R8(e + ASSOC_PEER + PEER_VHT_CAPS_2) | R8(e + ASSOC_PEER + PEER_VHT_CAPS_3)) == 0)
		return;
	if (R8(TX_PAIR) != 0)
		return;
	if (!(R8(e + ASSOC_PEER + PEER_VHT_CAPS_1) & 0x10))
		return;
	if (R32(STA_DELETE_HOST) != 0)
		return;
	os_ndpa_send(s);
}

/* ---- 0xD4809050 (the sounding scan: under the lock of the sounding list, the ring of sounding reports is walked down from the hardware read index
 * to the write index, each valid report of a known station queued by os_sounding_energy, then the list of pending soundings is walked for the rest
 * of the budget) */

uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_sounding_energy(uint32_t p, uint32_t c, uint32_t f);

#define TX5(addr) ROM_TX(addr, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t *, uint32_t))


/* stock 0xD4809050: the pass of os_mu_task that measures the stations. The sounding reports are read from the last one written back to the one read at the
 * last pass, as many as there are stations at most. A valid one, of a station that has frames to send (SND_LOAD) and was not measured yet at this pass, gives
 * its energies (os_sounding_energy). Then the stations that kept a report of another number of streams (SND_REPORT) use it. MU_PENDING_MAX stations at most
 * (MU_LIMIT_HITS). Nothing is measured without MU_ON. Returns the result of ThreadX for the mutex. */
uint32_t os_sounding_scan(void)
{
	uint32_t a, b, c, e, r, rec, sta, nd, w, i, act;
	uint16_t n;
	int more = 1;

	n = R16(MU_NODE_COUNT);
	a = R32(REG_MU_REPORTS_AT);
	c = R32(REG_MU_REPORTS_AT) & 0xFFF;
	e = (a >> 16) & 0xFFF;
	r = TX2(ROM_MUTEX_GET)(MU_MUTEX, 0xFFFFFFFFu);
	if (r != 0)
		return r;
	R32(MU_RING_INDEXES) = R32(REG_MU_REPORTS_AT);
	a = R32(REG_MU_REPORTS_SEQ);
	R32(MU_RING_SEQUENCE) = a;
	R32(REG_MU_REPORTS_SEQ) = (a + 0x80) & 0xFF;
	a = R32(REG_MU_REPORTS_AT);
	b = R32(REG_MU_REPORTS_AT);
	R32(REG_MU_REPORTS_AT) = (a & 0x1FFF) | (((b & 0x1FFF) ^ 0x1000) << 16);
	if (R8(MU_ON) == 0)
		return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
	if (R32(MU_PENDING_COUNT) >= R16(MU_PENDING_MAX)) {
		R32(MU_LIMIT_HITS) = R32(MU_LIMIT_HITS) + 1;
		goto out;
	}
	while (c != e && n != 0) {
		act = 0;
		TX5(ROM_EVENT_GET)(MU_EVENTS, 1, 1, &act, 0);
		c = (uint16_t)((int32_t)(c - 1) % 256);
		rec = R32(REG_MU_REPORTS) + (c << 12);
		a = R32(rec + CSI_MARK);
		if ((a >> 16) != 0xABCD || (a & 0x4000) == 0)
			continue;
		R32(MU_REPORTS_READ) = R32(MU_REPORTS_READ) + 1;
		sta = os_hash_find_exact(1, (const uint16_t *)(uintptr_t)(rec + CSI_FROM));
		if (sta == 0 || R32(sta + STN_SOUNDING + SND_NEXT) == 0)
			continue;
		if (R32(sta + STN_SOUNDING + SND_PASS) == R32(MU_PASS) + 1)
			continue;
		if (R16(sta + STN_SOUNDING + SND_LOAD) == 0 || os_sounding_energy(rec, sta, 1) != 0)
			continue;
		R32(sta + STN_SOUNDING + SND_REPORT) = 0;
		n--;
		if (R32(MU_PENDING_COUNT) >= R16(MU_PENDING_MAX)) {
			R32(MU_LIMIT_HITS) = R32(MU_LIMIT_HITS) + 1;
			more = 0;
			break;
		}
	}
	if (n != 0)
		for (nd = R32(MU_STATE), i = 0; R32(MU_NODE_COUNT) > i && n != 0; i = (uint16_t)(i + 1), nd = R32(nd + SND_NEXT)) {
			w = R32(nd + SND_REPORT);
			if (w == 0)
				continue;
			rec = nd - STN_SOUNDING;
			if (more) {
				os_sounding_energy(w, rec, 0);
				if (R32(MU_PENDING_COUNT) >= R16(MU_PENDING_MAX)) {
					R32(MU_LIMIT_HITS) = R32(MU_LIMIT_HITS) + 1;
					more = 0;
				}
			}
			n--;
			R32(nd + SND_REPORT) = 0;
		}
out:
	R32(MU_PASS) = R32(MU_PASS) + 1;
	return TX1(ROM_MUTEX_PUT)(MU_MUTEX);
}

/* ---- 0xD4809D38 (no group proposed) and 0xD480A3AC (a node put at the head of a list: +0 head, +4 tail, +8 count) */

/* stock 0xD4809D38: no group is proposed any more. Returns LINK_STATE. */
uint32_t os_mu_groups_clear(void)
{
	const uint32_t g = LINK_STATE;

	R16(R32(LINK_REPORT) + MRP_GROUP_COUNT) = 0;
	R8(LINK_LOWEST) = 0;
	R32(LINK_LOWEST_COST) = 0;
	return g;
}

/* stock 0xD480A3AC: n at the head of the list l (an empty list, +4 = 0, takes n as its tail, else n->next = the old head);
 * then *(tail) = n, the head n, the count counted.  Returns l. */
uint32_t os_list_push_head(uint32_t l, uint32_t n)
{
	if (R32(l + LST_LAST) == 0)
		R32(l + LST_LAST) = n;
	else
		R32(n) = R32(l + LST_FIRST);
	R32(R32(l + LST_LAST)) = n;
	R32(l + LST_FIRST) = n;
	R32(l + LST_COUNT) = R32(l + LST_COUNT) + 1;
	return l;
}

/* ---- 0xD4809330 (creates the objects of the multi-user task) and 0xD48092CC (that task) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD4809490, 12 B: name given by os_mu_init */
const char s_mug_proc_d4809490[12] NAMED(0xD4809490) = "mug_proc";
/* 0xD480949C, 8 B: name given by os_mu_init */
const char s_mug_mtx_d480949c[8] NAMED(0xD480949C) = "mug_mtx";
/* 0xD48094A8, 12 B: name given by os_mu_init */
const char s_mug_timer_d48094a8[12] NAMED(0xD48094A8) = "mug_timer";
/* 0xD48094B4, 28 B: name given by os_mu_init */
const char s_mug_csi_lltf_circ_buffer_d48094b4[28] NAMED(0xD48094B4) = "mug_csi_lltf_circ_buffer";

uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
uint32_t os_list_init(uint32_t *p);
uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_mu_report_start(uint32_t x);
uint32_t os_sounding_scan(void);
uint32_t os_mu_report_make(void);


#define MU_STACK	0xD481136Cu	/* 0x400 bytes */

/* stock 0xD4809330: what the multi-user task needs: its two lists, the report to the host (allocated once, cleared each time), its event flags, its thread
 * (os_mu_task), its mutex, MU_TIMER (500 ms, not started) and the 1 MB of the sounding reports (allocated once). */
void os_mu_init(void)
{
	uint32_t b;

	os_list_init((uint32_t *)(uintptr_t)MU_STATE);
	os_list_init((uint32_t *)(uintptr_t)(MU_PENDING));
	R8(MU_ON) = 0;
	R32(MU_PASS) = 0;
	R32(MU_PAIR_PASS) = 0;
	R8(MU_REPORT_NEW) = 0;
	R8(MU_AGE_MAX) = 2;
	R16(MU_PENDING_MAX) = 0x28;
	b = R32(MU_REPORT_BUF);
	if (b == 0) {
		b = os_alloc_pool0(MRP_SIZE, 0x20, PTR(0xD480947C));
		R32(MU_REPORT_BUF) = b;
	}
	os_memset_lib(PTR(b), MRP_SIZE, 0);
	os_mu_report_start(R32(MU_REPORT_BUF));
	ROM_TX(ROM_EVENT_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t))(MU_EVENTS, R32(MU_EVENT_NAME), 0x28);
	ROM_TX(ROM_THREAD_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))
		(MU_THREAD, 0xD4809490, AT_MU_TASK, 0, MU_STACK, 0x400, 0x1E, 0x1E, 0, 1, 0xC0);
	ROM_TX(0xFFFF5980, uint32_t (*)(uint32_t, uint32_t))(MU_THREAD, 1);
	ROM_TX(ROM_MUTEX_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t))(MU_MUTEX, 0xD480949C, 0, 0x34);
	ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))
		(MU_TIMER, 0xD48094A8, AT_EVT_POST, 0, 0x20C, 0x20C, 0, 0x30);
	if (R32(MU_REPORTS) == 0)
		R32(MU_REPORTS) = os_alloc_pool0(0x100000, 0x20, PTR(0xD48094B4));
}

/* stock 0xD48092CC: the thread of the multi-user work: it waits for MU_EVENTS: 1 = os_sounding_scan, 2 = os_mu_report_make. Never returns. */
void os_mu_task(void)
{
	volatile uint32_t ev;

	for (;;) {
		ev = 0;
		ROM_TX(ROM_EVENT_GET, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(MU_EVENTS, 3, 1, (uint32_t)(uintptr_t)&ev, 0xFFFFFFFFu);
		if (ev & 1)
			os_sounding_scan();
		if (ev & 2)
			os_mu_report_make();
	}
}
