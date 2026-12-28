/* tx_build.c - the descriptors of a transmit unit, as the MAC reads them */
#include "map.h"
#include "records.h"
#include "firmware.h"

uint32_t os_slot_addr(uint32_t w);
uint32_t os_tx_chains(void);
uint32_t os_pick(uint32_t a, uint32_t b);
uint32_t os_rate_entry(uint32_t x);
uint32_t os_acnt_alloc(uint32_t n);
uint32_t os_clear6(uint8_t *p);
uint32_t os_mac_copy(uint8_t *d, const uint8_t *s);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n);


/* shift by a register: the stock lsl / lsr by the low byte of a register give 0 from 32 on */
static inline uint32_t lsl_reg(uint32_t x, uint32_t n)
{
	n &= 0xFF;
	return n < 32 ? x << n : 0;
}

static inline uint32_t lsr_reg(uint32_t x, uint32_t n)
{
	n &= 0xFF;
	return n < 32 ? x >> n : 0;
}

/* high word of the signed 32 x unsigned 32 product, as the umull + mla pair gives it */
static inline uint64_t smul_u32(int32_t a, uint32_t b)
{
	return (uint64_t)((int64_t)a * (int64_t)b);
}

struct tx {
	uint32_t hwq, q, mu, flags;	/* the arguments: hardware queue, transmit queue, MU transmission it is a member of (0 = none), frame control bits to put in (modified) */
	uint32_t sta, rate, side;	/* station of the queue, rate record, 1 = the MU rate of the station */
	uint32_t slot, slots;		/* first slot; the address TXQ_SLOTS below it when the unit is taken from the slots of the queue */
	uint32_t hlen;			/* header bytes of one frame, later the air time of the burst */
	uint32_t dur;
	uint32_t ctl;			/* control word of the descriptor (+0x28) */
	uint32_t xflag;			/* 0 / 0x2000 */
	uint32_t ack;			/* test mode bits 0x10020 / 0x30020 */
	uint32_t ssp;			/* spatial stream limit, test mode 3 */
	uint32_t ctlw;			/* word of the descriptor (+0x1C) */
	uint32_t group;			/* the frame goes to a group address */
	uint32_t keep;			/* mask of the frame control bits kept */
	uint32_t w88;			/* halfword of the descriptor (+0x20) */
	uint32_t maxlen;		/* byte budget of the burst */
	int32_t key;			/* key of the slots (SLOT_KEY), below 0 = none */
	int32_t mfd;			/* minimum frame time, 0 = none */
	int32_t lim50, lim54;
	uint32_t ifty;			/* interface type, 3 adds 6 header bytes */
	uint32_t count;			/* entries the burst takes */
	uint32_t nfrag;			/* sum of the fragment counts */
	uint32_t ndesc;			/* descriptors written */
	uint64_t bits;			/* bit i = entry i is in the burst */
	uint32_t fc2;			/* frame control halfword of the first frame */
	uint32_t airtime;		/* r0 of the stock: total length of the burst */
	uint32_t frame;			/* frame header of the first descriptor */
	uint32_t desc;			/* first descriptor */
	uint32_t i;			/* entries looked at */
	uint32_t r8;			/* rate record of the second kind (0 = none) */
};

/* the first slot of the unit to come is TXQ_SLOTS above (0x2624C) */
static inline uint32_t slot_table(uint32_t q)
{
	return q + (R8(q + TXQ_AIR_HEAD) & 0x7F) * SLOT_SIZE;
}

/* the descriptor that is next to be filled */
static inline uint32_t desc_at(uint32_t hwq)
{
	return R32(hwq + HWQ_DESC) + MACD_SIZE * (R8(hwq + HWQ_INDEX) & R8(hwq + HWQ_MASK));
}

/* one frame alone (a control frame built here, or one the host built): its type decides the header size and the control bits kept, 0x262E8 */
static void tx_single(struct tx *t)
{
	const uint32_t buf = R32(t->slot + SLOT_BUFFER), r3 = R32(t->rate + RTE_CONTROL);
	uint32_t frame = R32(buf + TXB_FRAME), fc = R16(frame + HDR_CONTROL), ty = fc & 0xF;

	t->key = (int8_t)R8(t->slot + SLOT_KEY);
	t->mfd = 0;
	t->maxlen = 0;
	t->lim54 = 0;
	t->lim50 = 0;
	t->ctlw = r3 + 0x40000010;
	t->group = R8(frame + HDR_ADDR1) & 1;
	t->count = 1;
	if (ty == 0) {
		t->keep = 0xCFFF;
		if ((fc & 0xFF) == 0xE0)
			t->flags |= 0x200000;
	} else if (ty == 8) {
		t->keep = 0xCFCF;
		if (fc & 0x80)
			t->hlen = 0x25;
		if ((0x300 & ~fc) == 0) {
			t->hlen += 6;
			t->ctlw += 1;
		}
	} else if (ty == 4) {
		t->ctlw += 2;
		t->keep = 0xFFFF;
		t->hlen = 0x1B;
		R16(frame + HDR_CONTROL) = fc & ~0x800u;
	} else {
		t->keep = 0xFFFF;
	}
}

/* counts the slots that can join the unit, at most n: *len = the aligned length so far, *small = the shortest MPDU; the key of all must agree */
static uint32_t tx_scan(struct tx *t, uint32_t n, uint32_t *len, uint32_t *small)
{
	uint32_t e = t->slots + TXQ_SLOTS, total = 0, least = 0x2CBE, k = 1;

	t->key = -1;
	for (; (int32_t)k < (int32_t)(n + 1); k++, e = R32(e + SLOT_NEXT)) {
		uint32_t elen, sum;
		int32_t id;

		if (R8(e + SLOT_FLAGS) & 1)
			break;
		if (R8(e + SLOT_STATE) == 3)
			continue;
		if (R8(e + SLOT_POST) != 2)
			break;
		id = (int8_t)R8(e + SLOT_KEY);
		if (id != t->key) {
			if (t->key < 0)
				t->key = id;
			else if (id >= 0)
				break;
		}
		elen = R16(e + SLOT_BYTES);
		sum = (t->hlen + total + elen) & ~3u;
		if (sum > t->maxlen && total != 0)
			break;
		if (least > elen)
			least = elen;
		total = sum;
	}
	*len = total;
	*small = least;
	return k - 1;
}

/* a unit of the slots of the queue, 0x263E0..0x26740: fills its limits and returns 0 when nothing can be sent */
static int tx_burst(struct tx *t)
{
	const uint32_t g8 = DP_STATE + 0x800, q = t->q, rate = t->rate;
	const uint32_t mu_streams = t->mu ? R8(t->mu + MUX_STREAMS) : 0, now = R16(g8 + 0x14), lr = R8(rate + RTE_PREAMBLE);
	uint32_t n, total, small, x, y, r0;

	if (lr >= 0x60) {
		r0 = (uint32_t)((uint64_t)(uint32_t)(now - lr) * R32(rate + RTE_BITS) >> 20);
		if (r0 >= 0xFFF)
			r0 = 0xFFF;
	} else {
		const uint32_t rf = R32(rate + RTE_WORD);
		uint64_t v;
		uint32_t cap;

		r0 = lr;
		if (mu_streams)
			r0 = R8(VHT_PREAMBLES + mu_streams);
		r0 = (uint32_t)((int32_t)(now - r0) >> 2);
		if (rf & 0x40)
			r0 = (r0 * 0x471D) >> 14;
		if (rf & 4)
			r0 &= ~1u;
		if (rf & 0x400000)
			r0 -= 1;
		v = (uint64_t)r0 * R32(rate + RTE_BITS) - R32(rate + RTE_TAIL_BITS);
		x = (uint32_t)(v >> 20);
		cap = R16(rate + RTE_CODE) & 0xC000;
		if (cap == 0x4000)
			y = 0xFFFF;
		else if (cap == 0x8000)
			y = R32((mu_streams ? VHT_BYTES_MAX_MU : VHT_BYTES_MAX) + (R16(rate + RTE_CODE) & 0xC));
		else
			y = 0xFFF;
		r0 = x < y ? x : y;
	}
	t->maxlen = r0 < R32(q + TXQ_AMPDU_BYTES) ? r0 : R32(q + TXQ_AMPDU_BYTES);
	if (R8(t->sta + STN_QOS))
		t->hlen = 0x25;
	t->ifty = R8(t->sta + STN_TX_DS);
	if (t->ifty == 3)
		t->hlen += 6;
	n = (R8(q + TXQ_SLOT_HEAD) + R8(q + TXQ_SLOT_COUNT) - R8(q + TXQ_AIR_HEAD)) & 0xFF;
	if (n > R8(q + TXQ_AMPDU_MAX))
		n = R8(q + TXQ_AMPDU_MAX);
	if ((R16(rate + RTE_CODE) & 0xC000) == 0 && (int32_t)n > 1)
		n = 1;
	t->count = tx_scan(t, n, &total, &small);
	if (total == 0)
		return 0;
	/* the longest frame that fits the time window: mfd = its duration (0 = no limit) */
	x = (t->hlen + small) & ~3u;
	t->mfd = 0;
	if (R8(q + TXQ_DENSITY)) {
		const int32_t w = (int16_t)lsr_reg(R16(rate + RTE_SPEED), 7 - R8(q + TXQ_DENSITY));

		if ((uint32_t)w >= x) {
			const int32_t z = (int16_t)(((uint32_t)w + 4) & ~3u);
			const uint64_t m = smul_u32(z, R32(rate + RTE_SYMBOLS)) - 1;
			const int32_t z2 = (int16_t)((uint32_t)(m >> 32) + 1);

			t->mfd = (int16_t)(uint32_t)(smul_u32(z2, R32(rate + RTE_BITS)) >> 20);
		}
	}
	if (t->mfd != 0) {
		x = y = (uint32_t)t->mfd;
	} else {
		x = (R16(rate + RTE_SPEED) * 9 >> 6) & 0xFFFF;
		y = (R16(rate + RTE_SPEED) * 0xCCC) >> 16;
	}
	t->lim50 = (int16_t)((y + 3) & ~3u);
	t->lim54 = (int16_t)((((x + 3) & ~3u) - t->hlen) + 3);
	t->ctlw = R32(rate + RTE_CONTROL) + 0x40000010 + (t->ifty == 3);
	if (t->mu)
		t->ctlw &= 0xFBFFFFFB;
	t->slot = t->slots + TXQ_SLOTS;
	t->group = R8(R32(R32(t->slot + SLOT_BUFFER) + TXB_FRAME) + HDR_ADDR1) & 1;
	t->keep = 0xCFCF;
	return 1;
}

/* what goes: the first slot, the rate record, the budgets; returns 0 when there is nothing to send, 0x261C0..0x262E0 and the two ways */
static int tx_plan(struct tx *t)
{
	const uint32_t q = t->q, sta = R32(q + TXQ_STA);

	t->sta = sta;
	t->hlen = 0x23;
	t->ctl = 0;
	t->xflag = 0;
	t->ack = 0;
	t->ssp = 0;
	t->nfrag = 0;
	t->bits = 0;
	t->ndesc = 0;
	t->side = t->mu != 0;
	t->rate = R32(sta + (t->side ? STN_MU_RATE : STN_RATE));
	t->slot = R32(q + TXQ_PKT);
	if (t->slot) {
		t->rate = RATES_LEGACY + (R8(t->rate + RTE_ANSWER) & 0x3F) * RTE_SIZE;
	} else {
		uint32_t e, sb;

		t->slots = slot_table(q);
		t->slot = e = t->slots + TXQ_SLOTS;
		if ((R8(t->slots + TXQ_SLOTS + SLOT_FLAGS) & 3) == 0)
			return tx_burst(t);
		if (R8(e + SLOT_STATE) == 3 || R8(e + SLOT_POST) != 2)
			return 0;
		sb = R16(R32(e + SLOT_FIRST) + CELL_RATE_CODE);
		if (sb != 0xFFFF) {
			t->rate = os_slot_addr(sb);
			if (sb & 0x2000) {
				t->xflag = 0x2000;
				t->ctl = R32(OFFCHAN_TX_CONTROL);
			}
		}
		if (R8(e + SLOT_FLAGS) & 2)
			t->rate = R32(CUR_BAND) == 0 ? RATES_CCK_ALT : RATES_LEGACY;
	}
	if (t->mu)
		return 0;
	tx_single(t);
	return 1;
}

/* the frame that protects the unit, RTS or CTS to self (0x26D74..0x26F40): returns its rate record or 0, adds to the descriptor word *w, sets the bits of TXQ_AIR_FLAGS */
static uint32_t tx_rate_record(struct tx *t, uint32_t *w, uint32_t rec)
{
	const uint32_t g8 = DP_STATE + 0x800, q = t->q, rate = t->rate, first = t->desc, lr = R8(rate + RTE_PREAMBLE);
	uint32_t r8;
	int in_window;

	if (t->group || (t->fc2 & 7) || t->mu || (R32(RX_STAMP) & 0x20000)) {
		if (!t->group || !R8(GROUP_CTS))
			return 0;
		*w += 0x80;
		r8 = R32(CTS_RATE);
		if (t->ctl & 0x30)
			r8 += 8 * RTE_SIZE;		/* the same at 40 MHz */
		R16(q + TXQ_AIR_FLAGS) = R16(q + TXQ_AIR_FLAGS) | 0x800;
		R32(first + MACD_PROTECTION) = R32(r8 + RTE_WORD);
		return r8;
	}
	if ((R8(R32(first + MACD_FRAME) + HDR_CONTROL) & 0xF) == 8 && R32(RTS_RATE_GIVEN) != 0) {
		*w |= 0x20;
		return rec;
	}
	if ((R8(t->sta + STN_FLAGS) & 0x80) && (R16(rate + RTE_CODE) & 0x300))
		goto table;
	r8 = R32(RTS_RATE);
	/* the burst fits the limits of the fast record (fragment count and air time) */
	/* step rts1: the threshold counts for the units of several frames too, the stock looks at a frame alone only. 2347, the value of the start and the "never" of
	 * the first standards, and 0xFFFF ask for none */
	in_window = !((t->nfrag == 1 || (R32(RTS_THRESHOLD) != 2347 && R32(RTS_THRESHOLD) != 0xFFFF)) && R16(g8 + 0x1A) < t->airtime) && R16(g8 + 0x1C) >= t->dur;
	if (r8 != 0 && lr < 0x60) {
		if (t->ctl & 0x30)
			r8 += 8 * RTE_SIZE;		/* the same at 40 MHz */
		if (in_window) {
			*w += 0x80;
			R16(q + TXQ_AIR_FLAGS) = R16(q + TXQ_AIR_FLAGS) | 0x800;
			R32(first + MACD_PROTECTION) = R32(r8 + RTE_WORD);
			return r8;
		}
		goto set;
	}
	if (in_window) {
		if (R16(RTS_RETRY) > R8(t->sta + STN_NOTE_AGE))
			return 0;
		goto table;
	}
	r8 = R32(CTS_RATE);
	if (r8 == 0)
		goto table;
	if ((R16(r8 + RTE_CODE) & ~0x3FF3u) == 0)
		r8 += ((R8(rate + RTE_CODE) >> 2) & 3) << 8;
	goto set;
table:
	r8 = RATES_LEGACY + R8(rate + RTE_ANSWER) * RTE_SIZE;
set:
	*w += 0x20;
	R16(q + TXQ_AIR_FLAGS) = R16(q + TXQ_AIR_FLAGS) | 0x1001;
	R16(first + MACD_MEMBER) = R16(first + MACD_MEMBER) | 4;
	if (R16(q + TXQ_AIR_FLAGS) & 0x400)
		R32(first + MACD_RESULT) = 2;
	R32(first + MACD_PROTECTION) = R32(r8 + RTE_WORD);
	return r8;
}

/* the descriptor of an NDP announcement (frame control 0x54) for the stations of a MU group, 0x2713C: the first station of the frame asks for the feedback of a group (its byte
 * +0x22 is not 0).  m = the mode byte of 0x43D74.  The stock reads one stack word that nothing has written (the high bits of the first slot request): taken as 0 here. */
static void ndpa_group(struct tx *t, uint32_t m)
{
	const uint32_t first = t->desc, q = t->q, hi8 = m << 24, stale = 0;
	uint32_t slot2c, d44 = m == 7 ? 0x20 : 0x10, d08 = d44, fp, b, cnt = 0, k, n30 = 0, w, mode;

	slot2c = (R32(os_rate_entry(hi8 | 0x54 << 22 | stale << 8 | 2)) >> 16) & 0x3F;
	if (m == 0xF) {
		d44 = 0x30;
		d08 = 0x20;
	}
	fp = (R8(R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_RATES) + 0x1C) >> 2) & 3;
	t->ssp = fp == 0 ? slot2c : 0x1A + fp;
	if (R8(NDPA_RATE_MODE))
		w = fp << 4 | t->ssp << 16 | hi8 | 0x500;
	else
		w = R32(os_rate_entry(hi8 | fp << 4 | 2));
	R32(first + MACD_RATE) = w;
	R32(first + MACD_NDP_RATE) = hi8 | slot2c << 16 | d44 << 8 | fp << 4 | 2;
	b = hi8 | d08 << 8;
	R8(first + MACD_NDP_2) = (R32(os_rate_entry(b | 0x12)) >> 16) & 0x3F;
	R8(first + MACD_NDP_3) = (R32(os_rate_entry(b | 0x22)) >> 16) & 0x3F;
	R8(first + MACD_NDP_4) = (R32(os_rate_entry(b | 0x32)) >> 16) & 0x3F;
	R16(first + MACD_GROUP_ID) = 0x3F;
	R8(first + MACD_NDP_FLAGS) = 2;
	R32(first + MACD_CONTROL) = R32(first + MACD_CONTROL) | 0x80400100;
	if (!(R8(CDD_MODE) & 4))
		R8(first + MACD_NDP_FLAGS) = 0x42;
	R8(first + MACD_NDP_FLAGS) = (R8(CDD_MODE) & 8) ? R8(first + MACD_NDP_FLAGS) & ~0x80 : R8(first + MACD_NDP_FLAGS) | 0x80;
	R16(first + MACD_SOUNDING) = 0x200;
	R16(first + MACD_NDP_GROUP) = R8(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_ID);
	mode = R8(NDPA_RATE_MODE);
	if (mode == 1)
		R8(R32(first + MACD_FRAME) + HDR_ADDR2) = R8(R32(first + MACD_FRAME) + HDR_ADDR2) | 1;
	for (k = MUG_STATIONS; k <= MUG_STATIONS + 8; k += 4) {
		const uint32_t sta = R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + k);

		if (sta && R8(sta + STN_SLEEP) == 0)
			cnt++;
	}
	R8(first + MACD_ANSWER) = 0;
	R16(first + MACD_MEMBER) = ((cnt << 8) - 0x100) | R8(R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_PORT) + MUP_NUMBER) << 7 | (mode == 1 ? 0x30 : 0x20);
	R8(BF_STATIONS + BFS_COUNT) = cnt;
	R8(BF_STATIONS + BFS_PORT) = R8(R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_PORT) + MUP_NUMBER) + 1;
	R8(BF_STATIONS + BFS_CAME) = 0;
	os_clear6((uint8_t *)(BF_STATIONS + BFS_ADDR));
	os_clear6((uint8_t *)(BF_STATIONS + BFS_ADDR + 6));
	os_clear6((uint8_t *)(BF_STATIONS + BFS_ADDR + 12));
	/* the (up to three) stations of the record: their addresses go in the descriptor and in BF_STATIONS */
	for (k = 0; k < 3; k++) {
		const uint32_t sta = R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_STATIONS + 4 * k);
		uint32_t l1, l2, dst1, dst2, mac;

		if (!sta || R8(sta + STN_SLEEP) != 0)
			continue;
		if (n30 == 0) {
			l1 = 4;
			l2 = 2;
			dst1 = first + MACD_PEER_1;
			dst2 = first + MACD_PEER_1_END;
			mac = BF_STATIONS + BFS_ADDR;
		} else if (n30 == 1) {
			l1 = 4;
			l2 = 2;
			dst1 = first + MACD_PEER_2;
			dst2 = first + MACD_LENGTH;
			mac = BF_STATIONS + BFS_ADDR + 6;
		} else {
			l1 = 2;
			l2 = 4;
			dst1 = first + MACD_LENGTH + 2;
			dst2 = first + MACD_PEER_3_END;
			mac = BF_STATIONS + BFS_ADDR + 12;
		}
		n30++;
		os_memmove_lib((uint8_t *)dst1, (const uint8_t *)sta, l1);
		os_memmove_lib((uint8_t *)dst2, (const uint8_t *)(sta + l1), l2);
		os_mac_copy((uint8_t *)mac, (const uint8_t *)sta);
	}
	R32(MU_SOUNDING_COUNT) = R32(MU_SOUNDING_COUNT) + 1;
	R32(R32(R32(q + TXQ_MU_UNIT) + MUX_GROUP) + MUG_SOUNDED) = R32(CLOCK_US);
}

/* the same for one station, 0x271D8 */
static void ndpa_station(struct tx *t, uint32_t m)
{
	const uint32_t first = t->desc, hi8 = m << 24;
	uint32_t t24 = m == 7 ? 0x20 : 0x10, rr = t24, s, fp, sel, w, mode, b, f;

	if (m == 0xF) {
		t24 = 0x30;
		rr = 0x20;
	}
	b = hi8 | rr << 8;
	s = (R32(os_rate_entry(b | 2)) >> 16) & 0x3F;
	w = R32(first + MACD_RATE);
	fp = (w >> 4) & 3;
	if (R32(TEST_MODE) == 3 && fp > t->ssp) {
		fp = t->ssp;
		R32(first + MACD_RATE) = (w & ~0x30u) | fp << 4;
	}
	sel = fp == 0 ? s : 0x1A + fp;
	R32(first + MACD_RATE) = (R32(first + MACD_RATE) & ~0x3F0000u) | sel << 16;
	R32(first + MACD_NDP_RATE) = hi8 | s << 16 | t24 << 8 | fp << 4 | 2;
	R8(first + MACD_NDP_2) = (R32(os_rate_entry(b | 0x12)) >> 16) & 0x3F;
	R8(first + MACD_NDP_3) = (R32(os_rate_entry(b | 0x22)) >> 16) & 0x3F;
	R8(first + MACD_NDP_4) = (R32(os_rate_entry(b | 0x32)) >> 16) & 0x3F;
	R32(first + MACD_CONTROL) = R32(first + MACD_CONTROL) | 0x80400100;
	R8(first + MACD_ANSWER) = 0;
	R16(first + MACD_MEMBER) = 0;
	R32(first + MACD_RATE) = R32(first + MACD_RATE) & ~0x800000u;
	R32(first + MACD_NDP_RATE) = R32(first + MACD_NDP_RATE) & ~0x800000u;
	R16(first + MACD_FLAGS) = R16(first + MACD_FLAGS) | 0x20;
	f = (R8(CDD_MODE) & 1) ? R8(first + MACD_NDP_FLAGS) & ~0x40 : R8(first + MACD_NDP_FLAGS) | 0x40;
	R8(first + MACD_NDP_FLAGS) = f;
	R8(first + MACD_NDP_FLAGS) = (R8(CDD_MODE) & 2) ? f & ~0x80 : f | 0x80;
	R16(first + MACD_SOUNDING) = 0x200;
	mode = R8(NDPA_RATE_MODE);
	if (mode == 2) {
		R32(first + MACD_RATE) = fp << 4 | sel << 16 | hi8 | 0x500;
	} else if (mode == 1) {
		const uint32_t h = R32(first + MACD_FRAME);

		w = fp << 4 | sel << 16 | hi8 | 0x500;
		R8(h + HDR_ADDR2) = R8(h + HDR_ADDR2) | 1;
		R32(first + MACD_RATE) = w;
	}
}

/* the descriptors of the burst, one per entry taken (0x269B0..0x26BCC): fills t->ndesc, t->nfrag, t->bits, t->airtime and t->i; the entries are marked sent (state 5) */
static void tx_fill(struct tx *t)
{
	const uint32_t flags = t->flags, ctlw20 = t->ack | t->ctlw;
	uint32_t desc = desc_at(t->hwq), e = t->slot, pad = 0, k;

	t->airtime = 0;
	for (k = 0; k < t->count; k++, e = R32(e + SLOT_NEXT)) {
		uint32_t elen = R16(e + SLOT_BYTES), len, buf, frame;
		int16_t w;

		if (R8(e + SLOT_STATE) == 3)
			continue;
		len = (t->hlen + t->airtime + elen + pad) & ~3u;
		if (len > t->maxlen && t->airtime != 0)
			break;
		t->bits += os_lsl64(1, 0, k);
		buf = R32(e + SLOT_BUFFER);
		if (buf == 0)
			R32(STAT_NO_BUFFER) = R32(STAT_NO_BUFFER) + 1;
		w = (int16_t)((t->lim54 - elen) & ~3u);
		pad = w < 0 ? 0 : (t->lim50 < w ? (uint32_t)t->lim50 : (uint32_t)w);
		frame = R32(buf + TXB_FRAME);
		if (frame == 0)
			R32(STAT_NO_FRAME) = R32(STAT_NO_FRAME) + 1;
		R32(desc + MACD_OPTIONS) = 0x03000000;
		R32(desc + MACD_RATE) = t->ctl;
		R32(desc + MACD_CONTROL) = t->ctlw;
		if (t->group == 0)
			R32(desc + MACD_CONTROL) = ctlw20;
		R16(desc + MACD_MEMBER) = 0;
		if (t->mu) {
			R16(desc + MACD_MEMBER) = 0x400;
			R32(desc + MACD_CONTROL) = R32(desc + MACD_CONTROL) | 0x9000;
		}
		if (R16(e + SLOT_FC_BITS) != flags) {
			R16(frame + HDR_CONTROL) = flags + (R16(frame + HDR_CONTROL) & t->keep);
			R16(e + SLOT_FC_BITS) = flags;
		}
		t->nfrag += R8(e + SLOT_FRAMES);
		R16(desc + MACD_FLAGS) = (R8(e + SLOT_FRAMES) > 1 ? 0x80 : 0) + t->w88;
		R32(desc + MACD_FRAME) = frame;
		R32(desc + MACD_SLOT) = e;
		R32(desc + MACD_TIME) = 0;
		R32(desc + MACD_CLEARED) = 0;
		t->ndesc++;
		t->airtime = len;
		desc = R32(desc + MACD_NEXT);
		R8(e + SLOT_POST) = 5;
	}
	t->i = k;
}

/* the frame flags, the rate word and the station log (0x26740..0x26888) */
static void tx_flags(struct tx *t)
{
	const uint32_t q = t->q;
	uint32_t pk, m, x;

	t->w88 = (uint16_t)(R8(q + TXQ_TID) + (t->flags >> 16));
	x = (t->w88 & 0x20) | t->group;
	t->flags &= 0xFFFFu ^ t->keep;
	if (x) {
		t->ctlw += 0x100;
		t->w88 |= 0x20;
		t->rate = R32(GROUP_RATE + 8);
	}
	m = os_tx_chains();
	pk = os_pick((R32(t->rate + RTE_WORD) >> 24) & 0xF, m);
	if (R16(q + TXQ_NUMBER) != 0x9EA) {
		x = t->ctl ? t->ctl : R32(t->rate + RTE_WORD);
		t->ctl = (x & ~0x0F000000u) | pk << 24;
	}
	if (t->mu) {
		t->ctl = R8(t->mu + MUX_WIDTH) << 4 | R8(t->mu + MUX_SHORT_GI) << 6 | (t->ctl & ~0x70u);
		if (R32(MU_LOG_ON)) {
			const uint32_t rec = RCT_OF(R16(t->sta + STN_NUMBER)) + RCT_SIZE, n = R32(MU_LOG_COUNT);

			R32(MU_LOG_COUNT) = n + 1;
			R32(MU_LOG + (n - (uint32_t)((uint64_t)n * 0xCCCCCCCD >> 35) * 10) * 4) = (uint16_t)t->ctl | R8(t->sta + STN_NUMBER) << 28 | R8(rec + RCT_TRIAL) << 24 | R16(rec + RCT_INDEX) << 20;
		}
	}
}

/* the test mode TEST_MODE reshapes the control word of 0x0F frames (0x268E4..0x269B0) */
static void tx_testmode(struct tx *t, uint32_t frame)
{
	const uint32_t mode = R32(TEST_MODE);
	uint32_t c = t->ctl, sub;

	if (mode == 0 || (R8(frame + HDR_CONTROL) & 0xF) != 8)
		return;
	if (mode == 1) {
		t->ack = 0x10020;
	} else if (mode == 2) {
		t->ack = 0x30020;
	} else if (mode == 3) {
		sub = R32(TEST_WIDTHS);
		if (sub == 1) {
			if (c & 0x30) {
				c &= ~0x30u;
				t->ssp = 0;
			}
		} else if (sub == 2) {
			if ((c >> 4 & 3) > 1) {
				c = (c & ~0x30u) | 0x10;
				t->ssp = 1;
			}
		} else if (sub == 4) {
			if ((c >> 4 & 3) > 2) {
				c = (c & ~0x30u) | 0x20;
				t->ssp = 2;
			}
		}
		t->ctl = c;
	}
}

/* the air time of the burst, in the same time unit as the rate record (0x26CA8..0x26D74) */
static void tx_duration(struct tx *t)
{
	const uint32_t rate = t->rate, lr = R8(rate + RTE_PREAMBLE), mu_streams = t->mu ? R8(t->mu + MUX_STREAMS) : 0;
	uint32_t d;

	if (lr >= 0x60) {
		d = lr + (uint32_t)((uint64_t)t->airtime * R32(rate + RTE_SYMBOLS) >> 29) + 1;
	} else {
		const uint32_t rf = R32(rate + RTE_WORD);
		uint64_t v = R32(rate + RTE_TAIL) + (uint64_t)t->airtime * R32(rate + RTE_SYMBOLS);

		d = (uint32_t)(v >> 32) + 1;
		if (rf & 0x400000)
			d++;
		if (rf & 4) {
			d++;
			d &= ~1u;
		}
		if (rf & 0x40)
			d = (d * 0x3999 + 0x3FFF) >> 14;
		d = (mu_streams ? R8(VHT_PREAMBLES + mu_streams) : lr) + (d << 2);
	}
	t->dur = (uint16_t)d;
}

/* the end (0x277A0..0x27A58): the hardware queue is told of the new descriptors, the host gets the accounting record of the unit (ACT) with its first
 * descriptor and its first frame: the header, then that of the cipher for a protected frame, nothing for data in clear, the body for the others (0x100 bytes
 * at most). The unit is on the air, or behind the one that is; the station keeps a note (NOTE) for the choice of its rate */
static void tx_post(struct tx *t, uint32_t frame)
{
	const uint32_t hwq = t->hwq, q = t->q, sta = t->sta, first = t->desc;
	uint32_t idx, body, act, slot0, waited, rec, r2, flag;
	uint64_t c;

	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	idx = (t->ndesc + R8(hwq + HWQ_INDEX)) & 0xFF;
	R8(hwq + HWQ_INDEX) = idx;
	R32(R32(hwq + HWQ_DOORBELL)) = lsl_reg(idx & R8(hwq + HWQ_BELL_MASK), R8(hwq + HWQ_BELL_SHIFT));
	if (t->key >= 0) {
		body = R8(CIPHER_HEADERS + R8(R32(sta + t->key * 4 + STN_TX_KEYS) + KEYR_CIPHER));
	} else if ((t->fc2 & 0xC) == 8) {
		body = 0;
	} else {
		body = R16(frame + HDR_BYTES);
		if (body > 0x100)
			body = 0x100;
	}
	act = os_acnt_alloc((body + ACT_SIZE + 3) >> 2 & 0xFF);
	slot0 = R32(first + MACD_SLOT);
	R8(act + ACT_HWQ) = R8(hwq + HWQ_NUMBER);
	R16(act + ACT_AIR_TIME) = t->dur;
	R16(act + ACT_FRAMES) = t->nfrag;
	if (R32(q + TXQ_PKT) != 0) {
		waited = 0;
	} else {
		waited = (R32(act + ACT_TIME) - R32(R32(slot0 + SLOT_FIRST) + CELL_TIME)) >> 7;
		if (waited >= 0xFFFF)
			waited = 0xFFFF;
	}
	R16(act + ACT_WAITED) = waited;
	R8(act + ACT_RATE_ENTRY) = R8(sta + t->side + STN_RATE_ENTRY);
	R8(act + ACT_MU) = t->side;
	R8(act + ACT_CLEARED_1E) = 0;
	R8(act + ACT_TRIES) = R8(slot0 + SLOT_TRIES);
	R32(act + ACT_MPDUS) = t->ndesc;
	R16(act + ACT_RATE) = t->xflag | R16(t->rate + RTE_CODE);
	R16(act + ACT_PROTECTION) = t->r8 ? R16(t->r8 + RTE_CODE) : 0xFFFF;
	R16(act + ACT_TXQ) = R16(q + TXQ_NUMBER);
	R32(act + ACT_MAP) = (uint32_t)t->bits;
	R32(act + ACT_MAP_HIGH) = (uint32_t)(t->bits >> 32);
	os_memmove_lib((uint8_t *)(act + ACT_DESCRIPTOR), (const uint8_t *)first, MACD_SIZE);
	os_memmove_lib((uint8_t *)(act + ACT_FRAME), (const uint8_t *)frame, body + HDR_SIZE);
	R16(act + ACT_CODE) = 3;
	if (R32(hwq + HWQ_ON_AIR) != 0) {
		R32(hwq + HWQ_BEHIND) = q;
	} else {
		R32(hwq + HWQ_ON_AIR) = q;
		R32(hwq + HWQ_TIME) = R32(act + ACT_TIME);
	}
	R8(q + TXQ_AIR_LEFT) = t->ndesc;
	R8(q + TXQ_AIR_SLOTS) = t->i;
	R32(q + TXQ_HWQ) = hwq;
	c = ((uint64_t)R32(COUNT_BURSTS + 4) << 32 | R32(COUNT_BURSTS)) + 1;
	R32(COUNT_BURSTS + 4) = (uint32_t)(c >> 32);
	R32(COUNT_BURSTS) = (uint32_t)c;
	c = ((uint64_t)R32(COUNT_FRAMES + 4) << 32 | R32(COUNT_FRAMES)) + (uint64_t)(int64_t)(int32_t)t->ndesc;
	R32(COUNT_FRAMES + 4) = (uint32_t)(c >> 32);
	R32(COUNT_FRAMES) = (uint32_t)c;
	if (R16(sta + STN_AID) == 0)
		return;
	rec = R32(REQ_FREE);
	if (rec == 0)
		return;
	r2 = t->ndesc & 0xFF;
	flag = t->mu != 0;
	R32(REQ_FREE) = R32(rec + NOTE_NEXT);
	R32(q + TXQ_NOTE) = rec;
	R32(rec + NOTE_STA) = sta;
	R32(rec + NOTE_RATE) = t->rate;
	R32(rec + NOTE_PROTECTION) = t->r8;
	R32(rec + NOTE_TIME) = R32(act + ACT_TIME);
	R16(rec + NOTE_CONTROL) = t->fc2;
	R8(rec + NOTE_TRIES) = R8(slot0 + SLOT_TRIES);
	R8(rec + NOTE_MPDUS) = r2;
	R8(rec + NOTE_FAILED) = 0;
	R8(rec + NOTE_RSSI) = 0x80;
	R8(rec + NOTE_MU) = 0;
	if (flag) {
		R8(rec + NOTE_MU_MPDUS) = r2;
		R8(rec + NOTE_MU) = 1;
		R8(rec + NOTE_MU_FAILED) = 0;
	}
}

/* stock 0x261C0: builds the transmit descriptors of the packet pkt on the ring ring (sta = the station or 0; flags = the control word, by value) and posts them.  The four callers
 * (0x2FFFC, 0x30330, 0x305E8, 0x32C24) do not read the result.  Either the one entry already queued in the packet, or (no station queued) a burst of the slot table, is sized from the
 * rate record; one descriptor per entry is written, the rate record and the test mode words are put in, the doorbell at ring + 0x10 is rung and the completion block is built.
 * rec: the rate record of a data frame when the debug word RTS_RATE_GIVEN is set (the stock takes what its caller has in r8). */
void os_tx_build(uint32_t hwq, uint32_t q, uint32_t mu, uint32_t flags, uint32_t rec)
{
	struct tx tx, *t = &tx;
	uint32_t first, w, frame0, m;

	t->hwq = hwq;
	t->q = q;
	t->mu = mu;
	t->flags = flags;
	if (!tx_plan(t))
		return;
	tx_flags(t);
	t->desc = desc_at(hwq);
	frame0 = R32(t->desc + MACD_FRAME);
	if ((R8(frame0 + HDR_CONTROL) & 0xF) == 8)
		R32(PINS_TO_SET) = R32(PINS_TO_SET) + 1;
	tx_testmode(t, frame0);
	tx_fill(t);
	first = t->desc = desc_at(hwq);
	t->frame = R32(first + MACD_FRAME);
	if (mu)
		R16(first + MACD_MEMBER) = R16(first + MACD_MEMBER) & ~0x400;
	if (t->ndesc == 1 && mu == 0) {
		w = t->ctlw + 0x2000;
		if (!(t->ctl & 2))
			t->airtime = R16(t->frame + HDR_BYTES) + t->hlen - 7;
		R16(q + TXQ_AIR_FLAGS) = t->group ? 0x8000 : 0;
	} else {
		w = t->ctlw + 0x1204000;
		R16(q + TXQ_AIR_FLAGS) = (t->group ? 0xC000 : 0x4400) + (mu ? 0x20 : 0);
	}
	if ((t->w88 & 0x20) && mu == 0)
		R16(q + TXQ_AIR_FLAGS) = R16(q + TXQ_AIR_FLAGS) | 8;
	t->fc2 = R16(t->frame + HDR_CONTROL);
	tx_duration(t);
	t->r8 = tx_rate_record(t, &w, rec);
	if (R32(TEST_MODE) == 1 || R32(TEST_MODE) == 2) {
		if (!t->group)
			w |= t->ack;
	}
	w += 0x9000;
	R32(first + MACD_CONTROL) = w;
	R32(first + MACD_LENGTH) = ((t->mfd > 0 ? lsl_reg(0xA, R8(q + TXQ_DENSITY)) - 2 : 0) & 0xFFF) << 20 | (t->airtime & 0xFFFFF);
	if (mu)
		R16(first + MACD_GROUP_ID) = R8(R32(mu + MUX_GROUP) + MUG_ID);
	else
		R16(first + MACD_GROUP_ID) = t->group ? 0x3F : R16(t->sta + STN_VHT_ID);
	if (R16(q + TXQ_NUMBER) == 0x9EC) {
		uint32_t fl;

		w |= 0x3100 | 1;
		R8(first + MACD_RESULT) = 1;
		w |= 0x8100;
		R32(first + MACD_CONTROL) = w;
		R8(first + MACD_QUEUE) = 0;
		R32(first + MACD_OPTIONS) = R32(first + MACD_OPTIONS) & ~0x7000000u;
		R8(first + MACD_ANSWER) = 0;
		R16(first + MACD_MEMBER) = 0;
		fl = R16(first + MACD_FLAGS) | 0x20;
		R32(first + MACD_RATE) = R32(TONE_RATE);
		R16(first + MACD_FLAGS) = fl;
		if (R32(BF_ON) != 0)
			R32(first + MACD_CONTROL) = 0xC000004 | w;
	}
	if (R32(BF_ON) != 0)
		R32(first + MACD_RATE) = R32(first + MACD_RATE) | 0x800000;
	R32(first + MACD_CONTROL) = (R8(CDD_MODE) & 1) ? R32(first + MACD_CONTROL) & ~0x4000000u : R32(first + MACD_CONTROL) | 0x4000000;
	R32(first + MACD_CONTROL) = (R8(CDD_MODE) & 2) ? R32(first + MACD_CONTROL) & ~0x8000000u : R32(first + MACD_CONTROL) | 0x8000000;
	R32(first + MACD_CONTROL) = (R8(CDD_MODE) & 0x10) ? R32(first + MACD_CONTROL) | 4 : R32(first + MACD_CONTROL) & ~4u;
	m = os_tx_chains();
	if (R16(R32(first + MACD_FRAME) + HDR_CONTROL) == 0x54) {
		if (R8(R32(first + MACD_FRAME) + HDR_SIZE + 2))
			ndpa_group(t, m);
		else
			ndpa_station(t, m);
	}
	if (mu) {
		R32(first + MACD_RATE) = R32(first + MACD_RATE) | 0x800000;
		R32(first + MACD_CONTROL) = (R8(CDD_MODE) & 4) ? R32(first + MACD_CONTROL) & ~0x4000000u : R32(first + MACD_CONTROL) | 0x4000000;
		R32(first + MACD_CONTROL) = (R8(CDD_MODE) & 8) ? R32(first + MACD_CONTROL) & ~0x8000000u : R32(first + MACD_CONTROL) | 0x8000000;
	}
	tx_post(t, t->frame);
}
