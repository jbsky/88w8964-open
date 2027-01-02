/* rate_node.c - rate adaptation, station by station */
#include "map.h"
#include "records.h"
#include "rules.h"
#include "firmware.h"
#include "rate_record.h"
#include "../named/named.h"

/* ---- the reports of the units go to the rate adaptation: the counters of each station and the level of its tries (0x435F4), all the reports of a pass
 * (os_rate_done); and the accounting records copied to the host (0x3EF50; its entry falls into the body 0x3EF94 that nobody else calls: one function) */

uint32_t os_rate_entry(uint32_t x);
uint32_t os_queues_limit(uint32_t p, uint32_t q, uint32_t f, uint32_t v);
uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

#define ROM_UDIV(n, d) (STOCK(ROM_DIVIDE, uint32_t (*)(uint32_t, uint32_t))((n), (d)))


/* step sil1, not in the stock, which forgets a unit without an answer as soon as the next one gets one: a rate too fast for the station, each unit sent again at a slower one, looked
 * perfect.  The units since the last verdict, those without an answer and
 * the MPDUs of these that the stock did not count are kept in RCT_SILENCE.  Returns the failures of the unit for the stock. */
static uint32_t silence_count(uint32_t rec, uint32_t tries, uint32_t fails, uint32_t counted)
{
	uint32_t w = R32(rec + RCT_SILENCE);

	if (SILENCE_UNITS(w) >= 32 && RULE_ON(RULE_SIL2))	/* the last units only: half of the older ones */
		w = (w >> 1 & 0x7F7F0000) | SILENCE_MPDUS(w);
	if (SILENCE_UNITS(w) < 0xFF) {
		w += 1u << 24;
		if (fails == NOTE_SILENT)
			w += 1u << 16 | (counted ? 0 : tries);
		R32(rec + RCT_SILENCE) = w;
	}
	return fails == NOTE_SILENT ? 0 : fails;
}

/* `least` units without an answer, and one in four: too often for a collision */
static uint32_t silence_often(uint32_t w, uint32_t least)
{
	return SILENCE_LOST_UNITS(w) >= least && 4 * SILENCE_LOST_UNITS(w) >= SILENCE_UNITS(w);
}

/* step sil2: a rate in use needs four, counted on through its good verdicts: these come every 13 ms, and two units lost in such a short time are often one collision, or the
 * station away for 4 ms.  A rate on trial still needs two. */
#define SILENCE_LEAST(trial)	((trial) || !RULE_ON(RULE_SIL2) ? 2 : 4)

/* stock 0x435F4 (station a, its report n (NOTE), k = 0 the units sent to it alone, else those of its MU group): what a unit brought goes to the record of its
 * rate (RCT). No MPDU: nothing.
 * The MPDUs and those that failed are added up; once RCT_SILENT is above RATE_SILENT_MAX all of them count as failed. In a group, more than 3 silent units
 * ask for a new rate (MUG_NEW_RATE).
 * RCT_STEPS_DOWN, 3 at most, grows by one when 2 units in a row were silent or when more than 80 % failed, but at 160 MHz with MCS 8 or 9 and three streams
 * it stays. The rate of the list that many places
 * below the first one, or the first one of the list of the group, then bounds the MPDUs of the queues of the station (os_queues_limit), if the firmware
 * chooses the rates. The report is left empty. */
void os_rate_node(uint32_t a, uint32_t n, uint32_t k)
{
	uint32_t e = STA(a), sta, base, tab, rec, rp, r, tries, fails, thr, lvl, q, h, up = 0;

	if (R8(e + ASSOC_STATE) != 8)
		return;
	if (k != 0) {
		if (R8(n + NOTE_MU_MPDUS) == 0) {
			R8(n + NOTE_MU_FAILED) = 0;
			return;
		}
	} else if (R8(n + NOTE_MPDUS) == 0) {
		R8(n + NOTE_FAILED) = 0;
		R8(n + NOTE_TRIES) = 0;
		return;
	}
	sta = R32(e + ASSOC_STA);
	base = R32(RATE_RECORDS);
	tab = R32(RATE_LISTS);
	rec = RCT_IN(base, a);
	rp = RCT_IN(base, a & 0xFFFF);
	if (k != 0) {
		rec += RCT_SIZE;
		tries = R8(n + NOTE_MU_MPDUS);
		fails = R8(n + NOTE_MU_FAILED);
		r = tab + (R32(rp + RCT_SIZE + RCT_STATION) << 7) + 8 * RCE_SIZE;
	} else {
		tries = R8(n + NOTE_MPDUS);
		fails = R8(n + NOTE_FAILED);
		r = tab + (R32(rp + RCT_STATION) << 7);
	}
	R32(rec + RCT_USED) += tries;
	R32(rec + RCT_TRIES_ALL) += tries;
	R32(rec + RCT_TRIES) += tries;
	R32(rec + RCT_TRIES_OUT) = 0;
	if (k == 1 && R32(rec + RCT_SILENT) > 3)
		R8(MU_GROUPS + MUG_SIZE * R8(sta + STN_GROUP_ID) - MUG_SIZE + MUG_NEW_RATE) = 1;
	lvl = R32(rec + RCT_SILENT);
	thr = R8(RATE_SILENT_MAX + k);
	if (k == 0)
		fails = silence_count(rec, tries, fails, lvl > thr);
	R32(rec + RCT_FAILED) += lvl > thr ? tries : fails;
	q = ROM_UDIV(fails * 100, tries);
	h = R16(r + RCE_WORD);
	if (((h >> 4) & 3) != 3 || ((h >> 8) & 0xF) < 8 || ((h >> 12) & 7) < 2)
		up = 1;
	if (R32(rec + RCT_STEPS_DOWN) < 3 && !(lvl <= 1 && q <= 0x50))
		R32(rec + RCT_STEPS_DOWN) += up;
	if (k == 0) {
		uint32_t s = R32(rec + RCT_STEPS_DOWN);

		r += s > 7 ? 7 * RCE_SIZE : s * RCE_SIZE;
	}
	h = R32(r + RCE_WORD);
	if (R8(sta + STN_STEERING) == 0xFF)
		h &= ~0x800000u;
	h = os_rate_entry(h);
	if (R32(RATE_MODE) == 1)
		os_queues_limit(sta, h, k, R8(r + RCE_NUMBER));
	R8(n + NOTE_MPDUS) = 0;
	R8(n + NOTE_FAILED) = 0;
	R8(n + NOTE_TRIES) = 0;
}

/* stock 0x28AC8: the reports of the units that are finished (REQ_DONE_FIRST), taken all together: each one whose station is still there goes to the rate
 * adaptation (os_rate_node), then they are free again. */
void os_rate_node(uint32_t a, uint32_t n, uint32_t k);

void os_rate_done(void)
{
	uint32_t s = cpsr_read(), tail, head, p, f;

	cpsr_write_c(s | 0xC0);
	tail = R32(REQ_DONE_LAST);
	R32(REQ_DONE_LAST) = 0;
	head = R32(REQ_DONE_FIRST);
	cpsr_write_c(s);
	if (tail == 0)
		return;
	for (p = head; p != 0; p = R32(p + NOTE_NEXT)) {
		f = R32(p + NOTE_STA);
		if (R16(f + STN_AID) < 0xFFFE)
			os_rate_node(R16(f + STN_NUMBER), p, R8(p + NOTE_MU));
	}
	s = cpsr_read();
	cpsr_write_c(s | 0xC0);
	R32(tail + NOTE_NEXT) = R32(REQ_FREE);
	R32(REQ_FREE) = head;
	cpsr_write_c(s);
}

/* stock 0x3EF50: the accounting records (ACN) that are complete go to the ring of the host, one copy at a time (HOST_ACNT_SENDING). ACNT_READY moves up to the first
 * record whose code is still 0.
 * From ACNT_READ on, 0x1000 bytes at most, not over the end of our ring, are sent when there are as many, when our ring ends there, or when the oldest record waits for 25
 * ms. The host has room up to REG_ACNT_TAIL, less 4 bytes, or up to the end of its ring. The span is cut to whole records; os_acnt_sent follows the copy. */
void os_acnt_push(void)
{
	uint32_t end, cur, lim, s, p, len, hw, at;
	int32_t span, room;

	if (R32(HOST_ACNT_SENDING) != 0)
		return;
	end = R32(ACNT_WRITE);
	cur = R32(ACNT_READY);
	lim = R32(ACNT_END);
	while (cur != end && R16(cur + ACN_CODE) != 0) {
		cur += R8(cur + ACN_WORDS) << 2;
		if (cur == lim)
			cur = R32(ACNT_START);
	}
	s = R32(ACNT_READ);
	R32(ACNT_READY) = cur;
	span = (int32_t)(cur - s);
	if (span == 0)
		return;
	if (span > 0) {
		if (span >= 0x1000)
			span = 0x1000;
		else if (R32(CLOCK_US) - R32(s + ACN_TIME) < 25000)
			return;
	} else {
		span = (int32_t)(lim - s);
		if (span > 0x1000)
			span = 0x1000;
	}
	hw = R32(REG_ACNT_TAIL) & ~0x1Fu;
	at = R32(HOST_ACNT_WRITE);
	room = (int32_t)(hw - at);
	if (room > 0)
		room -= 4;
	else {
		room = (int32_t)(R32(HOST_ACNT_SIZE) - at);
		if (hw == 0 && span >= room)
			return;
	}
	if (room <= 0)
		return;
	if (span > room)
		span = room;
	p = s;
	span = (span >> 2) - R8(s + ACN_WORDS);
	while (span > 0) {
		p += R8(p + ACN_WORDS) << 2;
		span -= R8(p + ACN_WORDS);
	}
	if (span == 0)
		p += R8(p + ACN_WORDS) << 2;
	len = p - s;
	if (len == 0)
		return;
	R32(HOST_ACNT_SENDING) = len;
	for (hw = s & ~0x1Fu; hw < p; hw += 0x20)
		dc_clean(hw);
	os_desc_post(s, R32(HOST_ACNT_RING) + at, len & 0xFFFF, AT_ACNT_SENT, 0);
}

/* ---- of the newdp_dma_process task 0x220B8, 0x4242C (the rate-adaptation step of one station record: the verdict of os_rate_verdict decides
 * whether the rate slot moves, and to which row of the table RATE_WAITS; reached through 0x437F4) */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x55E54, 48 B: RATE_WAITS */
const uint32_t rows_55e54[12] NAMED(0x55E54) = {
	0x0000000A, 0x00000064, 0x000003E8, 0x00001388, 0x00001B58, 0x00001F40, 0x0000000A, 0x00000064,
	0x000003E8, 0x00000064, 0x000000C8, 0x000003E8
};

uint32_t os_rate_verdict(uint32_t p, uint32_t out, uint32_t k);
uint32_t os_rate_trial_begin(uint32_t *p, uint32_t a);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);

/* the rate i of the record p is at 160 MHz, MCS 7 or more, with three streams */
static uint32_t hi_mcs(uint32_t p, uint32_t i)
{
	uint32_t h = R16(RCT_RATE(p, i) + RCE_WORD);

	return ((h >> 4) & 3) == 3 && ((h >> 8) & 0xF) >= 7 && ((h >> 12) & 7) == 2;
}

/* what the rate word w brings when `fail` MPDUs out of 100 are lost: kbit/s of RATE_GOODPUT_ times those that get through; VHT is capped at 702 Mbit/s */
static uint32_t rate_cost(uint32_t w, uint32_t fail)
{
	uint32_t a, ix;

	switch (w & 3) {
	case 1:
		a = R32(RATE_GOODPUT_HT + ((w >> 8) & 0x7F) * 8 + ((w >> 4) & 3) * 4);
		break;
	case 2:
		ix = ((((w >> 4) & 3) * 3 + ((w >> 12) & 3)) * 5);
		ix = (w >> 8 & 0xF) + ix * 2;
		ix = ((w >> 6) & 1) + ix * 2;
		a = R32(RATE_GOODPUT_VHT + ix * 4);
		if (a > 0xAB630)
			a = 0xAB630;
		break;
	default:
		a = R32(RATE_GOODPUT_LEGACY + ((w >> 8) & 0x7F) * 4);
		break;
	}
	return a * (100 - fail);
}

/* stock 0x4242C: a step of the trial of the record p (RCT), each time the turn of its station comes: 13 ms are counted. Nothing while a record is set up
 * (RATE_SETUP), nor when the verdict on
 * the rate in the queues is not known yet (os_rate_verdict).
 * - The rate in use (RCT_STATE 0). Good: when it has been used and kept for RCT_WAIT_MS, and is not the best one, its result is written down and the one
 *   above goes on trial. Bad: the one below does, or for the slowest one the one above, not in a group.
 * - A trial (1 below, 2 above): the rate that brings the most is kept (rate_cost); if none got anything through, the one below. The one on trial is taken, or
 *   the one in use stays, for the time that its line of RATE_WAITS says: 0 ordinary, 1 a rate of hi_mcs, 2 and 3 a group of two and three. When the one below
 *   lost, the one above is tried too before that, but not in a group, nor when the rate is one of hi_mcs.
 *   Step climb1: on the line 0, the first four trials that a station loses are followed by a shorter time (RCT_LOST_TRIALS).
 * - In a group: a station left out of its group for a rate too low (STN_GROUP_LOW above RATE_MU_LOW_MAX) for RATE_MU_LOW_MS gets the rate RCT_MU_INDEX to
 *   come back, if the rate it uses alone is as good.
 * Returns 1 when a trial goes on. */
uint32_t os_rate_step(uint32_t p)
{
	volatile uint32_t out;
	uint32_t e34, s, r0, r5 = 0, r7 = 0, b, v, c0, c1, e, h, x, t;
	uint32_t silence;

	e34 = R32(STA(R32(p + RCT_STATION)) + ASSOC_STA);
	s = R32(p + RCT_STATE);
	if (R32(RATE_SETUP) != 0)
		return s & 0xFF;
	R32(p + RCT_VERDICT_MS) = R32(p + RCT_VERDICT_MS) + 13;
	R32(p + RCT_RATE_MS) = R32(p + RCT_RATE_MS) + 13;
	h = (R16(RATE_YOUNG_MS) + 13) & 0xFFFF;
	R16(RATE_YOUNG_MS) = h;
	if (h >= 0x3E8)
		R8(RATE_YOUNG) = 0;
	if (s == 0) {
		r5 = 1;
		v = os_rate_verdict(p, (uint32_t)(uintptr_t)&out, 0);
		if (v == 2)
			goto end;
		silence = R32(p + RCT_SILENCE) & 0xFFFF0000;	/* the units; their MPDUs go with RCT_TRIES */
		rate_counts_clear(p);
		if (v != 0) {
			if (RULE_ON(RULE_SIL2))
				R32(p + RCT_SILENCE) = silence;		/* a trial clears it */
			if (R32(p + RCT_INDEX) == R32(p + RCT_LAST))
				goto end;
			if (R32(p + RCT_RATE_MS) < R32(p + RCT_WAIT_MS))
				goto end;
			if (R32(p + RCT_USED) == 0)
				goto end;
			R32(p + RCT_VERDICTS) = R32(p + RCT_VERDICTS) + 1;
			e = RCT_RESULT(p, R32(p + RCT_STATE));
			R32(e + RCS_INDEX) = R32(p + RCT_TRIAL);
			R32(e + RCS_FAILED) = out;
			R32(p + RCT_STATE) = 2;
			x = R32(p + RCT_INDEX);
			t = R32(p + RCT_LAST);
			os_rate_trial_begin((uint32_t *)(uintptr_t)p, t <= x ? t : x + 1);
			goto end;
		}
		R32(p + RCT_VERDICTS) = R32(p + RCT_VERDICTS) + 1;
		e = RCT_RESULT(p, R32(p + RCT_STATE));
		R32(e + RCS_INDEX) = R32(p + RCT_TRIAL);
		R32(e + RCS_FAILED) = out;
		x = R32(p + RCT_INDEX);
		if (R8(p + RCT_MU) == 0 && x == 0) {
			R32(p + RCT_STATE) = 2;
			os_rate_trial_begin((uint32_t *)(uintptr_t)p, R32(p + RCT_LAST) != 0);
			goto end;
		}
		if (x == 0)
			goto end;
		R32(p + RCT_STATE) = r5;
		os_rate_trial_begin((uint32_t *)(uintptr_t)p, x - 1);
		goto end;
	}

	/* a trial goes on */
	r7 = R8(p + RCT_LOWEST);
	v = os_rate_verdict(p, (uint32_t)(uintptr_t)&out, 1);
	if (v == 2)
		goto end;
	R32(p + RCT_TRIES_ALL) = 0;
	R32(p + RCT_TRIES) = 0;
	R32(p + RCT_FAILED) = 0;
	R32(p + RCT_CLEARED_10) = 0;
	R32(p + RCT_TRIES_OUT) = 0;
	R32(p + RCT_VERDICT_MS) = 0;
	x = R32(p + RCT_VERDICTS) + 1;
	R32(p + RCT_VERDICTS) = x;
	e = RCT_RESULT(p, R32(p + RCT_STATE));
	R32(e + RCS_INDEX) = R32(p + RCT_TRIAL);
	R32(e + RCS_FAILED) = out;
	s = R32(p + RCT_STATE);
	r0 = s & 0xFF;
	e = RCT_RESULT(p, r0);
	c1 = rate_cost(R32(RCT_RATE(p, R32(e + RCS_INDEX)) + RCE_WORD), R32(e + RCS_FAILED));
	c0 = rate_cost(R32(RCT_RATE(p, R32(p + RCT_RESULTS + RCS_INDEX)) + RCE_WORD), R32(p + RCT_RESULTS + RCS_FAILED));
	if (R32(e + RCS_FAILED) == 100 && R32(p + RCT_RESULTS + RCS_FAILED) == 100) {
		if (r0 != 1)
			r0 = 0;
	} else {
		if (c1 < c0)
			r0 = 0;
	}
	b = R8(p + RCT_MU);
	if (b == 1)
		r5 = R8(p + RCT_MEMBERS) != 2 ? 3 : 2;
	if (r0 == 0) {
		if (R32(p + RCT_VERDICTS) < 3) {
			if (s == 1) {
				if (R8(RATE_YOUNG) == 1 && R32(p + RCT_INDEX) + 1 == r7)
					goto keep_line;
				if (b != 0)
					goto keep;
				if (hi_mcs(p, R32(p + RCT_INDEX))) {
					R32(p + RCT_STATE) = 0;
					os_rate_trial_begin((uint32_t *)(uintptr_t)p, R32(p + RCT_INDEX));
					R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12);
					goto over;
				}
				R32(p + RCT_STATE) = 2;
				x = R32(p + RCT_INDEX);
				t = R32(p + RCT_LAST);
				os_rate_trial_begin((uint32_t *)(uintptr_t)p, t > x ? x + 1 : t);
				goto end;
			} else if (s == 2) {
				if (b == 0)
					r5 = hi_mcs(p, R32(p + RCT_INDEX));
				goto keep;
			}
			goto end;
		}
keep_line:
		if (b == 0)
			r5 = hi_mcs(p, R32(p + RCT_INDEX));
keep:
		R32(p + RCT_STATE) = 0;
		os_rate_trial_begin((uint32_t *)(uintptr_t)p, R32(p + RCT_INDEX));
		R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * r5 + 8);
		/* the first trials of a station are judged on few frames: one that is lost is made again after 100 ms, then 200, 400 and 800; a second each time after that, as the stock */
		x = R32(p + RCT_LOST_TRIALS);
		if (r5 == 0 && x < 4 && RULE_ON(RULE_CLIMB1)) {
			R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 4) << x;
			R32(p + RCT_LOST_TRIALS) = x + 1;
		}
		goto over;
	}
	if (r0 == 1) {
		if (b == 0)
			r5 = hi_mcs(p, R32(p + RCT_TRIAL));
		R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * r5 + 4);
		if (R32(p + RCT_INDEX) == r7 && R8(RATE_YOUNG) == 1)
			R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * r5 + 8);
		goto take;
	}
	if (r0 == 2) {
		if (b == 0)
			r5 = hi_mcs(p, R32(p + RCT_TRIAL));
		R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * r5);
		if (R32(p + RCT_TRIAL) + 1 == r7 && R8(RATE_YOUNG) == 1)
			R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * r5 + 8);
		goto take;
	}
	goto end;
take:
	x = R32(p + RCT_TRIAL);
	R32(p + RCT_INDEX) = x;
	R32(p + RCT_STATE) = 0;
	os_rate_trial_begin((uint32_t *)(uintptr_t)p, x);
over:
	os_memset_std((uint8_t *)(uintptr_t)(p + RCT_RESULTS), 0, 3 * RCS_SIZE);
	R32(p + RCT_VERDICTS) = 0;
end:
	if (R8(p + RCT_MU) == 1) {
		uint32_t r2 = R8(p + RCT_MEMBERS), th, own, r8 = r2 != 2;

		if (e34 != 0 && R32(e34 + STN_GROUP_LOW) > R32(RATE_MU_LOW_MAX + 4 * r8)) {
			x = R32(p + RCT_MU_LOW_MS) + 13;
			R32(p + RCT_MU_LOW_MS) = x;
			th = R32(RATE_MU_LOW_MS + 4 * r8);
			own = RCT_OF(R32(p + RCT_STATION));
			if (x > th && R32(own + RCT_MU_INDEX) <= R32(own + RCT_INDEX)) {
				x = R32(p + RCT_MU_INDEX);
				R32(p + RCT_INDEX) = x;
				R32(p + RCT_WAIT_MS) = R32(RATE_WAITS + 12 * (r2 != 2 ? 3 : 2) + 8);
				R32(p + RCT_STATE) = 0;
				os_rate_trial_begin((uint32_t *)(uintptr_t)p, x);
				os_memset_std((uint8_t *)(uintptr_t)(p + RCT_RESULTS), 0, 3 * RCS_SIZE);
				R32(p + RCT_VERDICTS) = 0;
			}
		} else
			R32(p + RCT_MU_LOW_MS) = 0;
	}
	return R32(p + RCT_STATE) != 0;
}

/* ---- the frames of the firmware go to their queues; the rate step of one half of a station and its block limit (0x437F4), and the rate tick that runs it on
 * both halves of one station in turn (0x43964) */

int32_t os_frame_queue(uint32_t a, uint32_t q, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_tx_quota_step(void);
uint32_t os_rate_step(uint32_t p);

/* ROM ROM_DIVIDE: unsigned divide, quotient in r0 and remainder in r1 */
#define ROM_UDIVMOD(n, d) (STOCK(ROM_DIVIDE, uint64_t (*)(uint32_t, uint32_t))((n), (d)))

/* stock 0x24E18 (f, n): n frames of the firmware, HTX one behind the other, go to their queues with the flags 0xC1: with their 802.11 header, data in the
 * memory of the firmware, nothing to give back to the host. A queue number from 0xC00 on is only counted (COUNT_NO_CELL). With fewer than TX_CELL_LOW free
 * cells os_tx_quota_step runs. */
void os_frames_post_run(uint32_t f, uint32_t n)
{
	uint32_t t = R32(CLOCK_US), k, i;

	for (k = n - 1; (int32_t)k >= 0; k--, f += HTX_SIZE) {
		i = R32(f + HTX_CONTROL) >> 14 & 0xFFF;
		if (i >= 0xC00)
			R32(COUNT_NO_CELL) += 1;
		else
			os_frame_queue(f, R32(STA_ROWS) + i * 261 * 32, t, 0xC1, 0);
	}
	if (R32(TX_CELL_COUNT) < R32(TX_CELL_LOW))
		os_tx_quota_step();
}

/* stock 0x437F4 (station s, k = 0 or 1 the record of its MU group): a step of its trial (os_rate_step), then the MPDUs of its queues are bounded by the rate
 * now in use (os_queues_limit): the first one of its list, or what
 * RATE_MODE says: 2 the rate RATE_FIXED_INDEX of its table, 3 RATE_FIXED, 4 ASSOC_RATE; RATE_FIXED then keeps it. A station without a steering matrix loses
 * the beamforming bit. Nothing for a station that sleeps. Returns 0 when there is no such station. */
uint32_t os_rate_pick(uint32_t s, uint32_t k)
{
	uint32_t e = STA(s), p = R32(e + ASSOC_STA), v = 0xFF, m, r, w, x;

	if (R8(e + ASSOC_STATE) != 8)
		return 0;
	if (R8(p + STN_SLEEP) == 1)
		return 1;
	r = RCT_OF(s);
	if (k != 0)
		r += RCT_SIZE;
	R32(r + RCT_STEPS_DOWN) = 0;
	os_rate_step(r);
	m = R32(RATE_MODE);
	if (m == 4) {
		w = R32(e + ASSOC_RATE);
		R32(RATE_FIXED) = w;
	} else if (m == 3) {
		w = R32(RATE_FIXED);
	} else {
		r = RCT_OF(s & 0xFFFF);
		if (m == 2) {
			w = R32(RCT_RATE(r, R32(RATE_FIXED_INDEX)) + RCE_WORD);
			R32(RATE_FIXED) = w;
		} else {
			x = R32(RATE_LISTS) + (R32(r + (k != 0 ? RCT_SIZE : 0)) << 7);
			if (k != 0)
				x += 8 * RCE_SIZE;
			v = R8(x + RCE_NUMBER);
			w = R32(x + RCE_WORD);
		}
	}
	if (R8(p + STN_STEERING) == 0xFF)
		w &= ~0x800000u;
	if (w != 0)
		os_queues_limit(p, os_rate_entry(w), k, v);
	return 1;
}

/* stock 0x43964: the tick of the rate control: every RATE_PERIOD ticks the turn of the next station comes, out of 301, for both its records. Returns the
 * ticks counted. */
uint32_t os_rate_tick(void)
{
	uint32_t t;

	if (R32(RATE_STARTED) != 0 && (uint32_t)(ROM_UDIVMOD(R32(RATE_TICK), R32(RATE_PERIOD)) >> 32) == 0) {
		if (R32(RATE_TURN) > 300)
			R32(RATE_TURN) = 0;
		os_rate_pick(R32(RATE_TURN), 0);
		os_rate_pick(R32(RATE_TURN), 1);
		R32(RATE_TURN) += 1;
	}
	t = R32(RATE_TICK) + 1;
	R32(RATE_TICK) = t;
	return t;
}

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x55E24, 48 B: RATE_ENOUGH */
const uint32_t thresh_55e24[12] NAMED(0x55E24) = {
	0x00000014, 0x00000008, 0x00000004, 0x00000320, 0x00000190, 0x00000005, 0x00000064, 0x00000032,
	0x00000019, 0x00000064, 0x00000032, 0x00000019
};

typedef uint32_t (*g1_t)(uint32_t);
uint32_t os_acnt_alloc(uint32_t n);

/* stock 0x3C75C: the record n becomes the first of the list l (LST); 0 = nothing. Returns the count of the list. */
uint32_t os_list_push_first(uint32_t l, uint32_t n)
{
	uint32_t h, c;

	if (n == 0)
		return l;
	R32(n) = R32(l + LST_FIRST);
	R32(n + 4) = 0;
	h = R32(l + LST_FIRST);
	if (h != 0)
		R32(h + 4) = n;
	else
		R32(l + LST_LAST) = n;
	c = R32(l + LST_COUNT) + 1;
	R32(l + LST_COUNT) = c;
	R32(l + LST_FIRST) = n;
	return c;
}

/* stock 0x41F50: the verdict on a rate of the record p: 0 bad, 1 good, 2 not known yet; *out = the MPDUs that failed, out of 100. k = 0: the rate in use,
 * else the one on trial. No MPDU sent: not known. An accounting
 * record (ACV) tells the host (0xFF and RATE_FIXED instead of the rate when the firmware does not choose it). A line of RATE_ENOUGH and of RATE_BAD
 * goes with the rate: 0 ordinary, 1 at 160 MHz with MCS 8 or 9 and three
 * streams, 2 and 3 in a group of two and three. The MPDUs sent reach the first number of RATE_ENOUGH: bad from the first limit of RATE_BAD on, else good. The
 * second: bad from its limit on, else not known. On the line 1, both times, good only
 * if nothing failed, else not known. The third: bad from its limit on, else not known. Fewer: not known for a second, then good below the last limit of the
 * line 0. */
uint32_t os_rate_verdict(uint32_t p, uint32_t out, uint32_t k)
{
	uint32_t f, t, s, q, b, i, h, m = 0, T, U, v, w;
	uint32_t silence;

	s = R8(p + RCT_SESSIONS);
	f = R32(p + RCT_FAILED);
	silence = R8(p + RCT_MU) == 0 && silence_often(R32(p + RCT_SILENCE), SILENCE_LEAST(k));
	if (silence)
		f += SILENCE_MPDUS(R32(p + RCT_SILENCE));
	t = R32(p + RCT_TRIES);
	if (s != 0) {
		s = R32(p + RCT_TRIES_OUT);
		if (s > t)
			return 2;
		t -= s;
	}
	if (t == 0)
		return 2;
	q = ROM_UDIV(f * 100, t);
	if (silence && RULE_ON(RULE_SIL2)) {	/* the units lost before the last good verdict count too */
		s = ROM_UDIV(SILENCE_LOST_UNITS(R32(p + RCT_SILENCE)) * 100, SILENCE_UNITS(R32(p + RCT_SILENCE)));
		if (q < s)
			q = s;
	}
	R32(out) = q;
	if (q > 100)
		q = 100;
	R32(out) = q;
	b = os_acnt_alloc(ACV_SIZE / 4);
	R16(b + ACV_CODE) = 10;
	R8(b + ACV_FAILED) = R8(out);
	R16(b + ACV_STATION) = R16(p + RCT_STATION);
	R8(b + ACV_MU) = R8(p + RCT_MU);
	R32(b + ACV_TRIES) = t;
	i = k != 0 ? RCT_TRIAL : RCT_INDEX;
	R8(b + ACV_NUMBER) = R8(RCT_RATE(p, R32(p + i)) + RCE_NUMBER);
	R32(b + ACV_RATE) = R32(RCT_RATE(p, R32(p + i)) + RCE_WORD);
	if (R32(RATE_MODE) != 1) {
		R8(b + ACV_NUMBER) = 0xFF;
		R32(b + ACV_RATE) = R32(RATE_FIXED);
	}
	if (R8(p + RCT_MU) == 1)
		m = R8(p + RCT_MEMBERS) == 2 ? 2 : 3;
	else {
		h = R16(RCT_RATE(p, R32(p + i)) + RCE_WORD);
		if (((h >> 4) & 3) == 3 && ((h >> 8) & 0xF) >= 8 && ((h >> 12) & 7) == 2)
			m = 1;
	}
	if (silence)
		return 0;	/* one unit in four is all lost, too few for the limits below: is the rate under this one better? */
	T = RATE_ENOUGH + 12 * m;
	U = RATE_BAD + 12 * m;
	if (R32(T) <= t) {
		if (m == 1) {
			w = R32(U);
			v = R32(out);
			return v >= w ? 0 : v != 0 ? 2 : 1;
		}
		v = R32(out);
		return v >= R32(U) ? 0 : 1;
	}
	if (R32(T + 4) <= t) {
		if (m == 1) {
			w = R32(RATE_BAD + 0x10);
			v = R32(out);
			return v >= w ? 0 : v != 0 ? 2 : 1;
		}
		v = R32(out);
		return v >= R32(U + 4) ? 0 : 2;
	}
	if (t >= R32(T + 8)) {
		v = R32(out);
		return R32(U + 8) <= v ? 0 : 2;
	}
	if (R32(p + RCT_VERDICT_MS) < 1000)
		return 2;
	w = R32(RATE_BAD + 8);
	return w > R32(out) ? 1 : 0;
}
