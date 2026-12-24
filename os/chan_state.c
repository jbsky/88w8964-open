/* chan_state.c - steps of a channel change seen from the data path, off-channel stays */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the spectral measure */

uint32_t os_key_lookup(uint32_t x);
uint32_t os_chan_place(uint32_t x);
uint32_t os_visit_is_spectral(void);
uint32_t os_radio_hold(int32_t a);
void os_visit_spectral_end(void);

/* stock 0xD4808318: a function left empty by the vendor; r0 comes back as given */
__attribute__((noipa)) uint32_t os_chan_hook(uint32_t khz, uint32_t w)
{
	(void)w;
	return khz;
}

/* stock 0xD4805468: the centre of the channel in use, in kHz, and a code of its width go to os_chan_hook, which does nothing */
uint32_t os_chan_note_freq(void)
{
	uint32_t f = os_key_lookup(R32(CUR_CHANNEL)), w = R32(CUR_WIDTH);

	switch (w) {
	case 0:
		w = 3;
		break;
	case 1:
		w = 2;
		f = R32(CUR_SECOND_ABOVE) != 0 ? f + 10 : f - 10;
		break;
	case 2:
		w = 4;
		break;
	case 4:
		w = 1;
		f += 30 - 20 * (os_chan_place(R32(CUR_CHANNEL)) & 3);
		break;
	case 5:
		w = 0;
		f += 70 - 20 * (os_chan_place(R32(CUR_CHANNEL)) & 7);
		break;
	default:
		return w;
	}
	return os_chan_hook(f * 1000, w);
}

/* stock 0xD4805538: the word p + 4 of a command: SPEC_CENTER */
void os_cmd_spectral_center(uint32_t p)
{
	uint32_t on = R32(p + 4);

	R8(SPEC_CENTER) = on != 0;
	if (on != 0)
		(void)os_chan_note_freq();
}

/* stock 0xD4805BAC: the spectral measure ends. When it was already being stopped the state is left for os_chan_switch to see; else all is cleared and the
 * visit that it was made by (VIS_KIND 2)
 * ends too. */
void os_spectral_stop(void)
{
	uint32_t now = R32(TICKS);
	int32_t running = (int32_t)R32(SPEC_RUNNING);

	if (running < 0) {
		if (running == -1)
			return;
		R32(SPEC_BEGAN) = 0;
		R32(SPEC_ENDED) = now;
		R32(SPEC_RUNNING) = 0xFFFFFFFF;
		return;
	}
	R32(SPEC_CLEARED_10) = 0;
	R8(SPEC_FLAG_0) = 0;
	R32(SPEC_RUNNING) = 0;
	R32(SPEC_BEGAN) = 0;
	R32(SPEC_ENDED) = now;
	if (os_visit_is_spectral() == 0)
		return;
	if (R32(SPEC_GATE_RADIO) != 0) {
		R32(RADIO_AGAIN) = 1;
		os_radio_hold(0);
	}
	os_visit_spectral_end();
}

/* ---- the end of a visit, and the copy of a frame to send that came with its 802.11 header (os_raw_frame_post) */

uint32_t os_visit_give_up(void);
uint32_t os_radio_channel_set(uint32_t chan, uint32_t mode, uint32_t ref);
uint32_t os_channel_word(void);
uint32_t os_rx_stamp_set(uint32_t a, uint32_t b);
uint32_t os_queues_enabled_set(uint32_t a);
uint32_t os_visit_answer(uint32_t a, uint32_t b);
uint32_t os_beacons_release(void);
void os_bank_write(uint32_t n, uint32_t v);
uint32_t os_dp_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

/* stock 0x3E54C: the visit is over, by its timer: the radio goes back to the channel of the interfaces, the queues open, the beacons go, the host is told
 * once (OFFCHAN_END_SAID). It waits for
 * the next turn when the ring of the answers is full or when the channel does not change (os_radio_channel_set). Returns what the stock left in r0. */
uint32_t os_visit_end(void)
{
	uint32_t rings, read, write, req;

	if (R32(TX_RESET_ON) != 0)
		return os_visit_give_up();
	R8(R32(OFFCHAN_REQUEST) + VIS_STEP) = 1;
	if (R8(OFFCHAN_BUSY) == 0)
		return 0;
	rings = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
	write = R32(rings);
	read = R32(rings + 4);
	if (write + 1 == read || (write == 0x7F && read == 0))
		return read;
	if (os_radio_channel_set(R16(CFG_CHANNEL_WANTED), R8(CFG_WIDTH_WANTED), 0) == 0)
		return 0;
	os_rx_stamp_set(os_channel_word(), QUOTAS_ASKED);
	R8(OFFCHAN_QUEUES_HELD) = 0;
	os_queues_enabled_set(0x7F);
	if (R8(OFFCHAN_END_SAID) == 0) {
		req = R32(OFFCHAN_REQUEST);
		os_visit_answer(R32(req + VIS_TAG), R8(req + VIS_STEP));
		R8(OFFCHAN_END_SAID) = 1;
	}
	read = os_beacons_release();
	R32(OFFCHAN_ENDED) = 1;
	R8(OFFCHAN_BUSY) = 0;
	return read;
}

/* stock 0x3E470: the frame sent off channel is finished: the bank register 0x70 comes back, then the visit ends */
uint32_t os_visit_frame_done(void)
{
	os_bank_write(0x70, R8(OFFCHAN_BANK_70));
	return os_visit_end();
}

/* stock 0x24800 (f = the slot): a frame that came with its 802.11 header is copied to the packet memory: the header, 0x1E bytes, and the data, without the
 * halfword of the length in front of them; os_tx_hdr_fill goes on from there. When the frame is in the memory of the firmware (CELL_FLAGS bit 6) the
 * descriptor is filled here, without the flag of a source in the one of the host; the rest is os_dp_post. Returns POST_FREE. */
uint32_t os_raw_frame_post(uint32_t f)
{
	uint32_t b, c, a, w, k, ring, p, n;
	int32_t v;

	R32(TX_REQUESTS_LEFT) = R32(TX_REQUESTS_LEFT) - 1;
	R8(f + SLOT_POST) = 3;
	b = R32(f + SLOT_FIRST);
	c = (R16(b + CELL_BYTES) + 0x1E) & 0xFFFF;
	a = R32(b + CELL_DATA) + 2;
	w = R32(R32(f + SLOT_BUFFER) + TXB_CLEAR) + HDR_CONTROL;
	if (!(R8(f + SLOT_FLAGS) & 0x40))
		return os_dp_post(a, w, c, AT_TX_HDR_FILL, f);
	k = R8(POST_RING);
	ring = DP_STATE + 4 * k;
	p = R32(R32(RING_WORD(ring, POST_RING_LAST_0)) + COPY_NEXT);
	R32(p + COPY_USER) = f;
	R32(p + COPY_CALL) = AT_TX_HDR_FILL;
	R32(p + COPY_TO) = w;
	R32(p + COPY_FROM) = a;
	R32(p + COPY_CONTROL) = c;
	n = R32(POST_COUNT) + 1;
	R32(POST_COUNT) = n;
	R32(p + COPY_NUMBER) = n;
	R32(p + COPY_LATER) = 0;
	if (R32(POST_FIRST) == 0)
		R32(POST_FIRST) = p;
	else
		R32(R32(POST_LAST) + COPY_LATER) = p;
	R32(POST_LAST) = p;
	dc_clean(p);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R32(R32(RING_WORD(ring, POST_REGS_0)) + COPY_REG_LAST) = p;
	R32(RING_WORD(ring, POST_RING_LAST_0)) = p;
	v = (int32_t)(R32(POST_CREDIT) - c - 0x80);
	R32(POST_CREDIT) = v;
	if (v <= 0) {
		R32(POST_CREDIT) = -v;
		R8(POST_RING) = k ^ 1;
	}
	n = R32(POST_FREE) - 1;
	R32(POST_FREE) = n;
	return n;
}

/* ---- the visits of kind 2, and what those of kind 1 need */

uint32_t os_beacons_hold(void);
uint32_t os_spectral_run_set(uint32_t x);
int32_t os_frame_queue(uint32_t a, uint32_t q, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_tx_quota_step(void);
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d);

/* stock 0x3E994: a turn of a visit of kind 2, the spectral measure: begun when it was not (the beacons are held; the measure itself does nothing in this
 * firmware and ends at once), else the
 * end, as in os_visit_end but for the host, who knows nothing of it. Returns what the stock left in r0. */
uint32_t os_visit_spectral_turn(void)
{
	uint32_t req = R32(OFFCHAN_REQUEST), step = R8(req + VIS_STEP), rings, read, write;

	if (step == 5)
		return req;
	if (step != 1 && step != 0) {
		R8(req + VIS_STEP) = 5;
		os_beacons_hold();
		os_spectral_run_set(1);
		os_spectral_stop();
		return 0;
	}
	R8(req + VIS_STEP) = 1;
	if (R32(TX_RESET_ON) != 0)
		return os_visit_give_up();
	if (R8(OFFCHAN_BUSY) == 0)
		return 0;
	rings = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
	write = R32(rings);
	read = R32(rings + 4);
	if (write + 1 == read || (write == 0x7F && read == 0))
		return read;
	if (os_radio_channel_set(R16(CFG_CHANNEL_WANTED), R8(CFG_WIDTH_WANTED), 0) == 0)
		return 0;
	R8(OFFCHAN_QUEUES_HELD) = 0;
	os_queues_enabled_set(0x7F);
	read = os_beacons_release();
	R32(OFFCHAN_ENDED) = 1;
	R8(OFFCHAN_BUSY) = 0;
	return read;
}

/* stock 0x24DB0: n frames of the host, from a on (HTX), go in the queue q; then the limits of the queues when few cells are left. Returns what the stock left
 * in r0. */
uint32_t os_frames_queue(uint32_t a, uint32_t n, uint32_t q)
{
	uint32_t now = R32(CLOCK_US), x;
	int32_t k;

	for (k = (int32_t)(n - 1); k >= 0; k--) {
		os_frame_queue(a, q, now, 0x81, 0);
		a += HTX_SIZE;
	}
	x = R32(TX_CELL_COUNT);
	if (x < R32(TX_CELL_LOW))
		return os_tx_quota_step();
	return x;
}

/* stock 0x2A09C: the queue 0x9EA, for the frames sent off channel, as those of the interface i: no station, one try, no aggregate, no block acknowledgment.
 * Returns it. */
uint32_t os_offchan_queue_get(uint32_t i)
{
	uint16_t b[6];
	uint32_t q, s;

	os_addr_get((uint8_t *)b, 1, i);
	q = R32(STA_NODES);
	R16(q + STN_BSSID) = b[0];
	R16(q + STN_BSSID_1) = b[1];
	R16(q + STN_BSSID_2) = b[2];
	R32(q + STN_BSS) = R32(BSS_TABLE) + (i << 6);
	s = 0x1437240 + R32(STA_ROWS);
	R32(s + TXQ_STA) = q;
	R32(s + TXQ_BSS) = R32(q + STN_BSS);
	R8(s + TXQ_TRIES_MAX) = 1;
	R16(s + TXQ_SEQ) = 0;
	R8(s + TXQ_AMPDU_MAX) = 1;
	R8(s + TXQ_AMSDU_MAX) = 1;
	R32(s + TXQ_AMPDU_BYTES) = 0xFFFC;
	R16(s + TXQ_MPDU_BYTES) = 0xFFFF;
	R8(s + TXQ_DENSITY) = 0;
	R32(s + TXQ_LIMITS) = TXL_ENTRY(R32(TX_LIMITS), 16);
	R8(s + TXQ_TID) = 0;
	R16(s + TXQ_AGE_MAX) = R16(R32(OFFCHAN_REQUEST) + VIS_MS);
	R32(s + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * 12;
	R8(s + TXQ_MODE) = (R8(s + TXQ_MODE) & ~1u) | 8;
	R16(s + TXQ_NUMBER) = 0x9EA;
	return s;
}

/* stock 0x23B58 (len = the body of a frame): a place in the packet memory of the frames to send, used as a ring, or 0 when it is full or when nothing can be
 * posted (POST_FREE, TX_REQUESTS_LEFT). The frames at TX_COPY_READ that the cipher unit has read (HDR_BYTES bit 15) give their place back first. A place is
 * len + 0x3F bytes rounded down to 32, and 0x80 more; when it does not fit before the end, 0xFFFF marks what is left there and it is taken at the start. */
uint32_t os_tx_copy_place(uint32_t len)
{
	uint32_t r, e, h, m, t;

	if ((int32_t)R32(POST_FREE) <= 0 || (int32_t)R32(TX_REQUESTS_LEFT) <= 0)
		return 0;
	r = R32(TX_COPY_WRITE);
	e = R32(TX_COPY_READ);
	while (e != r) {
		h = R16(e + HDR_BYTES);
		if (!(h & 0x8000))
			break;
		e += (((h & ~0x8000u) + 0x3F) & ~0x1Fu) + 0x80;
		if (R32(TX_COPY_END) <= e)
			e = R32(TX_COPY_START);
	}
	R32(TX_COPY_READ) = e;
	m = ((((len + 0x3F) & ~0x1Fu) + 0x80) & 0xFFFF);
	t = r + m;
	if (r < e) {
		if (t >= e)
			return 0;
	} else if (t >= R32(TX_COPY_END)) {
		R16(r + HDR_BYTES) = 0xFFFF;
		r = R32(TX_COPY_START);
		t = r + m;
		if (t >= e)
			return 0;
	}
	R16(r + HDR_BYTES) = len;
	R32(TX_COPY_WRITE) = t;
	return r;
}

/* ---- the visits of kind 1 */

uint32_t os_offchan_queue_get(uint32_t i);
uint32_t os_frames_queue(uint32_t a, uint32_t n, uint32_t c);
uint32_t os_bank_read(uint32_t n);

/* stock 0x3E6D4: a turn of a visit of kind 1, a frame to send:
 * - 4: the frame goes in the queue 0x9EA, os_visit_frame_done will be called when it is finished, the beacons are held
 * - 5: once the frame is ready to go (block 7, HWQ_TO_START) and the ring of the answers has room: the radio changes of channel, the host is told, bit 2 of
 *   the bank register 0x70 is cleared
 * and that queue alone opens
 * - 1 or 0: the end
 * Returns what the stock left in r0. */
uint32_t os_visit_frame_turn(void)
{
	uint32_t queue = 0x1437240 + R32(STA_ROWS), req, step, r, write, read, b;

	if (R32(TX_RESET_ON) != 0)
		return os_visit_give_up();
	req = R32(OFFCHAN_REQUEST);
	step = R8(req + VIS_STEP);
	if (step == 4) {
		os_offchan_queue_get(0);
		req = R32(OFFCHAN_REQUEST);
		R32(req + VIS_FRAME + HTX_CALL) = AT_VISIT_FRAME_DONE;
		R32(req + VIS_FRAME + HTX_USER) = 0;
		os_frames_queue(req + VIS_FRAME, 1, queue);
		R8(R32(OFFCHAN_REQUEST) + VIS_STEP) = 5;
		return os_beacons_hold();
	}
	if (step == 5) {
		if (R8(QUEUE_BLOCKS + HWQ_SIZE * 7 + HWQ_TO_START) == 0)
			return req;
		r = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
		write = R32(r);
		read = R32(r + 4);
		if (write + 1 == read || (write == 0x7F && read == 0))
			return req;
		R8(CFG_OFFCHAN) = 1;
		r = os_radio_channel_set(R32(req + VIS_CHANNEL), R32(req + VIS_WIDTH), 0);
		R8(CFG_OFFCHAN) = 0;
		if (r == 0)
			return 0;
		os_rx_stamp_set(os_channel_word(), QUOTAS_ASKED + QUO_SIZE);
		req = R32(OFFCHAN_REQUEST);
		R8(req + VIS_STEP) = 2;
		os_visit_answer(R32(req + VIS_TAG), 2);
		R8(OFFCHAN_QUEUES_HELD) = 0;
		b = os_bank_read(0x70);
		R8(OFFCHAN_BANK_70) = b;
		os_bank_write(0x70, b & 0xFB);
		return os_queues_enabled_set(0x80);
	}
	if (step == 0 || step == 1)
		return os_visit_frame_done();
	return req;
}

/* ---- a visit that stays on the other channel, and the turn of any visit */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x3E988, 12 B: name given by os_visit_stay_turn */
const char s_offchannel_3e988[12] NAMED(0x3E988) = "offchannel";

uint32_t os_timer_core_exclude(uint32_t p, uint32_t v);
uint32_t os_visit_end(void);
uint32_t os_visit_frame_turn(void);
uint32_t os_visit_spectral_turn(void);

/* stock 0x3E828: a turn of a visit of kind 0, a stay: when it is not begun and the ring of the answers has room, the beacons are held, the radio changes of
 * channel, the host is told and
 * OFFCHAN_TIMER, made the first time, will call os_visit_end after VIS_MS. Returns what the stock left in r0. */
uint32_t os_visit_stay_turn(void)
{
	uint32_t step, rings, read, write, req, width, ticks, r;

	step = R8(R32(OFFCHAN_REQUEST) + VIS_STEP);
	if (step == 0 || step == 1)
		return os_visit_end();
	if (step == 2)
		return 2;
	rings = R32(R32(OFFCHAN_SLOT) + VRG_INDEX);
	write = R32(rings);
	read = R32(rings + 4);
	if (write + 1 == read)
		return read;
	if (write == 0x7F && read == 0)
		return 0;
	os_beacons_hold();
	R8(CFG_OFFCHAN) = 1;
	req = R32(OFFCHAN_REQUEST);
	width = R32(req + VIS_WIDTH);
	r = os_radio_channel_set(R32(req + VIS_CHANNEL), width, 0);
	R8(CFG_OFFCHAN) = 0;
	if (r == 0)
		return 0;
	os_rx_stamp_set(os_channel_word(), QUOTAS_ASKED + 2 * QUO_SIZE);
	req = R32(OFFCHAN_REQUEST);
	R8(req + VIS_STEP) = 2;
	os_visit_answer(R32(req + VIS_TAG), 2);
	if (R8(OFFCHAN_TIMER_MADE) != 0) {
		TX1(ROM_TIMER_DEACTIVATE)(OFFCHAN_TIMER);
		ticks = (R32(R32(OFFCHAN_REQUEST) + VIS_MS) * 0x10CCC8u) >> 20;	/* 1.05 tick a ms */
		ROM_TX(ROM_TIMER_CHANGE, uint32_t (*)(uint32_t, uint32_t, uint32_t))(OFFCHAN_TIMER, ticks, 0);
		return TX1(ROM_TIMER_ACTIVATE)(OFFCHAN_TIMER);
	}
	ticks = (R32(R32(OFFCHAN_REQUEST) + VIS_MS) * 0x10CCC8u) >> 20;
	ROM_TX(ROM_TIMER_CREATE, uint32_t (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t))(
		OFFCHAN_TIMER, 0x3E988, AT_VISIT_END, 0, ticks, 0, 1, 0x30);
	r = os_timer_core_exclude(OFFCHAN_TIMER, 2);
	R8(OFFCHAN_TIMER_MADE) = 1;
	return r;
}

/* stock 0x3EA74: a turn of the visit under way, by its kind. Before it begins the queues close, and it waits until they have all stopped (QUEUES_SWITCHED). A
 * visit without a request, or of an
 * unknown kind, ends at once. Returns 1, or 0 when there is none or when it waits. */
uint32_t os_visit_turn(void)
{
	uint32_t step, req, kind;

	if (R8(OFFCHAN_BUSY) == 0)
		return 0;
	if (R32(TX_RESET_ON) != 0) {
		os_visit_give_up();
		return 0;
	}
	step = R8(R32(OFFCHAN_REQUEST) + VIS_STEP);
	if (step != 5 && step != 2 && step != 1) {
		if (R8(OFFCHAN_QUEUES_HELD) == 0) {
			os_queues_enabled_set(0);
			R8(OFFCHAN_QUEUES_HELD) = 1;
		}
		if (R16(QUEUES_SWITCHED) != 0)
			return 0;
	}
	req = R32(OFFCHAN_REQUEST);
	if (req == 0) {
		R32(OFFCHAN_NO_REQUEST) += 1;
		R8(OFFCHAN_BUSY) = 0;
		R8(OFFCHAN_QUEUES_HELD) = 0;
		os_queues_enabled_set(0x7F);
		return 1;
	}
	kind = R8(req + VIS_KIND);
	if (kind == 0)
		os_visit_stay_turn();
	else if (kind == 1)
		os_visit_frame_turn();
	else if (kind == 2)
		os_visit_spectral_turn();
	else {
		R8(OFFCHAN_BUSY) = 0;
		R8(OFFCHAN_QUEUES_HELD) = 0;
		os_queues_enabled_set(0x7F);
		R32(OFFCHAN_ENDED) = 1;
	}
	return 1;
}
