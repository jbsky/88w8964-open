/* sta_cam_bss_step.c - the table of addresses the MAC filters on, and the turn from one BSS to the next */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* software side of the 128-entry hardware address table */
#define CAM_SIZE	0x80u

/* hardware window: command, then the two words of the address and flags */
#define CAM_READ	0x10000u
#define CAM_WRITE	0x20000u

/* flag words of the hardware entry, by address kind */
#define CAM_F_TYPE0	0x180000u
#define CAM_F_TYPE4	0x130000u
#define CAM_F_TYPE8	0x1B0000u
#define CAM_F_TYPE1	0x40000u

static inline void cam_command(uint32_t v)
{
	R32(REG_STA_ADDR_CMD) = v;
	while (R32(REG_STA_ADDR_CMD) & 0x80000000u)
		;
}

/* move CAM_ORDER[from + 1 .. count - 1] one position down, keeping CAM_SLOT in step */
static inline void cam_close_gap(uint32_t from, uint32_t count)
{
	uint32_t k;
	uint8_t v;

	for (k = from; k + 1 < count; k++) {
		v = R8(STA_ADDR_ENTRIES + k + 1);
		R8(STA_ADDR_ENTRIES + k) = v;
		R8(STA_ADDR_OF + v) = k;
	}
}

/*
 * stock 0x1D78C: look up the address mac[0..5] in the hardware address table and add it when absent.
 * kind selects the flag word of a new entry: 0, 1 (flags taken from the byte *bits), 4 or 8; 5 does nothing and any other
 * kind adds nothing to the hardware.  A present address is moved to the newest position of CAM_ORDER and the result is 0.
 * A new entry takes the first free hardware index (the oldest one when the table is full) and the result is 1.
 */
uint32_t os_cam_add(const uint8_t *mac, uint32_t kind, const uint8_t *bits)
{
	uint32_t lo, hi, count, i, idx, flags, b;

	if (kind == 5)
		return 0;
	lo = mac[0] | mac[1] << 8 | mac[2] << 16 | (uint32_t)mac[3] << 24;
	hi = mac[4] | mac[5] << 8;
	count = R32(STA_ADDR_COUNT);

	for (i = 0; i < count; i++) {
		idx = R8(STA_ADDR_ENTRIES + i);
		cam_command(idx | CAM_READ);
		if (R32(REG_STA_ADDR) == lo && (R32(REG_STA_ADDR_2) & 0xFFFF) == hi) {
			cam_close_gap(i, count);
			R8(STA_ADDR_ENTRIES + count - 1) = idx;
			R8(STA_ADDR_OF + idx) = count - 1;
			return 0;
		}
	}

	if (count == CAM_SIZE) {
		/* full: the oldest entry is replaced */
		idx = R8(STA_ADDR_ENTRIES);
		cam_close_gap(0, CAM_SIZE);
	} else {
		R32(STA_ADDR_COUNT) = count + 1;
		for (idx = 0; R8(STA_ADDR_OF + idx) != 0xFF; idx++)
			;
	}

	if (kind == 0) {
		flags = CAM_F_TYPE0;
	} else if (kind == 1) {
		b = *bits;
		flags = (b & 3) << 20 | (b >> 2 & 0xF) << 22 | CAM_F_TYPE1;
	} else if (kind == 4) {
		flags = CAM_F_TYPE4;
	} else if (kind == 8) {
		flags = CAM_F_TYPE8;
	} else {
		return 0;
	}

	R32(REG_STA_ADDR) = lo;
	R32(REG_STA_ADDR_2) = flags | hi;
	cam_command(idx | CAM_WRITE);
	R32(STA_ADDR_STATE) = idx;
	count = R32(STA_ADDR_COUNT);
	R8(STA_ADDR_ENTRIES + count - 1) = idx;
	R8(STA_ADDR_OF + idx) = count - 1;
	return 1;
}

uint32_t os_tx_chains(void);
uint32_t os_sta_width(uint32_t n);
uint32_t os_sta_addr_reg_remove(const uint8_t *p);

#define CFG_MODE	(BF_TYPE)	/* 6 = decided per station, 1 = unicast table, 0 = mirror, others = neither */
#define FILTER_NONE	5u


/* the descriptor may be 0 (the stock then reads the bytes at the bottom of memory): volatile reads by address */
static inline uint32_t rec_le32(uint32_t rec, uint32_t off)
{
	return R8(rec + off) | R8(rec + off + 1) << 8 | R8(rec + off + 2) << 16 | (uint32_t)R8(rec + off + 3) << 24;
}

/* add the address to the table, or refresh it when present: when it was present (result 0) it is removed from the other table first */
static inline uint32_t cam_replace(const uint8_t *mac, uint32_t kind, const uint8_t *bits)
{
	if (os_cam_add(mac, kind, bits) == 0)
		(void)os_sta_addr_reg_remove(mac);
	return os_cam_add(mac, kind, bits);
}

/* stock 0x3CFD4: the address mac of the station sta goes to the address table of the MAC, with what it says of its rates (rec, a PEER, may be 0);
 * ASSOC_FILTER keeps the kind of the entry, 5 = none. By BF_TYPE: 0 = as a station that is sounded alone, 1 = as an ordinary
 * one, 6 = the first one only for a station that answers a sounding (if it has VHT, one whose soundings hold as many streams as there are chains, two at
 * least), another value = no entry. An ordinary entry (kind 1) carries a byte: bits 0..1 = 1 when the station has more than one stream,
 * the others by its width and its kind (HT, VHT). The stock leaves these others as it found them in r3 when the width of the station is none of 0, 1 and 4:
 * flags_in. No result. */
void os_sta_filter(uint32_t rec, const uint8_t *mac, uint32_t sta, uint32_t flags_in)
{
	uint32_t w1c = R32(rec + PEER_VHT_CAPS);	/* read even when rec is 0 */
	uint32_t width = w1c ? (w1c >> 13 & 7) + 1 : 0;
	uint32_t mask = os_tx_chains();
	uint32_t need = mask == 0xF ? 4 : mask == 7 ? 3 : 2;
	uint32_t mode = R32(CFG_MODE);
	uint32_t st = STA(sta);
	uint32_t kind, lvl;
	uint8_t flags = flags_in;
	int mirror;

	if (mode == 6) {
		if (rec)
			w1c = R32(rec + PEER_VHT_CAPS);
		if (w1c)
			mirror = (w1c & 0x1000) && width >= need;
		else
			mirror = rec && (R8(rec + PEER_HT_BEAMFORMING) & 8);
	} else if (mode == 1) {
		mirror = 0;
	} else if (mode == 0) {
		mirror = 1;
	} else {
		R32(st + ASSOC_FILTER) = FILTER_NONE;
		return;
	}

	if (mirror) {
		if (!rec || !((R8(rec + PEER_HT_BEAMFORMING) >> 3 & 1) | ((R8(rec + PEER_VHT_CAPS) | R8(rec + PEER_VHT_CAPS_1) << 8) & 0x1000))) {
			R32(st + ASSOC_FILTER) = FILTER_NONE;
			return;
		}
		kind = R8(rec + PEER_VHT_CAPS_2) & 0x10 ? 8 : 0;
		(void)cam_replace(mac, kind, &flags);
		R32(st + ASSOC_FILTER) = kind;
		return;
	}

	R32(st + ASSOC_FILTER) = FILTER_NONE;
	if (os_sta_width(sta) == 4)
		lvl = 4;
	else if (os_sta_width(sta) == 1)
		lvl = 1;
	else if (os_sta_width(sta) == 0)
		lvl = 0;
	else
		lvl = 2;
	if (lvl != 2) {
		int has_1c = R32(rec + PEER_VHT_CAPS) != 0;
		uint32_t v = has_1c ? 0 : rec_le32(rec, PEER_HT_RATES);
		/* low bits of the flag byte: 1 when the word +0x1C is set and some two-bit field 1..7 of the word +0x18 is not 3,
		 * or when it is clear and the word +4 is 0x100 or more */
		uint32_t wide = has_1c ? (rec_le32(rec, PEER_VHT_RATES) & 0xFFFC) != 0xFFFC : v > 0xFF;

		if (lvl == 4 && has_1c)
			flags = (flags & ~0x14) | 0x28;
		else if (!has_1c && v == 0)
			flags = (flags & ~0x24) | 0x18;
		else if (lvl == 0)
			flags = (flags & ~0x34) | 0x08;
		else
			flags = (flags & ~0x30) | 0x0C;
		flags = (flags & ~3) | wide;
	}
	(void)cam_replace(mac, 1, &flags);
	R32(st + ASSOC_FILTER) = 1;
}

uint32_t os_rx_enable(uint32_t x);
uint32_t os_state_wait(void);
uint32_t os_nearest(uint32_t x);
void os_band_times(void);
uint32_t os_class(int32_t x);
uint32_t os_chan_switch(uint32_t a);


/* stock 0x3D818: the radio goes to the channel chan, of the given width (as CFG_WIDTH; 20 MHz for a frame sent off channel, CFG_WIDTH_WANTED on the way
 * back); chan = 0: to the one nearest to
 * freq, or to CUR_FREQUENCY without it. Nothing is done while SWITCH_FORBIDDEN, or when the receiver does not stop. Returns 1 when it is done, else 0. */
uint32_t os_radio_channel_set(uint32_t chan, uint32_t asked, uint32_t freq)
{
	uint32_t req, width, x, high, band;

	if (R32(SWITCH_FORBIDDEN) != 0)
		return 0;
	(void)os_rx_enable(0);
	if (os_state_wait() == 0) {
		(void)os_rx_enable(1);
		return 0;
	}
	R32(SWITCH_SAVED_RX) = R32(REG_RX_ENABLE);
	R32(REG_RX_ENABLE) = R32(REG_RX_ENABLE) & ~3u;
	if (os_state_wait() == 0) {
		(void)os_rx_enable(1);
		R32(REG_RX_ENABLE) = R32(SWITCH_SAVED_RX);
		return 0;
	}

	req = R32(OFFCHAN_REQUEST);
	width = R8(req + VIS_KIND) == 1 ? 0 : (asked & 0xFF);
	R8(OFFCHAN_WIDTH) = width;
	if (R8(req + VIS_STEP) <= 1) {
		width = R8(CFG_WIDTH_WANTED);
		R8(CFG_WIDTH) = width;
	}
	if (freq != 0 && chan == 0)
		chan = os_nearest(freq);

	R32(CUR_CHANNEL) = chan;
	if (chan != 0) {
		R32(CUR_BAND) = (chan - 1 <= 0xD && width != 3) ? 0 : 1;
		R32(CUR_FREQUENCY) = 0;
	} else {
		high = R32(CUR_FREQUENCY) >= 40000 ? 1 : 0;	/* 5 GHz */
		band = high ? 1 : 2;
		x = R32(CUR_BAND);
		if (x != high || R16(CFG_BAND) != band) {
			R16(CFG_BAND) = band;
			os_band_times();
		}
		R8(CFG_WIDTH_SET) = width;
		R32(CUR_BAND) = high;
	}

	switch (width < 7 ? width : 4) {
	case 1:
		R32(CUR_WIDTH) = 1;
		R32(CUR_SECOND_ABOVE) = 1;
		R32(CUR_PRIMARY_POS) = 0;
		break;
	case 2:
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_WIDTH) = 1;
		R32(CUR_PRIMARY_POS) = 1;
		break;
	case 3:
		R32(CUR_WIDTH) = 2;
		R32(CUR_SECOND_ABOVE) = 0;
		break;
	case 6:
		R32(CUR_WIDTH) = 4;
		if (chan != 0) {
			x = os_class(chan);
			R32(CUR_PRIMARY_POS) = x;
			R32(CUR_SECOND_ABOVE) = (x & 1) ? 0 : 1;
		}
		break;
	default:	/* 0, 4, 5 and above 6 */
		R32(CUR_WIDTH) = 0;
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_PRIMARY_POS) = 0;
		break;
	}

	R32(SWITCH_UNDER_WAY) = 1;
	(void)os_chan_switch(chan);
	R32(SWITCH_UNDER_WAY) = 0;
	(void)os_rx_enable(1);
	R32(REG_RX_ENABLE) = R32(SWITCH_SAVED_RX);
	return 1;
}
void os_beacon_build(uint32_t n, uint32_t p);
uint32_t os_irq_mask_a_set(uint32_t m, uint32_t on);
uint32_t os_phy_init(uint32_t p);
uint32_t os_gain_sync(uint32_t a, uint32_t f);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
void os_host_irq_channel(void);

/* the channel announced becomes the one in use, for the radio and for what is computed from it */
static inline void csa_radio(void)
{
	uint32_t w, width = R8(CSA_WIDTH);

	R32(CUR_CHANNEL) = R8(CSA_CHANNEL);
	R32(CUR_PRIMARY_POS) = R8(CSA_PRIMARY_POS);
	R32(CUR_SECOND_ABOVE) = (R8(CSA_PRIMARY_POS) & 1) ? 0 : 1;
	if (width == 1 || width == 2) {
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_PRIMARY_POS) = 0;
		w = 0;
	} else {
		w = width == 5 ? 4 : width == 6 ? 5 : 1;
	}
	if (R32(CUR_WIDTH) != w) {
		R32(CUR_WIDTH) = w;
		(void)os_phy_init(DEV_STATE);
	}
	R32(CUR_FREQUENCY) = 0;
	(void)os_gain_sync(DEV_STATE, 1);
}

/* the channel announced goes to the parameters b (APB) of the interface n and to its element HT operation; at 160 MHz that one says 20 MHz, as in the stock */
static inline void csa_elements(uint32_t b, uint32_t n)
{
	uint32_t first, e, len, v, k = n & 0xFF;

	R8(b + APB_CHANNEL) = R8(CSA_CHANNEL);
	first = BEL_SIZE * k + R32(BCN_ELEMENTS) + BEL_HT;
	len = R16(R32(BCN_FRAME_0) + HDR_BYTES);
	if (len == 0)
		return;
	for (e = first; R8(e + IE_ID) != 0x3D; ) {
		e += 2 + R8(e + IE_BYTES);
		if ((int32_t)(e - first) >= (int32_t)len)
			return;
	}
	if (e == 0)
		return;
	R8(e + IE_BODY) = R8(CSA_CHANNEL);
	v = R8(e + IE_HT_SECOND);
	if (R8(CSA_WIDTH) == 4 || R8(CSA_WIDTH) == 5)
		v = ((v & ~3u) | (R8(CSA_SECOND) & 3)) | 4;
	else
		v &= ~7u;
	R8(e + IE_HT_SECOND) = v;
}

/* nothing is announced any more, on no interface; the beacon of the interface n is to be made again, and the host is told */
static inline void csa_end(uint32_t n)
{
	uint32_t i, k = n & 0xFF;

	for (i = 0; i < 0x40; i += 4)
		R32(CSA_ON + i) = 0;
	for (i = 0; i < 0x10; i += 4)
		R32(CSA_LEFT + i) = 0;
	R8(CSA_CHANNEL) = 0;
	R8(CSA_WIDTH) = 0;
	R8(CSA_SECOND) = 0;
	R8(CSA_PRIMARY_POS) = 0;
	R8(BCN_CSA + IE_BYTES) = 0;
	os_memset_std((uint8_t *)BCN_CSA, 0, 5);
	os_memset_std((uint8_t *)BCN_CSA_WIDTH, 0, 5);
	R32(BCN_CHANGED + 4 * k) = BSS_PARAMS(k);
	(void)os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
	R32(REG_IRQ_MASK_A) = R32(REG_IRQ_MASK_A) | 0x880;
	if (R8(CSA_ONLY_SAID) == 0)
		os_host_irq_channel();
}

/* stock 0x3AAC4: a beacon of the interface n has left, the next one is made. While a change of channel is announced (CSA_ON), it says one beacon less
 * (CSA_LEFT); at the last one
 * the change is made: the radio (unless CSA_ONLY_SAID), the elements, then nothing is announced any more and the host is told. Else the beacon is made again
 * only if its
 * parameters have changed (BCN_CHANGED). The interrupt stops when no interface has anything left to do.
 * Returns the first word of BCN_CHANGED that is not 0, or CSA_CHANNEL as a word, or what os_irq_mask_a_set gives. The stock saves and restores r12. */
uint32_t os_bss_step(uint32_t n)
{
	uint32_t b = BSS_PARAMS(n), left, i, w;

	if (R32(CSA_ON + 4 * n) == 1) {
		left = R8(CSA_LEFT + n);
		if (left != 1) {
			R8(CSA_LEFT + n) = left - 1;
		} else {
			if (R8(CSA_ONLY_SAID) == 0)
				csa_radio();
			R32(BCN_CHANGED + 4 * n) = b;
			if (R8(CSA_ONLY_SAID) == 0)
				csa_elements(b, n);
			csa_end(n);
		}
		R32(BCN_CHANGED + 4 * n) = b;
		os_beacon_build(n & 0xFF, b);
		R32(BCN_CHANGED + 4 * n) = 0;
	} else if (R32(BCN_CHANGED + 4 * n) != 0) {
		os_beacon_build(n & 0xFF, R32(BCN_CHANGED + 4 * n));
		R32(BCN_CHANGED + 4 * n) = 0;
	}

	for (i = 0; i < 16; i++) {
		w = R32(BCN_CHANGED + 4 * i);
		if (w != 0)
			return w;
	}
	w = R32(CSA_CHANNEL);
	if (w != 0)
		return w;
	return os_irq_mask_a_set(IRQ_A_BEACON_SENT, 0);
}
