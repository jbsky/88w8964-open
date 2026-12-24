/* cmd_stations.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: our address, and what concerns every station. */

/* 0x0202 SET_MAC_ADDR, stock 0x3725C: the address + 10 is ours: MAC_ADDR, the registers, BOARD_ADDR, CFG_ADDR and CFG_BSSID; then the station tables are set
 * up again. The high half of REG_OWN_ADDR_2 gets the bytes 2 and 3 of the address, as in stock (it reuses a word half overwritten). */
static uint32_t h_0202(uint8_t *q)
{
	const uint32_t own = MAC_ADDR;
	uint32_t n;

	os_memcpy((uint8_t *)own, q + 10, 6);
	R32(REG_OWN_ADDR) = le32(q + 10);
	R32(REG_OWN_ADDR_2) = le16(q + 14) | le16(q + 12) << 16;
	for (n = 0; n < 6; n += 2)
		R16(BOARD_ADDR + n) = R16(own + n);
	for (n = 0; n < 6; n += 2)
		R16(CFG_ADDR + n) = R16(own + n);
	for (n = 0; n < 6; n += 2)
		R16(CFG_BSSID + n) = R16(own + n);
	(void)os_sta_tab_init(1);
	return HC_OK;
}

/* 0x1134 OPT_LEVEL, stock 0x38784 (0x1101 + 0x33 at 0x365F8; 0x1133 is unknown to the stock): byte +8 comes back at +12; for 0x49 the words of the seven cells of the column q[9] that
 * are set are packed from +0x18 on, with their size + 12 at +0xE, the column at +0x10 and their number at +0x11 */
static uint32_t h_1134(uint8_t *q)
{
	uint32_t n, v = 0, k = 0;

	q[12] = q[8];
	if (q[8] != 0x49)
		return HC_DATA;
	for (n = 0; n < 7; n++) {
		if (os_cell_get(n, &v, q[9]) == 0)
			continue;
		put32(q + 0x18 + k, v);
		k += 4;
	}
	q[0x11] = k / 4;
	put16(q + 0xE, k + 12);
	q[0x10] = q[9];
	return HC_DATA;
}

/* 0x1136 WSC_IE, stock 0x38550: action (halfword +8) 0 / 1 = one of the two blocks of the interface q[5] is set from +10, any other = nothing */
static uint32_t h_1136(uint8_t *q)
{
	if (deferred() != 0)
		return post(AT_TAIL_ELEMENT_CMD, q);
	if (le16(q + 8) == 0)
		(void)os_beacon_tail_set(q[5], q + 10);
	else if (le16(q + 8) == 1)
		(void)os_probe_tail_set(q[5], q + 10);
	return HC_DATA;
}

/* 0x1150 SET_CDD, stock 0x390D4 */
static uint32_t h_1150(uint8_t *q)
{
	R8(CDD_MODE) = q[8];
	return HC_OK;
}

/* 0x1163, stock 0x37870: the word + 12 is TEST_MODE (above 3: 0). 1: the field 17-18 of 0x8000A198 = 2; 3: the byte + 0x10 is TEST_WIDTHS and its bits 0 / 1
 * / 2 set or clear the pairs of bits 19-20 / 23-24 / 27-28 of REG_CTRL_BAND. */
static uint32_t h_1163(uint8_t *q)
{
	const uint32_t mode = TEST_MODE, rg = MAC_REGS;
	uint32_t act = le32(q + 12), n, v;

	if (act == 3)
		R8(TEST_WIDTHS) = q[0x10];
	R32(mode) = act <= 3 ? act : 0;
	if (act == 1) {
		R32(rg + 0x198) = (R32(rg + 0x198) & ~0x60000u) | 0x40000;
	} else if (act == 3) {
		v = R32(REG_CTRL_BAND);
		for (n = 0; n < 3; n++)
			v = q[0x10] >> n & 1 ? v | 0x180000u << 4 * n : v & ~(0x180000u << 4 * n);
		R32(REG_CTRL_BAND) = v;
	}
	return HC_OK;
}

/* 0x1177, stock 0x385EC: a station record (the address +8, the halfword +0xE, 0x94 bytes from +0x10) linked in the hash table as type 2.  The stock builds it in its own frame and
 * links that address, which dangles once the command is done: sta_add() does the same at the same place (f = [sp, #0x1c] of the stock frame).  Only reached when the requests
 * run here; the worker's version 0x359F8 has the same defect. */
static uint32_t h_1177(uint8_t *q)
{
	return deferred() != 0 ? post(AT_PEER_ENTER_CMD, q) : HC_STA;
}

static void sta_add(const uint8_t *q, uint32_t *f)
{
	uint8_t *r = (uint8_t *)f;

	os_memcpy(r, q + 8, 6);
	os_memcpy(r + 6, q + 0xE, 2 + 0x94);
	(void)os_hash_add(2, (const uint16_t *)r, (uint32_t)r);
}

/* 0x1185 and 0x1198, stock 0x38E64: refused */
static uint32_t h_refused(uint8_t *q)
{
	(void)q;
	return HC_FAIL;
}

/* 0x1196, stock 0x38DA8: the power (dBm, signed, q[8]) and the antennas (q[9]) of the frames sent off channel on the channel q[10] (OFFCHAN_POWERS). The
 * number of the power is the one of the band of the channel now in the entry, 0x1A when there is none. */
static uint32_t h_1196(uint8_t *q)
{
	uint32_t r;
	uint8_t c = 0;

	if (deferred() != 0)
		return post(AT_OFFCHAN_POWER_SET, q);
	r = OFFCHAN_POWERS + 3 * os_chan_idx(q[10]);
	if (os_code_map_status(0, R8(r + 2) <= 0xE ? 0 : 5, (int8_t)q[8], 0, &c) != 0)
		c = 0x1A;
	R8(r) = c;
	R8(r + 2) = q[10];
	R8(r + 1) = q[9];
	return HC_OK;
}

/* 0x1199, stock 0x37C7C: the rate record (see 0x1137) of the station +8; action (word +0xE) 0 = set up again and its table cleared, 1 = the rate word +0x12 inserted, any other =
 * nothing */
static uint32_t h_1199(uint8_t *q)
{
	uint32_t s, t, act;

	if (deferred() != 0)
		return post(AT_RATE_RECORD_CMD, q);
	s = os_hash_find_exact(1, (const uint16_t *)(q + 8));
	if (s == 0)
		return HC_DATA;
	t = RCT_OF(R16(s + STN_NUMBER));
	act = le32(q + 0xE);
	if (act == 0) {
		(void)os_rate_record_clear((uint8_t *)t, R16(s + STN_NUMBER));
		os_memset_std((uint8_t *)(t + RCT_RATES), 0, 58 * RCE_SIZE);
	} else if (act == 1) {
		(void)os_rate_enter((uint8_t *)t, le32(q + 0x12));
		(void)os_rate_trial_restart((uint32_t *)t);
	}
	return HC_DATA;
}

/* 0x119B, stock 0x375C0: the channel width in MHz (from the mode word CUR_WIDTH, 0 = unknown), or 5 / 10 when the word WIDTH_5 / WIDTH_10 is set (10 first) */
static uint32_t h_119b(uint8_t *q)
{
	uint32_t w;

	switch (R32(CUR_WIDTH)) {
	case 0: w = 20; break;
	case 1: w = 40; break;
	case 4: w = 80; break;
	case 5: w = 160; break;
	default: w = 0; break;
	}
	if (R32(WIDTH_5) != 0)
		w = 5;
	if (R32(WIDTH_10) != 0)
		w = 10;
	put32(q + 8, w);
	return HC_DATA;
}

/* 0x119D, stock 0x376D8: word +8 = 0: the forced gain is dropped (GAIN_FORCED = 0), else the word +12 is forced (GAIN_FREQUENCY); then the gain of the present
 * channel is set again */
static uint32_t h_119d(uint8_t *q)
{
	const uint32_t st = DEV_STATE;
	uint32_t on = le32(q + 8) != 0;

	R32(GAIN_FORCED) = on;
	if (on)
		R32(GAIN_FREQUENCY) = le32(q + 12);
	(void)os_gain_set(st, os_chan_map_index(R32(CUR_CHANNEL_SET), R32(CUR_BAND), R32(CUR_WIDTH), R32(CUR_SECOND_ABOVE)));
	return HC_DATA;
}

/* 0x1200, stock 0x39068: start (word +8 not 0: the interface q[5] is flagged, the two messages are set up, the timer is armed with 5000000) or stop */
static uint32_t h_1200(uint8_t *q)
{
	if (le32(q + 8) != 0) {
		(void)os_radio_measure_on(q[5]);
		os_measure_element_init();
		os_load_element_init();
		(void)os_load_timer_start(5000000);
	} else {
		(void)os_radio_measure_off(q[5]);
		(void)os_load_timer_stop();
	}
	return HC_OK;
}

/* 0x1205, stock 0x390B0 */
static uint32_t h_1205(uint8_t *q)
{
	R16(BCN_ADMISSION) = le16(q + 8);
	return HC_OK;
}

/* 0x2001, stock 0x390F8: one run of the cipher engine (0x2A910) on the command.  +10 = encrypt, +12 = the algorithm (6, 9, 10, 11 = its modes 4, 5, 7, 8), then four strings, each a
 * halfword length and its bytes: key (+0xE), nonce, additional data, data (done in place).  The status comes back at +8 (1 = unknown algorithm) and the length of the command (+2)
 * follows the one of the data.  The lengths are not checked against the command, as in stock. */
static uint32_t h_2001(uint8_t *q)
{
	uint8_t *key = q + 0xE, *nonce = key + 2 + le16(key), *aad = nonce + 2 + le16(nonce), *data = aad + 2 + le16(aad);
	uint32_t mode, old, r;

	put16(q + 8, 0);
	switch (le16(q + 12)) {
	case 6: mode = 4; break;
	case 9: mode = 5; break;
	case 10: mode = 7; break;
	case 11: mode = 8; break;
	default:
		put16(q + 8, 1);
		return HC_DATA;
	}
	old = le16(data);
	r = os_cipher_run(le16(q + 10), mode, le16(key), (uint32_t)(key + 2), le16(nonce), (uint32_t)(nonce + 2), le16(aad), (uint32_t)(aad + 2), (uint32_t)data, (uint32_t)(data + 2));
	put16(q + 2, le16(q + 2) + le16(data) - old);
	put16(q + 8, r);
	return HC_DATA;
}
