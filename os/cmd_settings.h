/* cmd_settings.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: radio, channel, stations, keys, block ack, country, temperature. */

static uint32_t h_001c(uint8_t *q) { hcmd_radio(q); return HC_OK; }
static uint32_t h_010a(uint8_t *q) { hcmd_channel(q); return HC_OK; }
static uint32_t h_0113(uint8_t *q) { hcmd_rts(q); return HC_OK; }

/* 0x010D SET_AID, stock 0x37240 */
static uint32_t h_010d(uint8_t *q)
{
	(void)os_bssid_set(q + 10);
	return HC_OK;
}

/* 0x0126, stock 0x38478 */
static uint32_t h_0126(uint8_t *q)
{
	if (deferred() != 0)
		return post(AT_FIXED_RATE_CMD, q);
	(void)os_fixed_rate_cmd(q);
	return HC_DATA;
}

/* 0x0127 SET_IES, stock 0x36DE0: action (+8) 1 only: what the interface q[5] adds to its beacons and probe responses (BEL): the HT elements (length +10,
 * bytes +0x10), the VHT ones
 * (+12, +0xA4), those of the makers (+14, +0xBC). The beacon does not change before its parameters do. */
static uint32_t h_0127(uint8_t *q)
{
	static const struct {
		uint8_t length, at, own_length, own_at;
	} part[] = {
		{10, 0x10, BEL_HT_BYTES, BEL_HT}, {12, 0xA4, BEL_VHT_BYTES, BEL_VHT}, {14, 0xBC, BEL_MAKER_BYTES, BEL_MAKER},
	};
	uint8_t *own = (uint8_t *)(R32(BCN_ELEMENTS) + BEL_SIZE * q[5]);
	uint32_t i, n;

	if (R16((uintptr_t)q + 8) != 1)
		return HC_OK;
	for (i = 0; i < sizeof part / sizeof *part; i++) {
		n = q[part[i].length];
		own[part[i].own_length] = n;
		os_memcpy(own + part[i].own_at, q + part[i].at, n);
	}
	return HC_OK;
}

/* 0x0206 DEL_MAC_ADDR, stock 0x3724C: byte 5 = the interface */
static uint32_t h_0206(uint8_t *q)
{
	(void)os_iface_remove(q[5], (uint32_t)(q + 10));
	return HC_OK;
}

/* 0x1110 SET_WDS, stock 0x38E54: accepted, nothing done */
static uint32_t h_1110(uint8_t *q)
{
	(void)q;
	return HC_OK;
}

/* 0x1111 SET_NEW_STN, stock 0x37B94: action (halfword + 0x12) 2 = delete: nothing to do for an unknown address (+ 10), else the request runs and is answered
 * as failed, as in stock. Any other action: posted, the result halfword + 6 tells. */
static uint32_t h_1111(uint8_t *q)
{
	const uint32_t del = STA_DELETE_HOST;

	if (le16(q + 0x12) != 2) {
		(void)os_rpc_call(AT_STA_WORK, (uint32_t)q);
		return le16(q + 6) == 0 ? HC_DATA : HC_FAIL;
	}
	if (os_hash_find_masked(1, (const uint16_t *)(q + 10)) == 0) {
		put16(q + 6, 0);
		return HC_DATA;
	}
	R32(del) = 1;
	(void)os_rpc_call(AT_STA_WORK, (uint32_t)q);
	R32(del) = 0;
	put16(q + 6, 1);
	return HC_FAIL;
}

/* 0x1114 SET_APMODE, stock 0x37D4C */
static uint32_t h_1114(uint8_t *q)
{
	R8(BCN_MODE) = q[8];
	return HC_OK;
}

/* 0x1122 UPDATE_ENCR, stock 0x37B84: the result is not looked at */
static uint32_t h_1122(uint8_t *q)
{
	(void)os_rpc_call(AT_KEY_CMD, (uint32_t)q);
	return HC_OK;
}

/* 0x1125 BASTREAM, 0x1172 RATE_DROP, 0x1173, 0x1174: stock 0x38460, 0x383F0, 0x38408, 0x38420 */
static uint32_t h_1125(uint8_t *q) { return post(AT_BLOCK_ACK_CMD, q); }
static uint32_t h_1172(uint8_t *q) { return post(AT_RATE_MODE_CMD, q); }
static uint32_t h_1173(uint8_t *q) { return post(AT_RX_QUOTA_CMD, q); }
static uint32_t h_1174(uint8_t *q) { return post(AT_HOST_ACNT_RING_SET, q); }

/* 0x1128 SPECTRUM_MGMT, stock 0x36AF8: the word +8 sets (not 0) or clears the flag of every active interface */
static uint32_t h_1128(uint8_t *q)
{
	uint32_t n, m = UNITS();

	for (n = 0; n < 16; n++) {
		if ((m >> n & 1) == 0)
			continue;
		if (le32(q + 8) != 0)
			(void)os_spectrum_mgmt_on(n);
		else
			(void)os_spectrum_mgmt_off(n);
	}
	return HC_OK;
}

/* 0x1129 POWER_CONSTR, stock 0x36B4C: the low byte of the word +8, for every active interface */
static uint32_t h_1129(uint8_t *q)
{
	uint8_t b[4] = { 0, 0, q[8], 0 };
	uint32_t n, m = UNITS();

	for (n = 0; n < 16; n++)
		if (m >> n & 1)
			(void)os_power_constraint_set(n, b);
	return HC_OK;
}

/* 0x1130 COUNTRY_CODE, stock 0x36B9C: word +8 = 0: the country element is cleared, else it is built (id 7, length, the 3 country bytes +12, then the channel triplets: +0x13 = length
 * and +0x14 = bytes, or +15 / +16 when +0x13 is 0) and set, for every active interface.  Stock writes up to 260 bytes in 160 of its frame: here the buffer holds them all. */
static uint32_t h_1130(uint8_t *q)
{
	uint8_t b[260];
	uint32_t n, k, m = UNITS();

	if (le32(q + 8) == 0) {
		for (n = 0; n < 16; n++)
			if (m >> n & 1)
				(void)os_country_clear(n);
		return HC_OK;
	}
	os_memset_std(b, 0, sizeof(b));        /* os_country_set copies 0x7D bytes whatever the length */
	k = q[0x13] != 0 ? 0x13 : 15;
	b[0] = 7;
	b[1] = q[k] + 3;
	b[2] = q[12];
	b[3] = q[13];
	b[4] = q[14];
	os_memcpy(b + 5, q + k + 1, q[k]);
	for (n = 0; n < 16; n++)
		if (m >> n & 1)
			(void)os_country_set(n, b);
	return HC_OK;
}

/* 0x1131, stock 0x3721C, and 0x1144 DWDS, stock 0x377D4: the word + 8 is kept */
static uint32_t h_1131(uint8_t *q)
{
	R32(HOST_1131) = le32(q + 8);
	return HC_OK;
}

static uint32_t h_1144(uint8_t *q)
{
	R32(DWDS_MODE) = le32(q + 8);
	return HC_OK;
}

/* 0x1132, stock 0x36E44: byte +8 for every active interface */
static uint32_t h_1132(uint8_t *q)
{
	uint32_t n, m = UNITS();

	for (n = 0; n < 16; n++)
		if (m >> n & 1)
			(void)os_ht_protection_set(n, q[8]);
	return HC_OK;
}

/* 0x1137 GET_RATETABLE, stock 0x37C10: the rates of the station +8 (RCT_RATES) come back at +15; byte +14 not 0 = those of its MU group.  An unknown station gets its command
 * back unchanged. */
static uint32_t h_1137(uint8_t *q)
{
	uint32_t r = os_hash_find_exact(1, (const uint16_t *)(q + 8)), t;

	if (r == 0)
		return HC_DATA;
	t = RCT_OF(R16(r + STN_NUMBER));
	if (q[14] != 0)
		t += RCT_SIZE;
	os_memcpy(q + 15, (const uint8_t *)(t + RCT_RATES), 58 * RCE_SIZE);
	return HC_DATA;
}

/* 0x1139, stock 0x38530: refused while the byte CAL_BLOB_TYPE is set */
static uint32_t h_1139(uint8_t *q)
{
	if (R8(CAL_BLOB_TYPE) != 0)
		return HC_FAIL;
	R32(REGION_CODE) = le16(q + 8);
	return HC_OK;
}

/* 0x1149, stock 0x36E74 */
static uint32_t h_1149(uint8_t *q)
{
	uint32_t n, m;

	if (deferred() != 0)
		return post(AT_BEACON_WIDTH_CMD, q);
	m = UNITS();
	for (n = 0; n < 16; n++)
		if (m >> n & 1)
			(void)os_ht_second_set(n, q[8]);
	R32(CUR_WIDTH) = q[8] != 0;
	(void)os_rate_stations_reset();
	return HC_OK;
}

/* 0x1159 GET_TEMP, stock 0x3759C */
static uint32_t h_1159(uint8_t *q)
{
	put32(q + 8, os_temp_diff());
	return HC_DATA;
}

/* 0x1171, stock 0x38454: the rings of the visits of another channel */
static uint32_t h_1171(uint8_t *q)
{
	os_visit_rings_set((volatile uint32_t *)(q + 8));
	return HC_DATA;
}

/* 0x1175, stock 0x384A8: the spectral measure is set up; the request also fails when it leaves 1 in the result halfword +6 */
static uint32_t h_1175(uint8_t *q)
{
	if (deferred() == 0)
		(void)os_spectral_setup(q);
	else if (post(AT_SPECTRAL_SETUP, q) == HC_FAIL)
		return HC_FAIL;
	return le16(q + 6) == 1 ? HC_FAIL : HC_OK;
}

/* 0x1176, stock 0x38500: the function 0xD4805674 is empty, it only runs when posted */
static uint32_t h_1176(uint8_t *q)
{
	return deferred() != 0 ? post(AT_CMD_1176, q) : HC_OK;
}

/* 0x1300 / 0x1301, stock 0x38438 / 0x38448: take / give back the ThreadX object CHANNEL_MUTEX */
static uint32_t h_1300(uint8_t *q)
{
	(void)q;
	(void)TX2(ROM_MUTEX_GET)(CHANNEL_MUTEX, 0xFFFFFFFF);
	return HC_DATA;
}

static uint32_t h_1301(uint8_t *q)
{
	(void)q;
	(void)TX1(ROM_MUTEX_PUT)(CHANNEL_MUTEX);
	return HC_DATA;
}
