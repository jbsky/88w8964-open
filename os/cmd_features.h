/* cmd_features.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: settings of an interface, LED, RTS. */

/* 0x0050 BCAST_SSID, stock 0x3745C: the bit of the interface q[5] in the halfword BSS_NAME_SHOWN is set (word +8 not 0) or cleared; an interface above 31 changes
 * nothing */
static uint32_t h_0050(uint8_t *q)
{
	const uint32_t a = BSS_NAME_SHOWN;
	uint32_t b = q[5] < 32 ? 1u << q[5] : 0, v = R16(a);

	v = le32(q + 8) != 0 ? v | b : v & ~b;
	R16(a) = v;
	(void)os_rx_ctrl_bit2(v & 0xFFFF);
	return HC_OK;
}

/* 0x010F, stock 0x374A0: the word + 8 gives the ERP element of every interface that is on, with ERP_FROM_HOST: always. 0x4341C is empty in the stock image. */
static uint32_t h_010f(uint8_t *q)
{
	uint32_t n, m, v = le32(q + 8);

	if (R32(ERP_FROM_HOST) != 0) {
		m = UNITS();
		for (n = 0; n < 16; n++)
			if (m >> n & 1)
				(void)os_erp_set(n, v, 1);
	}
	R32(HOST_010F) = v >> 1 & 1;
	STOCK(AT_CMD_1182, void (*)(uint32_t))(v);
	return HC_OK;
}

/* 0x011A, stock 0x392D4: what the element BSS load says: the stations (+0x10, halfword), the load of the channel (+0x12) and the other count of it (+0x13) */
static uint32_t h_011a(uint8_t *q)
{
	q[0x12] = R8(BCN_LOAD);
	q[0x13] = R8(BCN_LOAD_2);
	put16(q + 0x10, R16(STA_COUNT));
	return HC_DATA;
}

/* action word +8: 1 = the word +12 is written to a, 0 = a is read back to +12, any other = nothing */
static void word_rw(uint8_t *q, uint32_t a)
{
	uint32_t act = le32(q + 8);

	if (act == 1)
		R32(a) = le32(q + 12);
	else if (act == 0)
		put32(q + 12, R32(a));
}

/* 0x0124, stock 0x377F8 (the value read is put in the buffer but the short reply does not carry it, as in stock), and 0x0141, stock 0x37524 */
static uint32_t h_0124(uint8_t *q) { word_rw(q, RATE_GUARD); return HC_OK; }
static uint32_t h_0141(uint8_t *q) { word_rw(q, RATE_STBC); return HC_DATA; }

/* 0x1143 GET_SEQNO, stock 0x36FF0: station +8, TID +14, the number comes back at +15 */
static uint32_t h_1143(uint8_t *q)
{
	put16(q + 15, os_hash_val((const uint16_t *)(q + 8), q[14]));
	return HC_DATA;
}

/* 0x1146, stock 0x37948: on / off (word +8), kept in HOST_1146, and bit 16 of the register REG_CTRL */
static uint32_t h_1146(uint8_t *q)
{
	const uint32_t rg = REG_CTRL;
	uint32_t on = le32(q + 8) != 0;

	R32(HOST_1146) = on;
	R32(rg) = on ? R32(rg) | 0x10000 : R32(rg) & ~0x10000u;
	return HC_OK;
}

/* 0x1168 VHT_OPMODE, 0x1183, 0x1186, 0x1187, 0x1191: stock 0x38BAC, 0x3876C, 0x38BC4, 0x38BDC, 0x38894 */
static uint32_t h_1168(uint8_t *q) { return post(AT_STA_WIDTH_CMD, q); }
static uint32_t h_1183(uint8_t *q) { return post(AT_RATE_DECODE_CMD, q); }
static uint32_t h_1186(uint8_t *q) { return post(AT_STA_AMSDU_CMD, q); }
static uint32_t h_1187(uint8_t *q) { return post(AT_ATTENUATION_SET, q); }
static uint32_t h_1191(uint8_t *q) { return post(AT_MU_GROUP_CMD, q); }

/* 0x11F0 SET_STA_RATES, step rates1, not in the stock: the number that the open firmware of the 88W8864 gave it */
static uint32_t h_11f0(uint8_t *q) { return post((uint32_t)(uintptr_t)os_sta_rates_cmd, q); }

/* 0x1169 LED_CTRL, stock 0x390C8 */
static uint32_t h_1169(uint8_t *q)
{
	R32(LED_ENABLED) = q[8];
	return HC_DATA;
}

/* 0x1182, stock 0x38748: refused while the byte CAL_BLOB_TYPE is set */
static uint32_t h_1182(uint8_t *q)
{
	if (R8(CAL_BLOB_TYPE) != 0)
		return HC_FAIL;
	return post(AT_POWER_CODES_PULL, q);
}

/* 0x1184, stock 0x38B6C: bit 2 of the word +4 of the object *SPEC_CONTROL; no object = refused */
static uint32_t h_1184(uint8_t *q)
{
	uint32_t p = R32(SPEC_CONTROL);

	if (p == 0)
		return HC_FAIL;
	R32(p + 4) = le32(q + 8) != 0 ? R32(p + 4) | 4 : R32(p + 4) & ~4u;
	return HC_OK;
}

/* 0x1188, stock 0x38BF4 */
static uint32_t h_1188(uint8_t *q)
{
	R32(HOST_1188) = le32(q + 8);
	return HC_OK;
}

/* 0x1189 DMATHREAD_START, stock 0x38C18: once */
static uint32_t h_1189(uint8_t *q)
{
	(void)q;
	if (R32(DP_STARTED) != 0)
		return HC_OK;
	(void)os_init();
	(void)os_sta_tab_init(2);
	R32(DP_STARTED) = 1;
	return HC_OK;
}

/* 0x1190, stock 0x38810: the MU group q[0x28] (the number is not checked) comes back: its number and its state at +8, then for each of its three stations 10 bytes from
 * +10 on: its address, its number and the code of its rate */
static uint32_t h_1190(uint8_t *q)
{
	const uint32_t r = MU_GROUPS + MUG_SIZE * q[0x28];
	uint32_t n, p;
	uint8_t *d = q + 10;

	q[8] = R8(r + MUG_ID);
	q[9] = R8(r + MUG_STATE);
	for (n = 0; n < 3; n++, d += 10) {
		p = R32(r + MUG_STATIONS + 4 * n);
		if (p == 0)
			continue;
		os_memcpy(d, (const uint8_t *)p, 6);
		put16(d + 6, R16(p + STN_NUMBER));
		put16(d + 8, R16(R32(r + MUG_RATES + 4 * n) + 0x1C));
	}
	return HC_DATA;
}

/* 0x1195, stock 0x38C78: always 7 */
static uint32_t h_1195(uint8_t *q)
{
	put32(q + 12, 7);
	return HC_DATA;
}

/* 0x1197, stock 0x38E34: NDPA_RATE_MODE */
static uint32_t h_1197(uint8_t *q)
{
	if (deferred() != 0)
		return post(AT_NDPA_RATE_MODE_SET, q);
	R8(NDPA_RATE_MODE) = q[8];
	return HC_DATA;
}

/* 0x119A SET_RTS_RETRY, stock 0x3922C */
static uint32_t h_119a(uint8_t *q)
{
	R16(RTS_RETRY) = le16(q + 10);
	return HC_OK;
}

/* 0x119C, stock 0x39240 */
static uint32_t h_119c(uint8_t *q)
{
	R8(RATE_START_MODE) = q[8];
	return HC_DATA;
}

/* 0x119E / 0x119F, stock 0x3924C / 0x39280: byte +12 = 0 reads the word into +8, else writes it */
static uint32_t word_set(uint8_t *q, uint32_t a)
{
	if (q[12] != 0)
		R32(a) = le32(q + 8);
	else
		put32(q + 8, R32(a));
	return HC_DATA;
}

static uint32_t h_119e(uint8_t *q) { return word_set(q, RATE_PERIOD); }
static uint32_t h_119f(uint8_t *q) { return word_set(q, RATE_KEEP_ALL); }

/* 0x3001, stock 0x388AC: the stock caller passes q[8] != 0, which 0xD4809A28 does not read */
static uint32_t h_3001(uint8_t *q)
{
	(void)q;
	(void)os_mu_report_again();
	return HC_DATA;
}

/* 0x3002 / 0x3003 / 0x3004, stock 0x388C0 / 0x38914 / 0x38900: the settings of the groups, the place of their report in the host, */
static uint32_t h_3002(uint8_t *q)
{
	(void)os_mu_settings(le32(q + 8), le16(q + 12), le16(q + 14));
	return HC_DATA;
}

static uint32_t h_3003(uint8_t *q)
{
	(void)os_mu_report_place(le32(q + 8), le32(q + 12));
	return HC_DATA;
}

static uint32_t h_3004(uint8_t *q)
{
	(void)os_mu_timer_run(q[8] != 0);
	return HC_DATA;
}

/* 0x4001 MCAST_CTS, stock 0x39300: byte +9 = 0 reads GROUP_CTS into +8, else writes it */
static uint32_t h_4001(uint8_t *q)
{
	if (q[9] != 0)
		R8(GROUP_CTS) = q[8];
	else
		q[8] = R8(GROUP_CTS);
	return HC_DATA;
}
