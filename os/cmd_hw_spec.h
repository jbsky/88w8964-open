/* cmd_hw_spec.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: what the chip is, what the host gives at start, power, EDCA. */
#include "map.h"
#include "fw_version.h"

/* our own address goes to the registers and to BOARD_ADDR. The high half of REG_OWN_ADDR_2 gets the bytes 2 and 3, as in stock (it reuses a word half overwritten). */
static void own_mac_load(void)
{
	const uint32_t own = MAC_ADDR;
	uint32_t n;

	R32(REG_OWN_ADDR) = R16(own) | R16(own + 2) << 16;
	R32(REG_OWN_ADDR_2) = R16(own + 4) | R16(own + 2) << 16;
	for (n = 0; n < 6; n += 2)
		R16(BOARD_ADDR + n) = R16(own + n);
}

/* 0x0003 GET_HW_SPEC, stock 0x38064: the address +0xE becomes ours, or ours is answered there when its first byte is 0xFF; then the fixed description of the hardware (the stock
 * sets bit 0 of the byte +0x28 and leaves the rest of it as the host sent it) and the transmit pools are taken (0x3B038). */
static uint32_t h_0003(uint8_t *q)
{
	const uint32_t own = MAC_ADDR;
	uint32_t n;

	own_mac_load();
	if (q[0xE] == 0xFF) {
		os_memcpy(q + 0xE, (const uint8_t *)own, 6);
	} else {
		os_memcpy((uint8_t *)own, q + 0xE, 6);
		own_mac_load();
		for (n = 0; n < 6; n += 2)
			R16(CFG_ADDR + n) = R16(own + n);
		for (n = 0; n < 6; n += 2)
			R16(CFG_BSSID + n) = R16(own + n);
	}
	put16(q + 0x16, 3);
	put16(q + 0xC, 1);
	q[8] = 7;
	q[9] = os_two();
	put16(q + 0x14, R16(REGION_CODE));
	put32(q + 0x18, OS_FW_VERSION);	/* the stock: 9.3.2.12 */
	q[0x28] |= 1;
	put32(q + 0x1C, 0x2000);
	(void)os_beacon_memory_get();
	return HC_DATA;
}

/* 0x0004 SET_HW_SPEC, stock 0x381E8: six ring words (+0x28 to +0x34, +0x84, +0x88) to 0x2A7A0; the flags +0x78: bit 3 clear = the word BCN_SPREAD, bits 4 to 7 = the bytes
 * + 0x44 to + 0x47, bit 10 = the halfword + 0x20; then HW_SPEC_SET */
static uint32_t h_0004(uint8_t *q)
{
	uint32_t ring[6], n;

	for (n = 0; n < 4; n++)
		ring[n] = le32(q + 0x28 + 4 * n);
	ring[4] = le32(q + 0x84);
	ring[5] = le32(q + 0x88);
	(void)os_host_rings_set(ring);
	R32(BCN_SPREAD) = (q[0x78] >> 3 & 1) ^ 1;
	for (n = 0; n < 4; n++)
		R8(HOST_BEACONS + n) = q[0x78] >> (4 + n) & 1;
	R16(HOST_LIFETIME) = q[0x79] >> 2 & 1;
	R32(HW_SPEC_SET) = 1;
	return HC_DATA;
}

/* 0x001F TX_POWER, stock 0x36C7C: action (halfword +8) 3 = the power table in use to +0x12, 1 / 2 = the table +0x12 kept (0xF2DC) / used at once (0xF194); then the
 * gains are computed
 * again, also for the unknown actions.  While the byte CAL_BLOB_TYPE is set only the reading is accepted.  The stock also turns the band, channel and width into
 * arguments that none
 * of these functions reads: left out. */
static uint32_t h_001f(uint8_t *q)
{
	const uint32_t act = le16(q + 8);

	if (act == 3) {
		(void)os_code_table_get((uint32_t)(q + 0x12));
		return HC_DATA;
	}
	if (R8(CAL_BLOB_TYPE) != 0)
		return HC_FAIL;
	if (act == 1) {
		(void)os_code_table_ask(q + 0x12);
		(void)os_code_table_reset();
	} else if (act == 2) {
		(void)os_code_table_put(q + 0x12);
	}
	R32(CUR_FREQUENCY) = 0;
	(void)os_gain_sync(DEV_STATE, 0);
	return HC_DATA;
}

/* 0x0115 SET_EDCA, stock 0x372F8: the queue is the byte + 0x15, plus 1 (written back). Its windows (+ 0x10 the shortest, + 0xC the longest) go to the
 * registers and to EDCA; by the flags + 8, bit 1
 * = the longest burst (+ 0xA), bit 2 = the wait before the window (+ 0x14), to the registers too. */
static uint32_t h_0115(uint8_t *q)
{
	const uint32_t k = (uint8_t)(q[0x15] + 1), rec = EDCA + EDC_SIZE * k, what = le16(q + 8);

	q[0x15] = k;
	(void)os_cw_min_set(k, le32(q + 0x10));
	R32(rec + EDC_CW_MIN) = le32(q + 0x10);
	(void)os_cw_max_set(k, le32(q + 0xC));
	R32(rec + EDC_CW_MAX) = le32(q + 0xC);
	if (what & 2)
		R32(rec + EDC_TXOP) = le16(q + 0xA);
	if (what & 4) {
		(void)os_aifs_set(k, q[0x14]);
		R32(rec + EDC_AIFSN) = q[0x14];
	}
	return HC_OK;
}
