/* cmd_registers.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: registers of the MAC, the baseband, the RF part and the converters; memory, antennas. */

/* 0x0019, stock 0x37D5C: the register 0x80000000 + the halfword +10: action (halfword +8) 0 = read into +12, else written from +12 */
static uint32_t h_0019(uint8_t *q)
{
	const uint32_t rg = 0x80000000 | le16(q + 10);

	if (le16(q + 8) == 0)
		put32(q + 12, R32(rg));
	else
		R32(rg) = le32(q + 12);
	return HC_DATA;
}

/* 0x001A BBP_REG, stock 0x37F58: the same for a byte of the baseband bank */
static uint32_t h_001a(uint8_t *q)
{
	if (le16(q + 8) == 0)
		q[12] = os_bank_read(le16(q + 10));
	else
		os_bank_write(le16(q + 10), q[12]);
	return HC_DATA;
}

/* 0x001B RF_REG, stock 0x3800C: the same for a radio register */
static uint32_t h_001b(uint8_t *q)
{
	if (le16(q + 8) == 0)
		q[12] = os_reg_read(le16(q + 10));
	else
		(void)os_reg_write(le16(q + 10), q[12]);
	return HC_DATA;
}

/* 0x1157 CAU_REG, stock 0x37FAC: the same for a register behind the port PORT_REGS */
static uint32_t h_1157(uint8_t *q)
{
	if (le16(q + 8) == 0)
		q[12] = os_hw_xfer_byte(le16(q + 10));
	else
		(void)os_hw_put(le16(q + 10), q[12]);
	return HC_DATA;
}

/* 0x001D MEM_ADDR_ACCESS, stock 0x37DE8: action (halfword +14) 0 = the words (their number +12, 64 at most) from the address +8 to +16, 1 = the word +16 to the address,
 * 2 = 256 bytes from the address, 3 = the addresses of the two blocks DP_STATS and DP_STATE.  The address is not checked, as in stock. */
static uint32_t h_001d(uint8_t *q)
{
	const uint32_t a = le32(q + 8), cnt = le16(q + 12);
	uint32_t n;

	switch (le16(q + 14)) {
	case 0:
		if (cnt > 0x40)
			break;
		for (n = 0; n < cnt; n++)
			put32(q + 16 + 4 * n, R32(a + 4 * n));
		break;
	case 1:
		R32(a) = le32(q + 16);
		break;
	case 2:
		os_memcpy(q + 16, (const uint8_t *)a, 0x100);
		break;
	case 3:
		put32(q + 16, DP_STATS);
		put32(q + 24, DP_STATE);
		break;
	}
	return HC_DATA;
}

/* 0x0020 RF_ANTENNA, stock 0x38290: action (halfword +8) 1 = the receive antennas +10 (0xFFFF = no change), 2 = the transmit ones, 3 = the bytes +10 / +11 kept in
 * CHAINS_CHOSEN / CHAINS_CHOICE,
 * 4 / 8 = the byte ANTENNAS_READ_1 / ANTENNAS_READ read back, plus one, 0xFFFF when it is above 1 */
static uint32_t h_0020(uint8_t *q)
{
	const uint32_t st = DEV_STATE, sel = ANTENNAS_READ;
	uint32_t v = le16(q + 10), act = le16(q + 8), old;

	switch (act) {
	case 1:
		if (v == 0xFFFF)
			break;
		R8(sel) = 0;
		old = R32(RX_ANTENNAS_WANTED);
		R8(ANTENNAS_READ_1) = old == 2 ? 0 : old;
		R32(RX_ANTENNAS_WANTED) = v;
		R8(ANTENNAS_KEPT) = v;
		R32(RX_ANTENNAS) = v;
		(void)os_gain_sync(st, 0);
		break;
	case 2:
		(void)os_tried_rates_chains(v);
		(void)os_rate_chains_set(os_tx_chains());
		R32(TX_ANTENNAS) = os_tx_chains() & 0xF;
		break;
	case 3:
		R32(CHAINS_CHOSEN) = v & 0xFF;
		R32(CHAINS_CHOICE) = v >> 8;
		break;
	case 4:
	case 8:
		v = R8(act == 4 ? ANTENNAS_READ_1 : sel);
		put16(q + 10, v < 2 ? v + 1 : 0xFFFF);
		break;
	}
	return HC_DATA;
}

/* 0x1155 SET_BFTYPE, stock 0x3865C: action (word + 8) 0 = BF_TYPE is read into + 12, 1 = set from + 12; the types 5, 6 and 7 (kept as 6) also set BF_ON (0,
 * 1, 1) and bit 2 of the register REG_BF_CTRL (0, 1, 0) */
static uint32_t h_1155(uint8_t *q)
{
	const uint32_t kept = BF_TYPE, on = BF_ON, rg = REG_BF_CTRL;
	uint32_t act = le32(q + 8), v = le32(q + 12);

	if (act == 0)
		put32(q + 12, R32(kept));
	if (act != 1)
		return HC_DATA;
	R32(kept) = v;
	if (v < 5 || v > 7)
		return HC_DATA;
	R32(on) = v != 5;
	if (v == 7)
		R32(kept) = 6;
	R32(rg) = v == 6 ? R32(rg) | 4 : R32(rg) & ~4u;
	return HC_DATA;
}

/* an answer cut to its first 12 bytes; the result 1 put at +6 is cleared again by the reply (0x36304), as in stock */
static uint32_t short_reply(uint8_t *q)
{
	put16(q + 6, 1);
	put16(q + 2, 12);
	return HC_DATA;
}

/* 0x118A GET_FW_REGION_CODE_SC4, stock 0x38E9C: status +8 (1 = the byte CAL_BLOB_TYPE is clear, no table), the region code at +12 */
static uint32_t h_118a(uint8_t *q)
{
	if (R8(CAL_BLOB_TYPE) == 0) {
		put32(q + 8, 1);
		return short_reply(q);
	}
	put32(q + 12, R32(REGION_CODE));
	put32(q + 8, 0);
	return HC_DATA;
}

/* 0x118B GET_DEVICE_PWR_TBL_SC4, stock 0x38FC4: the record number +12 (76 bytes, not checked against the count, as in stock) of the power table *CAL_LIMIT at +16,
 * the bytes
 * + 4 and + 7 (the count) of the table at +10 / +11; status +8 as for 0x118A */
static uint32_t h_118b(uint8_t *q)
{
	const uint32_t t = R32(CAL_BLOB_BUF);

	if (R8(CAL_BLOB_TYPE) == 0) {
		put16(q + 8, 1);
		return short_reply(q);
	}
	q[10] = R8(t + 4);
	q[11] = R8(t + 7);
	os_memcpy(q + 16, (const uint8_t *)(t + 8 + 76 * le32(q + 12)), 76);
	put16(q + 8, 0);
	return HC_DATA;
}

/* 0x1192 and 0x1193: a block of bytes kept for the host: its type, the bytes at HOST_BLOCK; the types 9, 10 (and 15 for the write) are settings of the firmware */
enum { BLK_TYPE = HOST_BLOCK_TYPE, BLK_DATA = HOST_BLOCK, SET_9 = TEMP_FLAGS, SET_10 = SETTING_10, SET_15 = RTS_RATE_GIVEN };

/* 0x1192, stock 0x38A1C: read the type +8: the length at +10, the bytes from +12 on.  Type 12 = five counters and the mark 0xDEADBEEF; any other = the kept block and its type. */
static uint32_t h_1192(uint8_t *q)
{
	const uint32_t g = DP_STATE;
	uint32_t p, n = 0x40;

	switch (le16(q + 8)) {
	case 9:
		q[12] = R8(SET_9);
		n = 1;
		break;
	case 10:
		q[12] = R8(SET_10);
		n = 1;
		break;
	case 12:
		p = R32(BSS_TABLE);
		put32(q + 12, R8(R32(p + 0x1C) + 0x10E));
		put32(q + 16, R16(g + 0x634));
		put32(q + 20, R16(p + 0x28));
		put32(q + 24, R32(TX_HELD_FRAMES));
		put32(q + 28, R32(COUNT_QUEUE_FULL));
		put32(q + 44, 0xDEADBEEF);
		break;
	default:
		put16(q + 8, R16(BLK_TYPE));
		os_memcpy(q + 12, (const uint8_t *)BLK_DATA, 0x40);
		break;
	}
	put16(q + 10, n);
	return HC_DATA;
}

/* 0x1193, stock 0x38AFC: write: the type +8, the length +10 (not checked, as in stock), the bytes from +12 on */
static uint32_t h_1193(uint8_t *q)
{
	uint32_t type = le16(q + 8);

	R16(BLK_TYPE) = type;
	os_memcpy((uint8_t *)BLK_DATA, q + 12, le16(q + 10));
	if (type == 9)
		R8(SET_9) = q[12];
	else if (type == 10)
		R32(SET_10) = q[12];
	else if (type == 15)
		R32(SET_15) = q[12];
	return HC_DATA;
}

/* 0x1194, stock 0x38C94: the length +16 (512 at most) of the serial flash, from 0x2700 + the word +12 on, read to +20; only the action (halfword +8) 0.  Status at +10: 0, 2 = too
 * long, 3 = unknown action, 4 = the read failed. */
static uint32_t h_1194(uint8_t *q)
{
	uint32_t n = le32(q + 16), err = 0;

	if (n > 0x200)
		err = 2;
	else if (le16(q + 8) != 0)
		err = 3;
	else if (os_spi_read(le32(q + 12) + 0x2700, (uint32_t)(q + 20), n) != 0)
		err = 4;
	put16(q + 10, err);
	return err != 0 ? short_reply(q) : HC_DATA;
}
