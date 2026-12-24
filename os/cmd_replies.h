/* cmd_replies.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: the last handlers and the replies that are not one of the
 * three common ones.  With them no code goes back to the stock body. */

/* 0x0120 DETECT_RADAR, stock 0x368E4: action (halfword + 8) 0 = the detection ends, 2 = the same once the receiver is put back, 1 = the receiver is set for
 * the detection and the timer runs for the halfword + 0xA, 3 = only the timer; any other = nothing. RADAR_CHECK says that it runs. */
static uint32_t h_0120(uint8_t *q)
{
	const uint32_t st = DEV_STATE, act = le16(q + 8);
	uint32_t units, n;

	switch (act) {
	case 1:
		R32(RADAR_CHECK) = 1;
		(void)os_gain_sync(st, 0);
		R32(REG_TX_CTRL) = R32(REG_TX_CTRL) & ~0x10000u;
		R32(REG_RADIO_CTRL) = R32(REG_RADIO_CTRL) | 4;
		(void)os_timer_run(0);
		R32(REG_CTRL) = R32(REG_CTRL) | 0x30;
		(void)os_radar_start(R32(REGION_CODE), le16(q + 0xA), st);
		return HC_OK;
	case 3:
		(void)os_radar_start(R32(REGION_CODE), le16(q + 0xA), st);
		R32(RADAR_CHECK) = 1;
		break;
	case 2:
		R32(REG_TX_CTRL) = R32(REG_TX_CTRL) | 0x10000;
		(void)os_timer_run(1);
		R32(REG_CTRL) = R32(REG_CTRL) & ~0x30u;
		R32(REG_RADIO_CTRL) = R32(REG_RADIO_CTRL) & ~4u;
		(void)os_rx_enable(1);
		/* fall through */
	case 0:
		units = UNITS();
		R32(RADAR_CHECK) = 0;
		R8(SPEC_CENTER) = 0;
		(void)os_radar_stop();
		for (n = 0; n < 16; n++)
			if (units >> n & 1)
				(void)os_beacon_now(n);
		break;
	default:
		return HC_OK;
	}
	(void)os_gain_sync(st, 0);
	return HC_OK;
}

/* 0x1100 BSS_START, stock 0x3700C: bit 0 of the word + 8 = the interface q[5] starts (its beacons, those of the interfaces that are off, its unit, the
 * receiver, the four queues) or stops (0x28DD4 run by the worker). after_reply() does the rest. */
static uint32_t h_1100(uint8_t *q)
{
	const uint32_t n = q[5];
	uint32_t i;

	R32(RADIO_RUNNING) = 1;
	if ((q[8] & 1) == 0) {
		os_bcn_clear(n);
		(void)os_rpc_call(AT_IFACE_QUEUES_EMPTY, n);
		(void)os_iface_off(n);
		if (os_reg_popcount() == 0)
			(void)os_timer_run(0);
		return HC_OK;
	}
	(void)os_bss_rates_load((const uint8_t *)BSS_PARAMS(n));
	if (n < 16) {
		os_beacon_build(n, BSS_PARAMS(n));
		for (i = 0; i < 16; i++)
			if ((R8(BSS_ON + i) & 1) == 0)
				os_beacon_build(i, BSS_PARAMS(n));
		R32(MAC_REGS + 0x80C) = R32(MAC_REGS + 0x80C) & ~0x100u;
		(void)os_bss_dtim_set(n, R8(BSS_PARAMS(n) + APB_DTIM_PERIOD));
		(void)os_own_addr_put(0, (const uint8_t *)BSS_PARAMS(n), 0, n);
		(void)os_iface_on(n);
		(void)os_timer_run(1);
		(void)os_irq_mask_a_set(IRQ_A_BEACON_SENT, 1);
		R8(BSS_AMSDU + n) = q[0xC];
	}
	if (R32(BF_ON) != 0)
		os_bank_write(0x4DF, 0xFF);
	R32(REG_TX_CTRL) = 0x14000;
	R32(REG_IRQ_MASK_A) = R32(REG_IRQ_MASK_A) | 2;
	if (R8(STA_TABLES_MADE) == 0) {
		R8(STA_TABLES_MADE) = 1;
		(void)os_sta_tab_init(0);
	}
	os_addr_slot(n, (volatile const uint16_t *)BSS_PARAMS(n));
	for (i = 1; i < 5; i++) {
		(void)os_cw_min_set(i, R32(EDCA + EDC_SIZE * i + EDC_CW_MIN));
		(void)os_cw_max_set(i, R32(EDCA + EDC_SIZE * i + EDC_CW_MAX));
		(void)os_aifs_set(i, R32(EDCA + EDC_SIZE * i + EDC_AIFSN));
	}
	return HC_OK;
}

/* 0x11A0, not in the stock: the beacon of the interface q[5] is the frame the host built (os/bcn_host.c) */
static uint32_t h_11a0(uint8_t *q)
{
	return os_bcn_set(q) ? HC_OK : HC_FAIL;
}

static void after_1100(void)
{
	R32(REG_BF_CTRL) = R32(REG_BF_CTRL) | 0x7B;
	R32(REG_BF_CTRL) = R32(REG_BF_CTRL) & ~0x80u;
	R32(MAC_REGS + 0x1704) = R32(MAC_REGS + 0x1704) | 2;
	R32(MAC_REGS + 0x15B0) = 0xFF;
}

/* 0x1101 AP_BEACON, stock 0x36EDC: the data of the command become the beacon record of the interface q[5]; after_reply() does the rest */
static uint32_t h_1101(uint8_t *q)
{
	const uint32_t n = q[5];

	os_memcpy((uint8_t *)BSS_PARAMS(n), q + 8, APB_SIZE);
	return HC_LOAD;
}

/* the beacons of the interface changed (BCN_CHANGED); the interface 0 with another address than ours gives it to us: MAC_ADDR, BOARD_ADDR, CFG_ADDR and
 * CFG_BSSID */
static void after_1101(const uint8_t *q)
{
	const uint32_t own = MAC_ADDR, n = q[5], rec = BSS_PARAMS(n);
	uint32_t i;

	R32(BCN_CHANGED + 4 * n) = rec;
	if (os_memcmp_i8((const uint8_t *)own, (const uint8_t *)rec, 6) == 0 || n != 0)
		return;
	os_memcpy((uint8_t *)own, (const uint8_t *)rec, 6);
	for (i = 0; i < 6; i += 2)
		R16(BOARD_ADDR + i) = R16(rec + i);
	for (i = 0; i < 6; i += 2)
		R16(CFG_ADDR + i) = R16(own + i);
	for (i = 0; i < 6; i += 2)
		R16(CFG_BSSID + i) = R16(own + i);
}

/* 0x1121 SWITCH_CHAN, stock 0x36A10: the switch is announced on every active interface: channel (word +8), mode (+0xC), count (+0x10), then the width and the place of the primary
 * channel from the halfword +0x14 and the word +0x18.  Of each word only the low byte counts. */
static uint32_t h_1121(uint8_t *q)
{
	const uint32_t units = UNITS();
	uint8_t el[5] = { 0, 0, q[0xC], q[8], q[0x10] };
	uint32_t n, f = le16(q + 0x14);

	R8(CSA_ONLY_SAID) = q[0x1C];
	for (n = 0; n < 16; n++)
		if (units >> n & 1)
			(void)os_csa_announce(n, el, f >> 6 & 31, f >> 11 & 7, q[0x18]);
	return HC_OK;
}

/* 0x1178, stock 0x385BC: nothing is left of what it did here (0xD480831C is an empty function), only the worker's version 0x359F0 */
static uint32_t h_1178(uint8_t *q)
{
	return deferred() != 0 ? post(AT_CMD_1178, q) : HC_DATA;
}

/* 0x1179, stock 0x38964: the same as os_cmd_channel_info, at once */
static uint32_t h_1179(uint8_t *q)
{
	if (deferred() != 0)
		return post(AT_CMD_CHANNEL_INFO, q);
	if (q[8] != 0) {
		R16(CFG_CHANNEL) = le16(q + 9);
		R8(CFG_WIDTH) = q[0xB];
		R32(RX_ANTENNAS) = q[0xC];
		R32(TX_ANTENNAS) = q[0xD];
		os_memcpy((uint8_t *)(CFG_ADDR), q + 0x2A, 6);
	}
	R8(CFG_START_4A) = q[0x30];
	os_memcpy((uint8_t *)CFG_HT_CAPS, q + 0xE, 0x1C);
	return HC_DATA;
}

/* 0x1202 CORE_DUMP_DIAG, stock 0x38C3C: no reply when the halfword +8 is 0, else after_reply() stops everything */
static uint32_t h_1202(uint8_t *q)
{
	return le16(q + 8) != 0 ? HC_OK : HC_NONE;
}

/* IRQ and FIQ off for good, a mark in the trace ring (the string is ours: its address is what the stock logs), then the dump of the registers by the stock vector code 0x16C */
static void after_1202(void)
{
	uint32_t s;

	__asm__ volatile("mrs %0, cpsr\n\torr %0, %0, #0xc0\n\tmsr cpsr_c, %0" : "=r"(s) : : "memory");
	(void)os_trace((uint32_t)"B0B0", 0xFEEDB0B0);
	(void)STOCK(AT_GIVE_UP, uint32_t (*)(void))();
}

/* stock 0x3688C: a code that nobody handles */
static uint32_t h_unknown(uint8_t *q)
{
	(void)q;
	return HC_UNKNOWN;
}

/* bit 15 of the code set, result, then len bytes to the host in one push, where the common replies make two */
static void reply_once(uint32_t host, uint8_t *q, uint32_t result, uint32_t len)
{
	put16(q, le16(q) | 0x8000);
	put16(q + 6, result);
	(void)os_chan_cmd_bank0(3, host, (uint32_t)q, len, 2);
}

/* stock 0x3688C: result 2, pushed only to an address out of the first 64 KB */
static void reply_unknown(uint32_t host, uint8_t *q)
{
	if (host < 0x10000) {
		put16(q, le16(q) | 0x8000);
		put16(q + 6, 2);
		return;
	}
	reply_once(host, q, 2, 8);
}

/* what three commands still do once the host has its answer */
static void after_reply(uint32_t code, uint32_t kind, const uint8_t *q)
{
	if (code == 0x1100)
		after_1100();
	else if (code == 0x1101)
		after_1101(q);
	else if (code == 0x1202 && kind == HC_OK)
		after_1202();
}
