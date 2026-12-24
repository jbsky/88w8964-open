/* cmd_radio_channel.h - part of cmd_dispatch.c (host-command dispatcher 0x36454), included there and nowhere else: the first handlers: radio, RTS threshold, channel. */

/* 0x001C RADIO_CONTROL (stock 0x3777C): action 1 (set) only; the parameter 1 / 3 / 5 sets the word PREAMBLE_AUTO and the byte + 0x29, any other changes nothing */
static void hcmd_radio(const uint8_t *q)
{
	uint32_t v = le16(q + 10);

	if (le16(q + 8) != 1 || (v != 1 && v != 3 && v != 5))
		return;
	R32(PREAMBLE_AUTO) = v == 5;
	R8(PREAMBLE_SHORT) = v == 3;
}

/* 0x0113 RTS_THSD (stock 0x37750): the length from which the frames are protected; 0 only clears RTS_ALLOWED */
static void hcmd_rts(const uint8_t *q)
{
	uint32_t v = le16(q + 10);

	if (v == 0) {
		R32(RTS_ALLOWED) = 0;
		return;
	}
	R32(RTS_THRESHOLD) = v;
	R16(RTS_LENGTH) = v;
}

/* 0x010A SET_RF_CHANNEL (stock 0x37984): action at + 8 (1 = set, else nothing), channel at + 10, flags (little endian) at + 11: bit 0 / bit 2 = the band
 * (CUR_BAND 0 / 1), bits 6-10 = the width (1, 2, 5, 6, 8, else the default one), bits 11-13 = CUR_PRIMARY_POS (CUR_SECOND_ABOVE = bit 11 clear). With
 * RADIO_RUNNING, the transmitter is drained (QUEUES_SWITCHED falls to 0 within 11 sleeps of one tick, else COUNT_CMD_CHANNEL counts), the receiver is stopped and
 * the channel changes (os_chan_switch). */
static void hcmd_channel(const uint8_t *q)
{
	uint32_t f, m, old;
	int32_t n;

	if (le16(q + 8) != 1)
		return;
	f = le16(q + 11);
	if (f & 1)
		R32(CUR_BAND) = 0;
	else if (f & 4)
		R32(CUR_BAND) = 1;
	R32(CUR_PRIMARY_POS) = f >> 11 & 7;
	R32(CUR_SECOND_ABOVE) = !(f & 0x800);
	switch (f >> 6 & 0x1F) {
	case 8:
		m = 4;
		R32(CUR_WIDTH) = 3;
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_PRIMARY_POS) = 0;
		break;
	case 1:
		m = 3;
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_WIDTH) = 2;
		R32(CUR_PRIMARY_POS) = 0;
		break;
	case 2:
		m = 0;
		R32(CUR_WIDTH) = 0;
		R32(CUR_SECOND_ABOVE) = 0;
		R32(CUR_PRIMARY_POS) = 0;
		break;
	case 5:
		m = 6;
		R32(CUR_WIDTH) = 4;
		break;
	case 6:
		m = 7;
		R32(CUR_WIDTH) = 5;
		break;
	default:
		R32(CUR_WIDTH) = 1;
		m = f & 0x3800 ? 2 : 1;
		R32(CUR_SECOND_ABOVE) = m == 1;
		break;
	}
	R32(CUR_CHANNEL) = q[10];
	R16(CFG_CHANNEL) = q[10];
	R8(CFG_WIDTH) = m;
	R16(CFG_FLAGS) = 0x80;
	R32(CUR_FREQUENCY) = 0;
	if (R32(RADIO_RUNNING) != 0) {
		old = R32(REG_CTRL_BAND);
		(void)os_queues_enabled_set(0);
		R32(REG_CTRL_BAND) = R32(REG_CTRL_BAND) & 0xF557FFFF;
		R32(REG_CTRL_BAND) = R32(REG_CTRL_BAND) | 0x15570000;
		for (n = 10;; n--) {
			(void)TX1(ROM_THREAD_SLEEP)(1);
			if (R16(QUEUES_SWITCHED) == 0 || n == 0)
				break;
		}
		if (n == 0)
			R32(COUNT_CMD_CHANNEL) = R32(COUNT_CMD_CHANNEL) + 1;
		R32(REG_CTRL_BAND) = old;
		(void)os_beacons_hold();
		(void)os_rx_enable(0);
		(void)os_state_wait();
		R32(RX_CTL_KEPT) = R32(REG_RX_ENABLE);
		R32(REG_RX_ENABLE) = R32(REG_RX_ENABLE) & ~3u;
		(void)os_state_wait();
		(void)os_channel_note(R16(CFG_CHANNEL), R8(CFG_WIDTH), R16(CFG_FLAGS));
		(void)os_chan_switch(R32(CUR_CHANNEL));
		(void)os_rx_enable(1);
		R32(REG_RX_ENABLE) = R32(RX_CTL_KEPT);
		(void)os_beacons_release();
		(void)os_spectral_channel_note();
		(void)os_queues_enabled_set(0x7F);
	}
	(void)os_answer_rates_read();
}
