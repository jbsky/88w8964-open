/* chan_common.h - what the setting of a channel (chan_tune.c) and its fine tuning (chan_tune.c) have in common */
#ifndef CHAN_COMMON_H
#define CHAN_COMMON_H

#define REG_BASE RADIO_REGS	/* register file written by the table: word at base + 4 * index */

uint32_t os_nearest(uint32_t x);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_reg_list_play(const uint16_t *p);

/* the channel of the request: from the frequency (which also sets the band) or from the channel word; stored in DEV_CHANNEL_SET */
static uint32_t pick_channel(uint32_t ctx)
{
	uint32_t chan;

	if (R32(ctx + DEV_FREQUENCY) == 0) {
		chan = R32(ctx + DEV_CHANNEL);
	} else {
		uint32_t f = R32(ctx + DEV_FREQUENCY);

		R32(ctx + DEV_BAND) = f >= 0x9C40;
		chan = os_nearest(f);
	}
	R32(ctx + DEV_CHANNEL_SET) = chan;
	return chan;
}

/* the (index, value) halfword pairs at p loaded in the register file when IO_WRITE_ON, up to the pair (0xFF, 0xFF) */
static void load_pairs(uint32_t p)
{
	if (R32(IO_WRITE_ON) == 0)
		return;
	for (;;) {
		uint32_t idx = R16(p), val = R16(p + 2);

		p += 4;
		if (idx == 0xFF && val == 0xFF)
			break;
		R32(REG_BASE + 4 * idx) = val;
	}
}

/* index 0..9 of the first frequency ladder, times 0x10 (the value of the register 0x78); 0 above the last step */
static uint32_t freq_step(uint32_t f)
{
	static const uint16_t top[10] = {0x5F64, 0x6108, 0xC288, 0xC670, 0xCA58, 0xCE40, 0xD2F0, 0xD8CC, 0xE09C, 0xE772};
	uint32_t i;

	for (i = 0; i < 10; i++)
		if (f <= top[i])
			return 0x10 * i;
	return 0;
}

/* synthesizer divider from the frequency f when the register 0x75 has bit 0 clear: f / 10 into 0x77 / 0x76, bit 1 of 0x75 set when the remainder is 5, then the mode in 0x15DC */
static void write_divider(uint32_t ctx, uint32_t f)
{
	uint32_t q = f / 10;

	os_reg_write(0x77, q & 0xFF);
	os_reg_write(0x76, (q >> 8) & 0xFF);
	if (f - 10 * q == 5)
		reg_rmw(0x75, ~0u, 2);
	else
		reg_rmw(0x75, ~2u, 0);
	os_reg_write(0x15DC, 2);
	if (R32(ctx + DEV_WIDTH) == 1)
		os_reg_write(0x15DC, 3);
	else if (R32(ctx + DEV_WIDTH) == 4)
		os_reg_write(0x15DC, 4);
	else if (R32(ctx + DEV_WIDTH) == 5)
		os_reg_write(0x15DC, 5);
	if (R32(WIDTH_5) != 0)
		os_reg_write(0x15DC, 0);
	else if (R32(WIDTH_10) != 0)
		os_reg_write(0x15DC, 1);
}

/* register lists by the band sl, the mode fp and the frequency f (band 1: by the frequency ladder LISTS_STEP5 + 0x1C * step) */
static void load_band_lists(uint32_t ctx, uint32_t sl, uint32_t fp, uint32_t f)
{
	static const uint16_t top[5] = {0xC670, 0xCFD0, 0xD610, 0xDF70, 0xE772};
	uint32_t i;

	if (sl == 1) {
		os_reg_list_play(PTR(LIST_BAND5));
		if (fp == 5)
			os_reg_list_play(PTR(R16(ctx + DEV_REVISION) >= 3 ? LIST_BAND5_160_REV3 : LIST_BAND5_160));
		else if (fp == 4)
			os_reg_list_play(PTR(LIST_BAND5_80));
		else if (fp == 1)
			os_reg_list_play(PTR(LIST_BAND5_40));
		for (i = 0; i < 5; i++) {
			if (f <= top[i]) {
				os_reg_list_play(PTR(LISTS_STEP5 + 0x1C * i));
				break;
			}
		}
	} else if (sl == 0) {
		os_reg_list_play(PTR(LIST_BAND2));
		if (fp == 1)
			os_reg_list_play(PTR(LIST_BAND2_40));
	}
}

#endif
