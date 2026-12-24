/* dma.c - descriptors handed to the DMA engines */
#include "map.h"
#include "records.h"
#include "firmware.h"

/* ---- the end of two copies (the empty buffers of the host, the frames received), and two table pickers, 0xEA6C and 0xE8E8 (a table address chosen by the
 * words +0xE8 / +0xEC of a state) */

/* stock 0x2D22C (d = the block, os_host_rx_pull): the empty buffers are here: the host is told that they are read, the block is dropped from the cache and
 * the sign of its number is right again: they can be taken (RO_POOL). Returns d. */
uint32_t os_host_rx_pulled(uint32_t d)
{
	uint32_t a8 = R32(d + HBLK_INDEX), m = 0u - R32(d + HBLK_COUNT), b = d + HBLK_SIZE, a;

	R32(REG_RX_TAIL) = a8;
	for (a = b & ~0x1Fu; a < b + (m << 3); a += 0x20)
		dc_inval(a);
	R32(d + HBLK_COUNT) = m;
	return d;
}

/* stock 0x2D388 (d = the block, os_host_rxdone_push): the frames received are in the memory of the host: it is told our index of the ring and interrupted,
 * COUNT_HOST_DONE grows by their number and the block is free again. Returns d. */
uint32_t os_host_rxdone_sent(uint32_t d)
{
	const uint32_t c = COUNT_HOST_DONE;
	uint64_t v;

	R32(REG_RXDONE_HEAD) = R32(d + HBLK_INDEX);
	R32(REG_HOST_IRQ) = 0x40000;
	v = (((uint64_t)R32(c + 4) << 32) | R32(c)) - (uint64_t)(int64_t)(int32_t)R32(d + HBLK_COUNT);
	R32(c) = (uint32_t)v;
	R32(c + 4) = (uint32_t)(v >> 32);
	R32(d + HBLK_COUNT) = 0;
	return d;
}

/* stock 0xEA6C (s = a state): a table address by the mode +0xEC, two sets as +0xE8 is set or not; 0 for another mode. */
uint32_t os_tab_pick_mode(uint32_t s)
{
	uint32_t m = R32(s + DEV_WIDTH);

	if (R32(s + DEV_BAND)) {
		switch (m) {
		case 4: return LIST_BAND5_80;
		case 0: return LIST_BAND5_20;
		case 1: return LIST_BAND5_40;
		case 2: return LIST_BAND5_10;
		case 3: return LIST_BAND5_5;
		}
		return 0;
	}
	switch (m) {
	case 0: return LIST_BAND2_20;
	case 1: return LIST_BAND2_40;
	case 2: return LIST_BAND2_10;
	case 3: return LIST_BAND2_5;
	}
	return 0;
}

/* stock 0xE8E8 (s as above): the same choice over other tables; mode 4 of the first set picks by the halfword +0xA. */
uint32_t os_tab_pick_half(uint32_t s)
{
	uint32_t m = R32(s + DEV_WIDTH);

	if (R32(s + DEV_BAND)) {
		switch (m) {
		case 5: return LIST_MODE5_160;
		case 4: return R16(s + DEV_REVISION) ? LIST_MODE5_80 : LIST_MODE5_80_REV0;
		case 1: return LIST_MODE5_40;
		case 0: return LIST_MODE5_20;
		case 2: return LIST_MODE5_10;
		case 3: return LIST_MODE5_5;
		}
		return 0;
	}
	if (m == 1)
		return LIST_MODE2_40;
	if (m == 0)
		return LIST_MODE2_20;
	return 0;
}

/* ---- 0xE060 (a 0x24-byte descriptor posted to the DMA engine SEC_REGS: scratch bytes taken from the entry, 0x24 bytes copied from the source to
 * the destination, the engine started, waited on, then its cache lines cleaned) */

uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_delay(uint32_t n);

/* stock 0xE060 (a = entry, b = destination, c = 16-byte scratch, d = mode): waits for bit 0 of REG_SEC_STATE to clear (a
 * dummy read of 0x9000A92C), writes 0x100000 to REG_SEC_START, copies the bytes a + 0x20..0x22 to the scratch c and posts
 * its words 0 and 1 (and, when d == 1, 2 and 3) to 0x9000A918 / 0x9000A91C (/ 0x9000A920 / 0x9000A924).  The 0x24 bytes
 * at a are copied to b (word by word when 0 < (b - a) >> 2 < 9, else os_memmove_lib).  The engine is programmed
 * (REG_SEC_MODE = 0, REG_SEC_FROM = a + 0x24, REG_SEC_TO = b + 0x24, REG_SEC_BYTES = halfword a - 8), started with
 * 0x100005 | d << 6, waited on after os_delay(0x14), 1 written to REG_SEC_ACK, then the cache lines of
 * b .. b + 0x24 cleaned.  Returns 0. */
uint32_t os_dma_post_long(uint8_t *a, uint8_t *b, uint8_t *c, uint32_t d)
{
	uint32_t s = (uint32_t)a, t = (uint32_t)b, u = (uint32_t)c, p;
	uint32_t hw;
	int32_t k;

	while (R32(REG_SEC_STATE) & 1)
		;
	(void)R32(SEC_REGS + 0x12C);
	R32(REG_SEC_START) = 0x100000;
	R8(u) = R8(s + HDR_SIZE);
	R8(u + 1) = R8(s + HDR_SIZE + 1);
	R8(u + 2) = R8(s + HDR_SIZE + 2);
	R32(SEC_REGS + 0x118) = R32(u);
	R32(SEC_REGS + 0x11C) = R32(u + 4);
	if (d == 1) {
		R32(SEC_REGS + 0x120) = R32(u + 8);
		R32(SEC_REGS + 0x124) = R32(u + 12);
	}
	k = (int32_t)(t - s) >> 2;
	hw = *(volatile uint16_t *)s;
	if (k > 0 && k < 9) {
		for (p = 0; p < 0x24; p += 4)
			R32(t + p) = R32(s + p);
	} else {
		os_memmove_lib(b, a, 0x24);
	}
	R32(REG_SEC_MODE) = 0;
	R32(REG_SEC_FROM) = s + 0x24;
	R32(REG_SEC_TO) = t + 0x24;
	R32(REG_SEC_BYTES) = hw - 8;
	R32(REG_SEC_START) = 0x100005 | (d << 6);
	os_delay(0x14);
	while (R32(REG_SEC_STATE) & 1)
		;
	R32(REG_SEC_ACK) = 1;
	os_delay(0x14);
	for (p = t & ~0x1FU; p < t + 0x24; p += 0x20)
		dc_clean(p);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	return 0;
}
/* ---- 0xD870 (a 0x20-byte entry copied to the destination and posted to the DMA engine SEC_REGS as a 0x20-byte descriptor whose address words are
 * picked from the entry by its flags; the engine started, waited on, the destination cache line(s) cleaned) */

/* little-endian word / halfword at an unaligned address */
static inline uint32_t le32(uint32_t p)
{
	return R8(p) | (uint32_t)R8(p + 1) << 8 | (uint32_t)R8(p + 2) << 16 | (uint32_t)R8(p + 3) << 24;
}

/* stock 0xD870 (e = the entry, dst = its copy, m = a 6-byte address, a = word for 0x9000A834, d = value shifted into
 * the control word REG_SEC_MODE): clears the engine words REG_SEC_MIC .. 0x9000A8A8, writes 0x100000 to REG_SEC_START and
 * reads three status words (0x9000A92C, A928, A930).  Writes e + 0x28, halfword(e) - 0x14 and dst + 0x20 to
 * REG_SEC_FROM / A83C / A840.  The 0x20 bytes at e are copied to dst (word by word when 0 < (dst - e) >> 2 < 8, else
 * os_memmove_lib).  The flags halfword at e + 2 (bit 8, bit 9) selects where two address pairs
 * (REG_SEC_SOURCE / A830 and A824 / A828) are taken from, the pair A810 / A814 is always e + 0xC, e + 0x10:
 *   bit 8 clear:          A82C = word e + 0x12, A830 = half e + 0x16, A824 = word e + 6, A828 = half e + 0xA
 *   bit 8 set, bit 9 clear: A82C = word e + 0xC, A830 = half e + 0x10, A824 = word e + 0x12, A828 = half e + 0x16
 *   both set:             A82C = word e + 0x1A, A830 = half e + 0x1E, A824 = word e + 0x12, A828 = half e + 0x16
 * Then A834 = a, A900 = 8, A81C = the word m, A820 = the half m + 4, A818 = 0x20 | d << 6, the cache lines of
 * dst .. dst + 0x20 are cleaned, A900 |= 0x130047, the status bit 0 of A934 is waited on, 1 is written to A950,
 * os_delay(0x14).  Returns 0. */
uint32_t os_dma_post_short(uint8_t *e, uint8_t *dst, uint8_t *m, uint32_t a, uint32_t d)
{
	uint32_t s = (uint32_t)e, t = (uint32_t)dst, u = (uint32_t)m;
	uint32_t hw, fl, v;
	int32_t k;
	volatile uint32_t i;

	hw = R16(s + HDR_BYTES);
	R32(REG_SEC_MIC) = 0;
	R32(SEC_REGS + 0x9C) = 0;
	R32(SEC_REGS + 0xA0) = 0;
	R32(SEC_REGS + 0xA4) = 0;
	R32(SEC_REGS + 0xA8) = 0;
	R32(REG_SEC_START) = 0x100000;
	(void)R32(SEC_REGS + 0x12C);
	(void)R32(SEC_REGS + 0x128);
	(void)R32(SEC_REGS + 0x130);
	R32(REG_SEC_FROM) = s + 0x28;
	R32(REG_SEC_BYTES) = hw - 0x14;
	R32(REG_SEC_TO) = t + 0x20;
	k = (int32_t)(t - s) >> 2;
	if (k > 0 && k < 8) {
		for (v = 0; v < 0x20; v += 4)
			R32(t + v) = R32(s + v);
	} else {
		os_memmove_lib(dst, e, 0x20);
	}
	fl = R16(s + HDR_CONTROL);
	if (!(fl & 0x100)) {
		R32(REG_SEC_SOURCE) = le32(s + HDR_ADDR3);
		R32(REG_SEC_SOURCE + 4) = R16(s + HDR_ADDR3_2);
		R32(REG_SEC_DEST) = le32(s + HDR_ADDR1);
		R32(REG_SEC_DEST + 4) = R16(s + HDR_ADDR1_2);
	} else if (!(fl & 0x200)) {
		R32(REG_SEC_SOURCE) = le32(s + HDR_ADDR2);
		R32(REG_SEC_SOURCE + 4) = R16(s + HDR_ADDR2_2);
		R32(REG_SEC_DEST) = le32(s + HDR_ADDR3);
		R32(REG_SEC_DEST + 4) = R16(s + HDR_ADDR3_2);
	} else {
		R32(REG_SEC_SOURCE) = le32(s + HDR_ADDR4);
		R32(REG_SEC_SOURCE + 4) = R16(s + HDR_ADDR4_2);
		R32(REG_SEC_DEST) = le32(s + HDR_ADDR3);
		R32(REG_SEC_DEST + 4) = R16(s + HDR_ADDR3_2);
	}
	R32(REG_SEC_ADDR2) = le32(s + HDR_ADDR2);
	R32(REG_SEC_ADDR2 + 4) = R16(s + HDR_ADDR2_2);
	R32(SEC_REGS + 0x34) = a;
	R32(REG_SEC_START) = 8;
	R32(REG_SEC_COUNT) = le32(u);
	R32(REG_SEC_COUNT + 4) = R8(u + 4) | (uint32_t)R8(u + 5) << 8;
	R32(REG_SEC_MODE) = 0x20 | d << 6;
	for (v = t & ~0x1FU; v < t + 0x20; v += 0x20)
		dc_clean(v);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	R32(REG_SEC_START) = 0x130047 | R32(REG_SEC_START);
	do {
		for (i = 2; i < 0x1E; i++)
			;
	} while (R32(REG_SEC_STATE) & 1);
	R32(REG_SEC_ACK) = 1;
	os_delay(0x14);
	return 0;
}
