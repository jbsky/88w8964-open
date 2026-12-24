/* cfg_flash.c - configuration records read from the flash */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* ---- the loaders of the flash configuration records */

uint32_t os_alloc_pool1(uint32_t size, uint32_t align);
uint32_t os_flash_read_word(uint32_t a);

/* the record state at CHAN_BYTES */

/* blob layout: byte 0 type (1 or 3), 1 checksum, 2 and 3 header bytes (3 = number of records); the records follow from byte 4, each
 * starting with its id, its 16-bit length (which counts the 4 bytes of the record header) and a byte used as a limit */
#define BLOB_SIZE 0x11D8
#define TAG_MAX 0x3C		/* a wanted record whose byte 3 is not below this is ignored */

/* copy the n bytes (multiple of 4) at flash address src to the buffer at dst, one word at a time */
static void blob_read(uint32_t dst, uint32_t src, uint32_t n)
{
	uint32_t o = 0;

	do {
		R32(dst + o) = os_flash_read_word(src + o);
		o += 4;
	} while (o < n);
}

/* stock 0xD48019B4: load the blob at flash address src into the buffer (allocated at the first call), check it and pick the wanted record.
 * a and c are not read; ctx is the caller's context.  The record sizes are added up (the type, bytes 2 and 3 and every record, byte 3 = count);
 * the wanted record is the last one whose id equals the word ctx[0xF8]; when its byte 3 is below 0x3C it is read again to the buffer, and
 * with the checksum byte equal to 1 - sum the record type is kept in the state byte 3 (cleared again unless ctx[0xF8] is 0x10, 0x20 or 0x30).
 * Returns 1 when the buffer cannot be allocated, 2 for a type other than 1 and 3, else 0. */
uint32_t os_blob_load_flash(uint32_t a, uint32_t src, uint32_t c, uint32_t ctx) __attribute__((noinline));
uint32_t os_blob_load_flash(uint32_t a, uint32_t src, uint32_t c, uint32_t ctx)
{
	uint32_t buf = R32(CAL_BLOB_BUF);
	uint32_t type, count, k, len, j, pos, sum;
	uint32_t found = 0, tag = 0;

	if (buf == 0) {
		buf = os_alloc_pool1(BLOB_SIZE, 4);
		R32(CAL_BLOB_BUF) = buf;
		if (buf == 0)
			return 1;
	}
	blob_read(buf, src, BLOB_SIZE);
	type = R8(buf);
	if (type != 1 && type != 3)
		return 2;
	count = R8(buf + 3);
	sum = type + R8(buf + 2) + count;
	if (count == 0)
		return 0;
	pos = src + 4;
	for (k = 0; k < count; k++) {
		len = R8(buf + 5) | R8(buf + 6) << 8;
		for (j = 0; j < len; j++)
			sum += R8(buf + 4 + j);
		if (R8(buf + 4) == R32(ctx + DEV_REGION)) {
			found = pos;
			tag = R8(buf + 7);
		}
		pos += len;
		blob_read(buf + 4, pos, BLOB_SIZE - 4);
	}
	if (found == 0 || tag >= TAG_MAX)
		return 0;
	blob_read(buf + 4, found, BLOB_SIZE - 4);
	if (((1 - sum) & 0xFF) != R8(buf + 1))
		return 0;
	R8(CAL_BLOB_TYPE) = R8(buf);
	{
		uint32_t id = R32(ctx + DEV_REGION);

		if (id != 0x10 && id != 0x20 && id != 0x30)
			R8(CAL_BLOB_TYPE) = 0;
	}
	return 0;
}

uint32_t os_sum_is1(const uint8_t *p, int32_t n);
uint32_t os_band_slot_set(uint32_t idx, const uint8_t *val);
uint32_t os_rec_get(uint32_t i, uint32_t d, uint32_t n);
uint32_t os_slot_enter_table(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);

/* the rate table loader */
#define RATE_BUF 0xD480EF4C	/* the table is read here (static buffer of the D48 image) */
#define RATE_SIZE 0x80C
#define ST_LIMIT16 0x04
#define RATE_LEN 2		/* buffer bytes 2, 3: size of the table (little endian); the checksummed length is capped at RATE_SIZE */
#define RATE_NODE 8		/* buffer byte 8: low nibble = node number */
#define RATE_COUNT 9		/* buffer byte 9: number of entries */
#define RATE_SLOT 0x0A		/* buffer byte 0xA: value of the two slots */
#define RATE_ENT 0x0C		/* entries from byte 0xC, 8 bytes each: +0 four bytes passed on, +4 flags, +6 code, +7 class (top two bits) */

/* the limit of a rate code x (entry byte 6) for the class cls = byte 7 >> 6 */
static inline uint32_t rate_limit(uint32_t x, uint32_t cls)
{
	if (x == 0xE)
		return 0x96E;
	if (x < 0xE && cls == 0)
		return 0x967;
	if (x < 0xB6)
		return 0x1388;
	if (x - 0xC9 <= 9)
		return 0xF61;
	if (x - 0xD3 <= 8)
		return 0xF32;
	if (x - 0xDC <= 6)
		return 0xF0A;
	return 0xFA0;
}

/* stock 0xD4800E30: read the 0x80C-byte table at the flash address src into the buffer 0xD480EF4C and, when its checksum holds (the sum of
 * the first min(size, 0x80C) bytes is 1), register it: the two slots from the byte at 0xA, then every entry (8 bytes from 0xC): the code x
 * gives the value 5 * x + rate_limit(), which is looked up among the seven records of the node (the first whose halfword bounds hold it, else
 * 0xFF), and the entry goes to the slot service with its bit fields.  The state bytes 1 / 2 record entries of class 1 / class 0.
 * Returns 1 when the table is good, else 0.  a is not read.  The entry index is a byte, as in the stock: with 255 entries the loop never ends. */
uint32_t os_rate_load(uint32_t a, uint32_t src)
{
	uint32_t o, size, n, x, v, b4, p;
	uint8_t i, j;
	volatile uint8_t rec[0x13];	/* the record the service fills in */

	os_memset_lib((uint8_t *)RATE_BUF, RATE_SIZE, 0);
	for (o = 0; o < RATE_SIZE; o += 4)
		R32(RATE_BUF + o) = os_flash_read_word(src + o);
	R32(CAL_RATE_BUF) = RATE_BUF;
	size = R8(RATE_BUF + RATE_LEN) | R8(RATE_BUF + RATE_LEN + 1) << 8;
	if (!os_sum_is1((const uint8_t *)RATE_BUF, size >= RATE_SIZE ? RATE_SIZE : size))
		return 0;
	os_band_slot_set(1, (const uint8_t *)(RATE_BUF + RATE_SLOT));
	os_band_slot_set(0, (const uint8_t *)(RATE_BUF + RATE_SLOT));
	for (i = 0; i < R8(RATE_BUF + RATE_COUNT); i++) {
		p = RATE_BUF + RATE_ENT + 8 * i;
		n = R8(RATE_BUF + RATE_NODE) & 0xF;
		b4 = R8(p + 4);
		x = R8(p + 6);
		R32(CAL_RATE_CODE) = x;
		v = 5 * x + rate_limit(x, R8(p + 7) >> 6);
		R32(CAL_LIMIT) = v;
		R16(CHAN_BYTES + ST_LIMIT16) = v;
		for (j = 0; j < 7; j++) {
			if (os_rec_get(j, (uint32_t)(uintptr_t)rec, n) == 0)
				continue;
			if ((rec[0] | rec[1] << 8) > v || v > (rec[2] | rec[3] << 8))
				continue;
			break;
		}
		if (j == 7)
			j = 0xFF;
		os_slot_enter_table(j, R8(p + 6) | (R8(p + 7) & 3) << 8, p, R8(RATE_BUF + RATE_NODE) & 0xF, ((b4 >> 3 & 7) - 1) & 0xFF, b4 >> 6);
		if (R8(p + 7) >> 6 == 1)
			R8(CAL_CLASS1_LOADED) = 1;
		else if ((R8(p + 7) & 0xC0) == 0)
			R8(CAL_CLASS0_LOADED) = 1;
	}
	return 1;
}

uint32_t os_rec_put(uint32_t i, uint32_t s, uint32_t n);
uint32_t os_crystal_slot_set(uint32_t idx, const uint8_t *val);
uint32_t os_cfg_walk(uint32_t ctx, uint32_t start) __attribute__((noinline));
uint32_t os_cell_put_96(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c);
uint32_t os_cell_put_a(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c, uint32_t d);
uint32_t os_cell_put_b(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c, uint32_t d);
uint32_t os_cell_put_16(uint32_t a, const uint32_t *p, uint32_t b);
uint32_t os_cell_put_64(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c);
uint32_t os_cell_put_32(uint32_t a, const uint32_t *p, uint32_t b);
uint32_t os_cell_put_64_ext(uint32_t a, const uint32_t *p, uint32_t b, uint32_t c, const uint8_t *e5, const uint8_t *e6);

/* the boot-time reader of the flash configuration */
#define FLASH_MAC_LO 0x0C	/* flash words: the station address, low and high part */
#define FLASH_MAC_HI 0x10
#define FLASH_MAGIC 0x00	/* flash word 0: the magic "X038" */
#define FLASH_BLOB 0x2C		/* flash word: address of the blob read by 0xD48019B4 (0 or -1: none) */
#define FLASH_BLOB_ID 0x28	/* flash word: its low halfword is passed on to it */
#define FLASH_HDR 0x4C		/* flash word: address of the header block (eight words) */
#define MAGIC_X038 0x38333058u
#define MAC_DEFAULT 0x2435000u	/* address used when the flash holds none */
#define MAC_HI_ERR 0x1FE	/* value of REG_MAC_HI when the header is bad */

/* the seven node records written at start: record index, lower and upper bound; each is stored for the four nodes 0..3 */
static const struct { uint16_t lo, hi; uint8_t idx; } NODE_RANGES[] = {
	{0x960, 0x9BA, 0}, {0x1324, 0x13D8, 2}, {0x143C, 0x14C8, 3}, {0x157C, 0x1658, 4}, {0x1671, 0x1711, 5}, {0x14DC, 0x1568, 6},
};

/* a header that is missing or of an unknown kind: the station address registers are left at the defaults; returns 0 */
static uint32_t header_error(void)
{
	R32(REG_OWN_ADDR) = MAC_DEFAULT;
	R32(REG_OWN_ADDR_2) = MAC_HI_ERR;
	return 0;
}

/* stock 0xD4801CD0: boot-time reader of the flash configuration.  Starts the stock reset 0x11D60, clears the header copy, reads the station
 * address from flash words 0x0C / 0x10 (blank or zero: 0x2435000 and the low half of register CLOCK_US) into the context ctx (halfwords 0x22,
 * 0x24, 0x26), stores the six default node records, then checks the magic "X038" and the header block (word 0x4C): a bad one sets
 * REG_OWN_ADDR / REG_OWN_ADDR_2 to the default and returns 0; a good one (first byte 0xC, 0xD, 0xE with a sum of 1 over its eight words, and 0xE
 * also sets the two slots, ctx[0xF8] and ctx[0x20C]) is walked by os_cfg_walk from its word 1.  A blob address in word 0x2C is loaded
 * by os_blob_load_flash.  Returns the or of the results (and 1 when the header is not good). */
uint32_t os_cfg_boot(uint32_t ctx)
{
	uint32_t a, b, magic, hdr, blob, blob_id, bad = 0, start = 0, r, k, n;

	os_tables_clear();
	for (k = 0; k < 8; k++)
		R32(CAL_HEADER + 4 * k) = 0;
	a = os_flash_read_word(FLASH_MAC_LO);
	b = os_flash_read_word(FLASH_MAC_HI);
	if ((a == 0xFFFFFFFFu && (b & 0xFFFF) == 0xFFFF) || ((b & 0xFFFF) | a) == 0) {
		a = MAC_DEFAULT;
		b = R32(CLOCK_US) & 0xFFFF;
	}
	R16(ctx + DEV_MAC_ADDR) = a;
	R16(ctx + DEV_MAC_ADDR + 2) = a >> 16;
	R16(ctx + DEV_MAC_ADDR + 4) = b;
	for (k = 0; k < sizeof NODE_RANGES / sizeof NODE_RANGES[0]; k++) {
		/* the stock copies 0x13 bytes from its stack: after these four, whatever the frame held (zero in the emulator) */
		uint32_t rec[5] = {NODE_RANGES[k].lo | NODE_RANGES[k].hi << 16, 0, 0, 0, 0};

		for (n = 0; n < 4; n++)
			os_rec_put(NODE_RANGES[k].idx, (uint32_t)(uintptr_t)rec, n);
	}
	magic = os_flash_read_word(FLASH_MAGIC);
	hdr = os_flash_read_word(FLASH_HDR);
	blob = os_flash_read_word(FLASH_BLOB);
	blob_id = os_flash_read_word(FLASH_BLOB_ID) & 0xFFFF;
	if (magic != MAGIC_X038 || hdr == 0xFFFFFFFFu) {
		R8(CHAN_BYTES) = 0;
		return header_error();
	}
	R8(CHAN_BYTES) = 1;
	k = os_flash_read_word(hdr) & 0xFF;
	if (k != 0xC && k != 0xD && k != 0xE)
		return header_error();
	R8(CAL_CLASS1_LOADED) = 0;
	R8(CAL_CLASS0_LOADED) = 0;
	for (k = 0; k < 0x20; k += 4)
		R32(CAL_HEADER + k) = os_flash_read_word(hdr + k);
	if (!os_sum_is1((const uint8_t *)CAL_HEADER, 0x20)) {
		bad = 1;
	} else if (R8(CAL_HEADER) == 0xE) {
		os_crystal_slot_set(0, (const uint8_t *)(CAL_HEADER_F));
		os_crystal_slot_set(1, (const uint8_t *)(CAL_HEADER_F));
		R32(ctx + DEV_REGION) = R8(CAL_HEADER + 0x10);
		R8(ctx + DEV_KIND) = R8(CAL_HEADER + 0x12);
		start = R32(CAL_HEADER + 4);
	} else if (R8(CAL_HEADER) == 0xC || R8(CAL_HEADER) == 0xD) {
		start = R32(CAL_HEADER + 4);
	} else {
		bad = 1;
	}
	r = os_cfg_walk(0, start) | bad;
	if (blob != 0 && blob != 0xFFFFFFFFu)
		r |= os_blob_load_flash(0, blob, blob_id, ctx);
	return r;
}

/* the walk of the configuration records */
#define WALK_HDR 0x46918	/* two words: the header of the record being handled (byte 0 = kind, halfword 2 = length), the address of the next */
#define ST_TAB_45 0x14		/* state words: the (stack) copy of the last record of each kind */
#define ST_TAB_47 0x18
#define ST_TAB_4A 0x1C
#define ST_TAB_4B 0x20
#define ST_TAB_53 0x24
#define ST_TAB_55 0x2C
/* gcc keeps one word below the frame array, so the records start FRAME_SKIP bytes into it: at the stack address where the stock puts them (the state words
 * hold these addresses, and the emulator compares them) */
#define FRAME_SKIP 4
#define REC_COUNT 9		/* record byte: number of 4- or 8-byte entries (from byte 0xC) */
#define REC_NODE 8		/* record byte: low nibble = node */

/* read the size bytes at flash address pos into buf (cleared first when clear), publish buf in the state word st (0 = none), and tell whether the sum of the first
 * min(size, halfword at buf + 2) bytes is 1 */
static uint32_t rec_load(uint8_t *buf, uint32_t pos, uint32_t size, uint32_t clear, uint32_t st)
{
	uint32_t o, len;

	if (clear)
		os_memset_lib(buf, size, 0);
	for (o = 0; o < size; o += 4)
		*(uint32_t *)(buf + o) = os_flash_read_word(pos + o);
	if (st)
		R32(CHAN_BYTES + st) = (uint32_t)(uintptr_t)buf;
	len = buf[2] | buf[3] << 8;
	return os_sum_is1(buf, len >= size ? size : len);
}

/* the cell row of an entry byte: the rate nibble (bits 2..5), plus 2 for the class 1 (top two bits) */
static inline uint32_t entry_row(uint32_t b)
{
	return (b >> 2 & 0xF) + (b >> 6 == 1 ? 2 : 0);
}

/* stock 0xD4801164: walk the chain of configuration records from flash address start (ctx is not read; the callers pass 0).  Each record has a header (kind, length,
 * address of the next), the chain ends on an address of -1, a header word of -1 or a next address below this one plus the length.  The kinds:
 * 0x45 / 0x47 / 0x48 / 0x49 / 0x4A / 0x4B / 0x55 are copied to the stack (the sum of their bytes must be 1) and their entries (byte 9 of them, 8 or 4 bytes from byte 0xC)
 * stored into the cell matrices by os_cell_put_*; 0x53 is copied and handed to the stock 0x10C84; 0x4D is the rate table (os_rate_load); other kinds are skipped.
 * The state words 0x14 .. 0x2C of CHAN_BYTES get the address of the stack copy.  Returns 0 when the chain ended well, else 1 (bad sum, or the rate table refused).
 * The stack copies are laid out as the stock lays them out: one frame, the record at its start, or 4 / 8 bytes above for the kinds 0x47, 0x48 and 0x55 (their stack
 * arguments sit below it). */
uint32_t os_cfg_walk(uint32_t ctx, uint32_t start)
{
	uint32_t frame[0x3D4 / 4];
	uint8_t *const home = (uint8_t *)frame + FRAME_SKIP;
	uint8_t *buf = home;
	uint32_t pos = start, next, kind, i;
	uint8_t *e;

	while (pos != 0xFFFFFFFFu) {
		R32(WALK_HDR) = os_flash_read_word(pos);
		next = os_flash_read_word(pos + 4);
		R32(WALK_HDR + 4) = next;
		if (R32(WALK_HDR) == 0xFFFFFFFFu || next < R16(WALK_HDR + 2) + pos)
			break;
		kind = R8(WALK_HDR);
		if (kind == 0x45) {
			if (!rec_load(buf, pos, 0xAC, 1, ST_TAB_45))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 8 * (uint8_t)i;
				os_cell_put_96(entry_row(e[0xF]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF, e[0xE] >> 6);
			}
			R32(CAL_USABLE) = 0;
		} else if (kind == 0x47 || kind == 0x48) {
			buf = home + 4;
			if (!rec_load(buf, pos, kind == 0x47 ? 0x3CC : 0x28C, 1, kind == 0x47 ? ST_TAB_47 : 0))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 4 * (uint8_t)i;
				(kind == 0x47 ? os_cell_put_a : os_cell_put_b)(entry_row(e[0xF]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF,
										      ((e[0xE] >> 3 & 7) - 3) & 0xFF, e[0xE] >> 6);
			}
			buf = home;
			R32(CAL_USABLE) = 0;
		} else if (kind == 0x49) {
			if (!rec_load(buf, pos, 0x28, 0, 0))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 4 * (uint8_t)i;
				os_cell_put_16(entry_row(e[0xF]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF);
			}
		} else if (kind == 0x4A) {
			if (!rec_load(buf, pos, 0x6C, 1, ST_TAB_4A))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 4 * (uint8_t)i;
				os_cell_put_64(entry_row(e[0xF]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF, ((e[0xE] >> 5) - 1) & 0xFF);
			}
		} else if (kind == 0x4B) {
			if (!rec_load(buf, pos, 0x10C, 1, ST_TAB_4B))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 8 * (uint8_t)i;
				os_cell_put_32(entry_row(e[0xC]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF);
			}
		} else if (kind == 0x53) {
			if (!rec_load(buf, pos, 0x18, 0, ST_TAB_53))
				return 1;
			os_blk16_set((uint32_t)(uintptr_t)buf + 8);
		} else if (kind == 0x55) {
			buf = home + 8;
			if (!rec_load(buf, pos, 0x6C, 1, ST_TAB_55))
				return 1;
			for (i = 0; (uint8_t)i < buf[REC_COUNT]; i++) {
				e = buf + 4 * (uint8_t)i;
				os_cell_put_64_ext(entry_row(e[0xF]), (const uint32_t *)(e + 0xC), buf[REC_NODE] & 0xF, ((e[0xE] >> 5) - 1) & 0xFF, buf + 0xA, buf + 0xB);
			}
			buf = home;
		} else if (kind == 0x4D) {
			if (os_rate_load(ctx, pos) == 0)
				return 1;
		}
		pos = R32(WALK_HDR + 4);
	}
	return 0;
}

/* ---- the loaders of the three flash configuration tables, their caller 0xD4803D88, and the start of the resource manager 0xD4804BF8 */

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xD4803220, 8 B: name given by os_cfg_load_power */
const char s_chnlmem_d4803220[8] NAMED(0xD4803220) = "chnlmem";
/* 0xD4803334, 8 B: name given by os_cfg_load_records */
const char s_prssi_d4803334[8] NAMED(0xD4803334) = "prssi";
/* 0xD48036F0, 8 B: name given by os_cfg_load_chains */
const char s_pical_d48036f0[8] NAMED(0xD48036F0) = "pical";
/* 0xD4804CEC, 12 B: name given by os_rm_start */
const char s_rxframerpt_d4804cec[12] NAMED(0xD4804CEC) = "rxFrameRpt";
/* 0xD4804CF8, 16 B: name given by os_rm_start */
const char s_rm_semaphore_d4804cf8[16] NAMED(0xD4804CF8) = "rm_semaphore";
/* 0xD4804D08, 4 B: name given by os_rm_start */
const char s_rm_d4804d08[4] NAMED(0xD4804D08) = "rm";
/* 0xD4804D0C, 12 B: name given by os_rm_start */
const char s_rm_process_d4804d0c[12] NAMED(0xD4804D0C) = "rm_process";
/* 0xD4804D1C, 20 B: name given by os_rm_start */
const char s_rm_process_mutex_d4804d1c[20] NAMED(0xD4804D1C) = "rm_process_mutex";
/* 0xD4804D30, 8 B: name given by os_rm_start */
const char s_allrm_d4804d30[8] NAMED(0xD4804D30) = "allrm";

uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_hw_read(uint32_t a, uint8_t *p, uint32_t n);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
uint32_t os_chan_hook_empty(void);
uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_reg_field_set(uint32_t a, uint32_t m, uint32_t v);
uint32_t os_trace(uint32_t a, uint32_t b);

typedef uint32_t (*t4_t)(uint32_t, uint32_t, uint32_t, uint32_t);
typedef uint32_t (*t11_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

/* the state of the configuration tables at PROF_WIDTH_BYTE */
#define CFG_INIT 0x0C		/* word: the three bytes of the registers 0xA4A.. are saved once */
#define CFG_TAB 0x10		/* word: the table of os_cfg_load_power (0x2500 bytes), allocated at the first call */
#define CFG_PORTS 0x1C		/* word: the 16 records of os_cfg_load_records (0x480 bytes) */
#define CFG_RATES_OFF 0x20		/* word: the 3 tables of os_cfg_load_chains (0xD8 bytes) */

/* the flash words are read one by one at the addresses 0x2500 .. 0x28C8 (os_flash_read_word), the bytes at 0x400 .. (os_hw_read) */
#define FLASH_OK 0x2500		/* halfword: 0x8000 when the configuration area is valid */

/* byte-wise store of the n low bytes of v, lowest first */
static inline void put_le(uint32_t p, uint32_t v, uint32_t n)
{
	uint32_t i;

	for (i = 0; i < n; i++)
		R8(p + i) = v >> (8 * i);
}

/* read the flash word at a and store its n low bytes at dst; returns the word */
static inline uint32_t xfer_put(uint32_t a, uint32_t dst, uint32_t n)
{
	uint32_t v = os_flash_read_word(a);

	put_le(dst, v, n);
	return v;
}

/* the allocation of the table of size bytes in the word CFG + off, done once; 0 when it fails */
static inline uint32_t table_get(uint32_t off, uint32_t size, uint32_t name)
{
	uint32_t t = R32(PROFILE_STATE + off);

	if (t == 0) {
		t = os_alloc_pool0(size, 0, (const uint8_t *)(uintptr_t)name);
		R32(PROFILE_STATE + off) = t;
	}
	return t;
}

/* ------------------------------------------------------------------ 0xD48030F4 */
#define REC_STRIDE 0x250	/* one record of the table in RAM */
#define SRC_STRIDE 0x210	/* the same record in flash, from 0x400 */
#define SRC_BASE 0x400
#define SUB_N 9			/* sub-blocks of a record */
#define SUB_SRC 58		/* size of a sub-block in the flash record, the first one starting at byte 6 */
#define SUB_DST 0x40

/* stock 0xD48030F4: allocate the 0x2500-byte table once (name 0xD4803220), then for each of the 14 records (16 when the halfword CFG_BAND is not 2)
 * read 0x210 flash bytes from 0x400 + 0x210 * i; a record whose halfword +2 is not 0x210 ends the load.  The record is rebuilt in RAM: five header bytes
 * (halfword +0 with its bit 15 cleared, halfword +2, byte +4), then nine sub-blocks of 7, 0x30 and 3 bytes.  Returns the number of records, the
 * halfword that was not 0x210, or 0 when the allocation fails. */
uint32_t os_cfg_load_power(void)
{
	uint16_t buf[SRC_STRIDE / 2];
	uint32_t n, i, j, r, w, d, s;

	R32(PROF_TABLE_COUNT) = 0;
	r = table_get(CFG_TAB, 0x2500, 0xD4803220);
	if (r == 0)
		return 0;
	n = R16(CFG_BAND) == 2 ? 0xE : 0x10;
	R32(PROF_TABLE_COUNT) = n;
	for (i = 0; i < n; i++, r += REC_STRIDE) {
		os_hw_read(SRC_BASE + SRC_STRIDE * i, (uint8_t *)buf, SRC_STRIDE);
		if (buf[1] != SRC_STRIDE)
			return buf[1];
		w = buf[0] & ~0x8000;
		put_le(r, w, 2);
		put_le(r + 2, buf[1], 2);
		R8(r + 4) = ((uint8_t *)buf)[4];
		for (j = 0; j < SUB_N; j++) {
			d = r + 0x10 + SUB_DST * j;
			s = (uint32_t)(uintptr_t)buf + SUB_SRC * j;
			os_memcpy((uint8_t *)(uintptr_t)d, (const uint8_t *)(uintptr_t)(s + 6), 7);
			os_memcpy((uint8_t *)(uintptr_t)(d + 8), (const uint8_t *)(uintptr_t)(s + 0xD), 0x30);
			os_memcpy((uint8_t *)(uintptr_t)(d + 0x38), (const uint8_t *)(uintptr_t)(s + 0x3D), 3);
		}
	}
	return n;
}

/* ------------------------------------------------------------------ 0xD480322C */
#define PORT_N 16
#define PORT_SRC 0x2510		/* flash: 16 records of 0x32 bytes */
#define PORT_STRIDE 0x32
#define PORT_DST 0x48

/* a 10-byte string of the flash at a, stored at dst + 1, its first byte copied to dst */
static inline void read_name(uint32_t a, uint32_t dst)
{
	os_hw_read(a, (uint8_t *)(uintptr_t)(dst + 1), 10);
	R8(dst) = R8(dst + 1);
}

/* stock 0xD480322C: PROF_PORTS (16 PRT, taken once) read from the flash: 16 records of 0x32 bytes from 0x2510 on, when the halfword at 0x2500 is 0x8000. A record whose
 * first byte is 0 is left out; the curves, 10 bytes each in the flash, get their first byte twice.
 * PROF_PORT_COUNT counts them all. Returns 0 without the memory, the halfword when the flash holds nothing, else 16. */
uint32_t os_cfg_load_records(void)
{
	uint32_t t, a, v, rec;

	t = table_get(CFG_PORTS, 0x480, 0xD4803334);
	if (t == 0)
		return 0;
	v = os_flash_read_word(FLASH_OK) & 0xFFFF;
	if (v != 0x8000)
		return v;
	R32(PROF_PORT_COUNT) = 0;
	a = PORT_SRC;
	rec = R32(PROF_PORTS);
	do {
		v = os_flash_read_word(a);
		if ((v & 0xFF) != 0) {
			R8(rec + PRT_CHANNEL) = v;
			R8(rec + PRT_BANK_57) = v >> 8;
			R32(rec + PRT_VALUES) = os_flash_read_word(a + 2);
			R32(rec + PRT_WIDTHS) = os_flash_read_word(a + 6);
			read_name(a + 0xA, rec + PRT_CURVES);
			read_name(a + 0x14, rec + PRT_CURVES + 0xC);
			read_name(a + 0x1E, rec + PRT_CURVES + 0x18);
			read_name(a + 0x28, rec + PRT_CURVES + 0x24);
		}
		rec += PORT_DST;
		a += PORT_STRIDE;
		v = R32(PROF_PORT_COUNT) + 1;
		R32(PROF_PORT_COUNT) = v;
	} while (v < PORT_N);
	return v;
}

/* ------------------------------------------------------------------ 0xD48034B0 */
#define RATE_SRC 0x2830		/* flash: four records of 0x12 bytes (2 + 4 + 4 + 4 + 4 bytes) */
#define RATE_CHECK 0x250D	/* halfword: 1 when the two other tables follow */
#define RATE_B 0x2878		/* flash: four records of 10 bytes (2 + 4 + 4) */
#define RATE_C 0x28A0
#define RATE_REC 0x12		/* record size in RAM */

/* four records of the second kind (2 + 4 + 4 bytes read from the flash at a, a + 2, a + 6, a step of 10) stored from dst with a step of 0x12; returns the last word */
static uint32_t rate_table(uint32_t a, uint32_t dst)
{
	uint32_t k, v = 0;

	for (k = 0; k < 4; k++, a += 10, dst += RATE_REC) {
		xfer_put(a, dst, 2);
		xfer_put(a + 2, dst + 2, 4);
		v = xfer_put(a + 6, dst + 6, 4);
	}
	return v;
}

/* stock 0xD48034B0: allocate the 0xD8-byte table once (name 0xD48036F0); when the flash is valid, read from 0x2830 four records of 0x12 bytes into it, copy
 * these 0x48 bytes twice (+0x48, +0x90), and when the halfword 0x250D is 1 overwrite the copies with the tables 0x2878 and 0x28A0 (four records of 10
 * flash bytes each, spread over 0x12).  Returns 0 when the allocation fails, the halfword that is not valid, or the last word read. */
uint32_t os_cfg_load_chains(void)
{
	uint32_t t, a, k, v, p;

	t = table_get(CFG_RATES_OFF, 0xD8, 0xD48036F0);
	if (t == 0)
		return 0;
	v = os_flash_read_word(FLASH_OK) & 0xFFFF;
	if (v != 0x8000)
		return v;
	for (k = 0, a = RATE_SRC, p = t; k < 4; k++, a += RATE_REC, p += RATE_REC) {
		xfer_put(a, p, 2);
		xfer_put(a + 2, p + 2, 4);
		xfer_put(a + 6, p + 6, 4);
		xfer_put(a + 0xA, p + 0xA, 4);
		xfer_put(a + 0xE, p + 0xE, 4);
	}
	os_memcpy((uint8_t *)(uintptr_t)(R32(PROF_RATES) + 0x48), (const uint8_t *)(uintptr_t)R32(PROF_RATES), 0x48);
	os_memcpy((uint8_t *)(uintptr_t)(R32(PROF_RATES) + 0x90), (const uint8_t *)(uintptr_t)R32(PROF_RATES), 0x48);
	v = os_flash_read_word(RATE_CHECK) & 0xFFFF;
	if (v != 1)
		return v;
	rate_table(RATE_B, R32(PROF_RATES) + 0x48);
	return rate_table(RATE_C, R32(PROF_RATES) + 0x90);
}

/* ------------------------------------------------------------------ 0xD4803D88 */
#define CAL_REG 0xA4A		/* per chain (step 0x100): the byte is kept three times at 0xD4810FC4 + c, +8, +12 */
#define CAL_COPY 0xD4810FC2
#define SER_SRC 0x3C53
#define SER_LEN 0xE
#define BANK_SEL 0x11		/* register 0x11 bits 4 and 5: gate of the registers 0x500 .. 0x57F */
#define GATE 0x30

/* stock 0xD4803D88: load the three flash tables, save once (flag CFG + 0xC) the register 0xA4A + 0x100 * c of the four chains as three bytes each
 * at 0xD4810FC4 + c / +4 / +8 (CAL_COPY + 2, +6, +0xA), read the 14 bytes at 0x3C53 into CAL_SERIAL; when the first one is 0xFF clear the buffer and call
 * os_chan_hook_empty for the 18 addresses 0x3C53 .. 0x3C64.  Then, with bits 4 and 5 of the register 0x11 set to 2, write 0 to the registers 0x500 .. 0x57F
 * except 1 to those of index 3 mod 4, and restore the bits.  Returns the result of the last os_reg_field_set. */
uint32_t os_cfg_init_flash(void)
{
	uint32_t c, a;

	os_cfg_load_power();
	os_cfg_load_records();
	os_cfg_load_chains();
	if (R32(PROFILE_STATE + CFG_INIT) == 0) {
		R32(PROFILE_STATE + CFG_INIT) = 1;
		for (c = 0; c < 4; c++) {
			uint32_t v = os_reg_read(CAL_REG + (c << 8));

			R8(CAL_COPY + c + 2) = v;
			R8(CAL_COPY + c + 6) = v;
			R8(CAL_COPY + c + 0xA) = v;
		}
	}
	os_hw_read(SER_SRC, (uint8_t *)CAL_SERIAL, SER_LEN);
	if (R8(CAL_SERIAL) == 0xFF) {
		os_memset_std((uint8_t *)CAL_SERIAL, 0, SER_LEN);
		/* os_chan_hook_empty ignores its two arguments (the address and 0) */
		for (a = SER_SRC; a < SER_SRC + 0x12; a++)
			os_chan_hook_empty();
	}
	os_reg_field_set(BANK_SEL, GATE, 0x20);
	for (a = 0; a < 0x80; a++)
		os_reg_write(0x500 | a, (a & 3) == 3);
	return os_reg_field_set(BANK_SEL, GATE, 0);
}

/* ------------------------------------------------------------------ 0xD4804BF8 */
#define RM_POOL 0x2710
#define RM_STACK 0x400

/* stock 0xD4804BF8: the start of the measures: the ring of the frames heard (0x2710 bytes, "rxFrameRpt"), MEASURE_SEMAPHORE, the task "rm_process" (priority 5, 0x400
 * bytes of stack; a trace and no more without them), MEASURE_MUTEX. Returns what its creation returns. */
uint32_t os_rm_start(void)
{
	uint32_t pool, desc, stack;

	pool = os_alloc_pool0(RM_POOL, 4, (const uint8_t *)0xD4804CEC);
	R32(MEASURE_RING_MEMORY) = pool;
	desc = R32(MEASURE_RING);
	R32(desc + RNG_START) = pool;
	R32(desc + RNG_END) = pool + RM_POOL;
	R32(desc + RNG_COUNT) = 0;
	R32(desc + RNG_CLEARED_14) = 0;
	R16(ENT_STATE) = 0;
	ROM_TX(ROM_SEMAPHORE_CREATE, t4_t)(MEASURE_SEMAPHORE, 0xD4804CF8, 0, 0x20);
	stack = os_alloc_pool0(RM_STACK, 0, (const uint8_t *)0xD4804D08);
	if (stack == 0)
		return os_trace(0xD4804D30, 1);
	ROM_TX(ROM_THREAD_CREATE, t11_t)(MEASURE_THREAD, 0xD4804D0C, AT_RING_TASK, 0, stack, RM_STACK, 5, 5, 0, 1, 0xC0);
	return ROM_TX(ROM_MUTEX_CREATE, t4_t)(MEASURE_MUTEX, 0xD4804D1C, 1, 0x34);
}
