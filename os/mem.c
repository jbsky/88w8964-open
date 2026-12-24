/* mem.c - memory allocator and locks */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0xC38, 12 B: name given by os_ttb_init */
const char s_ttb_l2_sq_c38[12] NAMED(0xC38) = "ttb_l2_sq";
/* 0x1E68, 8 B: name given by os_memmap_init */
const char s_core_1e68[8] NAMED(0x1E68) = "core";
/* 0x2390, 8 B: name given by os_pool_alloc */
const char s_align_2390[8] NAMED(0x2390) = "align";
/* 0x33E3C, 16 B: name given by os_tmr_init */
const char s_aggtmrbuckets_33e3c[16] NAMED(0x33E3C) = "AggTmrBuckets";
/* 0x33E50, 16 B: name given by os_tmr_init */
const char s_ttltmrbuckets_33e50[16] NAMED(0x33E50) = "TTLtmrBuckets";
/* 0x33E60, 8 B: name given by os_tmr_init */
const char s_musel_33e60[8] NAMED(0x33E60) = "muSel";

uint32_t os_ring_push2(uint32_t a);
uint32_t os_ring_push1(uint32_t a);
uint32_t os_trace(uint32_t a, uint32_t b);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);

#define ALLOC_HALT_FLAG		0x44998u	/* nonzero: an allocation failure stops the CPU */
#define ALIGN_MSG		0x2390u		/* stock string "align" */
#define TAG_ALLOC_FAIL		0x00CDCDDDu	/* ring marker of an allocation failure */

/* stock 0x2254: allocate size bytes from the ThreadX byte pool at `pool`, aligned to `align` (a power of two, at least 4), and clear them.  The
 * block is over-allocated by align + 3 bytes and the original block address is stored in the word just below the aligned one.  `name` is a tag
 * (4 bytes read big-endian) that only reaches the log when the allocation fails.  Returns the aligned address, or 0 after a failure; a failure
 * with the halt flag set, and an address that wraps to 0, never return.  The stock leaves its own `name` argument in the cell that the ROM
 * call receives as the output pointer, so a ROM stub that writes nothing yields the name as the block address: kept here. */
uint32_t os_pool_alloc(uint32_t pool, uint32_t size, uint32_t align, const uint8_t *name)
{
	uint32_t ptr = (uint32_t)(uintptr_t)name, mask, rc, tag, base;

	if (align < 4)
		align = 4;
	mask = align - 1;
	if (mask & align) {			/* not a power of two: log it and stop */
		os_trace(ALIGN_MSG, align);
		STOCK(AT_GIVE_UP, void (*)(void))();
	}
	rc = ROM_TX(ROM_BYTE_ALLOCATE, uint32_t (*)(uint32_t, uint32_t *, uint32_t, uint32_t))(pool, &ptr, size + mask + 4, 0);
	if (rc != 0) {
		tag = name == 0 ? 0 : (uint32_t)name[0] << 24 | (uint32_t)name[1] << 16 | (uint32_t)name[2] << 8 | name[3];
		os_ring_push2(TAG_ALLOC_FAIL);
		os_ring_push1(tag);
		os_ring_push1(size);
		os_ring_push1(rc);
		if (R32(ALLOC_HALT_FLAG) != 0)
			for (;;)
				;
		return 0;
	}
	base = ptr;
	ptr = (base + mask + 4) & ~mask;
	R32(ptr - 4) = base;
	if (ptr == 0)
		for (;;)
			;
	os_memset_std((uint8_t *)(uintptr_t)ptr, 0, size);
	return ptr;
}

/* The four wrappers 0x23a8, 0x2410, 0x2478, 0x24e0 differ only by their byte pool, by a status register and by the name tag (0x23a8 and 0x2410 pass none,
 * 0x2478 and 0x24e0 take it as a third argument): allocate size bytes aligned to `align` from the pool, then write the free space of the pool to the register, or its ThreadX error code | 0xFA000000.  Returns the block. */
static inline uint32_t pool_alloc_report(uint32_t pool, uint32_t reg, uint32_t size, uint32_t align, const uint8_t *tag)
{
	uint32_t res, rc, name, avail, fragments, first, suspended, next;

	res = os_pool_alloc(pool, size, align, tag);
	rc = ROM_TX(ROM_BYTE_POOL_INFO, uint32_t (*)(uint32_t, uint32_t *, uint32_t *, uint32_t *, uint32_t *, uint32_t *, uint32_t *))
		(pool, &name, &avail, &fragments, &first, &suspended, &next);
	R32(reg) = rc == 0 ? avail : rc | 0xFA000000u;
	return res;
}

/* stock 0x23a8: allocate from the pool POOL_1, report in POOL_1_LEFT */
uint32_t os_alloc_pool1(uint32_t size, uint32_t align)
{
	return pool_alloc_report(POOL_1, POOL_1_LEFT, size, align, 0);
}

/* stock 0x2410: allocate from the pool POOL_3, report in POOL_3_LEFT */
uint32_t os_alloc_pool3(uint32_t size, uint32_t align)
{
	return pool_alloc_report(POOL_3, POOL_3_LEFT, size, align, 0);
}

/* stock 0x2478: allocate from the pool POOL_0, report in POOL_0_LEFT */
uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name)
{
	return pool_alloc_report(POOL_0, POOL_0_LEFT, size, align, name);
}

/* stock 0x24e0: allocate from the pool POOL_2, report in POOL_2_LEFT */
uint32_t os_alloc_pool2(uint32_t size, uint32_t align, const uint8_t *name)
{
	return pool_alloc_report(POOL_2, POOL_2_LEFT, size, align, name);
}

#define MEMMAP_MAX	0x14u		/* region entries of the block */
#define CORE_NAME	0x1E68u		/* stock string "core" */

/* The memory at base, size bytes long, is added to MEMORY_MAP unless it is full; the pointer is read again before the count is stored, as the stock does. Returns the
 * count. */
static inline uint32_t memmap_add(uint32_t base, uint32_t size)
{
	uint32_t tab = R32(MEMORY_MAP), n = R8(tab + MML_COUNT);

	if (n < MEMMAP_MAX) {
		R32(tab + MML_ADDR + 8 * n) = base;
		R32(tab + MML_BYTES + 8 * n) = size;
		R8(R32(MEMORY_MAP) + MML_COUNT) = n + 1;
		return n + 1;
	}
	return n;
}

/* stock 0x1c40: allocate and clear the 0x418-byte memory-map block (kept in the word MEMORY_MAP), write its header (4, 0x18, 1, 1) and list the memory
 * regions of the chip: the block itself, 0 / 512 KB, the ROM-patch area 0xD4800000 (0x10CEC), the register banks, the two 0x7000xxxx windows, 0xD0000000
 * and SQRAM.  Returns the region count (r0 as the stock leaves it; the one caller ignores it). */
uint32_t os_memmap_init(void)
{
	uint32_t tab;

	tab = os_alloc_pool0(MML_SIZE, 0, (const uint8_t *)CORE_NAME);
	R32(MEMORY_MAP) = tab;
	os_memset_std((uint8_t *)(uintptr_t)tab, 0, MML_SIZE);
	tab = R32(MEMORY_MAP);
	R8(tab + MML_VERSION) = 4;
	R8(tab + MML_VERSION_1) = 0x18;
	R8(tab + MML_VERSION_2) = 1;
	R8(tab + MML_VERSION_3) = 1;
	memmap_add(tab, MML_SIZE);
	memmap_add(0, 0x80000);
	memmap_add(0xD4800000, BSS_BEGIN - 0xD4800000);
	memmap_add(MAC_REGS, 0x1DC0);
	memmap_add(DMA_REGS, 0x2C0);
	memmap_add(0x70000000, 0x80);
	memmap_add(0x70010000, 0x6DC);
	memmap_add(COPY_REGS, 0xB0);
	memmap_add(0xD0000000, 0x2F00000);
	return memmap_add(SQRAM, 0x177000);
}

#define NAME_AGG	0x33E3Cu	/* stock strings "AggTmrBuckets", "TTLtmrBuckets", "muSel" */
#define NAME_TTL	0x33E50u
#define NAME_MUSEL	0x33E60u

/* the ready lists of a hardware queue, in the order they are served */
static inline void hwq_lists(uint32_t hwq, uint32_t first, uint32_t second, uint32_t third)
{
	R32(QUEUE_BLOCKS + HWQ_SIZE * hwq + HWQ_LISTS) = READY_LISTS + RLIST_SIZE * first;
	R32(READY_LISTS + RLIST_SIZE * first + RLIST_NEXT) = READY_LISTS + RLIST_SIZE * second;
	R32(READY_LISTS + RLIST_SIZE * second + RLIST_NEXT) = READY_LISTS + RLIST_SIZE * third;
}

/* stock 0x33bd0: build the timer and station tables in G.  Allocates the timer bucket arrays (0x400 and 0x1000 bytes, 32-aligned) and the 0x208-byte
 * "muSel" block, which is cut into ten 0x34-byte elements chained by their first word; fills the 0xC00 records of 0x20A0 bytes of the table G[0x208]
 * and the 0x13C records of 0x1E0 bytes of the table G[0x218]; gives each hardware queue its ready lists and its bit, and the lists the way back to the first one.  Returns 0, or -1 when one allocation fails (the words 0x628 / 0x630 hold the failed 0). */
uint32_t os_tmr_init(void)
{
	uint32_t blk, sel, tab, ent, hwq, node, mask, k, sh;

	R32(TX_CELL_HIGH) = 0x40000;
	R32(TX_CELL_LOW) = 0;
	blk = os_alloc_pool2(0x400, 0x20, (const uint8_t *)NAME_AGG);
	R32(TX_WHEEL_AGG) = blk;
	if (blk == 0)
		return 0xFFFFFFFF;
	R16(TX_WHEEL_AGG_POS) = R32(CLOCK_US) >> 8;
	blk = os_alloc_pool2(0x1000, 0x20, (const uint8_t *)NAME_TTL);
	R32(TX_WHEEL) = blk;
	if (blk == 0)
		return 0xFFFFFFFF;
	R16(TX_WHEEL_POS) = R32(CLOCK_US) >> 12;
	sel = os_alloc_pool2(0x208, 4, (const uint8_t *)NAME_MUSEL);
	if (sel == 0)
		return 0xFFFFFFFF;
	R32(MU_GROUP_FREE) = sel;
	for (k = 0; k < 9; k++)
		R32(sel + MUX_NEXT + MUX_SIZE * k) = sel + MUX_SIZE * (k + 1);
	R16(QUEUES_ROOM) = 0xFF;

	tab = R32(STA_ROWS);
	for (k = 0; k < 0xC00; k++) {
		ent = tab + TXQ_SIZE * k;
		R32(ent + TXQ_READY_LIST) = READY_LISTS + RLIST_SIZE * 2;
		R16(ent + TXQ_AGE_MAX) = 0;
		R8(ent + TXQ_TRIES_MAX) = 0x40;
		R32(ent + TXQ_FILL_NEXT) = 1;
		R32(ent + TXQ_AGE_NEXT) = 1;
		R32(ent + TXQ_LEVEL_NEXT) = 1;
		R32(ent + TXQ_READY_NEXT) = 1;
		R32(ent + TXQ_RECLAIM_NEXT) = 1;
		R8(ent + TXQ_MODE) = 1;
	}

	/* the lists 0..7 are those of the traffic classes, 8..11 those of the stations that sleep, 12 the one of a visit to another channel */
	hwq_lists(4, 11, 7, 6);
	hwq_lists(3, 10, 5, 4);
	hwq_lists(2, 9, 3, 0);
	hwq_lists(1, 8, 2, 1);
	R32(QUEUE_BLOCKS + HWQ_SIZE * 7 + HWQ_LISTS) = READY_LISTS + RLIST_SIZE * 12;

	for (sh = 13; (int32_t)sh >= 0; sh--) {
		hwq = QUEUE_BLOCKS + HWQ_SIZE * 13 - HWQ_SIZE * (13 - sh);
		mask = (1u << sh) & 0xFFFF;
		node = R32(hwq + HWQ_LISTS);
		R16(hwq + HWQ_BIT) = mask;
		while (node != 0) {
			R16(node + RLIST_BIT) = mask;
			R32(node + RLIST_TOP) = R32(hwq + HWQ_LISTS);
			node = R32(node + RLIST_NEXT);
		}
	}

	for (k = 0; k < 4; k++)
		R8(READY_LISTS + RLIST_SIZE * (k + 8) + RLIST_SLEEPERS) = 1;

	tab = R32(STA_NODES);
	for (k = 0; k < 0x13C; k++) {
		R32(tab + STN_SIZE * k + STN_HELD_NEXT) = 1;
		R32(tab + STN_SIZE * k + STN_READY_NEXT) = 1;
	}
	R16(QUEUES_ENABLED) = 0x7F;
	return 0;
}
#define NAME_TTB_L2	0xC38u		/* stock string "ttb_l2_sq" */
/* ARM short-descriptor attributes */
#define SEC_A		0x1140Eu	/* 1 MB section */
#define SEC_B		0x11402u
#define SEC_C		0x10406u
#define SUP_A		0x51402u	/* 16 MB supersection (bit 18) */
#define SUP_B		0x50406u
#define PAGE_4K		0x452u		/* 4 KB small page */
#define PAGE_64K	0x141Du		/* 64 KB large page */

/* Fill first-level entries from the section `idx` up to the address `end` (exclusive) with attr, one per MB: the descriptor is the section address
 * with attr, or for a supersection the 16 MB-aligned address (the entries of one supersection are equal).  The table address is read once per
 * run of entries, as the stock does.  Returns the next section index. */
static inline uint32_t ttb_fill(uint32_t idx, uint32_t end, uint32_t attr, uint32_t keep)
{
	uint32_t tab = R32(CORE_PAGE_TABLE);

	while (idx << 20 < end) {
		R32(tab + 4 * idx) = (idx << 20 & keep) | attr;
		idx++;
	}
	return idx;
}

/* stock 0x81c: build the first-level translation table (4096 entries of 1 MB, at the address held in CORE_PAGE_TABLE): 0 / 16 MB sections, supersections
 * up to 0x80000000, 0x80000000 and 0x90000000 with their MMIO sections, up to SQRAM; the 1 MB at SQRAM is cut into a 0x400-byte second-level
 * table "ttb_l2_sq" (4 KB pages up to 0xC00F0000, then one 64 KB page), skipped when its allocation fails; then sections and supersections
 * to 0xFFF00000 and the last section.  Returns the table address. */
uint32_t os_ttb_init(void)
{
	uint32_t idx = 0, l2, i, addr, tab;

	idx = ttb_fill(idx, 0x01000000, SEC_A, 0xFFF00000);
	idx = ttb_fill(idx, 0x80000000, SUP_A, 0xFF000000);
	idx = ttb_fill(idx, 0x81000000, SEC_C, 0xFFF00000);
	idx = ttb_fill(idx, 0x90000000, SUP_A, 0xFF000000);
	idx = ttb_fill(idx, 0x91000000, SEC_C, 0xFFF00000);
	idx = ttb_fill(idx, SQRAM, SUP_B, 0xFF000000);
	l2 = os_alloc_pool0(0x400, 0x400, (const uint8_t *)NAME_TTB_L2);
	if (l2 != 0) {
		for (i = 0; (addr = (idx << 20) + (i << 12)) < 0xC00F0000; i++)
			R32(l2 + 4 * i) = (addr & ~0xFFFu) | PAGE_4K;
		for (; (addr = (idx << 20) + (i << 12)) < 0xC0100000; i++)
			R32(l2 + 4 * i) = (addr & ~0xFFFFu) | PAGE_64K;
		tab = R32(CORE_PAGE_TABLE);
		R32(tab + 4 * idx) = (l2 & ~0x3FFu) | 1;
		idx++;
	}
	idx = ttb_fill(idx, 0xC0200000, SEC_A, 0xFFF00000);
	idx = ttb_fill(idx, 0xC1000000, SEC_B, 0xFFF00000);
	idx = ttb_fill(idx, 0xD0000000, SUP_A, 0xFF000000);
	idx = ttb_fill(idx, 0xD2F00000, SEC_A, 0xFFF00000);
	idx = ttb_fill(idx, 0xD4800000, SEC_B, 0xFFF00000);
	idx = ttb_fill(idx, 0xD8000000, SEC_A, 0xFFF00000);
	idx = ttb_fill(idx, 0xFFF00000, SEC_C, 0xFFF00000);
	tab = R32(CORE_PAGE_TABLE);
	R32(tab + 4 * idx) = (idx << 20) | SEC_A;
	return tab;
}
/* ---- functions that call the ThreadX kernel of the boot ROM, rewritten in C */

#define TX1(addr) ROM_TX(addr, uint32_t (*)(uint32_t))
#define TX2(addr) ROM_TX(addr, uint32_t (*)(uint32_t, uint32_t))

/* ------------------------------------------------------------------ 0x21C68 */
/* stock 0x21C68: with the ThreadX object RPC_MUTEX taken (ROM_MUTEX_GET, wait forever) store b and a in the words RPC_ARGUMENT / +0x834, wait
 * for the object RPC_DONE (ROM_SEMAPHORE_GET, no wait, repeated until it is granted), take it once more waiting forever,
 * give RPC_MUTEX back (ROM_MUTEX_PUT).  Returns the word RPC_RESULT read before the give-back. */
uint32_t os_rpc_call(uint32_t a, uint32_t b)
{
	uint32_t r;

	TX2(ROM_MUTEX_GET)(RPC_MUTEX, 0xFFFFFFFFu);
	R32(RPC_ARGUMENT) = b;
	R32(RPC_FUNCTION) = a;
	while (TX2(ROM_SEMAPHORE_GET)(RPC_DONE, 0) == 0)
		;
	TX2(ROM_SEMAPHORE_GET)(RPC_DONE, 0xFFFFFFFFu);
	r = R32(RPC_RESULT);
	TX1(ROM_MUTEX_PUT)(RPC_MUTEX);
	return r;
}

/* ---- the ROM release 0x23A0 */

/* stock 0x23A0 (p; a tail call into the ROM service ROM_BYTE_RELEASE through the veneer 0x43FF0): the ROM service gets the word just below p
 * (the object p is the payload of, whose header word holds the handle) and its result is returned. */
uint32_t os_sem_put(const uint32_t *p)
{
	return ROM_TX(ROM_BYTE_RELEASE, g1_t)(p[-1]);
}
