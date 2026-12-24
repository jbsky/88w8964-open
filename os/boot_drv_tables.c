/* boot_drv_tables.c - stock 88W8964 function rewritten in C: the start-up allocation and initialisation of the driver tables. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "../named/named.h"

/* a block of a ring of the host: its record and the entries that follow */
#define TX_BLOCK	(HBLK_SIZE + 32 * HTX_SIZE)
#define TXDONE_BLOCK	(HBLK_SIZE + 64 * 4)
#define RX_BLOCK	(HBLK_SIZE + 32 * 8)
#define RXDONE_BLOCK	(HBLK_SIZE + 64 * 12)

/* constants of the original firmware that this file alone reads, kept at their address: tools/named.py writes them there, tools/os.ld keeps them out of
 * the linked code, which reads them by address */
/* 0x229F4, 8 B: name given by os_drv_tables_init */
const char s_rxbuff_229f4[8] NAMED(0x229F4) = "RxBuff";
/* 0x22A04, 8 B: name given by os_drv_tables_init */
const char s_txmc2uc_22a04[8] NAMED(0x22A04) = "TxMC2UC";
/* 0x22A0C, 8 B: name given by os_drv_tables_init */
const char s_keytab_22a0c[8] NAMED(0x22A0C) = "KeyTab";
/* 0x22A14, 8 B: name given by os_drv_tables_init */
const char s_statab_22a14[8] NAMED(0x22A14) = "STAtab";
/* 0x22A20, 8 B: name given by os_drv_tables_init */
const char s_bsstab_22a20[8] NAMED(0x22A20) = "BSStab";
/* 0x22A28, 8 B: name given by os_drv_tables_init */
const char s_txqueue_22a28[8] NAMED(0x22A28) = "TxQueue";
/* 0x22A38, 4 B: name given by os_drv_tables_init */
const char s_dra_22a38[4] NAMED(0x22A38) = "DRA";
/* 0x22FA4, 16 B: name given by os_drv_tables_init */
const char s_ecutxdonelistsw_22fa4[16] NAMED(0x22FA4) = "EcuTxDoneListSW";
/* 0x22FD0, 8 B: name given by os_drv_tables_init */
const char s_txdesc_22fd0[8] NAMED(0x22FD0) = "TxDesc";
/* 0x22FE0, 8 B: name given by os_drv_tables_init */
const char s_txpull_22fe0[8] NAMED(0x22FE0) = "TxPull";
/* 0x22FE8, 8 B: name given by os_drv_tables_init */
const char s_txpush_22fe8[8] NAMED(0x22FE8) = "TxPush";
/* 0x22FF0, 8 B: name given by os_drv_tables_init */
const char s_txbuff1_22ff0[8] NAMED(0x22FF0) = "TxBuff1";
/* 0x22FFC, 8 B: name given by os_drv_tables_init */
const char s_txbuff0_22ffc[8] NAMED(0x22FFC) = "TxBuff0";
/* 0x23008, 8 B: name given by os_drv_tables_init */
const char s_txneed_23008[8] NAMED(0x23008) = "TxNeed";
/* 0x23010, 8 B: name given by os_drv_tables_init */
const char s_rxdesc_23010[8] NAMED(0x23010) = "RxDesc";
/* 0x2367C, 8 B: name given by os_drv_tables_init */
const char s_rxqueue_2367c[8] NAMED(0x2367C) = "RxQueue";
/* 0x23688, 12 B: name given by os_drv_tables_init */
const char s_hashbuckets_23688[12] NAMED(0x23688) = "HashBuckets";
/* 0x23694, 12 B: name given by os_drv_tables_init */
const char s_hashents_23694[12] NAMED(0x23694) = "HashEnts";
/* 0x236A0, 8 B: name given by os_drv_tables_init */
const char s_acnt_236a0[8] NAMED(0x236A0) = "Acnt";
/* 0x236AC, 8 B: name given by os_drv_tables_init */
const char s_txquota_236ac[8] NAMED(0x236AC) = "TxQuota";
/* 0x236B4, 8 B: name given by os_drv_tables_init */
const char s_txlim_236b4[8] NAMED(0x236B4) = "TxLim";
/* 0x236BC, 8 B: name given by os_drv_tables_init */
const char s_rxlbuff_236bc[8] NAMED(0x236BC) = "RxLBUFF";
/* 0x236C8, 24 B: name given by os_drv_tables_init */
const char s_hal_set_channel_mutex_236c8[24] NAMED(0x236C8) = "hal_set_channel_mutex";
/* 0x236E0, 20 B: name given by os_drv_tables_init */
const char s_newdp_dma_semaphore_236e0[20] NAMED(0x236E0) = "newdp_dma_semaphore";
/* 0x236F4, 20 B: name given by os_drv_tables_init */
const char s_newdp_rpc_semaphore_236f4[20] NAMED(0x236F4) = "newdp_rpc_semaphore";
/* 0x2370C, 16 B: name given by os_drv_tables_init */
const char s_newdp_rpc_mutex_2370c[16] NAMED(0x2370C) = "newdp_rpc_mutex";
/* 0x23728, 20 B: name given by os_drv_tables_init */
const char s_newdp_dma_process_23728[20] NAMED(0x23728) = "newdp_dma_process";

uint32_t os_alloc_pool1(uint32_t size, uint32_t align);
uint32_t os_alloc_pool3(uint32_t size, uint32_t align);
uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_alloc_pool2(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_tmr_init(void);
uint32_t os_desc_tables(void);
void os_visit_init(void);
uint32_t os_cont_tx_memory_get(void);
uint32_t os_bank_rmw(uint32_t n, uint32_t mask, uint32_t v);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);

#define GW(off)		R32(DP_STATE + (off))
#define NAME(a)		((const uint8_t *)(uintptr_t)(a))

/* object names of the allocations and ThreadX objects, in the pool of the stock function */
#define S_RXBUFF	0x229F4u
#define S_TXMC2UC	0x22A04u
#define S_KEYTAB	0x22A0Cu
#define S_STATAB	0x22A14u
#define S_BSSTAB	0x22A20u
#define S_TXQUEUE	0x22A28u
#define S_RDA		0x22A38u
#define S_ECUDONE	0x22FA4u
#define S_TXDESC	0x22FD0u
#define S_TXPULL	0x22FE0u
#define S_TXPUSH	0x22FE8u
#define S_TXBUFF1	0x22FF0u
#define S_TXBUFF0	0x22FFCu
#define S_TXNED		0x23008u
#define S_RXDESC	0x23010u
#define S_RXQUEUE	0x2367Cu
#define S_HASHBUCKETS	0x23688u
#define S_HASHENTS	0x23694u
#define S_ACNT		0x236A0u
#define S_TXQOTA	0x236ACu
#define S_TXLIM		0x236B4u
#define S_RXLBFF	0x236BCu
#define S_CHAN_MUTEX	0x236C8u	/* "hal_set_channel_mutex" */
#define S_DMA_SEM	0x236E0u	/* "newdp_dma_semaphore" */
#define S_RPC_SEM	0x236F4u	/* "newdp_rpc_semaphore" */
#define S_RPC_MUTEX	0x2370Cu	/* "newdp_rpc_mutex" */
#define S_DMA_PROC	0x23728u	/* "newdp_dma_process" */

#define ROM_THREAD_RESUME	0xFFFF5980u

typedef uint32_t (*n_f4_t)(uint32_t, uint32_t, uint32_t, uint32_t);
typedef uint32_t (*n_f2_t)(uint32_t, uint32_t);
typedef uint32_t (*n_f11_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

/* a chain of n cells of `size` bytes: the word at +off of cell k holds the address of cell k + 1 */
static inline void chain(uint32_t base, uint32_t size, uint32_t off, uint32_t n)
{
	uint32_t k;

	for (k = 0; k < n; k++)
		R32(base + size * k + off) = base + size * (k + 1);
}

/* DMA queue cells of 32 bytes (the word +0xC links to the next cell, the last one closes the ring on the first): header words 1, buffer, buffer,
 * then `last` links and the closing one in cell `last` */
static inline void dma_cells(uint32_t base, uint32_t last)
{
	uint32_t k;

	R32(base + COPY_CONTROL) = 1;
	R32(base + COPY_FROM) = R32(TX_COPY_START);
	R32(base + COPY_TO) = R32(TX_COPY_START);
	for (k = 0; k < last; k++)
		R32(base + COPY_SIZE * k + COPY_NEXT) = base + COPY_SIZE * (k + 1);
	R32(base + COPY_SIZE * last + COPY_NEXT) = base;
}

/* head registers of the DMA queue engine `hw` (COPY_REGS + 4 n): first cell, mode */
static inline void dma_head(uint32_t hw, uint32_t base)
{
	R32(hw + 0x50) = base;
	R32(hw + 0x90) = 0;
	R32(hw + 0x80) = 2;
	R32(hw + 0x30) = base;
}

/* flush the first cell (pointer in the global word `slot`), give the engine the end of the ring and wait until it reports the first cell */
static inline void dma_start(uint32_t hw, uint32_t slot, uint32_t end)
{
	dc_clean(GW(slot));
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("dmb sy" : : : "memory");
	uint32_t first;

	R32(hw + 0x70) = end;
	R32(hw + 0x40) = 0x841100;
	first = GW(slot);			/* read once, as the stock does; only the engine register is polled */
	while (R32(hw + 0xE0) != first)
		;
}

/* stock 0x22644: allocate and set up the tables of the driver at start-up (RX / TX descriptors and buffers, station and key tables, the DMA queues,
 * hash tables, the ThreadX objects and the MAC registers they use).  Each allocation that fails ends the function at once with 0 (the allocator
 * has already logged it); the words already written stay.  Returns the last allocation (the 0x3000-byte block, stored in G+0x978), 0 after a
 * failed allocation, or the non-zero result of the timer table setup 0x33bd0.  The one caller (the start-up code 0xF58) drops r0-r3 and r12. */
uint32_t os_drv_tables_init(void)
{
	uint32_t p, q, a, b, f, bend, ends, sta, ring, at, slot, macd, e, hi, i, j, w, cnt;

	p = os_alloc_pool2(0x80009F, 0x20, NAME(S_RXBUFF));
	R32(RX_BUF_START) = p;
	if (p == 0)
		return 0;
	R32(RX_BUF_END) = p + 0x7FD000;
	R32(RX_SCAN) = p;
	R32(RX_NEXT) = p;
	R32(RX_CURRENT) = p;
	R32(RX_FREE_FRAME) = p;
	R32(RX_DEL_FRAME) = p + 0x800000;
	R16(p + 0x800000 + 0x60) = 0x8000;
	R16(p + 0x800000 + 0x62) = 8;

	p = os_alloc_pool1(0x1000, 8);
	R32(RX_RING) = p;
	R8(ECU_PAUSED) = 0;
	R32(ECU_CHECK_COUNT) = 0;
	R32(ECU_TX_FOUND) = 0;
	R32(ECU_TX_FOUND_DONE) = 0;
	R32(ECU_RX_FOUND) = 0;
	R32(ECU_RX_FOUND_DONE) = 0;
	R32(ECU_CHECK_PERIOD) = 0xA2C2;
	if (p == 0)
		return 0;

	p = os_alloc_pool2(0x200 * CAST_SIZE, 0x20, NAME(S_TXMC2UC));
	R32(MC2UC_GROUPS) = p;
	if (p == 0)
		return 0;

	/* key table: 0x1BD entries of 32 bytes, each starting with its own index, written from the last */
	p = os_alloc_pool2(0x1BD * KEYR_SIZE, 0x20, NAME(S_KEYTAB));
	R32(KEY_TABLE) = p;
	if (p == 0)
		return 0;
	for (i = 0x1BD; i-- > 0;)
		R16(p + (i << 5) + KEYR_NUMBER) = i;

	/* station table: 0x13D entries */
	sta = os_alloc_pool2(0x13D * STN_SIZE, 0x20, NAME(S_STATAB));
	if (sta == 0)
		return 0;
	R32(STA_NODES) = sta;
	for (i = 0; i < 0x13D; i++) {
		R16(sta + STN_NUMBER + STN_SIZE * i) = i;
		R8(sta + STN_STEERING + STN_SIZE * i) = 0xFF;
		R16(sta + STN_AID + STN_SIZE * i) = 0xFFFF;
		R8(sta + STN_NDPA_BUSY + STN_SIZE * i) = 0;
	}

	p = os_alloc_pool2(0x440, 0x20, NAME(S_BSSTAB));
	R32(BSS_TABLE) = p;
	if (p == 0)
		return 0;

	/* the transmit queues (TXQ), 0xC00 of them, laid out from the last one: the 128 slots of each are chained in a ring, and know their queue */
	p = os_alloc_pool2(0x1878000, 0x20, NAME(S_TXQUEUE));
	if (p == 0)
		return 0;
	R32(STA_ROWS) = p;
	for (i = 0; i < 0xC00; i++) {
		ring = p + 0xBFF * TXQ_SIZE - TXQ_SIZE * i;
		R16(ring + TXQ_NUMBER) = 0xBFF - i;
		for (j = 0x80; j-- > 0;) {
			at = ring + SLOT_SIZE * j;	/* the slot j is TXQ_SLOTS bytes further */
			R32(at + TXQ_SLOTS + SLOT_NEXT) = ring + SLOT_SIZE * ((j + 1) & 0x7F) + TXQ_SLOTS;
			R32(at + TXQ_SLOTS + SLOT_PREV) = ring + SLOT_SIZE * ((j - 1) & 0x7F) + TXQ_SLOTS;
			R32(at + TXQ_SLOTS + SLOT_TXQ) = ring;
		}
	}

	p = os_alloc_pool2(0x400, 0x20, NAME(S_RDA));
	if (p == 0)
		return 0;
	R32(REQ_FREE) = p;
	chain(p, NOTE_SIZE, NOTE_NEXT, 31);

	p = os_alloc_pool1(0x10000, 0x20);
	R32(TX_COPY_START) = p;
	if (p == 0)
		return 0;
	R32(TX_COPY_WRITE) = p;
	R32(TX_COPY_END) = p + 0x10000;
	R32(TX_COPY_READ) = p;

	p = os_alloc_pool1(0x30000, 0x20);
	R32(RX_COPY_START) = p;
	if (p == 0)
		return 0;
	R32(RX_COPY_WRITE) = p;
	R32(RX_COPY_END) = p + 0x30000;
	R32(RX_COPY_READ) = p;
	R32(COPY_REGS + 0x60) = 0;

	/* three DMA queues in one block: 434 cells, 434 cells, 128 cells */
	p = os_alloc_pool3(0x7C80, 0x20);
	if (p == 0)
		return 0;
	R32(POST_RING_LAST_0) = p;
	R32(POST_RING_TAKEN_0) = p;
	R32(POST_REGS_0) = COPY_REGS;
	dma_head(COPY_REGS, p);
	dma_cells(p, 433);
	dma_start(COPY_REGS, 0x5C, p + 0x3620);
	p += 0x3640;
	R32(POST_RING_LAST_1) = p;
	R32(POST_RING_TAKEN_1) = p;
	R32(POST_REGS_1) = COPY_REGS + 0x8;
	dma_head(COPY_REGS + 0x8, p);
	dma_cells(p, 433);
	dma_start(COPY_REGS + 0x8, 0x60, p + 0x3620);
	p += 0x3640;
	R32(PUSH_LAST) = p;
	R32(POST_WAITING_LEFT) = 4;
	R32(POST_FREE) = 0xE8;
	R32(TX_REQUESTS_LEFT) = 0x18;
	R32(PUSH_TAKEN) = p;
	dma_head(COPY_REGS + 0x4, p);
	dma_cells(p, 127);
	dma_start(COPY_REGS + 0x4, 0x9C, p + 0xFE0);

	R32(PUSH_ROOM) = 0x6A;
	R32(PUSH_WAITING_LEFT) = 4;
	R8(TX_SLOT_CURSOR) = 0;

	p = os_alloc_pool2(0x1F4, 4, NAME(S_ECUDONE));
	R32(ECU_TX_UNITS) = p;
	if (p == 0)
		return 0;
	R32(ECU_RX_FRAMES) = p + 0x64;

	p = os_alloc_pool1(0xDCB, 0x20);
	R32(ECU_TX_RING) = p;
	if (p == 0)
		return 0;
	R32(ECU_RX_RING) = p + 0x2BC;

	p = os_alloc_pool1(0x190, 4);
	R32(ECU_RX_STATUS) = p;
	if (p == 0)
		return 0;

	p = os_alloc_pool1(4, 4);
	R32(ECU_TEST_STATUS) = p;
	if (p == 0)
		return 0;

	p = os_alloc_pool1(0x77, 0x20);
	R32(ECU_TEST_DESC) = p;
	if (p == 0)
		return 0;

	p = os_alloc_pool1(0x128, 4);
	R32(ECU_TEST_SOURCE) = p;
	if (p == 0)
		return 0;

	p = os_alloc_pool1(0x128, 4);
	R32(ECU_TEST_RESULT) = p;
	if (p == 0)
		return 0;

	/* DMA register block: ring bases and sizes of the buffer manager */
	R32(DMA_REGS + 0x1C) = 0xE0000000;
	R32(REG_ECU_CTRL) = 0x80187520;
	p = os_alloc_pool1(0x37A0, 4);
	R32(KEY_MEMORY) = p;
	if (p == 0)
		return 0;
	R32(REG_ECU_KEYS) = p;
	R32(DMA_REGS + 0x24) = 0;
	R32(DMA_REGS + 0x28) = 0;
	R32(DMA_REGS + 0x2C) = 0x0FFFFFFE;
	R32(DMA_REGS + 0x34) = 0x0D0D0D0D;
	R32(REG_ECU_TX_CTRL) = 0x190002;
	R32(DMA_REGS + 0x180) = 0;
	R32(REG_ECU_TX_RING) = R32(ECU_TX_RING);
	R32(REG_ECU_RX_RING) = R32(ECU_RX_RING);
	R32(REG_ECU_RX_CTRL) = 0x640022;
	R32(REG_ECU_RX_STATUS) = R32(ECU_RX_STATUS);
	R32(REG_ECU_TEST_RING) = R32(ECU_TEST_DESC);
	R32(REG_ECU_TEST_STATUS) = R32(ECU_TEST_STATUS);
	R32(DMA_REGS + 0x108) = 0x10026;
	R32(DMA_REGS + 0x38) = 0x41;
	R32(SYS_REGS + 0x100) = 0xB8000588;	/* the stock computes this address from the block address (r6 & ~0x10026, ANDed with itself >> 2) */

	/* the frames that wait to be sent */
	p = os_alloc_pool2(0x800000, 0x20, NAME(S_TXDESC));
	if (p == 0)
		return 0;
	R32(TX_CELL_FREE) = p;
	R32(TX_CELL_COUNT) = 0x40000;
	chain(p, CELL_SIZE, CELL_NEXT, 0x3FFFF);
	R32(p + CELL_SIZE * 0x3FFFF + CELL_NEXT) = 0;

	/* the blocks of the four rings of the host, each kind in a ring of its own */
	p = os_alloc_pool2(0xC60, 0x20, NAME(S_TXPULL));
	if (p == 0)
		return 0;
	R32(HOST_TX_BLOCK) = p;
	R32(p + HBLK_NEXT) = p + TX_BLOCK;
	R32(p + TX_BLOCK + HBLK_NEXT) = p + 2 * TX_BLOCK;
	R32(p + 2 * TX_BLOCK + HBLK_NEXT) = R32(HOST_TX_BLOCK);

	p = os_alloc_pool2(0x360, 0x20, NAME(S_TXPUSH));
	if (p == 0)
		return 0;
	R32(HOST_TXDONE_BLOCK) = p;
	R32(p + HBLK_NEXT) = p + TXDONE_BLOCK;
	R32(p + TXDONE_BLOCK + HBLK_NEXT) = p + 2 * TXDONE_BLOCK;
	R32(p + 2 * TXDONE_BLOCK + HBLK_NEXT) = R32(HOST_TXDONE_BLOCK);

	p = os_alloc_pool1(0x5A0, 0x20);
	if (p == 0)
		return 0;
	R32(HOST_RX_BLOCK) = p;
	R32(RO_POOL) = p;
	R32(p + HBLK_NEXT) = p + RX_BLOCK;
	R32(p + 2 * RX_BLOCK + HBLK_NEXT) = p + 3 * RX_BLOCK;
	R32(p + RX_BLOCK + HBLK_NEXT) = p + 2 * RX_BLOCK;
	R32(p + 3 * RX_BLOCK + HBLK_NEXT) = p + 4 * RX_BLOCK;
	R32(p + 4 * RX_BLOCK + HBLK_NEXT) = R32(HOST_RX_BLOCK);

	p = os_alloc_pool1(0x960, 0x20);
	if (p == 0)
		return 0;
	R32(HOST_RXDONE_BLOCK) = p;
	R32(p + HBLK_NEXT) = p + RXDONE_BLOCK;
	R32(p + RXDONE_BLOCK + HBLK_NEXT) = p + 2 * RXDONE_BLOCK;
	R32(p + 2 * RXDONE_BLOCK + HBLK_NEXT) = R32(HOST_RXDONE_BLOCK);

	/* the transmit buffers: 0x800 records, each with its own 0x2CE0 bytes in a second block, which is not written here */
	f = os_alloc_pool2(0x10100, 0x20, NAME(S_TXBUFF1));
	if (f == 0)
		return 0;
	b = os_alloc_pool0(0x1670200, 0x20, NAME(S_TXBUFF0));
	if (b == 0)
		return 0;
	R32(TX_BUFFER_FREE) = f;
	for (i = 0; i < 0x800; i++) {
		R32(f + TXB_SIZE * i + TXB_FRAME) = b + 0x2CE0 * i;
		R32(f + TXB_SIZE * i + TXB_NEXT) = f + TXB_SIZE * (i + 1);
	}
	R32(f + TXB_SIZE * 0x7FF + TXB_NEXT) = 0;
	ends = f + TXB_SIZE * 0x800;		/* the 8 that follow, for the control frames */
	bend = b + 0x2CE0 * 0x800;

	p = os_alloc_pool2(0x200, 0x20, NAME(S_TXNED));
	if (p == 0)
		return 0;
	R32(PKT_FREE) = p;
	for (i = 0; i < 8; i++) {
		slot = p + SLOT_SIZE * i;
		R8(slot + SLOT_FLAGS) = 1;
		R8(slot + SLOT_POST) = 2;
		R8(slot + SLOT_FRAMES) = 1;
		R8(slot + SLOT_KEY) = 0xFF;
		R32(slot + SLOT_NEXT) = slot + SLOT_SIZE;
		R32(slot + SLOT_BUFFER) = ends + TXB_SIZE * i;
		R32(ends + TXB_SIZE * i + TXB_FRAME) = bend + 0x40 * i;
	}
	R32(p + SLOT_SIZE * 7 + SLOT_NEXT) = 0;

	/* what the host is told of the received frames: 0x4000 records (RXD), all free */
	p = os_alloc_pool2(0x80000, 0x20, NAME(S_RXDESC));
	if (p == 0)
		return 0;
	R32(RO_DESC_FREE) = p;
	chain(p, RXD_SIZE, RXD_OUT, 0x3FFF);
	R32(p + RXD_SIZE * 0x3FFF + RXD_OUT) = 0;
	R32(RO_WAIT) = RO_WAIT;		/* an empty list: RXD_NEXT and RXD_PREV of its head */
	R32(RO_WAIT + RXD_PREV) = RO_WAIT;

	p = os_alloc_pool1(0x1900, 0x20);
	if (p == 0)
		return 0;
	R32(RO_FRAME_FREE) = p;
	chain(p, ROF_SIZE, ROF_NEXT, 99);	/* the 100 entries of the frames on their way */
	R32(p + ROF_SIZE * 99 + ROF_NEXT) = 0;

	/* the ring of the four PPDUs under way; as in the stock, PPDU_PREV of the last one is not set */
	R32(RX_PPDUS + PPDU_NEXT) = RX_PPDUS + PPDU_SIZE;
	R32(RX_PPDUS + PPDU_SIZE + PPDU_NEXT) = RX_PPDUS + PPDU_SIZE * 2;
	R32(RX_PPDUS + PPDU_SIZE + PPDU_PREV) = RX_PPDUS;
	R32(RX_PPDUS + PPDU_SIZE * 2 + PPDU_NEXT) = RX_PPDUS + PPDU_SIZE * 3;
	R32(RX_PPDUS + PPDU_SIZE * 2 + PPDU_PREV) = RX_PPDUS + PPDU_SIZE;
	R32(RX_PPDUS + PPDU_PREV) = RX_PPDUS + PPDU_SIZE * 3;
	R32(RX_PPDUS + PPDU_SIZE * 3 + PPDU_NEXT) = RX_PPDUS;
	R32(RX_PPDU_NEXT) = RX_PPDUS + PPDU_SIZE * 3;

	a = os_alloc_pool1(0x460C, 0x4000);
	R32(QUEUE_MEMORY) = a;
	if (a == 0)
		return 0;
	b = os_alloc_pool1(0x22600, 0x20);
	R32(UNIT_MEMORY) = b;
	if (b == 0)
		return 0;
	q = a + 0x3000;
	R32(EV_RING_START) = q;
	R32(q + 0x1600) = 0;
	R32(EV_RING_READ) = q;
	R32(q + 0x1604) = 0;
	R32(q + 0x1604 + 4) = 0x800F0000;

	/* the 14 hardware queues, from the last one down: the table of each is in the block a, its descriptors are in the block b (the queues 8 .. 13 have half of them, twice in the table) */
	for (i = 0; i < 14; i++) {
		w = 13 - i;
		e = QUEUE_BLOCKS + HWQ_SIZE * 13 - HWQ_SIZE * i;
		hi = w & 8;
		if (hi) {
			R32(e + HWQ_DOORBELL) = MAC_REGS + 0x1530 + 8 * w;
			R8(e + HWQ_MASK) = 0x3F;
			R32(e + HWQ_TABLE) = a + ((w + (w >= 0xB ? 9 : 8)) << 9);
		} else {
			R32(e + HWQ_DOORBELL) = MAC_REGS + 0x40 + 8 * w;
			R32(e + HWQ_TABLE) = a + (w << 9);
			R8(e + HWQ_MASK) = 0x7F;
		}
		R8(e + HWQ_BELL_MASK) = 0xFF;
		R8(e + HWQ_BELL_SHIFT) = 1;
		macd = hi ? b + 0xC800 + 0x1900 * w : b + 0x3200 * w;
		R32(e + HWQ_DESC) = macd;
		R8(e + HWQ_NUMBER) = w;
		for (j = 0; j < 0x80; j++) {
			if (j == 0x40 && hi)
				macd -= 0x1900;
			R32(macd + MACD_NEXT) = macd + MACD_SIZE;
			R8(macd + MACD_QUEUE) = w + 0x80;
			R32(macd + MACD_RESULT) = 1;
			R8(macd + MACD_ANSWER) = 2;
			R16(macd + MACD_MEMBER) = 4;
			R32(macd + MACD_NOTE) = q + 0x1604;
			R32(R32(e + HWQ_TABLE) + 4 * j) = macd;
			macd += MACD_SIZE;
		}
		cnt = hi ? 0x40 : 0x80;
		R32(macd - MACD_SIZE + MACD_NEXT) = macd - MACD_SIZE * cnt;
	}
	R8(DP_STATE + 0x5EB) = 0;
	R8(DP_STATE + 0x607) = 1;
	R32(SPARE_UNIT_0) = QUEUE_BLOCKS + HWQ_SIZE * 8;
	R32(SPARE_UNIT_1) = QUEUE_BLOCKS + HWQ_SIZE * 11;

	p = os_alloc_pool2(0x348000, 0x20, NAME(S_RXQUEUE));
	R32(UNIT_BLOCKS) = p;
	if (p == 0)
		return 0;
	R32(RX_QUEUE_UNKNOWN) = p + 0x347BA0;

	p = os_alloc_pool2(0xFF4, 0x20, NAME(S_HASHBUCKETS));
	R32(HASH_BUCKETS) = p;
	if (p == 0)
		return 0;

	p = os_alloc_pool2(0x13C0, 0x20, NAME(S_HASHENTS));
	if (p == 0)
		return 0;
	R32(HASH_FREE) = p;
	chain(p, 16, 0, 315);

	p = os_alloc_pool2(0x100400, 0x1000, NAME(S_ACNT));
	R32(ACNT_START) = p;
	if (p == 0)
		return 0;
	R32(ACNT_END) = p + 0x100000;
	R8(p + 0x100000 + 2) = 1;
	R32(ACNT_WRITE) = p;
	R32(ACNT_READY) = p;
	R32(ACNT_READ) = p;
	R32(ACNT_SPARE) = p + 0x100000 + 4;
	R16(RX_BYTES_MAX) = 0xA8C;
	R16(RTS_LENGTH) = 0x900;
	R16(RTS_DURATION) = 0x7FFF;
	R32(TX_QUOTA_STEP) = 8;

	p = os_alloc_pool2(0x23B, 0x20, NAME(S_TXQOTA));
	R32(TX_QUOTA_TABLE) = p;
	if (p == 0)
		return 0;

	/* two tables of 17 pairs: -1 / -1 words, then 0xFF / 0x3FFFF */
	p = os_alloc_pool2(0x110, 0x20, NAME(S_TXLIM));
	R32(TX_LIMITS) = p;
	if (p == 0)
		return 0;
	for (i = 0; i < 34; i++)
		R32(p + 4 + 8 * i) = 0xFFFFFFFF;

	p = os_alloc_pool2(0x110, 0x20, NAME(S_TXLIM));
	R32(TX_LIMITS_FIXED) = p;
	if (p == 0)
		return 0;
	for (i = 0; i < 34; i++)
		R32(p + 4 + 8 * i) = (i & 1) ? 0x3FFFF : 0xFF;

	/* receive buffer pool: 32 blocks of 0x240 bytes, cleaned from the cache, chained */
	p = os_alloc_pool2(0x4800, 0x20, NAME(S_RXLBFF));
	if (p == 0)
		return 0;
	for (a = p & ~0x1FU; a < p + 0x4800; a += 0x20)
		dc_clean(a);
	R32(RO_BUF_FREE) = p;
	chain(p, 0x240, 0, 31);

	i = os_tmr_init();
	if (i != 0)
		return i;
	os_desc_tables();

	/* status words of the MAC, then the ThreadX objects of the driver */
	R32(REG_ACNT_HEAD) = 0;
	R32(REG_ACNT_TAIL) = 0;
	R32(REG_TX_HEAD) = 0;
	R32(REG_TX_TAIL) = 0;
	R32(REG_TXDONE_HEAD) = 0;
	R32(REG_TXDONE_TAIL) = 0;
	R32(REG_RXDONE_HEAD) = 0;
	R32(REG_RXDONE_TAIL) = 0;
	ROM_TX(ROM_MUTEX_CREATE, n_f4_t)(CHANNEL_MUTEX, S_CHAN_MUTEX, 1, 0x34);
	ROM_TX(ROM_SEMAPHORE_CREATE, n_f4_t)(DP_SEMAPHORE, S_DMA_SEM, 0, 0x20);
	ROM_TX(ROM_SEMAPHORE_CREATE, n_f4_t)(RPC_DONE, S_RPC_SEM, 0, 0x20);
	ROM_TX(ROM_MUTEX_CREATE, n_f4_t)(RPC_MUTEX, S_RPC_MUTEX, 1, 0x34);
	ROM_TX(ROM_THREAD_CREATE, n_f11_t)(DP_THREAD, S_DMA_PROC, AT_DP_TASK, 0, DP_STACK, 0x1000, 3, 3, 0, 1, 0xC0);
	ROM_TX(ROM_THREAD_RESUME, n_f2_t)(DP_THREAD, 2);

	R32(REG_TIMER_MATCH_3) = 0x17;
	w = R32(REG_TIMER_CTRL) & ~0xF000U;
	R32(REG_TIMER_CTRL) = w | 0x8000;
	R32(REG_TIMER_CTRL) = w | 0x3000;
	w = R32(REG_TIMER_MASK);
	R32(REG_TIMER_MATCH) = 8;
	R32(REG_TIMER_MASK) = w | 8;
	w = R32(REG_TIMER_CTRL) & ~0xFU;
	R32(REG_TIMER_CTRL) = w | 8;
	R32(REG_TIMER_CTRL) = w | 3;
	w = R32(REG_TIMER_MASK);
	R32(REG_TIMER_MASK) = w | 1;

	R32(MAC_REGS + 0x15A0) = R32(QUEUE_MEMORY) + 0x2000;
	R32(REG_TX_RING_0) = R32(QUEUE_MEMORY);
	R32(REG_EV_RING_START) = R32(EV_RING_START);
	R32(REG_EV_RING_END) = R32(EV_RING_START) + 0x15FC;
	R32(MAC_REGS + 0x9B8) = 0;
	R32(MAC_REGS + 0x868) = R32(MAC_REGS + 0x868) & ~0x80U;
	R32(MAC_REGS + 0x80C) = (R32(MAC_REGS + 0x80C) & ~0x800U) | 0x100;
	R32(REG_CTRL) = R32(REG_CTRL) | 0x20000000;
	R32(REG_RX_RING) = R32(RX_RING);
	R32(REG_RX_RING_SIZE) = 0x200;
	R32(REG_RX_RESET) = 0x80000000;
	R32(MAC_REGS + 0x320) = 2;
	R32(REG_RX_ENABLE) = 1;
	R32(REG_RX_POSTED) = 0;
	R32(REG_IRQ_CAUSE_A) = 0;
	R32(REG_IRQ_CAUSE_C) = 0;
	R32(REG_IRQ_CAUSE_B) = 0;
	R32(REG_TX_DONE) = 0;
	R32(MAC_REGS + 0x51C) = 0x9C08A882;
	R32(REG_IRQ_MASK_A) = 0x9C08A882;
	R32(REG_IRQ_MASK_C) = 0x19F0C0;
	R32(REG_IRQ_MASK_B) = 4;
	R32(MAC_REGS + 0xE08) = 1;
	R32(INTR_REGS + 0x1C) = 0x400;
	for (i = 0x2C8; i >= 0x2B0; i -= 4)
		R32(MAC_REGS + i) = 0x200;
	R32(MAC_REGS + 0x2CC) = 0x32;
	os_bank_rmw(0x6AC, 3, 1);
	os_mu_init();
	R32(REG_MU_REPORTS) = R32(MU_REPORTS);
	w = R32(REG_MU_REPORTS_AT) & 0x1FFF;
	R32(REG_MU_REPORTS_AT) = w | ((w ^ 0x1000) << 16);
	R32(MAC_REGS + 0xD68) = 0x1000400;
	R32(REG_MU_REPORTS_SEQ) = 0x80;
	os_visit_init();
	os_cont_tx_memory_get();
	R8(NDPA_STATE) = 1;
	os_memset_lib((uint8_t *)(uintptr_t)ZEROED_BLOCK, 0x200, 0);
	p = os_alloc_pool1(0x3000, 0x20);
	R32(ECU_WORK) = p;
	return p;
}
