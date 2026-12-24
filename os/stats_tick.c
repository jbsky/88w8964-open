/* stats_tick.c - stock 88W8964 function rewritten in C: 0x5970 (the periodic load / airtime
 * statistics: the busy / tx / rx / idle counters of the MAC are turned into percentages, the packet counters of the
 * last two snapshots into rates, the noise minimum and average are kept, the ten 10000-scaled counters are published). */
#include "map.h"
#include "records.h"
#include "firmware.h"

void os_host_irq_15(void);
uint32_t os_cpsr_mask_d4(uint32_t m);

#define ROM_UDIV(n, d) (STOCK(ROM_DIVIDE, uint32_t (*)(uint32_t, uint32_t))((n), (d)))

#define MAC_EN  0x0FFC0FFCu
#define LIM     0xF4240

/* the ten publishing divisions: source word of B, destination halfword of S */
static const uint8_t pub[10][2] = {
	{0x54, 0x50}, {0x68, 0x5A}, {0x58, 0x52}, {0x6C, 0x5C}, {0x5C, 0x54},
	{0x70, 0x5E}, {0x60, 0x56}, {0x74, 0x60}, {0x64, 0x58}, {0x78, 0x62},
};

/* percentage of v in total t: 100 when v is above t (unsigned), else v * 100 / t (32-bit wrap, ROM unsigned divide;
 * t == 0 reaches the ROM) */
static uint32_t pct(uint32_t v, uint32_t t)
{
	if (v > t)
		return 100;
	return ROM_UDIV(v * 100, t);
}

/* the fragment 0x1368 that the stock function jumps to (it belongs to no function): the word 2 at REG_HOST_IRQ; when
 * the word TASK_NOTIFY is non-zero, the pair at +0x18 / +0x1C is read and the second word stored at the address the
 * first one holds (ldrd r0, r1 then str r1, [r0]) */
static void tail_1368(void)
{
	uint32_t a, b;

	R32(REG_HOST_IRQ) = 2;
	if (R32(TASK_NOTIFY) != 0) {
		a = R32(NOTIFY_AT);
		b = R32(NOTIFY_VALUE);
		R32(a) = b;
	}
}

/* stock 0x5970 (no argument; void; pushes r4-fp, ip, lr): returns at once when the byte STATS_ENABLED is zero.  Else the MAC
 * enable word is written, the pointer word TASK_TRACE (when set) gets its +0x20 set to 1 after acknowledging (1408) if the
 * MAC word +0x3F8 is non-zero, or cleared if it is zero.  With IRQs masked (os_cpsr_mask_d4(0x80), the saved state
 * restored at the end, the second saved state passed back as the argument of the third call) the three counters at
 * AIR_COUNTS are taken and cleared; the elapsed time is accumulated in TIME_BUSY_TOTAL.  The total, the time and the counters
 * give the load percentage (running average in B + 8, x - x/16 + new), the other percentages and the rates of the two
 * snapshot rows (index word +0x3C swapped, the new row passed to the empty function 0x20FB0): the five words are
 * stored raw, then clamped to 1000000 and stored again, +0x34 being max(a - b, 0).  When the two halfwords at P + 0x5C /
 * +0x5E are equal the noise byte is taken (minimum kept in B + 0x48, running average in B + 0x50, countdown reloaded
 * to 0x3C with the minimum reset to 0xFF).  The ten counters are divided by 10000 into halfwords.  Quirks: the
 * percentages are 100 when the value exceeds the total (unsigned), and not rounded; a zero total with a zero value
 * reaches the ROM division by 0; the working time is added with bit 31 of the clock dropped.  The exit goes through
 * the fragment 0x1368 (tail_1368), but not the early return. */
void os_stats_tick(void)
{
	uint32_t p, r2, c8, k, v, fp, tot, r5, sl, r6, r8, ra, rb, a, old, nw;
	uint32_t r0, r1, r3, ip, d, i;

	if (R8(STATS_ENABLED) == 0)
		return;
	R32(REG_MARK) = MAC_EN;
	r2 = R32(TICK_ASKED);
	p = R32(TASK_TRACE);
	if (r2 != 0) {
		if (p != 0)
			R32(p + TRB_ASKED) = 1;
		os_host_irq_15();
	} else if (p != 0)
		R32(p + TRB_ASKED) = 0;
	c8 = os_cpsr_mask_d4(0x80);
	r5 = R32(AIR_COUNTS);
	sl = R32(AIR_COUNT_1);
	r6 = R32(AIR_COUNT_2);
	R32(AIR_COUNT_2) = 0;
	R32(AIR_COUNTS) = 0;
	R32(AIR_COUNT_1) = 0;
	k = os_cpsr_mask_d4(0x80);
	v = R32(REG_TIME_BUSY);
	a = R32(TIME_BUSY_TOTAL);
	R32(TIME_BUSY_TOTAL) = (v & 0x7FFFFFFF) + a;
	os_cpsr_mask_d4(k);
	fp = R32(TIME_BUSY_TOTAL);
	os_cpsr_mask_d4(c8);
	v = R32(CLOCK_US);
	r0 = R32(LOAD_STATE);
	R32(LOAD_STATE) = v;
	tot = v - r0;
	r1 = R32(LOAD_BUSY_TOTAL);
	R32(LOAD_BUSY_TOTAL) = fp;
	r0 = R32(REG_TIME_BUSY_2);
	r8 = fp - r1;
	r6 = pct(r0 + r6 + r5, tot);
	r0 = R32(LOAD_MEAN);
	fp = r0 + (r6 - (r0 >> 4));
	R32(LOAD_MEAN) = fp;
	r8 = pct(r8, tot);
	R32(TRACE_BUSY) = r8;
	R32(TRACE_SHARE_0) = pct(r5, tot);
	r0 = pct(sl, tot);
	R32(TRACE_SHARE_1) = r0;
	R32(TRACE_LOAD_MEAN) = fp >> 4;
	R32(TRACE_LOAD) = r6;
	R32(LOAD_BUSY) = r8;
	R32(LOAD_NOW) = R32(TRACE_LOAD);
	if ((R8(CFG_FLAGS) & 0x40) == 0)
		R32(TRACE_WORK) = 0;
	else {
		if (R32(WORK_ON) != 0) {
			r0 = R32(WORK_SINCE);
			r2 = R32(LOAD_STATE);
			r1 = R32(WORK_TIME);
			R32(WORK_TIME) = r2 - r0 + r1;
			R32(WORK_SINCE) = R32(LOAD_STATE);
		}
		R32(TRACE_WORK) = pct(R32(WORK_TIME), tot);
		R32(WORK_TIME) = 0;
	}
	old = R32(LOAD_SNAPSHOT);
	nw = 1 - old;
	R32(LOAD_SNAPSHOT) = nw;
	ra = LOAD_STATE + old * 20 + 0x14;
	rb = LOAD_STATE + nw * 20 + 0x14;
	r1 = R32(rb + LSN_TIME) - R32(ra + LSN_TIME);
	r0 = R32(rb + LSN_ACCESSES);
	r2 = R32(ra + LSN_ACCESSES);
	ip = R32(ra + LSN_TIME_ALL);
	R32(TRACE_RATE_1) = r1;
	r0 = r0 - r2;
	r3 = R32(rb + LSN_TIME_ALL) - ip;
	d = r1 < r3 ? r3 - r1 : 0;
	r0 = r0 * R32(CFG_ACCESS_US) + r1;
	R32(TRACE_RATE_TIME) = r0;
	r2 = R32(rb + LSN_TIME_2) - R32(ra + LSN_TIME_2);
	R32(TRACE_RATE_2) = r2;
	ip = R32(rb + LSN_TIME_3) - R32(ra + LSN_TIME_3);
	R32(TRACE_RATE_3) = ip;
	R32(TRACE_RATE_LOST) = d;
	if (r1 > LIM)
		r1 = LIM;
	R32(TRACE_RATE_1) = r1;
	if (r0 > LIM)
		r0 = LIM;
	if (r2 > LIM)
		r2 = LIM;
	R32(TRACE_RATE_TIME) = r0;
	if (ip > LIM)
		ip = LIM;
	R32(TRACE_RATE_2) = r2;
	R32(TRACE_RATE_3) = ip;
	R32(TRACE_RATE_LOST) = d <= LIM ? d : LIM;
	R32(LOAD_BITS_TX) = r0;
	R32(LOAD_BITS_RX) = R32(TRACE_RATE_2);
	if (R16(CFG_CHANNEL_SET) == R16(CFG_CHANNEL)) {
		r0 = R8(NOISE_LAST);
		R8(NOISE_LAST) = 0;
		if (r0 != 0) {
			if (R8(NOISE_MIN) > r0)
				R8(NOISE_MIN) = r0;
			r1 = R32(NOISE_MEAN);
			if (r1 != 0)
				r1 = r1 - (r1 >> 4) + r0;
			else
				r1 = r0 << 4;
			R32(NOISE_MEAN) = r1;
			R32(TRACE_NOISE) = r0;
			R32(TRACE_NOISE_MEAN) = R32(NOISE_MEAN) >> 4;
			R32(TRACE_NOISE_MIN) = R8(NOISE_MIN);
		}
		r0 = R32(NOISE_MIN_LEFT) - 1;
		R32(NOISE_MIN_LEFT) = r0;
		if (r0 == 0) {
			R8(NOISE_MIN) = 0xFF;
			R32(NOISE_MIN_LEFT) = 0x3C;
		}
	}
	for (i = 0; i < 10; i++)
		R16(TRACE_STATE + pub[i][1]) = (uint16_t)ROM_UDIV(R32(LOAD_STATE + pub[i][0]), 0x2710);
	tail_1368();
}
