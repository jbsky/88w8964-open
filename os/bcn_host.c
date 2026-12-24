/* bcn_host.c - OS_HOST_BEACON, not in the stock: the beacon of an interface is the frame the host built (mac80211), every element of it.
 *
 * The host command 0x11A0 leaves the body of that frame here; the beacon builder 0x3A174, which runs for each beacon slot, then puts it in the frame of the slot
 * in place of the one it makes of the records 0x1101 and the element lists.  One element stays ours: the TIM (number, DTIM count, group bit and map), which says what
 * the queues of this firmware hold for the stations asleep.  The hardware sends the frame on its own clock and writes the time stamp. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "bcn_host.h"

#define UNITS_MAX 16u
#define BODY_MAX 0x200u			/* host body without its TIM: the frame of a slot has 0x238 bytes for it and the TIM */
#define FRAME_MAX (BCN_SLOT_SIZE - BCN_SLOT_FRAME - HDR_SIZE)

struct bcn {
	uint16_t len, tim;		/* body length without the TIM; where the TIM goes */
	uint16_t csa, ecsa;		/* where the countdown byte of the elements 37 / 60 is, 0 = none */
	uint8_t body[0x238];
};

/* free memory of this firmware (OS_BCN_MEM): two buffers per interface, the one in use is named by CUR (0 = none), so that the
 * interrupt that builds a beacon always sees a whole one */
#define BUF(n, k) ((volatile struct bcn *)(uintptr_t)(OS_BCN_MEM + 0x40 + ((n) * 2 + (k)) * sizeof(struct bcn)))
#define CUR(n) (*(volatile uint32_t *)(uintptr_t)(OS_BCN_MEM + 4 * (n)))

_Static_assert(OS_BCN_MEM + 0x40 + 32 * sizeof(struct bcn) <= 0xD4860000u, "beacons past the free memory");

/* at start: the memory keeps what an earlier firmware left */
void os_bcn_init(void)
{
	uint32_t n;

	for (n = 0; n < UNITS_MAX; n++)
		CUR(n) = 0;
}

void os_bcn_clear(uint32_t n)
{
	if (n < UNITS_MAX)
		CUR(n) = 0;
}

/* host command 0x11A0, q: header (+2 the length of the command, +5 the interface), +8 halfword len, +10 zero, +12 the body from the time stamp on.
 * len 0 = back to the beacon of the firmware.  Returns 0 when the body is not a whole one with a TIM or does not fit: the former one stays. */
uint32_t os_bcn_set(const uint8_t *q)
{
	const uint32_t n = q[5], size = q[2] | (uint32_t)q[3] << 8, len = q[8] | (uint32_t)q[9] << 8;
	const uint8_t *b = q + 12;
	volatile struct bcn *s;
	uint32_t off, el, tim = 0, cut = 0, csa = 0, ecsa = 0, i, k;

	if (n >= UNITS_MAX)
		return 0;
	if (len == 0) {
		CUR(n) = 0;
		return 1;
	}
	if (size < 12 || len > size - 12 || len < 12)
		return 0;
	for (off = 12; off < len; off += el) {
		if (len - off < 2)
			return 0;
		el = 2u + b[off + 1];
		if (el > len - off)
			return 0;
		if (b[off] == 5 && tim == 0) {
			tim = off;
			cut = el;
		} else if (b[off] == 37 && el == 5) {
			csa = off - cut + 4;
		} else if (b[off] == 60 && el == 6) {
			ecsa = off - cut + 5;
		}
	}
	if (tim == 0 || tim > 0xE0 || len - cut > BODY_MAX)	/* the slot descriptor has one byte for the place of the TIM */
		return 0;
	k = CUR(n) == (uint32_t)(uintptr_t)BUF(n, 0);
	s = BUF(n, k);
	for (i = 0; i < len - cut; i++)
		s->body[i] = b[i < tim ? i : i + cut];
	s->len = len - cut;
	s->tim = tim;
	s->csa = csa;
	s->ecsa = ecsa;
	__asm__ volatile("dsb" : : : "memory");
	CUR(n) = (uint32_t)(uintptr_t)s;
	return 1;
}

/* a channel switch announced by the host: one beacon less to go, down to 1 */
static inline void count(volatile struct bcn *s, uint32_t at)
{
	if (at != 0 && s->body[at] > 1)
		s->body[at]--;
}

/* the builder 0x3A174 has made the frame f of the interface n (halfword 0 its length, header at +2, body at +0x20): the body of the host takes its place.  The time stamp, the
 * first 8 bytes, is the hardware's. */
void os_bcn_put(uint32_t n, uint32_t f)
{
	volatile struct bcn *s;
	uint32_t tim = R32(BCN_TIMS) + (n << 8), tl = 2u + R8(tim + TIM_BYTES), i, d;

	if (n >= UNITS_MAX || CUR(n) == 0)
		return;
	s = (volatile struct bcn *)(uintptr_t)CUR(n);
	if (s->len + tl > FRAME_MAX)
		return;
	d = f + HDR_SIZE;
	for (i = 8; i < s->tim; i++)
		R8(d + i) = s->body[i];
	d += s->tim;
	R32(BCN_TIM_AT + 4 * n) = d;
	for (i = 0; i < tl; i++)
		R8(d + i) = R8(tim + i);
	if (R8(tim + TIM_COUNT) != 0)		/* the group bit is for the DTIM beacon alone */
		R8(d + TIM_CONTROL) = R8(tim + TIM_CONTROL) & ~1u;
	d += tl;
	for (i = s->tim; i < s->len; i++)
		R8(d++) = s->body[i];
	R16(f + HDR_BYTES) = s->len + tl;
	count(s, s->csa);
	count(s, s->ecsa);
}
