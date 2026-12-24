/* mem_pool.h - the ring of the accounting records of the device (ACN), shared by the stock functions 0x3EB74, 0x3EC44 and 0x3ED1C. A record never crosses a 4
 * KB page: what is left of the page is a record of code 1, and the search goes on in the next page, or at the start of the ring. When the ring is full, and
 * from then on as long as ACNT_LOST is not 0, the record is only counted there and written in ACNT_SPARE. The caller masks the interrupts, and writes the
 * code of the record last. */
#ifndef MEM_POOL_H
#define MEM_POOL_H
#include "map.h"
#include "records.h"
#include "firmware.h"

static inline uint32_t blk_get(uint32_t n)
{
	uint32_t cur, nx, t, k;

	if (R32(ACNT_LOST) == 0) {
		cur = R32(ACNT_WRITE);
		for (;;) {
			k = R32(ACNT_READ);
			nx = cur + (n << 2);
			if (k > cur && k <= nx)
				break;
			if (((cur ^ nx) >> 12) == 0) {
				R16(cur + ACN_CODE) = 0;
				R8(cur + ACN_WORDS) = (uint8_t)n;
				t = R32(CLOCK_US);
				R32(cur + ACN_TIME) = t;
				R32(ACNT_WRITE) = nx;
				return cur;
			}
			R16(cur + ACN_CODE) = 1;
			R8(cur + ACN_WORDS) = (uint8_t)((0x1000 - cur) >> 2);
			t = R32(CLOCK_US);
			R32(cur + ACN_TIME) = t;
			cur = (cur & ~0xFFFu) + 0x1000;
			if (R32(ACNT_END) > cur)
				continue;
			cur = R32(ACNT_START);
			if (R32(ACNT_READ) > cur)
				continue;
			break;
		}
	}
	t = R32(ACNT_LOST);
	k = R32(ACNT_SPARE);
	R32(ACNT_LOST) = t + 1;
	return k;
}
#endif
