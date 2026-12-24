/* access.h - registers and memory by their address, helpers shared by the sources of os/ */
#ifndef ACCESS_H
#define ACCESS_H
#include "map.h"
#include <stdint.h>

#define R8(a)  (*(volatile uint8_t *)(uintptr_t)(a))
#define R16(a) (*(volatile uint16_t *)(uintptr_t)(a))
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define PTR(a) ((void *)(uintptr_t)(a))

/* the two addresses of six bytes are the same; they may start on any halfword */
static inline int same_addr(uint32_t a, uint32_t b)
{
	return R32(a) == R32(b) && R16(a + 4) == R16(b + 4);
}

/* the record of the station n (ASSOC) */
#define STA(n) (STA_RECORDS + 108u * (n))
#endif
