/* bcn_host.h - step bcn1: beacons built by the host (os/bcn_host.c) */
#pragma once
#include <stdint.h>

#define OS_BCN_MEM 0xD485B000u		/* 0x40 + 32 * 0x240 bytes at the end of the free memory; the code ends below */

void os_bcn_init(void);
void os_bcn_clear(uint32_t n);
uint32_t os_bcn_set(const uint8_t *q);
void os_bcn_put(uint32_t n, uint32_t f);
