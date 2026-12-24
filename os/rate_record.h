/* rate_record.h - the parts of a rate control record (RCT) that several functions put back to nothing */
#ifndef RATE_RECORD_H
#define RATE_RECORD_H
#include "records.h"

/* what was counted since the last verdict */
static inline void rate_counts_clear(uint32_t p)
{
	R32(p + RCT_VERDICT_MS) = 0;
	R32(p + RCT_TRIES_OUT) = 0;
	R32(p + RCT_CLEARED_10) = 0;
	R32(p + RCT_FAILED) = 0;
	R32(p + RCT_TRIES) = 0;
	R32(p + RCT_TRIES_ALL) = 0;
}

/* how far its failures have gone */
static inline void rate_failures_clear(uint32_t p)
{
	R32(p + RCT_CLEARED_254) = 0;
	R32(p + RCT_SILENT) = 0;
	R32(p + RCT_STEPS_DOWN) = 0;
	R32(p + RCT_CLEARED_64) = 0;
}

/* the record of the station v, that has no rate yet nor a group */
static inline void rate_record_new(uint32_t p, uint32_t v)
{
	R32(p + RCT_STATION) = v;
	rate_counts_clear(p);
	R32(p + RCT_CLEARED_14) = 0;
	R32(p + RCT_USED) = 0;
	R32(p + RCT_RATE_MS) = 0;
	R32(p + RCT_WAIT_MS) = 10;
	R32(p + RCT_STATE) = 0;
	R32(p + RCT_MU_LOW_MS) = 0;
	R32(p + RCT_MU_INDEX) = 0;
	R8(p + RCT_MEMBERS) = 0;
	R8(p + RCT_CLEARED_241) = 0;
	R8(p + RCT_SESSIONS) = 0;
	R32(p + RCT_CLEARED_238) = 0;
	R32(p + RCT_VHT_INDEX) = 0xFF;
	R8(p + RCT_HT_FIRST) = 0xFF;
	os_fill5((uint8_t *)(uintptr_t)(p + RCT_LOWEST), 0xFF);
}

#endif
