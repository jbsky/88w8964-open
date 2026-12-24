/* open_calls.h - open functions called from older files in place of a stock veneer (STOCK()).  K&R declarations
 * on purpose: the callers keep their own function-pointer casts, and the defining files do not include this. */
#ifndef OPEN_CALLS_H
#define OPEN_CALLS_H
extern uint32_t os_code_map_width();
extern uint32_t os_const_ff();
extern uint32_t os_mask_or();
extern uint32_t os_mu_station_drop();
extern uint32_t os_timer_core_exclude();
extern uint32_t os_trace();
extern uint32_t os_spectral_running();
#endif
