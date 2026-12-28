/* firmware.h - what the files of os/ share: the helpers to call the boot ROM and the Thumb library, and the prototypes of the open functions.
 *
 * An open function is called by a plain C call.  ROM services go through ROM_TX() / TX1() / TX2() / ROM_UDIV(), Thumb services through THUMB(), a
 * function known by its address alone through STOCK() (os.h). */
#ifndef FIRMWARE_H
#define FIRMWARE_H
#include "map.h"
#include "access.h"
#include "os.h"

/* ROM unsigned division (quotient in r0): the routine the stock code calls (clobbers r12) */
#define ROM_UDIV(n, d) (STOCK(ROM_DIVIDE, uint32_t (*)(uint32_t, uint32_t))((n), (d)))

/* open functions */
uint32_t os_bank_read(uint32_t n);
void os_bank_write(uint32_t n, uint32_t v);
void os_bank_load(const uint16_t *p);
void os_memcpy(uint8_t *d, const uint8_t *s, uint32_t n);
void os_memset_std(uint8_t *d, uint32_t v, uint32_t n);
int32_t os_memcmp_i8(const uint8_t *a, const uint8_t *b, uint32_t n);
uint32_t os_vht_time(uint32_t a, uint32_t b, uint32_t c, int32_t d);
uint32_t os_ht_time(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_hash_find_masked(uint32_t a, const uint16_t *p);
uint32_t os_hash_find_exact(uint32_t a, const uint16_t *p);
uint32_t os_popcount(uint32_t x);
uint32_t os_zero3(uint32_t *p);
uint32_t os_sta_width(uint32_t n);
uint32_t os_code_find(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_chan_map_code(uint32_t x, uint32_t m);
uint32_t os_irq_mask_a_set(uint32_t m, uint32_t on);
uint32_t os_fill5(uint8_t *p, uint32_t v);
uint32_t os_rate_trial_begin(uint32_t *p, uint32_t a);
uint64_t os_udiv64_body(uint64_t n, uint64_t d, uint64_t *rem);
uint64_t os_sdiv64_body(int64_t n, int64_t d, uint64_t *rem);

/* os_bank_load followed by what the stock leaves in r0: the address after the terminating
 * {0xFF, 0xFF} pair of the list when the bank is enabled (word IO_WRITE_ON != 0), else the list
 * address.  The tail-calling stock functions return it (the open os_bank_load returns nothing). */
static inline uint32_t bank_load_ret(const uint16_t *p)
{
	os_bank_load(p);
	if (R32(IO_WRITE_ON) == 0)
		return (uint32_t)(uintptr_t)p;
	for (;;) {
		uint32_t a = p[0], b = p[1];

		p += 2;
		if (a == 0xFF && b == 0xFF)
			return (uint32_t)(uintptr_t)p;
	}
}

/* shared between files */
uint32_t os_rate_record_clear(uint8_t *p, uint32_t v);

/* ThreadX service of the boot ROM at addr (Thumb): ROM_TX(ROM_SEMAPHORE_GET, uint32_t (*)(uint32_t, uint32_t))(a, b) */
#define ROM_TX(addr, fnptr_type) STOCK((addr) | 1u, fnptr_type)


/* shared between files */
uint32_t os_clk_mode(uint32_t a);
uint32_t os_hash_add(uint32_t a, const uint16_t *p, uint32_t v);

#define TX1(addr) ROM_TX(addr, uint32_t (*)(uint32_t))
#define TX2(addr) ROM_TX(addr, uint32_t (*)(uint32_t, uint32_t))

/* open functions */
uint8_t *os_copy6(const uint8_t *src, uint8_t *dst);
uint32_t os_timing(int32_t a);
uint32_t os_hw_xfer_byte(uint32_t a);
uint32_t os_flash_read_byte(uint32_t a);

/* shared between files */
uint32_t os_reg_read(uint32_t a);
uint32_t os_reg_write(uint32_t a, uint32_t v);
uint32_t os_hw_put(uint32_t a, uint32_t b);
uint32_t os_hw_list_play(const uint16_t *p);

/* open functions */
uint32_t os_rate_speed(const uint32_t *p);
uint32_t os_chan_cmd_bank0(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_clk_sync(uint32_t a);
uint32_t os_tx_chains(void);
uint32_t os_slot_enter_value(uint32_t x, uint32_t n, uint32_t v, const uint32_t *pp, uint32_t s0, uint32_t s1, uint32_t s2);
uint32_t os_reg_or(uint32_t a, uint32_t b);
uint32_t os_reg_bic(uint32_t a, uint32_t b);

static inline uint32_t cpsr_read(void)
{
	uint32_t o;

	__asm__ volatile("mrs %0, apsr" : "=r"(o) : : "memory");
	return o;
}

static inline void cpsr_write_c(uint32_t v)
{
	__asm__ volatile("msr cpsr_c, %0" : : "r"(v) : "memory", "cc");
}

uint32_t os_chains_choose(uint32_t a, uint32_t b);
uint32_t os_scale(const uint32_t *p, uint32_t a, uint32_t sel);
uint32_t os_mu_unit_reset(uint8_t *p);
uint32_t os_flash_read_word(uint32_t a);
uint32_t os_cau_xfer(uint32_t a, uint32_t ch, const uint32_t *w, uint32_t n);
uint32_t os_access_waits_set(const uint32_t *p);
uint32_t os_group_rate_set(const uint8_t *p);
uint32_t os_legacy_rate_number(uint32_t k, uint8_t *out);
uint32_t os_req_code_kind2(uint32_t x, uint32_t m, uint32_t c);
uint32_t os_req_code_kind1(uint32_t x, uint32_t m);

uint32_t os_delay(uint32_t n);
uint32_t os_temp_base_read(void);
uint32_t os_temp_read(void);
uint32_t os_queue_limit(uint32_t p, uint32_t a, uint32_t f, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_mu_leak_max_set(uint32_t x);
uint32_t os_addr_get(uint8_t *dst, uint32_t c, uint32_t d);
uint32_t os_desc_post(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_mac_copy(uint8_t *d, const uint8_t *s);
uint32_t os_list_add(uint32_t *l, uint32_t *n);
uint32_t os_reg_low2(uint32_t a);
uint32_t os_setup_load(void);
uint32_t os_reg_mode(const uint8_t *p, uint32_t q, uint32_t m);
uint32_t os_chan_idx(int32_t x);
uint32_t os_code_map_status(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint8_t *q);
uint32_t os_pair_reg_write(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_iface_highest(void);
uint32_t os_beacon_slots_trim(void);
uint32_t os_beacon_clock_set(void);
uint32_t os_mac_dup(const uint8_t *a, uint8_t *b);
uint32_t os_sta_short_preamble(uint32_t n);
uint32_t os_sta_ldpc(uint32_t n, uint32_t k);
uint32_t os_sta_short_gi(uint32_t n, uint32_t b);
uint32_t os_rate_entry(uint32_t x);
uint32_t os_rate_word_build(uint32_t p, uint32_t a, uint32_t c, uint32_t b, uint32_t e);
void os_blk_clear(void);
void os_bank_bic(uint32_t n, uint32_t v);

/* bfi: the width low bits of v replace the field of w at lsb */
static inline uint32_t bfi(uint32_t w, uint32_t v, uint32_t lsb, uint32_t width)
{
	uint32_t m = ((1u << width) - 1) << lsb;

	return (w & ~m) | ((v << lsb) & m);
}

/* Thumb service at addr (bit 0 set, as the stock `blx imm` into Thumb code) */
#define THUMB(addr, fnptr_type) STOCK((addr) | 1u, fnptr_type)
typedef uint32_t (*g0_t)(void);
typedef uint32_t (*g1_t)(uint32_t);
typedef uint32_t (*g2_t)(uint32_t, uint32_t);
typedef uint32_t (*g3_t)(uint32_t, uint32_t, uint32_t);
typedef uint32_t (*g4_t)(uint32_t, uint32_t, uint32_t, uint32_t);
typedef uint32_t (*g5_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
typedef uint32_t (*g8_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);

uint32_t os_beacon_now(uint32_t n);
uint32_t os_rate_stations_reset(void);
uint32_t os_bank_setup(void);
uint32_t os_rec_get(uint32_t i, uint32_t d, uint32_t n);
uint32_t os_list_pop(uint32_t l);
uint32_t os_iface_off(uint32_t a);
uint32_t os_radar_setup(uint32_t a, uint32_t b, uint32_t c);

uint32_t os_const_mac_block(void);
uint32_t os_const_226(void);
uint32_t os_tab2_get_a(uint32_t a, uint32_t b, uint8_t *d, uint32_t n, uint32_t e);
uint32_t os_tab2_get_b(uint32_t a, uint32_t b, uint8_t *d, uint32_t n, uint32_t e);
uint32_t os_tab2_get_pair(uint32_t a, uint32_t b, uint8_t *d, uint8_t *f, uint32_t n, uint32_t e);
uint32_t os_tab4_get(uint32_t a, uint32_t b, uint8_t *d, uint32_t n);
uint32_t os_rx_quota_set(uint32_t n, const uint8_t *p);
int os_rx_for_interface(uint32_t f);	/* step addr1 */
uint32_t os_queues_enabled_set(uint32_t a);
uint32_t os_rx_stamp_set(uint32_t a, uint32_t b);
uint32_t os_bank_rmw(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_tick_wait(uint32_t n);
uint32_t os_acnt_note_word(uint32_t a, uint32_t b);
uint32_t os_rate_goodput_init(void);
void os_sta_one_stream_set(uint32_t n, uint32_t v);
uint32_t os_rate_record_init(uint32_t p, uint32_t a, uint32_t c, uint32_t d);
uint32_t os_queues_limit(uint32_t p, uint32_t q, uint32_t f, uint32_t v);
uint32_t os_answer_rates_read(void);
uint32_t os_own_addr_put(uint32_t n, const uint8_t *s, uint32_t f, uint32_t k);
uint32_t os_iface_on(uint32_t a);
uint32_t os_key_group_bind(const uint16_t *a, uint32_t b, uint32_t c);
uint32_t os_key_mark_cmd(uint32_t a, uint32_t n);
typedef uint32_t (*g7_t)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
uint32_t os_list_del(uint32_t *l, uint32_t *n);
uint32_t os_interp(const uint8_t *s, uint8_t *d);

#define R64(a) (*(volatile uint64_t *)(uintptr_t)(a))

uint64_t os_lsl64(uint32_t lo, uint32_t hi, uint32_t n);
uint64_t os_lsr64(uint32_t lo, uint32_t hi, uint32_t n);
uint64_t os_asr64(uint32_t lo, uint32_t hi, uint32_t n);
uint32_t os_rand(void);
uint32_t os_memmove_lib(uint8_t *d, const uint8_t *s, uint32_t n);
uint32_t os_memset_lib(uint8_t *d, uint32_t n, uint32_t v);
int32_t os_memcmp_lib(const uint8_t *a, const uint8_t *b, uint32_t n);
uint32_t os_strcpy(uint8_t *d, const uint8_t *s);
uint32_t os_ctype_cell(void);
uint32_t os_errno_cell(void);
uint32_t os_digit(uint32_t c, uint32_t base);
uint32_t os_strtoul(const uint8_t *s, uint32_t *end, uint32_t base);
uint32_t os_strtol(const uint8_t *s, uint32_t *end, uint32_t base);
uint32_t os_node_flush(uint8_t *p, uint32_t f);
uint32_t os_mac_init(void);
uint32_t os_f2i(uint32_t x);
uint32_t os_f2u(uint32_t x);
uint64_t os_f2d(uint32_t x);
uint32_t os_double_to_int(uint32_t lo, uint32_t hi);
uint32_t os_fmul(uint32_t a, uint32_t b);

/* stock 0xD480AE42 (Thumb tail, r0 = value, r1 = guard word): bit 31 of the guard set = at least half an ulp: r0 + 1, and when the guard shifted
 * left by one is then zero (exactly half: a tie) bit 0 of the result is cleared (round to nearest even) */
static inline __attribute__((always_inline)) uint32_t fl_round(uint32_t r0, uint32_t r1)
{
	if ((int32_t)r1 >= 0)
		return r0;
	r1 <<= 1;
	r0 += 1;
	if (r1 == 0)
		r0 &= ~1u;
	return r0;
}

/* stock 0xD480AE54 (Thumb tail, r0 = unnormalised significand, r1 = sticky word, r2 = sign, r3 = exponent for a significand with its top bit at
 * bit 23): normalises r0 by clz (a register shift: 32 gives 0), folds the bits of r1 shifted out into a sticky bit, exponent = r3 - clz + 7 (a
 * negative one gives 0), assembles significand + exponent + sign and rounds with the 8 bits that fall off */
static inline __attribute__((always_inline)) uint32_t fl_norm(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3)
{
	uint32_t ip = r0 ? (uint32_t)__builtin_clz(r0) : 32, g, e;

	r0 = ip >= 32 ? 0 : r0 << ip;
	if ((r0 | r1) == 0)
		return r0;
	if (r1) {
		uint32_t sh = 32 - ip, sticky = (ip >= 32 ? 0 : r1 << ip) != 0;

		r1 = sh >= 32 ? 0 : r1 >> sh;
		r1 |= sticky;
		r0 |= r1;
	}
	ip = r3 - ip;
	g = r0 << 24;
	r3 = r0 >> 8;
	e = ip + 7;
	if ((int32_t)e < 0)
		return 0;
	r0 = r3 + (e << 23) + r2;
	return fl_round(r0, g);
}

/* stock 0xD480AEAA (Thumb tail, r1:r0 = 64-bit value, r3:r2 = guard pair): the double version of the rounding; bit 63 of the guard set = round
 * up (carry into the high word), and when the guard pair shifted left by one is zero (a tie) bit 0 is cleared */
static inline __attribute__((always_inline)) uint64_t fl_round64(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3)
{
	uint32_t n2, n3;

	if ((int32_t)r3 >= 0)
		return ((uint64_t)r1 << 32) | r0;
	r0 += 1;
	if (r0 == 0)
		r1 += 1;
	n2 = r2 << 1;
	n3 = (r3 << 1) | (r2 >> 31);
	if ((n2 | n3) == 0)
		r0 &= ~1u;
	return ((uint64_t)r1 << 32) | r0;
}

uint32_t os_fadd(uint32_t a, uint32_t b);
uint32_t os_fdiv(uint32_t a, uint32_t b);
uint32_t os_d2f(uint32_t lo, uint32_t hi);
uint64_t os_scalbn_lib(uint32_t lo, uint32_t hi, uint32_t n);
uint32_t os_i2f(uint32_t x);
uint32_t os_u2f(uint32_t x);
uint64_t os_dnorm(uint32_t r0, uint32_t r1, uint32_t r2, uint32_t r3, uint32_t s0, uint32_t s1, uint32_t s2);
uint64_t os_int_to_double(uint32_t x);
uint64_t os_u2d(uint32_t x);
uint64_t os_dadd(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);
uint64_t os_dmul(uint32_t alo, uint32_t ahi, uint32_t blo, uint32_t bhi);

/* stock `mcr p15, 0, rX, c7, c6, 1`: invalidate the data cache line holding the address p */
static inline void dc_inval(uint32_t p)
{
	__asm__ volatile("mcr p15, 0, %0, c7, c6, 1" : : "r"(p) : "memory");
}

uint32_t os_rx_ring_restart(uint32_t a, uint32_t b);
uint32_t os_rf_cfg(uint32_t a, uint32_t b, const uint32_t *t);
uint32_t os_cau_tab(void);
uint32_t os_rate_code(uint32_t w, uint16_t *o1, uint16_t *o2);
void os_band_times(void);
uint32_t os_copy8h(uint16_t *d, const uint16_t *s);
uint32_t os_blob_load_radio(void);
uint32_t os_tone_mode(uint8_t *p, uint32_t m);
uint32_t os_tone_save(uint32_t p);
uint32_t os_region_read(uint32_t p);
void os_log_push(uint32_t a, uint32_t b);
void os_pwr_tab(uint32_t p, uint32_t a, uint32_t b, uint32_t c, uint32_t e);
uint32_t os_rec_find_freq(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_cau_fill(void);
uint32_t os_cau_load(void);
uint32_t os_phy_init(uint32_t p);

uint32_t os_rate_map_column(void);
uint32_t os_rate_enter_new(uint32_t p, uint32_t m, uint32_t x, uint32_t y, uint32_t z);
uint32_t os_mu_unit_bind(uint32_t p);
uint32_t os_mu_group_mark(const uint32_t *p, uint32_t f);
uint32_t os_mu_unit_free(uint8_t *p);
uint32_t os_rf_mode(uint32_t m, uint32_t a, uint32_t b, uint32_t c);
uint32_t os_pwr_prog(uint32_t p, uint32_t f, uint32_t x);
uint32_t os_mu_rates_plan(uint32_t p, uint32_t b, uint32_t c);
uint32_t os_mu_group_set(uint32_t x, const uint16_t *arr, uint32_t idx, uint32_t v, uint32_t flag);
uint32_t os_answer_rates_set(void);
uint32_t os_hw_trim(uint32_t a);
uint32_t os_timer_start(void);
uint32_t os_init(void);
uint32_t os_cal_load_trim(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
uint32_t os_acnt_note(uint32_t a, uint32_t b);
uint32_t os_quiesce(void);
void os_rate_memory_init(void);
uint32_t os_boot_config_read(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);
void os_visit_init(void);

uint32_t os_cpsr_mask_d4(uint32_t m);
uint32_t os_sem_put(const uint32_t *p);
uint32_t os_tab_init_regs(void);
void os_tim_build(uint32_t p, uint32_t q, uint32_t n);
uint32_t os_key_station_bind(uint32_t k, uint32_t src, uint32_t m, uint32_t a, uint32_t len, uint32_t idx, uint32_t f);
void os_clk_retune(void);

uint32_t os_csa_wrapper_build(uint32_t a, uint8_t *out);
uint32_t os_mac_reg_2e4_set(uint32_t a, uint32_t b);
uint32_t os_dround(uint32_t lo, uint32_t hi);
void os_beacon_build(uint32_t n, uint32_t p);

uint32_t os_sta_legacy_rates(uint32_t n);
uint32_t os_sta_ht_rates(uint32_t n);
uint32_t os_rates_plan(uint32_t p, uint32_t m);
uint32_t os_stations_heard(void);
void os_measure_report(uint32_t a);
uint32_t os_gain_adj(uint32_t a, uint32_t b, uint32_t i, uint32_t c, uint32_t d);


uint32_t os_radio_measure_off(uint32_t n);
uint32_t os_spectrum_mgmt_off(uint32_t n);
uint32_t os_load_timer_start(uint32_t a);
uint32_t os_power_constraint_set(uint32_t n, const uint8_t *p);
uint32_t os_code_table_ask(const uint8_t *a);
uint32_t os_code_table_put(const uint8_t *a);
uint32_t os_beacons_release(void);
uint32_t os_spectral_channel_note(void);
uint32_t os_power_codes_channel(void);

uint32_t os_chan_words(void);

void os_spin(void);
void os_mu_init(void);
uint32_t os_dbg_access(uint32_t p);
void os_spectral_stop(void);
uint32_t os_addr_find(const uint8_t *s);
uint32_t os_alloc_pool0(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_alloc_pool1(uint32_t size, uint32_t align);
uint32_t os_alloc_pool2(uint32_t size, uint32_t align, const uint8_t *name);
uint32_t os_blk16_set(uint32_t s);
uint32_t os_cal_all(void);
uint32_t os_capture(uint32_t p, uint32_t flag, uint16_t *out);
uint32_t os_cfg_boot(uint32_t ctx);
uint32_t os_cfg_init_flash(void);
uint32_t os_visit_give_up(void);
uint32_t os_chan_setup(uint32_t ctx);
uint32_t os_chip_info(uint8_t *p);
uint32_t os_rx_restart(void);
uint32_t os_mac_rates_set(void);
uint32_t os_radio_hooks_2(uint32_t *p);
uint32_t os_hostcmd_buf(void);
uint32_t os_hw_init(void);
uint32_t os_hw_list_pick(const uint8_t *p);
uint32_t os_ht_second_set(uint32_t n, uint32_t b);
uint32_t os_radio_pause(void);
uint32_t os_list_push_first(uint32_t l, uint32_t n);
uint32_t os_phase_interp(uint32_t dev, uint32_t out);
uint32_t os_phy_bringup(uint32_t p);
uint32_t os_radar_scan(uint32_t a);
uint32_t os_radio_up(uint32_t p);
uint32_t os_answer_rates_write(void);
uint32_t os_reg_table_radio(void);
uint32_t os_rm_start(void);
uint32_t os_rate_station_reset(uint32_t a, uint32_t b);
uint32_t os_tables_clear(void);
uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_rate_record_plan(uint32_t p, uint32_t full);
void os_blk_reset(void);
void os_radio_first_start(void);
void os_radio_hooks_cal(uint32_t *p);
void os_ht_patch(uint32_t ie, uint32_t v);
void os_rx_poll(void);
void os_sta_drop(const uint16_t *mac);
void os_tx_reset(void);
void os_unit_answered(uint32_t f, uint32_t miss);
void os_txq_events(uint32_t arg);
void os_unit_finish(uint32_t u, uint32_t mode);

#include "helpers.h"

#endif
