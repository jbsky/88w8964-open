/* cmd_dispatch.c - the host-command dispatcher 0x36454 (called by the event loop 0x1740); its handlers are in cmd_*.h. */
#include "map.h"
#include "records.h"
#include "firmware.h"
#include "bcn_host.h"

uint32_t os_cmd_pull(void);
uint32_t os_status_read(void);
uint32_t os_reply_ok(uint32_t p, uint8_t *q);
uint32_t os_bssid_set(const uint8_t *p);
uint32_t os_iface_remove(uint32_t a, uint32_t b);
uint32_t os_beacons_hold(void);
uint32_t os_rx_enable(uint32_t x);
uint32_t os_state_wait(void);
uint32_t os_channel_note(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_queues_enabled_set(uint32_t a);
uint32_t os_answer_rates_read(void);
uint32_t os_chan_switch(uint32_t a);

uint32_t os_reply_varlen(uint32_t p, uint8_t *q);
uint32_t os_reply_fail(uint32_t p, uint8_t *q);
uint32_t os_rpc_call(uint32_t a, uint32_t b);
uint32_t os_fixed_rate_cmd(const uint8_t *p);
uint32_t os_sta_rates_cmd(const uint8_t *p);
uint32_t os_spectral_setup(uint8_t *p);
uint32_t os_temp_diff(void);
void os_visit_rings_set(volatile uint32_t *a);
uint32_t os_spectrum_mgmt_on(uint32_t n);
uint32_t os_country_set(uint32_t n, const uint8_t *src);
uint32_t os_country_clear(uint32_t n);
uint32_t os_ht_protection_set(uint32_t n, uint32_t s);
uint32_t os_ht_second_set(uint32_t n, uint32_t b);

uint32_t os_rx_ctrl_bit2(uint32_t x);
uint32_t os_erp_set(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_hash_val(const uint16_t *key, uint32_t b);
uint32_t os_init(void);
uint32_t os_sta_tab_init(uint32_t mode);
uint32_t os_mu_report_again(void);
uint32_t os_mu_settings(uint32_t a, uint32_t b, uint32_t c);
uint32_t os_mu_report_place(uint32_t a, uint32_t b);
uint32_t os_mu_timer_run(uint32_t a);

uint32_t os_cell_get(uint32_t a, uint32_t *p, uint32_t b);
uint32_t os_beacon_tail_set(uint32_t n, const uint8_t *src);
uint32_t os_probe_tail_set(uint32_t n, const uint8_t *src);
uint32_t os_rate_enter(uint8_t *a, uint32_t b);
uint32_t os_rate_trial_restart(uint32_t *p);
uint32_t os_radio_measure_on(uint32_t n);
void os_measure_element_init(void);
void os_load_element_init(void);
uint32_t os_load_timer_stop(void);
uint32_t os_chan_map_index(int32_t x, uint32_t a, uint32_t m, uint32_t f);
uint32_t os_gain_set(uint32_t p, uint32_t k);
uint32_t os_cipher_run(uint32_t enc, uint32_t mode, uint32_t klen, uint32_t key, uint32_t nlen, uint32_t nonce, uint32_t alen, uint32_t aad, uint32_t plen, uint32_t data);

uint32_t os_tried_rates_chains(uint32_t a);
uint32_t os_rate_chains_set(uint32_t n);
uint32_t os_gain_sync(uint32_t a, uint32_t f);
uint32_t os_spi_read(uint32_t a, uint32_t buf, uint32_t n);

uint32_t os_two(void);
uint32_t os_beacon_memory_get(void);
uint32_t os_host_rings_set(const uint32_t *p);
uint32_t os_code_table_get(uint32_t d);
uint32_t os_code_table_ask(const uint8_t *a);
uint32_t os_code_table_put(const uint8_t *a);
uint32_t os_code_table_reset(void);
uint32_t os_cw_min_set(uint32_t n, uint32_t v);
uint32_t os_cw_max_set(uint32_t n, uint32_t v);
uint32_t os_aifs_set(uint32_t a, uint32_t b);

uint32_t os_timer_run(uint32_t x);
uint32_t os_radar_start(uint32_t a, uint32_t unused, uint32_t c);
uint32_t os_radar_stop(void);
uint32_t os_beacon_now(uint32_t n);
uint32_t os_iface_off(uint32_t a);
uint32_t os_iface_on(uint32_t a);
uint32_t os_reg_popcount(void);
uint32_t os_bss_rates_load(const uint8_t *p);
void os_beacon_build(uint32_t n, uint32_t p);
uint32_t os_bss_dtim_set(uint32_t n, uint32_t v);
uint32_t os_own_addr_put(uint32_t n, const uint8_t *s, uint32_t f, uint32_t k);
uint32_t os_irq_mask_a_set(uint32_t m, uint32_t on);
void os_addr_slot(uint32_t idx, volatile const uint16_t *p);
int32_t os_memcmp_i8(const uint8_t *a, const uint8_t *b, uint32_t n);
uint32_t os_csa_announce(uint32_t n, const uint8_t *p, uint32_t k, uint32_t x, uint32_t y);
uint32_t os_trace(uint32_t a, uint32_t b);
uint32_t os_chan_cmd_bank0(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e);

static inline uint32_t le16(const uint8_t *p)
{
	return p[0] | p[1] << 8;
}

static inline uint32_t le32(const uint8_t *p)
{
	return le16(p) | le16(p + 2) << 16;
}

static inline void put16(uint8_t *p, uint32_t v)
{
	p[0] = v;
	p[1] = v >> 8;
}

static inline void put32(uint8_t *p, uint32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

#include "cmd_radio_channel.h"

/* the replies: what a handler returns, the tail of the stock dispatcher it jumps to */
enum { HC_OK /* 0x38E54: 8 bytes, result 0 */, HC_FAIL /* 0x38E64: 8 bytes, result 1 */, HC_DATA /* 0x385AC: the whole command back, result 0 */,
       HC_STA /* 0x1177 only: sta_add() in the frame of the dispatcher, then HC_DATA */,
       HC_LOAD /* 0x1101 only: 0x147 bytes in one push */, HC_UNKNOWN /* 0x3688C: 8 bytes, result 2 */, HC_NONE /* no reply */ };
typedef uint32_t (*hcmd_t)(uint8_t *q);

/* the mask of the active interfaces: one bit per interface, 0 to 15, read once */
#define UNITS() R32(REG_BSS_MAP)

/* the request runs in another thread: the stock function fn is posted with the command and its result waited for */
static uint32_t post(uint32_t fn, uint8_t *q)
{
	return os_rpc_call(fn, (uint32_t)q) != 0 ? HC_OK : HC_FAIL;
}

/* set while the worker thread takes the requests; 0 = they run here */
static inline uint32_t deferred(void)
{
	return R32(STATIONS_READY);
}

#include "cmd_settings.h"
#include "cmd_features.h"
#include "cmd_stations.h"
#include "cmd_registers.h"
#include "cmd_hw_spec.h"
#include "cmd_replies.h"

/* The register commands are refused while REGISTERS_REFUSED, but the stock forgets to stop there: it runs them all the same and answers a second time. */
static uint32_t refused_first(uint32_t code)
{
	return (code == 0x0019 || code == 0x001A || code == 0x001B || code == 0x001D || code == 0x1157) && R32(REGISTERS_REFUSED) != 0;
}

/* the handler of a code */
static hcmd_t hcmd_find(uint32_t code)
{
	switch (code) {
	case 0x0003: return h_0003;
	case 0x0004: return h_0004;
	case 0x0019: return h_0019;
	case 0x001A: return h_001a;
	case 0x001B: return h_001b;
	case 0x001C: return h_001c;
	case 0x001D: return h_001d;
	case 0x001F: return h_001f;
	case 0x0020: return h_0020;
	case 0x0050: return h_0050;
	case 0x010A: return h_010a;
	case 0x010D: return h_010d;
	case 0x010F: return h_010f;
	case 0x0113: return h_0113;
	case 0x0115: return h_0115;
	case 0x011A: return h_011a;
	case 0x0120: return h_0120;
	case 0x0124: return h_0124;
	case 0x0126: return h_0126;
	case 0x0127: return h_0127;
	case 0x0141: return h_0141;
	case 0x0202: return h_0202;
	case 0x0206: return h_0206;
	case 0x1100: return h_1100;
	case 0x1101: return h_1101;
	case 0x1110: return h_1110;
	case 0x1111: return h_1111;
	case 0x1114: return h_1114;
	case 0x1121: return h_1121;
	case 0x1122: return h_1122;
	case 0x1125: return h_1125;
	case 0x1128: return h_1128;
	case 0x1129: return h_1129;
	case 0x1130: return h_1130;
	case 0x1131: return h_1131;
	case 0x1132: return h_1132;
	case 0x1134: return h_1134;
	case 0x1136: return h_1136;
	case 0x1137: return h_1137;
	case 0x1139: return h_1139;
	case 0x1143: return h_1143;
	case 0x1144: return h_1144;
	case 0x1146: return h_1146;
	case 0x1149: return h_1149;
	case 0x1150: return h_1150;
	case 0x1155: return h_1155;
	case 0x1157: return h_1157;
	case 0x1159: return h_1159;
	case 0x1163: return h_1163;
	case 0x1168: return h_1168;
	case 0x1169: return h_1169;
	case 0x1171: return h_1171;
	case 0x1172: return h_1172;
	case 0x1173: return h_1173;
	case 0x1174: return h_1174;
	case 0x1175: return h_1175;
	case 0x1176: return h_1176;
	case 0x1177: return h_1177;
	case 0x1178: return h_1178;
	case 0x1179: return h_1179;
	case 0x1182: return h_1182;
	case 0x1183: return h_1183;
	case 0x1184: return h_1184;
	case 0x1185: return h_refused;
	case 0x1186: return h_1186;
	case 0x1187: return h_1187;
	case 0x1188: return h_1188;
	case 0x1189: return h_1189;
	case 0x118A: return h_118a;
	case 0x118B: return h_118b;
	case 0x1190: return h_1190;
	case 0x1191: return h_1191;
	case 0x1192: return h_1192;
	case 0x1193: return h_1193;
	case 0x1194: return h_1194;
	case 0x1195: return h_1195;
	case 0x1196: return h_1196;
	case 0x1197: return h_1197;
	case 0x1198: return h_refused;
	case 0x1199: return h_1199;
	case 0x119A: return h_119a;
	case 0x119B: return h_119b;
	case 0x119C: return h_119c;
	case 0x119D: return h_119d;
	case 0x119E: return h_119e;
	case 0x119F: return h_119f;
	case 0x11A0: return h_11a0;
	case 0x11F0: return h_11f0;
	case 0x1200: return h_1200;
	case 0x1202: return h_1202;
	case 0x1205: return h_1205;
	case 0x1300: return h_1300;
	case 0x1301: return h_1301;
	case 0x2001: return h_2001;
	case 0x3001: return h_3001;
	case 0x3002: return h_3002;
	case 0x3003: return h_3003;
	case 0x3004: return h_3004;
	case 0x4001: return h_4001;
	}
	return h_unknown;
}

/* stock 0x36454.  Pulls the command (0xE3A0), keeps the host address (0xE43C) in slot[0], runs the handler and answers.  Bit 15 of the code is ignored.  The words
 * COUNT_CMDS: +0 the
 * code, +4 the commands received, +8 the commands done.  slot = the words [sp, #0x18] on of the frame below. */
uint32_t os_hcmd_front(uint32_t *slot) __attribute__((used, noinline));
uint32_t os_hcmd_front(uint32_t *slot)
{
	uint32_t code, kind;
	uint8_t *q;

	R32(COUNT_CMD_BEGUN) = R32(COUNT_CMD_BEGUN) + 1;
	q = (uint8_t *)os_cmd_pull();
	slot[0] = os_status_read();
	code = le16(q) & 0x7FFF;
	R32(COUNT_CMD_LAST) = code;
	if (refused_first(code))
		(void)os_reply_fail(slot[0], q);
	kind = hcmd_find(code)(q);
	switch (kind) {
	case HC_OK:
		(void)os_reply_ok(slot[0], q);
		break;
	case HC_FAIL:
		(void)os_reply_fail(slot[0], q);
		break;
	case HC_LOAD:
		reply_once(slot[0], q, 0, 0x147);
		break;
	case HC_UNKNOWN:
		reply_unknown(slot[0], q);
		break;
	case HC_NONE:
		break;
	case HC_STA:
		sta_add(q, slot + 1);
		/* fall through */
	default:
		(void)os_reply_varlen(slot[0], q);
		break;
	}
	after_reply(code, kind, q);
	R32(COUNT_CMD_ENDED) = R32(COUNT_CMD_ENDED) + 1;
	return 0;
}

/* The stock frame is kept (9 registers, 0xBC bytes): 0x1177 leaves the address of its record there (see sta_add). */
__attribute__((naked)) void os_hcmd(void)
{
	__asm__ volatile(
		"push {r4-r11, lr}\n\t"
		"sub sp, sp, #0xbc\n\t"
		"add r0, sp, #0x18\n\t"
		"bl os_hcmd_front\n\t"
		"add sp, sp, #0xbc\n\t"
		"pop {r4-r11, pc}");
}
