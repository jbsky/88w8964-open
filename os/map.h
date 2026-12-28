#ifndef OS_MAP_H
#define OS_MAP_H
/* The memory of the firmware: one name for each state block and each group of registers, used by every file.  A block that is not here is private to one file.
 * The host driver and the ROM share some of these addresses, so the layout is fixed. */

/* --- state blocks, low memory --- */
#define TICK_STATE	0x4499C		/* the clock of the timers */
#define TASK_STATE	0x44968		/* the task of the driver: +8 notify, +0xC flag word, +0x10 pending causes, +0x14 trace block */
#define RADIO_IO	0x44A5C		/* +0xC write enable, +0x10 read enable of the radio registers, +0x18 / +0x1C mode */
#define CHAN_BYTES	0x468E8		/* the record of the channel state */
#define PHY_CAL		0x46968		/* +0x10 calibration scan done, +0x40 mask of each chain, +0x44 count of the runs */
#define COL_INDEX	0x469E8		/* the column of a table, by mode and width */
#define RADAR_STATE	0x4841C		/* the detector of radar pulses, and its tables of known patterns */
#define BSS_START	0x485A8		/* +0 started, +0x10 address in use */
#define TX_PAIR		0x487E0		/* a pair of queues and its flag word +0x10 */
#define BF_REPORTS	0x48808		/* word: memory of the beamforming reports of a MU group, three of 0xA8C bytes; 0 = not taken yet */
#define BF_ANGLES	0x4880C		/* word: memory of the angles read in them, 0x100 bytes */
#define BF_MATRIX	0x48810		/* word: memory of the matrices made of them, 0x1600 bytes */
#define BF_REFUSED	0x48814		/* word: groups whose reports did not fit together */
#define BF_TIMEOUTS	0x48818		/* word: times the unit that takes the matrices did not finish */
#define TX_OPTIONS	0x48788		/* what the unit builder is asked for */
#define NDPA_RATE_MODE	(TX_OPTIONS + 0x0)	/* byte, host command 0x1197: the announcement of a sounding: 0 at the usual rate, 1 at 24 Mbit/s with its width in the address of the sender, 2 without it */
#define GROUP_CTS	(TX_OPTIONS + 0x1)	/* byte, host command 0x4001: not 0 = a CTS to self before the group frames */
#define COUNT_QUEUE_FULL	(TX_OPTIONS + 0x4)	/* word: frames refused, their queue is above its high limits */
#define MU_SOUNDING_COUNT	(TX_OPTIONS + 0x8)	/* word: groups sounded */
#define MU_LOG_COUNT	(TX_OPTIONS + 0xC)	/* word: rates written in MU_LOG */
#define MU_LOG_ON	(TX_OPTIONS + 0x10)	/* word: not 0 = MU_LOG is used; nobody sets it */
#define RTS_RATE_GIVEN	(TX_OPTIONS + 0x14)	/* word: not 0 = the data frames are all protected, at the rate that the caller gives; nobody sets it */
#define MU_LOG		0x721A8		/* the last ten rate words used in a group, with the station and its rate */
#define CIPHER_HEADERS	0x487A0		/* a byte for each cipher (KEYR_CIPHER): length of its header, before the body */
#define PWR_STATE	0x48840		/* what several host commands set */
#define BCN_STATE	0x48898		/* beacons and their templates */
#define SWITCH_STATE	0x48958		/* the visits of another channel, and the change of channel */
#define QUOTAS_ASKED	0x48984		/* 3 QUO: the received frames that the host asks for: on the channel of the interfaces, while a frame is sent off channel, during a visit */
#define RATE_LINK	0x55DEC		/* the settings of the rate control */
#define RATE_STATE	0x56230		/* the state of the rate control */
#define BOARD_KIND	0x44964		/* word: the kind of board, from the flash (0x28EE) or else from BOARD_FUSES: 0x81, 0x86, 0x91, 0x93, 0xA1 to 0xA4, 0xB0; 0xFF = not known */
#define BOARD_FUSES	0x44960		/* word: read from the chip; 0xFFFF = nothing */
#define FLASH_STATE	0x44A04		/* words read from the flash at the start (os_board_read) */
#define BOARD_STATE	0x586BC		/* the board */
#define RADIO_CFG	0x586E0		/* the configuration of the radio */
#define LEGACY_NUMBERS	0x4441C		/* bytes: number of a legacy rate (0 to 13) by the rate in Mbit/s */
#define LEGACY_RATES	0x44453		/* 13 bytes: the legacy rate of each number, units of 500 kbit/s; 0 = none */
#define LEGACY_BASIC	0x563E0		/* 12 bytes: the legacy rates, units of 500 kbit/s, bit 7 = every station must know it (from CFG_RATES) */
#define RADIO_AGAIN	0x449D0		/* word: not 0 = at the next change of channel, the times and the rates of the answers are computed again (os_answer_rates_set) */
#define AIR_STATE	0x58C20		/* the times on the air */
#define RADIO_REF	0x589E0		/* +0xB4 current channel, +0xBA, +0xBC */
#define LOAD_STATE	0x58CC4		/* +0 / +4 last total and time, +8 load average, +0x68 load of each class */
#define DEV_STATE	0x58E80		/* +0x3C mode word, +0xE8, +0xEC width, +0x1F0 test mode */
#define RADAR_LISTS	0x6FCF8		/* work area of the detector: 7 lists of 10 pulse intervals, one a pattern */
#define RING_STATE	0x6FFDC		/* +0xBC write pointer of the output ring, +0xC0 its start, +0xC4 its end, +0x14C last run */
#define NODE_SCHED	0x70150		/* the node scheduler: +0 flags, +4 queued, +8 running */
#define DP_STATE	0x706C0		/* the data path: queues, schedulers, stations */
#define TX_READY	0x70CC0		/* +0x34 counter, +0x36 mask of the ready queues, +0x3E */
#define DP_STATS	0x72FF8		/* counters of dropped frames and resets */
#define BF_STATIONS	0x730B8		/* the MU group sounded last (BFS) */
#define RX_LAST_LEVELS	0x730E0		/* four words: RXF_POWER of the last data frame to us and the top byte of the three words behind it; nothing in the firmware reads them */
#define CONT_TX		0x73100		/* continuous transmission (test) */
#define CSA_STATE	0x731A0		/* the change of channel that the beacons announce */
#define BCN_CHANGED	0x731F4		/* 16 words: the record (APB) of an interface whose beacon must be made again, 0 = none */
#define APB_RECORDS	0x73234		/* 16 interfaces as the host describes them (APB) */
#define BCN_RATES_MORE	0x74624		/* 10 bytes: the element (IE) 0x32: the rates that do not fit in BCN_RATES */
#define BCN_RATES_KNOWN	0x7462E		/* 14 bytes: the rates of APB_RATES that BCN_LEGACY_RATES has */
#define BCN_BASIC_KNOWN	0x7463C		/* 14 bytes: the same of APB_BASIC_RATES */
#define BCN_TIM_AT	0x7464C		/* 16 words: where the TIM is in the beacon of each interface */
#define BCN_RATES	0x7468C		/* 10 bytes: the element (IE) 1: the first 8 rates, bit 7 = a rate that every station must know */
#define BCN_COUNTRY	0x74696		/* 125 bytes: the country element (IE), no length = none */
#define BCN_WMM_COPY	0x74713		/* 26 bytes: where the element APB_WMM goes on its way to a frame */
#define BCN_WPA_COPY	0x7472D		/* 24 bytes: APB_WPA */
#define BCN_RSN_COPY	0x74745		/* 48 bytes: APB_RSN */
#define BCN_LOAD_TIMER	0x74778		/* the timer of os_load_timer_body (block of the ROM kernel) */
#define STA_RECORDS	0x747C0		/* the station table, 108 bytes an entry */
#define OFFCHAN_QUEUES	0x7CD7C		/* the requests for a visit (VIS) that wait: word: how many; then six queues, one a priority: count, first, last */
#define OFFCHAN_FREE	0x7CDC8		/* the free records: list: first, last, count */
#define OFFCHAN_STATE	0x7CDD4		/* the visit under way */
#define OFFCHAN_TIMER	0x7CDE0		/* its ThreadX timer */
#define OFFCHAN_POWERS	0x7CE10		/* 55 times 3 bytes, by os_chan_idx: number of the power for a frame sent off channel, its antennas, the channel (host command 0x1196) */

/* --- state blocks, second memory --- */
#define PROFILE_STATE	0xD480BA0C	/* +8 per-channel offsets, +0x10 table of channel records, +0x20 profile tables */
#define ENT_STATE	0xD480BA30	/* +0 halfword, +2 index, +4 count, +0xC flags, +0x10 / +0x14 pool */
#define SPEC_STATE	0xD480BA68	/* the spectral measure: most of what it calls does nothing in this firmware */
#define TICKS	0x7F620		/* word: the clock of ThreadX: 1.05 tick a ms */
#define BCN_LOCK	0xD4811274	/* ThreadX mutex: who stops the beacons and lets them go */
#define OWN_ADDRS	0xD48112A8	/* the addresses of the interfaces: word: 0x20, their number; then byte i of the address k at + 4 + 0x20 i + k */
#define SLOTS_STATE	0xD480BAB0	/* the beacon slots and a few counters */
#define MU_POINTERS	0xD480BB30	/* what the multi-user task was given at its start */
#define MU_IRQS	(MU_POINTERS + 0x0)	/* word: interrupts of the sounding reports since the last report to the host, which gets the low half */
#define MU_EVENT_NAME	(MU_POINTERS + 0x4)	/* word */
#define MU_REPORTS	(MU_POINTERS + 0xC)	/* word: 1 MB where the hardware writes the sounding reports */
#define TRACE_STATE	0xD480EE68	/* the published statistics */
#define MU_STATE	0xD481176C	/* the pending soundings: lists at +0 and +0xC */
#define LINK_STATE	0xD481190C	/* the groups of stations proposed to the host */
#define LINK_REPORT	(LINK_STATE + 0x0)	/* word: the report (MRP) */
#define LINK_LEAK_MAX	(LINK_STATE + 0x4)	/* word: MRL_LEAK allowed in a group: 30 % at the start */
#define LINK_LEAK_8	(LINK_STATE + 0x8)	/* word: 4 %, nothing reads it */

/* --- the start, the traces, the calibration, the constant tables: one line each --- */
#define RATE_KEYS	0x44460		/* 10 bytes: number (AIR_ANSWER_RATE) of each rate of AIR_ACK_US_2 */
#define KEY_PAIRS	0x4446A		/* 56 pairs of halfwords: value, key (os_key_lookup) */
#define BOARD_86_RATES	0x4454C		/* 0x70 bytes: tables of the board of kind 0x86 */
#define BOARD_86_RATES_2	0x445BC		/* 0xC0 bytes */
#define MAC_START_VALUES	0x4467C		/* 0x288 bytes: values of the registers of the MAC at the start (os_mac_init) */
#define STEER_WINDOW	0x4492C		/* 2 words: the coefficients of os_bf_steer */
#define MCS_MAPS	0x44934		/* halfwords: the MCS maps of a station and ours by the number of streams, then those of os_mu_rates_plan */
#define CORE_STATE	0x44954		/* word: 0x31323334 = the second core may start */
#define ATTENUATION_ON	0x4498C		/* byte, from the host: bit 0 LIST_ATTENUATION is used, bit 1 LIST_ATTENUATION_2 */
#define QUIESCE_FLAGS	0x44990		/* word: the flags of the processor kept by os_quiesce */
#define COUNT_IRQS	0x449B4		/* 2 words: interrupts, one a core */
#define COUNT_PERIODIC_CORE	0x449BC		/* 2 words: periodic interrupts, one a core */
#define RETUNE_STATE	0x449C4		/* the radio stopped for os_clk_retune */
#define LIST_ATTENUATION	0x449D4		/* list of bank registers: the receive attenuation asked by the host */
#define ANTENNAS_KEPT	0x44A24		/* byte: the receive antennas asked by the host; nobody reads it */
#define BOARD_NO_BAND	0x44A28		/* word: 1 = the pins of the board name no band */
#define BUS_STATE	0x44A2C		/* the serial buses */
#define GAINS_RSSI	0x44AC8		/* 4 halfwords, one a chain: correction of the RSSI */
#define GAINS_RSSI_2	0x44AD0		/* the same, used unless bits 16 and 17 of RXF_WIDTH are both set */
#define SLOPES_RSSI	0x44AD8		/* 4 halfwords: the share of the temperature */
#define TEMP_ROW	0x44AE0		/* 8 bytes: the record of the chain under way (os_rate_copy) */
#define LIST_ATTENUATION_2	0x44AE8		/* the same: two registers */
#define LIST_KEPT	0x44AF4		/* 11 registers read back after the start of the radio, to be put back at each change of channel */
#define LIST_KEPT_2	0x44B24		/* 2 more */
#define TAB_NEAREST	0x44B68		/* 125 pairs of words: key, value (os_nearest) */
#define CHAN5_NUMBERS	0x44FAA		/* bytes: the line of CHAN5_FREQUENCIES of each index of channel */
#define CHAN2_FREQUENCIES	0x450AA		/* halfwords: frequency of the channels at 2.4 GHz, by index */
#define CHAN5_FREQUENCIES	0x450C6		/* halfwords: at 5 GHz */
#define LIST_START	0x451AE		/* bank registers: every start and change of channel */
#define LIST_START_REV0	0x45376		/* more for the first revision of the chip */
#define LIST_START_REV2	0x4538E		/* more for revision 2 */
#define LIST_5GHZ	0x4539A		/* bank registers at 5 GHz */
#define LIST_5GHZ_40	0x45406		/* more at 40 MHz */
#define LIST_5GHZ_80	0x45416
#define LIST_5GHZ_160	0x45436
#define LIST_REGION30	0x45462		/* the same for the region 0x30 (Europe) */
#define LIST_REGION30_40	0x45486
#define LIST_REGION30_80	0x4549E
#define LIST_REGION30_160	0x454B6
#define LIST_REGION40	0x454EA		/* the same for the region 0x40 (Japan) */
#define LIST_REGION40_40	0x45516
#define LIST_REGION40_80	0x45536
#define LIST_REGION40_160	0x45562
#define LIST_GAIN_2GHZ	0x455A2		/* registers of os_gain_setup at 2.4 GHz */
#define LIST_GAIN_5GHZ	0x455F2		/* at 5 GHz */
#define LIST_MODE2_40	0x4565E		/* os_tab_pick_half at 2.4 GHz, 40 MHz */
#define LIST_MODE2_20	0x456C2
#define LIST_MODE5_5	0x45726		/* at 5 GHz, 5 MHz */
#define LIST_MODE5_10	0x4578A
#define LIST_MODE5_20	0x457EE
#define LIST_MODE5_40	0x45852
#define LIST_MODE5_80	0x458B6
#define LIST_MODE5_80_REV0	0x4591A		/* first revision of the chip */
#define LIST_MODE5_160	0x45932
#define LIST_CLASS1_2GHZ	0x459C2		/* four classes of antennas, two bands */
#define LIST_CLASS1_5GHZ	0x459D6
#define LIST_CLASS2_2GHZ	0x459FA
#define LIST_CLASS2_5GHZ	0x45A0E
#define LIST_CLASS3_2GHZ	0x45A32
#define LIST_CLASS3_5GHZ	0x45A46
#define LIST_CLASS4_2GHZ	0x45A6A
#define LIST_CLASS4_5GHZ	0x45A7E
#define LIST_TUNE_REV3	0x45AA2		/* radio registers after the tuning, from revision 3 on */
#define LIST_TUNE	0x45AEA		/* before it */
#define LIST_FRONT_REV0	0x45B26		/* the front end, first revision */
#define LIST_FRONT	0x45D2A
#define LIST_BAND2	0x45F2E		/* radio registers at 2.4 GHz */
#define LIST_BAND5	0x45F56		/* at 5 GHz */
#define LIST_BAND2_20	0x45F6E		/* more by width */
#define LIST_BAND2_40	0x45F72
#define LIST_BAND2_10	0x45F92
#define LIST_BAND2_5	0x45F96
#define LIST_BAND5_20	0x45F9A
#define LIST_BAND5_40	0x45F9E
#define LIST_BAND5_80	0x45FBA
#define LIST_BAND5_160_REV3	0x45FDE		/* from revision 3 on */
#define LIST_BAND5_160	0x46012
#define LIST_BAND5_10	0x4603E
#define LIST_BAND5_5	0x46042
#define LISTS_STEP5	0x46046		/* five lists of 0x1C bytes, by the frequency at 5 GHz */
#define LIST_PORT_REV3	0x460EE		/* the serial port at the start, from revision 3 on */
#define LIST_PORT	0x46102
#define LIST_RADIO	0x46112		/* os_reg_table_radio */
#define LIST_PATCH	0x46118		/* records of 12 bytes: offset, mask, value; 0xFFFF = the end (os_regs_patch) */
#define TUNING_2GHZ	0x464E4		/* lines of 5 bytes by index of channel; the sixth one when the frequency is given */
#define TUNING_5GHZ	0x4652A		/* at 5 GHz, by CHAN5_NUMBERS */
#define HOST_CMD_BUFFER	0x46770		/* word: 0x420 bytes, the host command under way */
#define COUNT_COPY_EMPTY	0x46774		/* 2 words: copies refused, of no length (os_chan_cmd_bank0, os_chan_cmd_bank1) */
#define BANKS_CAL48_HIGH	0x46780		/* 4 bank registers, one a chain: second byte of the pairs of CAL_48 */
#define BANKS_CAL48_LOW	0x46788		/* first byte */
#define BANKS_CAL47_HIGH	0x46790		/* the same for CAL_47 */
#define BANKS_CAL47_LOW	0x46798
#define BANKS_CAL45_HIGH	0x467A0		/* the same for CAL_45 */
#define BANKS_CAL45_LOW	0x467A8
#define CODES_GIVEN	0x467B0		/* word: 1 = CODE_TABLE comes from the calibration, 0 = it is CODE_TABLE_ASKED */
#define CODE_TABLE_ASKED	0x467B4		/* 32 halfwords: 0x1E each at the start */
#define CODE_TABLE_FIRST	0x467F4		/* 32 halfwords: what CODE_TABLE is when nothing was given */
#define CRYSTAL_SLOTS	0x46924		/* 2 bytes: the setting of the crystal read in the header of the calibration, the same twice */
#define BAND_SLOTS	0x46927		/* 2 bytes, one a band: read with the powers by rate, for os_rate_tab */
#define CAL_LEVELS_REGS_2	0x4696B		/* 3 bytes: registers of CAL_LEVELS_2 */
#define CAL_USABLE	0x4697C		/* word: 1 = this chip uses the results of its own calibration (from revision 2 on), until a table of the flash comes */
#define GAIN_STEP_REGS_B	0x46998		/* 2 halfwords: registers of os_gain_adj */
#define GAIN_STEP_REGS_D	0x4699C
#define GAIN_STEP_REGS_A	0x469A0
#define GAIN_STEP_REGS_C	0x469A4
#define BANKS_PAIRS_A	0x469B8		/* 4 bank registers, one a chain, for CAL_PAIRS_A */
#define BANKS_PAIRS_A_2	0x469C0
#define BANKS_PAIRS_B	0x469C8		/* for CAL_PAIRS_B */
#define BANKS_PAIRS_B_2	0x469D0
#define BANKS_PASSES	0x469D8		/* for CAL_PASSES */
#define BANKS_PASSES_2	0x469E0
#define CAL_SCAN_LOW	0x46A78		/* bytes [16 band + 4 which + chain]: result of os_cal_scan */
#define CAL_SCAN_HIGH	0x46A98
#define CLOCKS_DOWN	0x46AB8		/* word: 0 = os_delay counts loops, the clock does not run yet */
#define ONCE_DONE	0x46ABC		/* byte: 1 = os_once_cfg ran */
#define STA_ADDR_STATE	0x46AC0		/* + 4: entries of the table of the addresses of the stations (REG_STA_ADDR_CMD) */
#define CHAINS_CHOICE	0x47AC8		/* word, host command 0x0020: the rates that take CHAINS_CHOSEN: 1, 3, 5 / 2, 3 / 4, 5 */
#define CAU_VALUES	0x48128		/* 30 then 33 records of 12 bytes written in the CAU at the start */
#define SETTING_10	0x4876C		/* byte, host commands 0x1192 and 0x1193, type 10; nobody else reads it */
#define COUNT_MAC_IRQS	0x48778		/* 2 words: interrupts of the MAC, one a core */
#define COUNT_TIMER_IRQS	0x48780		/* 2 words: interrupts of the first timer, one a core */
#define STATIONS_READY	0x487EC		/* word: 1 = the tables of the stations are made: the ticks and the host commands are served */
#define QUEUE_BITS	0x48835		/* 8 bytes: number of a queue (high half) and its access category bit (low half), highest first */
#define RATE_ANSWERS_HT	0x489E4		/* 8 bytes: rate of the answer by MCS */
#define RATE_FIRST	0x54F4C		/* the rate of a station before it is known: 6 Mbit/s */
#define RATE_ANSWERS_VHT	0x5586C		/* 16 bytes: rate of the answer by MCS */
#define RATE_BAD_START	0x56018		/* 0x30 bytes: RATE_BAD at the start */
#define RATE_MAPS_START	0x56048		/* RATE_MAPS at the start */
#define ANTENNAS_READ	0x56258		/* 2 bytes: what the host reads back of the receive antennas */
#define CRC_COPY_AT	0x562C0		/* word: where the next block of an image goes */
#define STAT_COUNT	0x563BC		/* halfword: words of STAT_TOTALS that are compared */
#define LIST_UNIT	0x563C4		/* bank registers of os_radio_bank_load */
#define LIST_UNIT_2GHZ	0x563C8		/* at 2.4 GHz, lists at 0, 0xC and 0x14 */
#define LIST_UNIT_5GHZ	0x563CC		/* at 5 GHz */
#define LIST_UNIT_RADIO	0x563D0		/* radio registers */
#define BITS_HT	0x563EC		/* halfwords: bits of a symbol by MCS, + 0x20 at 40 MHz */
#define BITS_VHT	0x5646C		/* halfwords: the same by MCS + 10 a stream + 30 a width */
#define CHAN_LINES	0x56530		/* 30 lines of 5 bytes: a channel, then a value of each chain, kept from one visit to the other */
#define POOL_0	0x565C8		/* pool of memory of the ROM kernel: 25 MB at 0xD2F00000 */
#define POOL_2	0x565FC		/* 47 MB at 0xD0000000 */
#define POOL_LOW	0x56630		/* the end of the low memory */
#define POOL_1	0x56664		/* 0xEED00 bytes at 0xC0001300 */
#define POOL_3	0x56698		/* 0x90000 bytes at 0xC00F0000 */
#define IDLE_STACK	0x57EE0		/* 0x100 bytes: stack of the idle task */
#define CRC_TABLE	0x57FE0		/* 256 words */
#define CMD_THREAD	0x583E0		/* the task of the host commands */
#define CMD_SEMAPHORE	0x584A0		/* what wakes it */
#define CMD_SEMAPHORE_2	0x584C0		/* made and never used */
#define IDLE_THREAD	0x585FC		/* the idle task */
#define COUNT_PERIODIC	0x58A6C		/* word: periodic interrupts */
#define SECOND_TIMER	0x58ABC		/* timer of the ROM kernel: once a second */
#define IRQ_COUNTS	0x58AEC		/* counts of the interrupts */
#define RETUNE_WAITS	0x58BF4		/* 8 words: how long the matrices of the beamforming took to stop: up to 1, 2, 4, 6, 8, 12, 16 ms, more */
#define AIR_COUNTS	0x58C14		/* three times counted since the last tick, us; nothing adds to them any more */
#define STAT_COPY	0x58D40		/* 0x78 bytes: STAT_TOTALS at the last report to the host */
#define STAT_SINCE	0x58DB8		/* 0x78 bytes: what changed since */
#define TRACE_RING	0x58E30		/* the ring of the traces */
#define BUS_SEMAPHORE	0x590A0		/* who uses the serial buses */
#define TEMP_LEVELS	0x590C0		/* words [4 record + column of the width]: temperature at which a calibration was done */
#define GAIN_MUTEX	0x59140		/* who changes the channel or the gain */
#define CHAIN_GAINS	0x59174		/* 4 records of 4 signed bytes, one a chain (os_copy4) */
#define TEMP_BLOCK	0x59184		/* 32 bytes: the record of the temperature (os_blk32_get) */
#define WAKE_TIMER	0x591A4		/* timer of the ROM kernel: the temperature is read once a second */
#define COPY_MUTEX	0x591D4		/* who uses the ring 3 of the copy engine */
#define CODE_TABLE	0x5921C		/* 32 halfwords: the level of each code of a power (os_code_find) */
#define CAL_HEADER	0x5925C		/* 0x20 bytes: the header of the calibration read in the flash */
#define CAL_CLEARED_1	0x5927C		/* 0x3C bytes, only cleared */
#define CAL_47	0x592B8		/* records of the kind 0x47: pairs of bytes; masks of the ranges present at + 0x540 */
#define CAL_48	0x597FC		/* kind 0x48, the same */
#define CAL_RATES	0x59D40		/* kind 0x4D: the powers by rate */
#define CAL_45	0x6CAC0		/* kind 0x45: 8 bytes [96 range + 24 chain + 8 e]; masks at + 0x2A0 */
#define CAL_4A	0x6CD64		/* kind 0x4A: 64 bytes a range; masks at + 0x1C0 */
#define CAL_55	0x6CF34		/* kind 0x55: the same; masks at + 0x1C8 */
#define CAL_CLEARED_2	0x6D11C		/* 0xE4 bytes, only cleared */
#define CAL_49	0x6D23C		/* kind 0x49: a word [4 range + chain]; masks at + 0x70 */
#define CAL_4B	0x6D2B0		/* kind 0x4B: 8 bytes [4 range + chain], the RSSI and the temperature; masks at + 0xE0 */
#define CAL_RANGES	0x6D394		/* 19 bytes [76 range + 19 chain]; masks at + 0x214 */
#define CAL_CLEARED_3	0x6D6D4		/* 0xE0 bytes, only cleared */
#define CAL_CLEARED_4	0x6D7B4		/* 0x310 bytes, only cleared */
#define CAL_LEVELS_1	0x6DB00		/* words [192 range + 48 width + 16 step + 4 chain]: results of the calibration, registers PHY_CAL */
#define CAL_LEVELS_2	0x6E040		/* the same, registers CAL_LEVELS_REGS_2 */
#define CAL_PAIRS_A	0x6E580		/* bytes [48 range + 12 width + 4 step + chain] */
#define CAL_PAIRS_A_2	0x6E6D0		/* the second byte */
#define CAL_PAIRS_B	0x6E82C		/* the same */
#define CAL_PAIRS_B_2	0x6E97C
#define CAL_SCAN_LOWS	0x6EAD8		/* words [16 band + 4 which + chain]: what CAL_SCAN_LOW comes from */
#define CAL_SCAN_HIGHS	0x6EB58
#define CAL_PASSES	0x6EBD8		/* bytes [32 range + 8 width + 4 pass + chain] */
#define CAL_OFFSETS	0x6EDA4		/* halfwords [32 band + 8 width + 2 chain]: a pair of offsets a chain, the first one */
#define CAL_OFFSETS_2	0x6EDE4		/* the second one */
#define RADIO_SETUP	0x6F254		/* the block of os_reg_slot and os_setup_load */
#define STA_ADDR_ENTRIES	0x6F558		/* 128 bytes: the station of each entry of the table of addresses */
#define STA_ADDR_OF	0x6F5D8		/* 128 bytes: the entry of each station, 0xFF = none */
#define RATE_ANSWERS_READ	0x6FA58		/* + 0x230: 14 words: REG_RATE read back */
#define RADAR_PATTERN	0x6FE60		/* 0x38 bytes: the frequencies of a long pulse */
#define RADAR_FOUND	0x6FE98		/* 0x50 bytes: the ten pulses of the last radar */
#define RADAR_NOW	0x6FEE8		/* the ten pulses looked at now */
#define RADAR_HOST	0x6FF38		/* the copy the host reads */
#define AIR_WORK	0x6FFC4		/* a time at work kept apart */
#define ZEROED_BLOCK	0x703A4		/* 0x200 bytes, cleared at the start */
#define BRIDGE_ADDR	0x72250		/* the address 01:0B:85:00:00:00 in the table of the stations, number 2 */
#define COUNT_QUEUE_BASE	0x730F0		/* + 4: ends of a list of queues found where a queue was expected */
#define COUNT_CMDS	0x73140		/* how many times some host commands ran */
#define HOST_BLOCK	0x73160		/* 0x40 bytes the host keeps here (host commands 0x1192 and 0x1193) */
#define STA_LIST_1	0x747A8		/* three words, only cleared */
#define STA_LIST_2	0x747B4		/* the same */
#define TRACE_BLOCK_AT	0x7F5CC		/* word: address of the pointer to the block of the traces */
#define REG_NOTIFY	0x8000005C	/* word: bit 16 = the host wants a write (REG_NOTIFY_AT) after each answer */
#define REG_NOTIFY_AT	0x80000060	/* word: its address */
#define REG_NOTIFY_VALUE	0x80000064	/* word: its value */
#define BUS_PORT	0xB0000200		/* the serial bus of the radio */
#define SHARED_ZONE	0xC0000100		/* what the host may look at, cleared at the start over 0xED0 bytes */
#define KEPT_ZONE	0xC0000FD0		/* 0x30 bytes kept over a restart */
#define KEPT_MARK	0xC0000FFC		/* word: 1 = KEPT_ZONE was cleared once */
#define SNAP_ZONE	0xD480B974		/* 2 bytes: the start of a report element */
#define BANK_TABLE_ON	0xD480BA14		/* word: not 0 = CHAN_LINES is not kept */
#define REPORT_HEADER	0xD480BA50		/* 16 bytes: header of the report frame, 8 are used */
#define MEASURE_START	0xD480BA60		/* 2 words: clock and busy time at the start of the measure */
#define RANGE_NAME_A	0xD480BA94		/* two texts of os_spectral_setup */
#define RANGE_NAME_B	0xD480BA9C
#define OWN_ADDR_OF	0xD480BAF4		/* bytes: the line of OWN_ADDRS of each interface */
#define VERSION_TEXT	0xD480BB24		/* text: the number of the version given to the host */
#define RETUNE_ON	0xD480BB2F		/* byte: not 0 = the radio is tuned again when the clock drifted; 0 */
#define RAND_SEED	0xD480BB40		/* word */
#define ERRNO_CELL	0xD480BB44		/* word: the errno of the library */
#define RETUNE_5GHZ	0xD480BB48		/* 37 lines of 4 halfwords: channel, then the value of 3 chains */
#define RETUNE_2GHZ	0xD480BC70		/* 14 lines */
#define RADIO_BLOB	0xD480BCE0		/* the program of the radio chip: its length, then its bytes */
#define STAT_TOTALS	0xD480EED4		/* 0x78 bytes: the counters sent to the host, the first word is their length */
#define REPORT_STATIONS	0xD480FCDC		/* 256 records of 14 bytes: the stations heard: address, + 12 level, + 13 frames */
#define BSS_BEGIN	0xD4810CEC		/* its start */
#define POWER_CURVES	0xD4810D34		/* 5 tables of 128 bytes: made of the points of the profile (os_port_settings_load) */
#define RSSI_POWERS	0xD4810F34		/* 128 bytes: the level of an RSSI */
#define CAL_SERIAL	0xD4810FB4		/* 14 bytes read from the flash (0x3C53); then 14 more */
#define MEASURE_ASKED	0xD4810FD0		/* the measures asked by the host; + 4: a number put in the report */
#define MEASURE_ELEMENT_1	0xD48110D4		/* 10 bytes: the load of the channel */
#define MEASURE_ELEMENT_2	0xD48110DE		/* 10 bytes: the histogram of the levels */
#define MEASURE_ELEMENT_3	0xD48110E8		/* 10 bytes: the stations heard */
#define MEASURE_THREAD	0xD48110F4		/* the task of these reports */
#define MEASURE_SEMAPHORE	0xD48111B4		/* what wakes it */
#define MEASURE_MUTEX	0xD48111D4		/* who reads REPORT_STATIONS */
#define MEASURE_LEVELS	0xD4811206		/* the histogram: a halfword every 4 bytes */
#define COUNT_ECU_LATE	0xD4811234		/* word: ends of a decryption found without an interrupt */
#define BSS_END	0xD4811D20		/* end of the memory cleared at the start */
#define SETUP_REGS_A	0x469B0		/* 4 numbers of registers kept in SETUP_A, one bank a chain */
#define SETUP_REGS_B	0x469F4		/* 17 for SETUP_B */
#define SETUP_REGS_BANK	0x46A16		/* 33 bank registers for SETUP_BANK */
#define TICK_DIVIDERS	0x563B0		/* what os_tick counts down: 20 ticks, then 5 of these, then 10 */
#define NDPA_STATE	0x48768		/* the rhythm of the sounding announcements */
#define BROKEN_MARK	0xB7FF0		/* word: written by the wrong versions of a few functions, for the tests */

/* --- registers --- */
#define MAC_REGS	0x8000A000
#define CLOCK_US	0x8000A600	/* the free running clock, in microseconds */
#define COPY_REGS	0x8000E800	/* the copy engine between the host and the device, three rings */
#define COPY_REG_LAST	0x50		/* offset of the register of a ring that takes the last descriptor posted; the registers of the three rings are 4 bytes apart */
#define HOST_REGS	0x80000C00	/* the registers shared with the host (its BAR 1) */
#define DMA_REGS	0x9000A000	/* the encryption unit (ECU), three rings */
#define SEC_REGS	0x9000A800	/* the security engine */
#define TIMER_REGS	0x90009000	/* four timers */
#define INTR_REGS	0x90008000	/* the interrupt controller; + 0x200 * the number of the core */
#define SYS_REGS	0x80002000	/* clocks, resets and identity of the chip */
#define PORT_REGS	0xB0000000	/* the serial port of the radio chip */
#define PIN_REGS	0xB0000A00	/* the pins */
#define RADIO_REGS	0xA0004000	/* the registers of the radio, a byte each, 4 bytes apart; read and written only when IO_READ_ON and IO_WRITE_ON say so */
#define PLL_REGS	0x9000B000	/* clocks of the radio */
#define SQRAM		0xC0000000	/* the memory shared with the host */

/* --- services of the boot ROM: ThreadX (Thumb, through ROM_TX), and the divisions of the C library (ARM) --- */
#define ROM_TIMER_INTERRUPT	0xFFFF1DD4	/* tick of the kernel */
#define ROM_THREAD_SLEEP	0xFFFF439C	/* (ticks) */
#define ROM_BYTE_ALLOCATE	0xFFFF4C58	/* (pool, &pointer, size, wait) */
#define ROM_BYTE_POOL_CREATE	0xFFFF4CC8	/* (pool, name, start, size, control size) */
#define ROM_BYTE_POOL_INFO	0xFFFF4DA8	/* (pool, &name, &available, &fragments, ...) */
#define ROM_BYTE_RELEASE	0xFFFF4DF0	/* (pointer) */
#define ROM_EVENT_CREATE	0xFFFF4E28	/* (group, name, control size) */
#define ROM_EVENT_GET	0xFFFF4EEC	/* (group, flags, option, &flags, wait) */
#define ROM_EVENT_SET	0xFFFF4F78	/* (group, flags, option) */
#define ROM_MUTEX_CREATE	0xFFFF4FB8	/* (mutex, name, inherit, control size) */
#define ROM_MUTEX_GET	0xFFFF508C	/* (mutex, wait) */
#define ROM_MUTEX_INFO	0xFFFF50E0	/* (mutex, &name, &count, &owner, ...) */
#define ROM_MUTEX_PUT	0xFFFF5128	/* (mutex) */
#define ROM_SEMAPHORE_CREATE	0xFFFF5398	/* (semaphore, name, count, control size) */
#define ROM_SEMAPHORE_GET	0xFFFF5460	/* (semaphore, wait) */
#define ROM_SEMAPHORE_PUT	0xFFFF54E8	/* (semaphore) */
#define ROM_THREAD_CREATE	0xFFFF5518	/* (thread, name, entry, input, stack, size, priority, threshold, slice, start, control size) */
#define ROM_TIMER_ACTIVATE	0xFFFF57F4	/* (timer) */
#define ROM_TIMER_CHANGE	0xFFFF580C	/* (timer, first, repeat) */
#define ROM_TIMER_CREATE	0xFFFF5848	/* (timer, name, expiry, input, first, repeat, start, control size) */
#define ROM_PROTECT	0xFFFF5B78	/* (): interrupts masked, the kernel locked for the other processor; the argument of ROM_UNPROTECT */
#define ROM_UNPROTECT	0xFFFF5F48	/* (what ROM_PROTECT gave) */
#define ROM_TIMER_DEACTIVATE	0xFFFF5900	/* (timer) */
#define ROM_TIMER_INFO	0xFFFF5950	/* (timer, &name, &active, &remaining, &repeat, &next) */
#define ROM_DIVIDE_SIGNED	0xFFFF6964	/* (a, b) */
#define ROM_DIVIDE	0xFFFF6AE0	/* (a, b) */

/* --- fields of these blocks, with their offset.  Named only when the driver or the code shows what they are for. --- */
#define PREAMBLE_SHORT	(DEV_STATE + 0x29)	/* byte, RADIO_CONTROL of the host: short preamble */
#define PREAMBLE_AUTO	(DEV_STATE + 0x2C)	/* word, the same command: automatic preamble */
#define CUR_CHANNEL	(DEV_STATE + 0xE0)	/* word: the channel number in use */
#define CUR_BAND	(DEV_STATE + 0xE8)	/* word: 0 = 2.4 GHz, 1 = 5 GHz */
#define CUR_WIDTH	(DEV_STATE + 0xEC)	/* word: 0 = 20 MHz, 1 = 40, 4 = 80, 5 = 160; 2 and 3 = the two narrow ones */
#define CUR_SECOND_ABOVE	(DEV_STATE + 0xF0)	/* word: not 0 = the second channel of the pair is above the primary one */
#define CUR_PRIMARY_POS	(DEV_STATE + 0xF4)	/* word: place of the primary channel in the block, 0 to 7 */
#define REGION_CODE	(DEV_STATE + 0xF8)	/* word, set by the host command 0x1139 and given back in GET_HW_SPEC */
#define BF_TYPE	(DEV_STATE + 0x178)	/* word, SET_BFTYPE of the host */
#define TEST_MODE	(DEV_STATE + 0x1F0)	/* word, host command 0x1163, 0 to 3 */
#define CDD_MODE	(DEV_STATE + 0x20D)	/* byte, SET_CDD of the host */
#define RTS_THRESHOLD	(PWR_STATE + 0x18)	/* word, RTS_THSD of the host, 2347 at the start */
#define RADIO_RUNNING	(PWR_STATE + 0x28)	/* word */
#define FULL_RATE_LIMIT	(PWR_STATE + 0x40)	/* word: limit of a full rate set */
#define CFG_CHANNEL	(RADIO_CFG + 0x5C)	/* halfword: the channel the radio is set to */
#define CFG_WIDTH	(RADIO_CFG + 0x62)	/* byte: 0 / 3 / 4 = 20 MHz and the narrow ones, 6 = 80, 7 = 160 */
#define CFG_OFFCHAN	(RADIO_CFG + 0x386)	/* byte: 1 while an off-channel visit sets the radio */
#define IO_WRITE_ON	(RADIO_IO + 0xC)	/* word: writes to the radio registers allowed */
#define IO_READ_ON	(RADIO_IO + 0x10)	/* word: reads allowed */
#define RX_ANTENNAS	(RADIO_CFG + 0xA4)	/* word, RF_ANTENNA of the host, action 1 */
#define TX_ANTENNAS	(RADIO_CFG + 0x70)	/* word, the same command, action 2: a mask of 4 bits */
#define RX_ANTENNAS_WANTED	(DEV_STATE + 0x54)	/* word: the receive antennas as the host gave them */
#define TEMP_BASE	(RADIO_IO + 0x8)	/* word: reading of the temperature probe taken as the zero */
#define TEMP_BASE_STALE	(RADIO_IO + 0x28)	/* word: not 0 = that zero must be read again */
#define WAKE_TIMER_MADE	(RADIO_IO + 0x50)	/* word: the timer WAKE_TIMER exists */
#define WAKE_TIMER_ON	(RADIO_IO + 0x54)	/* word: it is running */
#define BUS_CTRL	(PORT_REGS + 0x208)	/* the serial bus: size of the transfer and start, bit 10 = under way */
#define BUS_BUSY	(PORT_REGS + 0x21C)	/* bits 0x1C7: transfer not finished */
#define BUS_DATA	(PORT_REGS + 0x224)
#define BUS_ADDR	(PORT_REGS + 0x228)
#define TASK_NOTIFY	(TASK_STATE + 0x8)	/* word */
#define TASK_FLAGS	(TASK_STATE + 0xC)	/* word */
#define TASK_PENDING	(TASK_STATE + 0x10)	/* word: causes waiting for the task, changed with the IRQs masked */
#define TASK_TRACE	(TASK_STATE + 0x14)	/* word: the trace block */
#define OFFCHAN_REQUEST	(OFFCHAN_STATE + 0x8)	/* word: its request (VIS) */
#define RADAR_REGION	(RADAR_STATE + 0x24)	/* word: 1 = FCC, 2 = ETSI, 3 = Japan */
#define SWITCH_UNDER_WAY	(SWITCH_STATE + 0x4)	/* word */
#define SWITCH_FORBIDDEN	(SWITCH_STATE + 0x18)	/* word: 1 = a beacon is due soon: no visit of another channel may start */
#define SWITCH_SAVED_RX	(SWITCH_STATE + 0x28)	/* word: receiver word to put back */
#define OUT_RING_WRITE	(RING_STATE + 0xBC)	/* word: write pointer of the output ring */
#define OUT_RING_START	(RING_STATE + 0xC0)	/* word */
#define OUT_RING_END	(RING_STATE + 0xC4)	/* word */
#define OUT_RING_LAST_RUN	(RING_STATE + 0x14C)	/* word */
#define NODES_QUEUED	(NODE_SCHED + 0x4)	/* word */
#define NODES_RUNNING	(NODE_SCHED + 0x8)	/* word */
#define CAL_SCAN_DONE	(PHY_CAL + 0x10)	/* word */
#define CAL_CHAIN_MASKS	(PHY_CAL + 0x40)	/* bytes */
#define CAL_RUNS	(PHY_CAL + 0x44)	/* word */
#define BCN_TIMS	(BCN_STATE + 0x28)	/* word: address of the TIM of each interface, 256 bytes each */
#define CAL_CLASS1_LOADED	(CHAN_BYTES + 0x1)
#define CAL_CLASS0_LOADED	(CHAN_BYTES + 0x2)
#define CAL_BLOB_TYPE	(CHAN_BYTES + 0x3)	/* byte: record type of the last good blob, 0 when none */
#define CAL_BLOB_BUF	(CHAN_BYTES + 0x8)	/* word: buffer of the blob loader, allocated on first use */
#define CAL_RATE_CODE	(CHAN_BYTES + 0xC)	/* word: rate code of the entry being handled */
#define CAL_LIMIT	(CHAN_BYTES + 0x10)	/* word (low half also at +4): the value looked up for it */
#define CAL_RATE_BUF	(CHAN_BYTES + 0x28)	/* word: the buffer */
#define CHIP_REVISION	(DEV_STATE + 0xA)	/* halfword: revision of the chip, bits 0..7 of the register REG_CHIP_ID */
#define CHIP_NUMBER	(DEV_STATE + 0x8)	/* halfword: number of the chip, its bits 16..31 */
#define CHIP_BITS_8	(DEV_STATE + 0xC)	/* halfword: its bits 8..13; nobody reads it */
#define STATS_ENABLED	(DEV_STATE + 0x28)	/* byte */
#define DP_FRAME_SEQ	(DP_STATE + 0x8)	/* byte: frame sequence counter */
#define EV_RING_START	(DP_STATE + 0x14)	/* word: the ring of event records */
#define EV_RING_READ	(DP_STATE + 0x18)	/* word: its read position */
#define TX_ON_AIR	(DP_STATE + 0x1C)	/* word: the request on the air */
#define RX_RING	(DP_STATE + 0x20)	/* word: the ring of 8-byte descriptors (512 of them) */
#define RX_REFILL	(DP_STATE + 0x24)	/* halfword: refill index of that ring */
#define RX_READ	(DP_STATE + 0x26)	/* halfword: read index; bit 9 flips at each lap */
#define RX_BUF_START	(DP_STATE + 0x28)	/* word: the buffer area */
#define RX_BUF_END	(DP_STATE + 0x2C)	/* word */
#define RX_SCAN	(DP_STATE + 0x30)	/* word: first block the hardware may still own */
#define RX_NEXT	(DP_STATE + 0x34)	/* word: next block to hand to the hardware */
#define RX_CURRENT	(DP_STATE + 0x38)	/* word: the frame being read */
#define RX_LAST_OWN	(DP_STATE + 0x3C)	/* word: the last frame whose address matched our own */
#define RX_FREE_FRAME	(DP_STATE + 0x40)	/* word */
#define RX_STAMP	(DP_STATE + 0x48)	/* word: written in each frame when it comes: bits 0..15 the channel, 17 it is not the one of the interfaces, 28..31 go up at each change */
#define PUSH_LAST	(DP_STATE + 0x9C)	/* word: last descriptor posted to the copy ring to the host */
#define PUSH_ROOM	(DP_STATE + 0xA4)	/* signed word: places left in that ring */
#define RO_DESC_FREE	(DP_STATE + 0x160)	/* word: free frame descriptors */
#define RO_FRAME_FREE	(DP_STATE + 0x164)	/* word: free frames */
#define RO_BUF_FREE	(DP_STATE + 0x168)	/* word: free receive buffers, chained by their first word */
#define RO_OUT_FIRST	(DP_STATE + 0x16C)	/* word: first frame handed up */
#define RO_OUT_LAST	(DP_STATE + 0x170)	/* word: last frame handed up */
#define RO_OUT_COUNT	(DP_STATE + 0x174)	/* word: frames handed up */
#define RO_WAIT	(DP_STATE + 0x178)	/* list head: frames parked, oldest first */
#define RO_POOL	(DP_STATE + 0x19C)	/* word: chain of blocks of ready buffers */
#define RO_PENDING	(DP_STATE + 0x1D0)	/* word: first frame waiting for the reorder engine */
#define RO_SUSP	(DP_STATE + 0x1D8)	/* word: cursor in the A-MSDU of the frame in progress, 0 = none */
#define RO_SUSP_LEN	(DP_STATE + 0x1DC)	/* halfword: bytes left */
#define RO_SUSP_DA	(DP_STATE + 0x1E0)	/* word: destination address to check, or 0 */
#define RO_SUSP_SA	(DP_STATE + 0x1E4)	/* word: source address to check, or 0 */
#define RO_SUSP_SLOT	(DP_STATE + 0x1E8)	/* word: the window slot the frame belongs to */
#define REQ_DONE_FIRST	(DP_STATE + 0x1F4)	/* word: queue of finished requests */
#define REQ_DONE_LAST	(DP_STATE + 0x1F8)	/* word */
#define REQ_FREE	(DP_STATE + 0x1FC)	/* word: free list of request blocks */
#define TX_ON_AIR_OWNER	(DP_STATE + 0x200)	/* word: the owner of the queue of the request on the air */
#define PKT_FREE	(DP_STATE + 0x204)	/* word: free list of single slots (SLOT_ of records.h), for the control frames */
#define STA_ROWS	(DP_STATE + 0x208)	/* word: table of 8352-byte rows (261 * 32 bytes) */
#define STA_NODES	(DP_STATE + 0x218)	/* word: table of 480-byte node records, from +0x1E00 */
#define BSS_TABLE	(DP_STATE + 0x21C)	/* word: the BSS table, 64 bytes an interface: +0 address, +0x14 transmit limits, +0x19 number */
#define UNIT_BLOCKS	(DP_STATE + 0x24C)	/* word: table of 0x460-byte blocks, 35 * 32 bytes each unit */
#define QUEUE_BLOCKS	(DP_STATE + 0x254)	/* the 14 hardware queues, 0x40 bytes each */
#define SPARE_UNIT_0	(DP_STATE + 0x5D4)	/* the first MU port (MUP) */
#define SPARE_UNIT_1	(DP_STATE + 0x5F0)	/* the second one */
#define QUEUES_ENABLED	(DP_STATE + 0x63E)	/* halfword: mask */
#define QUEUE_CURRENT	(DP_STATE + 0x810)	/* word: the queue being served, 0 = none */
#define RTS_LENGTH	(DP_STATE + 0x81A)	/* halfword: the RTS threshold of the host */
#define EVENTS_LEFT_A	(DP_STATE + 0x828)	/* word: events left to the data path task */
#define EVENTS_LEFT_B	(DP_STATE + 0x82C)	/* word */
#define EVENTS_LEFT_C	(DP_STATE + 0x830)	/* word */
#define COUNT_BIT13_ACKED	(DP_STATE + 0x918)	/* 64-bit count of the acknowledged bit 13 */
#define COUNT_NO_ANSWER	(DP_STATE + 0x928)	/* 64-bit count of the units whose block ack did not come */
#define COUNT_FAILED	(DP_STATE + 0x938)	/* 64-bit count of the MPDUs that were not acknowledged, and of those received with the retry bit */
/* words, only counted; nothing in this firmware reads them */
#define STAT_DELETED	(DP_STATS + 0x4)	/* stations whose deletion went through the reorder engine */
#define STAT_COPY_FULL_WRAP	(DP_STATS + 0x8)	/* no room for a received frame in clear, back at the start of its ring */
#define STAT_COPY_FULL	(DP_STATS + 0xC)	/* no room before its read position */
#define STAT_DELETED_NO_KEY	(DP_STATS + 0x10)	/* marks of a deletion (FORM_DELETED) on a frame that could not be decrypted: before the cipher unit */
#define STAT_DECRYPT_NONE	(DP_STATS + 0x14)	/* passes without a decrypted frame */
#define STAT_DELETED_BAD_MIC	(DP_STATS + 0x18)	/* as STAT_DELETED_NO_KEY: after it */
#define STAT_RX_STILL_BLOCKED	(DP_STATS + 0x1C)	/* passes that end at once: still no room for RX_COPY_BLOCKED */
#define STAT_EMPTY(kind)	(DP_STATS + 0x20 + 4 * (kind))	/* frames of no byte: 0 those for us, 1 data that only the quota asks for, 2 management, 3 control */
#define STAT_LONG(kind)	(DP_STATS + 0x30 + 4 * (kind))	/* frames too long: more than 11500 bytes for the kind 0, 2000 for the others */
#define STAT_SWITCH_STUCK	(DP_STATS + 0x4C)	/* changes of channel that found the receiver still busy after 1000 turns */
#define STAT_EVENT_BAD	(DP_STATS + 0x54)	/* ends of transmission without a slot that waits for one: the transmitter starts again */
#define STAT_UNIT_BAD	(DP_STATS + 0x58)	/* ends of a unit asked for a queue that is not the one on the air */
#define STAT_NO_BUFFER	(DP_STATS + 0x5C)	/* slots without a buffer in a unit */
#define STAT_NO_FRAME	(DP_STATS + 0x60)	/* buffers without a frame in a unit */
#define STAT_ENCRYPT_NO_BUFFER	(DP_STATS + 0x64)	/* slots without a buffer given to the cipher unit */
#define STAT_TX_RESTARTS	(DP_STATS + 0x68)	/* the transmitter started again; the stock counts STAT_BLOCK_LOW in the same word */
#define STAT_BLOCK_LOW	(DP_STATS + 0x68)	/* counter: frame buffer below the SQRAM, announcement of a sounding */
#define STAT_BLOCK_LOW_ALT	(DP_STATS + 0x6C)	/* the same, control frame of a queue */
#define STAT_DECRYPT_ASKED	(DP_STATS + 0x80)	/* frames given to the cipher unit to decrypt */
#define STAT_DECRYPT_DONE	(DP_STATS + 0x84)	/* frames it gave back */
#define STAT_RX_BLOCKED	(DP_STATS + 0x9C)	/* times the receiver stopped for RX_COPY_BLOCKED */
#define STAT_ENCRYPT_ASKED	(DP_STATS + 0xA0)	/* frames given to the cipher unit to encrypt */
#define STAT_ENCRYPT_DONE	(DP_STATS + 0xA4)	/* frames it gave back */
#define STAT_RX_FREED	(DP_STATS + 0xA8)	/* times it went on */
#define RX_BAD_COUNT	(DP_STATS + 0x44)	/* word: frames the hardware described wrongly */
#define ENT_ADDRS	(ENT_STATE + 0x28)	/* 8-byte slots, the 6-byte addresses */
#define LOAD_CLASS2	(LOAD_STATE + 0x54)	/* second load word of each class */
#define LOAD_CLASS	(LOAD_STATE + 0x68)	/* load word of each class */
#define REG_REQUEST	(MAC_REGS + 0x254)	/* request bits: 13 = port B, 12 = port A */
#define REG_REQUEST_ACK	(MAC_REGS + 0x258)	/* the same bits when the request is served */
#define REG_IRQ_CAUSE_A	(MAC_REGS + 0x510)	/* write 0 bits to clear */
#define REG_IRQ_MASK_A	(MAC_REGS + 0x514)
#define IRQ_A_BEACON_SENT	(1u << 27)	/* in the two: the beacon of the interface REG_BSS_CURRENT has left: its next one can be made */
#define IRQ_A_BEACON_TIME	(1u << 28)	/* a beacon is due */
#define REG_IRQ_CAUSE_B	(MAC_REGS + 0x540)
#define REG_IRQ_CAUSE_C	(MAC_REGS + 0x9E0)
#define REG_EV_RING_WRITE	(MAC_REGS + 0x9BC)	/* the write position of the event ring */
#define REG_TX_DONE	(MAC_REGS + 0xEE4)	/* bit 0: pending */
#define NODE_START_TICK	(NODE_SCHED + 0xC)	/* word: the tick of the last node start */
#define NODE_WAIT	(NODE_SCHED + 0x14)	/* word: wait before the next node */
#define NODE_SLOTS	(NODE_SCHED + 0x18)	/* five slots, one a priority: the node waiting */
#define NODE_SLOT_LASTS	(NODE_SCHED + 0x2C)	/* the same: the last node queued in each */
#define NODE_DEADLINE	(NODE_SCHED + 0x250)	/* word: tick at which the current node times out */
#define PROF_TABLE_COUNT	(PROFILE_STATE + 0x14)	/* word: number of records of the channel table */
#define PROF_TABLE	(PROFILE_STATE + 0x10)	/* word: the table of channel records */
#define PROF_PORTS	(PROFILE_STATE + 0x1C)	/* word: 16 records (0x480 bytes) */
#define PROF_RATES	(PROFILE_STATE + 0x20)	/* word: 3 tables (0xD8 bytes) */
#define CAL_CHANNEL	(RADIO_CFG + 0xAA)	/* halfword: the channel of the calibration */
#define CAL_PER_CHANNEL	(RADIO_CFG + 0xAE)	/* signed bytes, -99 = not calibrated */
#define OUT_RING_BUSY	(RING_STATE + 0x8)	/* word: a command is in progress */
#define OUT_RING_WAIT	(RING_STATE + 0x154)	/* word: what a stopped node waits for, -1 = none given */
#define OUT_RING_WAIT_NEXT	(RING_STATE + 0x158)	/* word: the same, requested */
#define TICK_BUSY	(TICK_STATE + 0xC)	/* word */
#define TICK_SECONDS	(TICK_STATE + 0x10)	/* word */
#define TICK_LAST	(TICK_STATE + 0x14)	/* word */
#define QUEUES_ACTIVE	(TX_READY + 0x34)	/* halfword: count */
#define QUEUES_READY	(TX_READY + 0x36)	/* halfword: mask */
#define BCN_LOAD	(BCN_STATE + 0x0)	/* byte: share of the time when the channel is busy, out of 255, for the element BSS load */
#define BCN_LOAD_2	(BCN_STATE + 0x1)	/* byte: the same from the counter REG_TIME_BUSY_3 of the MAC */
#define BCN_WMM	(BCN_STATE + 0x2)	/* byte: 1 = the beacons have the element APB_WMM; nothing changes it */
#define BCN_MODE	(BCN_STATE + 0x3)	/* byte, SET_APMODE of the host: 1 to 3 = 802.11b and g, from 4 on also n, 0x10 to 0x1C also ac */
#define CSA_ONLY_SAID	(BCN_STATE + 0x4)	/* byte, SWITCH_CHAN of the host: 1 = the change of channel is announced, the radio does not follow (a test of the detection of radars) */
#define BCN_ADMISSION	(BCN_STATE + 0x6)	/* halfword, host command 0x1205: time left to the stations, units of 32 us a second, for the element BSS load */
#define BCN_OUI_HT	(BCN_STATE + 0xA)	/* 3 bytes: 00:90:4C, a maker that has an HT operation element of its own (type 0x34) */
#define BCN_OUI_HT_2	(BCN_STATE + 0xD)	/* 3 bytes: 00:17:35, another one, with a byte more in front */
#define BCN_POWER_LESS	(BCN_STATE + 0x10)	/* 3 bytes: the element (IE) 0x20: power that the stations must leave, dB */
#define BCN_LOAD_READY	(BCN_STATE + 0x14)	/* word: BCN_LOAD_TIMER has been made */
#define BCN_LOAD_RUNS	(BCN_STATE + 0x18)	/* word: it runs */
#define BCN_SLOTS	(BCN_STATE + 0x20)	/* word: the beacons of the 16 interfaces, BCN_SLOT_SIZE bytes each: a descriptor (MACD), then the frame (HDR) at + BCN_SLOT_FRAME */
#define BCN_SLOT_SIZE	0x2B8
#define BCN_SLOT_FRAME	0x60
#define BCN_NOT_USED	(BCN_STATE + 0x24)	/* word: 0xFB0 bytes taken for nothing */
#define BCN_SLOTS_LOW	(BCN_STATE + 0x2C)	/* word: beacon of the interface 0 */
#define BCN_SLOTS_HIGH	(BCN_STATE + 0x30)	/* word: beacon of the interface 8 */
#define BCN_FRAME_0	(BCN_STATE + 0x34)	/* word: the frame (HDR) of the interface 0; its length bounds every walk through the elements, whatever the interface */
#define BCN_BASIC_COUNT	(BCN_STATE + 0x38)	/* word: basic rates read in APB_BASIC_RATES */
#define BCN_RATES_COUNT	(BCN_STATE + 0x3C)	/* word: rates read in APB_RATES */
#define BCN_HT_PROTECTION	(BCN_STATE + 0x40)	/* word: the three bits put last in IE_HT_PROTECTION */
#define BCN_HT_SECOND	(BCN_STATE + 0x44)	/* word: the three bits put last in IE_HT_SECOND */
#define BCN_ERP	(BCN_STATE + 0x48)	/* byte: value of the element ERP (0x2A) */
#define BCN_ELEMENTS	(BCN_STATE + 0x4C)	/* word: 16 records (BEL), the elements each interface adds to its beacons and probe responses */
#define BCN_LAST_ELEMENT	(BCN_STATE + 0x50)	/* word: 16 records (XEL), the element put last in the beacons */
#define BCN_LAST_ELEMENT_PRB	(BCN_STATE + 0x54)	/* word: 16 records of 253 bytes (XEL), the same for the probe responses */
#define BCN_BASIC_LOW_AT	(BCN_STATE + 0x58)	/* word: place in BCN_LEGACY_RATES of the slowest basic rate */
#define BCN_BASIC_LOW	(BCN_STATE + 0x5C)	/* word: the slowest basic rate */
#define BCN_BASIC_HIGH	(BCN_STATE + 0x60)	/* word: the fastest one */
#define BCN_RATES_LOW_AT	(BCN_STATE + 0x64)	/* word: place in BCN_LEGACY_RATES of the slowest rate */
#define BCN_RATES_LOW	(BCN_STATE + 0x68)	/* word: the slowest rate */
#define BCN_RATES_HIGH	(BCN_STATE + 0x6C)	/* word: the fastest one */
#define BCN_BASIC_HIGH_AT	(BCN_STATE + 0x70)	/* word: place in BCN_LEGACY_RATES of the fastest basic rate */
#define BCN_RATES_HIGH_AT	(BCN_STATE + 0x74)	/* word: place in BCN_LEGACY_RATES of the fastest rate */
#define BCN_CSA	(BCN_STATE + 0x78)	/* 5 bytes: the element (IE) 0x25: the channel changes: mode, channel, beacons left */
#define BCN_CSA_WIDTH	(BCN_STATE + 0x7D)	/* 5 bytes: the element (IE) 0xC2: the width of the new channel */
#define BCN_GROUP_ADDR	(BCN_STATE + 0x82)	/* 6 bytes: the address of everybody */
#define BCN_POWER_LIMITS	(BCN_STATE + 0x88)	/* 7 bytes: the element (IE) 0xC3: highest power for each width */
#define BCN_MEASURES	(BCN_STATE + 0x8F)	/* 7 bytes: the element (IE) 0x46: the radio measurements that the interface can make */
#define BCN_BSS_LOAD	(BCN_STATE + 0x96)	/* 7 bytes: the element (IE) 0x0B: stations, BCN_LOAD, BCN_ADMISSION */
#define BCN_LEGACY_RATES	(BCN_STATE + 0x9E)	/* 13 halfwords: the rates of 802.11b and g, units of 500 kbit/s */
#define CSA_LEFT	(CSA_STATE + 0x0)	/* 16 bytes: for each interface, the beacons before the change */
#define CSA_ON	(CSA_STATE + 0x10)	/* 16 words: 1 = the interface announces it */
#define CSA_CHANNEL	(CSA_STATE + 0x50)	/* byte: the new channel; also read as a word: 0 = nothing is announced */
#define CSA_WIDTH	(CSA_STATE + 0x51)	/* byte: its width: 1 or 2 = 20 MHz, 4 = 40, 5 = 80, 6 = 160 */
#define CSA_SECOND	(CSA_STATE + 0x52)	/* byte: place of its second channel, as in IE_HT_SECOND */
#define CSA_PRIMARY_POS	(CSA_STATE + 0x53)	/* byte: place of the primary channel in it, as CUR_PRIMARY_POS */
#define STA_COUNT	(PWR_STATE + 0x4)	/* halfword: stations associated */
#define MAC_ADDR	(DEV_STATE + 0x22)	/* 6 bytes: our address, as the host gives it (GET_HW_SPEC, SET_MAC_ADDR) */
#define BCN_SPREAD	(DEV_STATE + 0x30)	/* word, bit 3 of SET_HW_SPEC of the host is not set: the beacons of the interfaces are spread over the interval */
#define HOST_BEACONS	(DEV_STATE + 0x44)	/* byte, bit 4 of SET_HW_SPEC: the host makes the beacons: only the descriptor is filled here */
#define SLOT_US	(DEV_STATE + 0xDC)	/* word: length of a slot, us: 9 or 20 */
#define BSS_INTERVALS	(DEV_STATE + 0x180)	/* 16 halfwords: beacon interval of each interface, units of 1024 us */
#define BSS_NAME_SHOWN	(DEV_STATE + 0x1D2)	/* halfword, BCAST_SSID of the host: bit n = the beacons of the interface n give the name of the network */
#define REG_BSS_SLOTS	(MAC_REGS + 0x2E0)	/* beacon slots in an interval, less one: 19 = one each 5.12 ms */
#define REG_BSS_CURRENT	(MAC_REGS + 0x2E8)	/* bits 8 to 13: the interface of the slot under way */
#define REG_BSS_MAP	(MAC_REGS + 0x380)	/* one bit for each interface that is on */
#define REG_BEACON_NEXT	(MAC_REGS + 0x608)	/* 64 bits: clock of the next beacon */
#define REG_BEACON_INTERVAL	(MAC_REGS + 0x618)	/* in units of 1024 us */
#define TX_CELL_FREE	(DP_STATE + 0x10C)	/* word: free cells, one for each frame the host gave to send */
#define TX_CELL_DONE	(DP_STATE + 0x110)	/* word: cells whose frame is sent, to give back to the host */
#define TX_CELL_COUNT	(DP_STATE + 0x114)	/* word: how many are free */
#define QUOTA_CLOCK	(DP_STATE + 0x220)	/* word: the quota of received data: clock of its last credit */
#define QUOTA_USED	(DP_STATE + 0x224)	/* word: used so far */
#define QUOTA_PERIOD	(DP_STATE + 0x238)	/* word: periods of 1024 us after which it is empty again; times the rate = the limit */
#define QUOTA_RATE	(DP_STATE + 0x23C)	/* word: credit of a period */
#define POST_FIRST	(DP_STATE + 0x6C)	/* word: descriptors posted to the two copy rings and not retired, oldest first */
#define POST_LAST	(DP_STATE + 0x70)	/* word */
#define POST_COUNT	(DP_STATE + 0x74)	/* word: posted since the start */
#define POST_DONE	(DP_STATE + 0x78)	/* word: retired since the start */
#define POST_CREDIT	(DP_STATE + 0x7C)	/* signed word: bytes left to the ring in use before the other one takes over */
#define POST_RING	(DP_STATE + 0x80)	/* byte: the ring in use, 0 or 1 */
#define POST_FREE	(DP_STATE + 0x84)	/* signed word: free descriptors of the two rings */
#define TX_REQUESTS_LEFT	(DP_STATE + 0x88)	/* signed word: transmit requests that may still be posted */
#define KEY_MEMORY	(DP_STATE + 0xD8)	/* word: the keys, 32 bytes each */
#define TX_CELL_LOW	(DP_STATE + 0x118)	/* word: with fewer free cells os_tx_quota_step runs */
#define QUOTA	(DP_STATE + 0x228)	/* the quota in force (QUO), what the host asks of the frames that are for no station of ours; its first halfword: the data frames */
#define QUOTA_STAMP	(DP_STATE + 0x240)	/* word: stamp of the last frame that was read (RX_STAMP) */
#define QUOTA_TIME	(DP_STATE + 0x244)	/* word: clock when it was given */
#define QUOTA_NEXT	(DP_STATE + 0x248)	/* word: the record that replaces it, 0 = none */
#define TASK_CLOCK	(DP_STATE + 0x8E0)	/* word: the clock at the start of the pass of the data path task */
#define COUNT_NO_CELL	(DP_STATE + 0x944)	/* word: frames dropped, no free cell */
#define CFG_BAND	(RADIO_CFG + 0x60)	/* halfword: 1 = 5 GHz, 2 = 2.4 GHz */
#define CFG_CHANNEL_SET	(RADIO_CFG + 0x5E)	/* halfword: the channel last applied */
#define CFG_WIDTH_SET	(RADIO_CFG + 0x63)	/* byte: the width last applied */
#define CFG_WIDTH_WANTED	(RADIO_CFG + 0x3B9)	/* byte */
#define CFG_CHANNEL_WANTED	(RADIO_CFG + 0x3BA)	/* halfword */
#define MU_LIMIT_HITS	(MU_STATE + 0x174)	/* word: times the limit of soundings was reached */
#define MU_REPORT_BUF	(MU_POINTERS + 0x8)	/* word: the report to the host (MRP) */
#define LINK_LOWEST	(LINK_STATE + 0x88)	/* byte: the group of the lowest value once there are 62 */
#define LINK_LOWEST_COST	(LINK_STATE + 0x8C)	/* word: its value: a new one must have more */
#define RADAR_WRITE	(RADAR_STATE + 0x1C)	/* word: write index of the pulses */
#define RADAR_READ	(RADAR_STATE + 0x20)	/* word: read index */
#define OFFCHAN_QUEUES_HELD	(OFFCHAN_STATE + 0x1)	/* byte: the queues are closed for an off-channel visit */
#define SWITCH_BEACON_SEEN	(SWITCH_STATE + 0x10)	/* word: 1 = a beacon has been due, SWITCH_BEACON_US counts */
#define SWITCH_BEACON_US	(SWITCH_STATE + 0x14)	/* word: CLOCK_US at the last beacon */
#define SWITCH_COUNTDOWN	(SWITCH_STATE + 0x1C)	/* signed word: turns of the task before the requests are looked at again */
#define REG_BEACON_GUARD	(MAC_REGS + 0x634)	/* us from a beacon to 2 ms before the next one */
#define OFFCHAN_ENDED	(SWITCH_STATE + 0x8)	/* word: the visit is over, its request can be given back */

/* the soundings of os_mu_task and the pairing that follows */
#define MU_NODE_COUNT	(MU_STATE + 0x8)	/* word: nodes of the first list */
#define MU_PENDING	(MU_STATE + 0xC)	/* list of three words, sorted: the measured stations that wait for a pair */
#define MU_PENDING_COUNT	(MU_STATE + 0x14)	/* word: its nodes */
#define MU_ON	(MU_STATE + 0x18)	/* byte: soundings are on */
#define MU_PASS	(MU_STATE + 0x1C)	/* word: passes of os_sounding_scan; a station keeps the number of the pass that measured it, plus 1 */
#define MU_AGE_MAX	(MU_STATE + 0x20)	/* byte: passes after which a measure is too old, 2 at the start */
#define MU_PAIR_PASS	(MU_STATE + 0x24)	/* word: passes of os_mu_report_make since the start of the task */
#define MU_HOST_REPORT	(MU_STATE + 0x150)	/* word: where the host wants the report, 0 = nowhere */
#define MU_HOST_REPORT_BYTES	(MU_STATE + 0x154)	/* word: at most */
#define MU_REPORT_NEW	(MU_STATE + 0x158)	/* byte: 1 = the report is to be sent */
#define MU_RING_INDEXES	(MU_STATE + 0x15C)	/* word: the indexes of the ring of the sounding reports at the last pass */
#define MU_RING_SEQUENCE	(MU_STATE + 0x160)	/* word: the word after them */
#define MU_TIMER_COUNT	(MU_STATE + 0x168)	/* word: ends of MU_TIMER */
#define MU_PAIR_COUNT	(MU_STATE + 0x16C)	/* word: passes of os_mu_report_make, never cleared */
#define MU_REPORTS_LOST	(MU_STATE + 0x170)	/* word: reports not sent, no room in the copy ring to the host */
#define MU_EVENTS	(MU_STATE + 0x178)	/* ThreadX event flags of os_mu_task: 1 measure, 2 make the groups */
#define MU_PENDING_MAX	(MU_STATE + 0x28)	/* halfword: with that many nodes a pass measures no more */
#define MU_THREAD	(MU_STATE + 0x2C)	/* ThreadX thread of os_mu_task */
#define MU_MUTEX	(MU_STATE + 0xEC)	/* ThreadX mutex of this block */
#define MU_TIMER	(MU_STATE + 0x120)	/* ThreadX timer */
#define MU_REPORTS_READ	(MU_STATE + 0x164)	/* word: valid reports read */
#define LINK_COSTS	(LINK_STATE + 0xC)	/* 62 halfwords: MRG_VALUE of each group proposed */
#define LINK_INDEXES	(LINK_STATE + 0x90)	/* 300 halfwords: SND_INDEX of the stations of the pass */
#define LINK_GROUPS	(LINK_STATE + 0x2E8)	/* 300 bytes: their SND_GROUP */
#define OFFCHAN_SLOT	(SWITCH_STATE + 0x20)	/* word: the rings shared with the host for the visits (VRG) */
#define OFFCHAN_NODES	(SWITCH_STATE + 0x24)	/* word: the 32 records of the requests (VIS) */
#define TX_HELD_FRAMES	(DP_STATE + 0xE0)	/* word: frames in the transmit queues */
#define TX_HELD_WORDS	(DP_STATE + 0xE4)	/* word: their size, in words of 4 bytes */
#define TX_REAP_LIST	(DP_STATE + 0x108)	/* word: the queues os_dp_queue has to go through, linked by +0xC */
#define TX_QUOTA_STEP	(DP_STATE + 0x60C)	/* word: the bound in force, 0 to 8 */
#define TX_LIMITS	(DP_STATE + 0x610)	/* word: a table of 17 entries (TXL) */
#define TX_QUOTA_TABLE	(DP_STATE + 0x618)	/* word: the bounds and the limits of each */
#define TX_WHEEL	(DP_STATE + 0x630)	/* word: the first time wheel, 1024 lists */
#define TX_SLOT_CURSOR	(DP_STATE + 0x974)	/* byte: the slot the next pass of os_tx_sched_pass starts from */

/* the data path: the rings shared with the host, the copy engine, the encryption unit, the scheduler */
#define OWN_ADDR	(DP_STATE + 0x2)	/* three halfwords: the address of the board; bit 1 of the first one is not compared */
#define OWN_ADDR_1	(DP_STATE + 0x4)	/* the second one */
#define OWN_ADDR_2	(DP_STATE + 0x6)	/* the third one, compared under the mask of the first halfword of the block */
#define RX_DEL_FRAME	(DP_STATE + 0x44)	/* word: the empty frame that tells the host a station is gone (its case SLOW_DEL_DONE) */
#define STA_DEL_DONE	(DP_STATE + 0x840)	/* word: the stations taken out and not told yet, linked by +0xEC */
#define RX_PPDU_NEXT	(DP_STATE + 0x844)	/* word: the record for the next PPDU */
#define RX_PPDU	(DP_STATE + 0x848)	/* word: the record of the PPDU being read, 0 = none */
#define HASH_BUCKETS	(DP_STATE + 0x4C)	/* word: table of the address hash */
#define HASH_FREE	(DP_STATE + 0x50)	/* word: free entries of that hash */
#define POST_REGS_0	(DP_STATE + 0x54)	/* word: the registers of the first copy ring (host to device) */
#define POST_REGS_1	(DP_STATE + 0x58)	/* word: of the second one */
#define POST_RING_LAST_0	(DP_STATE + 0x5C)	/* word: last descriptor posted to the first ring */
#define POST_RING_LAST_1	(DP_STATE + 0x60)	/* word */
#define RING_WORD(ring, WORD_0)	((ring) + ((WORD_0) - DP_STATE))	/* the word POST_REGS_0 or POST_RING_LAST_0 of one of these two rings; ring = DP_STATE + 4 * its number */
#define POST_RING_TAKEN_0	(DP_STATE + 0x64)	/* word: last descriptor the engine had taken */
#define POST_RING_TAKEN_1	(DP_STATE + 0x68)	/* word */
#define POST_WAITING_LEFT	(DP_STATE + 0x8C)	/* signed word: how many of the waiting copies may still be posted */
#define POST_ACTIVE_TIME	(DP_STATE + 0x90)	/* word: clock when these rings last moved or were empty */
#define POST_WAITING	(DP_STATE + 0x94)	/* word: the copies that wait, a list */
#define PUSH_TAKEN	(DP_STATE + 0xA0)	/* word: last descriptor of the third copy ring (device to host) the engine had taken */
#define PUSH_WAITING_LEFT	(DP_STATE + 0xA8)	/* signed word: how many of the waiting copies may still be posted */
#define PUSH_ACTIVE_TIME	(DP_STATE + 0xAC)	/* word: clock when this ring last moved or was empty */
#define PUSH_WAITING	(DP_STATE + 0xB0)	/* word: the copies that wait, a list */
#define ECU_TX_RING	(DP_STATE + 0xB8)	/* word: 25 descriptors of 28 bytes, the frames to encrypt */
#define ECU_TX_UNITS	(DP_STATE + 0xBC)	/* word: the unit of each one */
#define ECU_TX_WRITE	(DP_STATE + 0xC0)	/* halfword: write index */
#define ECU_TX_READ	(DP_STATE + 0xC2)	/* halfword: index of the first one not done */
#define ECU_TX_ACTIVE_TIME	(DP_STATE + 0xD4)	/* word: clock when that ring last moved or was empty */
#define TX_COPY_START	(DP_STATE + 0xC4)	/* word: the memory of the frames copied from the host, used as a ring */
#define TX_COPY_END	(DP_STATE + 0xC8)	/* word */
#define TX_COPY_WRITE	(DP_STATE + 0xCC)	/* word: where the next frame goes */
#define TX_COPY_READ	(DP_STATE + 0xD0)	/* word: first frame not released */
#define WEP_IV	(DP_STATE + 0xDC)	/* word: the next IV, a shift register of 24 bits */
#define TX_TOTAL_LIMITS	(DP_STATE + 0xE8)	/* word: limits of the frames held in all the queues together */
#define TX_TOTAL_DROP	(DP_STATE + 0xEC)	/* byte: chance (of 256) to drop a frame between the two marks */
#define HOST_TX_RING	(DP_STATE + 0xF0)	/* word: bus address of the ring of the frames to send, 32 bytes an entry */
#define HOST_TX_SIZE	(DP_STATE + 0xF4)	/* word: its entries */
#define HOST_TX_READ	(DP_STATE + 0xF8)	/* word: read index */
#define HOST_TXDONE_RING	(DP_STATE + 0xFC)	/* word: bus address of the ring of the frames sent, 4 bytes an entry */
#define HOST_TXDONE_SIZE	(DP_STATE + 0x100)	/* word */
#define HOST_TXDONE_WRITE	(DP_STATE + 0x104)	/* word: write index */
#define TX_CELL_HIGH	(DP_STATE + 0x11C)	/* word: with more free cells os_tx_quota_step runs */
#define HOST_TX_BLOCK	(DP_STATE + 0x120)	/* word: the block the next entries are copied to */
#define HOST_TXDONE_BLOCK	(DP_STATE + 0x124)	/* word: the block being filled */
#define HOST_TX_TRIES	(DP_STATE + 0x128)	/* byte: passes that found less than 32 entries */
#define HOST_TXDONE_WAIT	(DP_STATE + 0x129)	/* byte: countdown before a short block goes */
#define HOST_ACNT_RING	(DP_STATE + 0x12C)	/* word: bus address of the ring of the accounting records */
#define HOST_ACNT_SIZE	(DP_STATE + 0x130)	/* word: its bytes */
#define HOST_ACNT_WRITE	(DP_STATE + 0x134)	/* word: write offset */
#define HOST_ACNT_SENDING	(DP_STATE + 0x138)	/* word: bytes under way, 0 = none */
#define ACNT_LOST	(DP_STATE + 0x13C)	/* word: records lost, the ring was full */
#define ACNT_START	(DP_STATE + 0x140)	/* word: the accounting records of the device, a ring */
#define ACNT_END	(DP_STATE + 0x144)	/* word */
#define ACNT_WRITE	(DP_STATE + 0x148)	/* word */
#define ACNT_READY	(DP_STATE + 0x14C)	/* word: end of the records already filled */
#define ACNT_READ	(DP_STATE + 0x150)	/* word */
#define ACNT_SPARE	(DP_STATE + 0x154)	/* word: the record written when the ring is full */
#define TX_SHARED_MAX	(DP_STATE + 0x158)	/* word: most cells that share a frame (group frame sent to several queues) */
#define TX_SHARED	(DP_STATE + 0x15C)	/* word: how many now */
#define HOST_RX_RING	(DP_STATE + 0x180)	/* word: bus address of the ring of the empty buffers, 8 bytes an entry */
#define HOST_RX_SIZE	(DP_STATE + 0x184)	/* word */
#define HOST_RX_READ	(DP_STATE + 0x188)	/* word */
#define HOST_RXDONE_RING	(DP_STATE + 0x18C)	/* word: bus address of the ring of the frames received, 12 bytes an entry */
#define HOST_RXDONE_SIZE	(DP_STATE + 0x190)	/* word */
#define HOST_RXDONE_WRITE	(DP_STATE + 0x194)	/* word */
#define HOST_RX_BLOCK	(DP_STATE + 0x198)	/* word: the block the next entries are copied to */
#define HOST_RXDONE_BLOCK	(DP_STATE + 0x1A0)	/* word: the block being filled */
#define HOST_RX_WAIT	(DP_STATE + 0x1A4)	/* byte: countdown before a short block is copied */
#define HOST_RXDONE_WAIT	(DP_STATE + 0x1A5)	/* byte: countdown before a short block goes */
#define ECU_RX_RING	(DP_STATE + 0x1A8)	/* word: 100 descriptors of 28 bytes, the frames to decrypt */
#define ECU_RX_STATUS	(DP_STATE + 0x1AC)	/* word: the status of each one */
#define ECU_RX_FRAMES	(DP_STATE + 0x1B0)	/* word: the frame of each one */
#define ECU_RX_WRITE	(DP_STATE + 0x1B4)	/* halfword: write index */
#define ECU_RX_READ	(DP_STATE + 0x1B6)	/* halfword: index of the first one not done */
#define RX_COPY_START	(DP_STATE + 0x1B8)	/* word: the memory of the decrypted frames, used as a ring */
#define RX_COPY_END	(DP_STATE + 0x1BC)	/* word */
#define RX_COPY_WRITE	(DP_STATE + 0x1C0)	/* word: where the next frame goes */
#define RX_COPY_READ	(DP_STATE + 0x1C4)	/* word: first frame not released */
#define RX_COPY_BLOCKED	(DP_STATE + 0x1C8)	/* word: the frame that found no room there, tried again first */
#define ECU_RX_ACTIVE_TIME	(DP_STATE + 0x1CC)	/* word: clock when that ring last moved or was empty */
#define RX_BYTES_MAX	(DP_STATE + 0x1EC)	/* halfword: bytes of a buffer of the host */
#define RO_PENDING_LAST	(DP_STATE + 0x1D4)	/* word: the last one */
#define TX_BUFFER_FREE	(DP_STATE + 0x1F0)	/* word: free buffers of the frames to send */
#define MC2UC_GROUPS	(DP_STATE + 0x20C)	/* word: table of 1088-byte records, the queues a group frame is copied to */
#define OFFCHAN_TX_CONTROL	(DP_STATE + 0x210)	/* word: control word of the frame sent off channel */
#define KEY_TABLE	(DP_STATE + 0x214)	/* word: 445 records of 32 bytes */
#define QUOTA_MANAGEMENT	(DP_STATE + 0x22C)	/* halfword: the same mask for the management frames */
#define QUOTA_CONTROL	(DP_STATE + 0x230)	/* halfword: for the control frames */
#define QUOTA_OTHER	(DP_STATE + 0x234)	/* halfword: for the other frames */
#define RX_QUEUE_UNKNOWN	(DP_STATE + 0x250)	/* word: the last block of UNIT_BLOCKS, for the frames of no known station */
#define TX_LIMITS_FIXED	(DP_STATE + 0x614)	/* word: a second one, never changed */
#define TX_RECLAIM_FIRST	(DP_STATE + 0x61C)	/* word: queues holding more frames than they need, whose buffers are taken back when none is free (TXQ_RECLAIM_NEXT) */
#define TX_RECLAIM_LAST	(DP_STATE + 0x620)	/* word */
#define TX_LEVEL_LIST	(DP_STATE + 0x624)	/* word: queues whose level is to be worked out again (TXQ_LEVEL_NEXT) */
#define TX_WHEEL_AGG	(DP_STATE + 0x628)	/* word: the second time wheel, 256 lists: aggregates that wait for more frames */
#define TX_WHEEL_AGG_POS	(DP_STATE + 0x62C)	/* halfword: its position */
#define TX_WHEEL_POS	(DP_STATE + 0x62E)	/* halfword: position of the first wheel */
#define QUEUES_ROOM	(DP_STATE + 0x638)	/* halfword: mask of the queues that take one more unit */
#define QUEUES_LOADED	(DP_STATE + 0x63A)	/* halfword: mask of the queues given a unit in this pass */
#define QUEUES_FINISHED	(DP_STATE + 0x63C)	/* halfword: mask of the queues with a unit sent */
#define QUEUES_SWITCHED	(DP_STATE + 0x640)	/* halfword: mask of the hardware queues enabled or disabled lately: the first ones start, a disabled one stays here until nothing of it is on the air */
#define BSS_READY_LISTS	(DP_STATE + 0x644)	/* 16 words: the stations to serve, a list for each BSS */
#define DTIM_WAKE	(DP_STATE + 0x684)	/* 16 pairs of words: for each interface, the station of its group frames when they go after the beacon on the air, after the next one */
#define MU_GROUP_FREE	(DP_STATE + 0x704)	/* word: free MU transmissions (MUX) */
#define MU_GROUP_WAITING	(DP_STATE + 0x708)	/* word: queues that wait for one (TXQ_READY_NEXT) */
#define MU_GROUPS	0x72268	/* 62 MU groups (MUG), the one of VHT group ID n at n - 1 */
#define READY_LISTS	(DP_STATE + 0x70C)	/* 13 lists of ready queues (RLIST) */
#define TX_DURATION_MAX	(DP_STATE + 0x814)	/* halfword: longest PPDU, in microseconds */
#define RTS_DURATION	(DP_STATE + 0x81C)	/* halfword: a burst longer than this one is protected */
#define RPC_FUNCTION	(DP_STATE + 0x834)	/* word: function another thread wants this task to call, 0 = none */
#define RPC_ARGUMENT	(DP_STATE + 0x838)	/* word */
#define RPC_RESULT	(DP_STATE + 0x83C)	/* word */
#define RX_PPDUS	(DP_STATE + 0x860)	/* the records of the PPDUs being read (PPDU), a ring of four */
#define COUNT_TX_FETCHED	(DP_STATE + 0x8E8)	/* 64-bit count of the entries read from the ring of the frames to send */
#define COUNT_ECU_TX	(DP_STATE + 0x8F0)	/* 64-bit count of the frames given to the encryption */
#define COUNT_ECU_TX_CELLS	(DP_STATE + 0x8F8)	/* 64-bit count of the cells of these frames */
#define COUNT_ECU_BYTES	(DP_STATE + 0x900)	/* 64-bit count of the bytes, both ways */
#define COUNT_HOST_DONE	(DP_STATE + 0x908)	/* 64-bit count of the entries given back to the host, sent and received */
#define COUNT_DMA_IRQS	(DP_STATE + 0x910)	/* 64-bit count */
#define COUNT_BURSTS	(DP_STATE + 0x920)	/* 64-bit count of the bursts posted to the transmitter */
#define COUNT_FRAMES	(DP_STATE + 0x930)	/* 64-bit count of the frames, sent and received */
#define TASK_PASSES	(DP_STATE + 0x940)	/* word: turns of the data path task */
#define ECU_CHECK_COUNT	(DP_STATE + 0x948)	/* word: turns since the last check of the encryption unit */
#define ECU_CHECK_PERIOD	(DP_STATE + 0x94C)	/* word */
#define ECU_TX_FOUND	(DP_STATE + 0x950)	/* word: frames whose end was missed and found by that check */
#define ECU_TX_FOUND_DONE	(DP_STATE + 0x954)	/* word: how many were handled */
#define ECU_RX_FOUND	(DP_STATE + 0x958)	/* word */
#define ECU_RX_FOUND_DONE	(DP_STATE + 0x95C)	/* word */
#define ECU_PAUSED	(DP_STATE + 0x960)	/* byte */
#define ECU_TEST_STATUS	(DP_STATE + 0x964)	/* word: one more ring, a single descriptor for os_cipher_run */
#define ECU_TEST_DESC	(DP_STATE + 0x968)	/* word */
#define ECU_TEST_SOURCE	(DP_STATE + 0x96C)	/* word */
#define ECU_TEST_RESULT	(DP_STATE + 0x970)	/* word */
#define ECU_WORK	(DP_STATE + 0x978)	/* word: memory of the jobs done by the processor itself (WEP, TKIP) */
#define DP_THREAD	(DP_STATE + 0x980)	/* ThreadX thread of the data path task */
#define DP_SEMAPHORE	(DP_STATE + 0xA40)	/* ThreadX semaphore, given to wake it */
#define DP_STACK	(DP_STATE + 0xA60)	/* its stack, 4 KiB */
#define RPC_DONE	(DP_STATE + 0x1A60)	/* ThreadX semaphore */
#define RPC_MUTEX	(DP_STATE + 0x1A80)	/* ThreadX mutex */
#define CHANNEL_MUTEX	(DP_STATE + 0x1AB4)	/* ThreadX mutex */

/* the registers of these rings; the indexes are named as in the driver of the host */
#define REG_HOST_COMMAND	(HOST_REGS + 0x10)	/* address of the command of the host */
#define REG_HOST_SIGNATURE	(HOST_REGS + 0x14)	/* 0xF1F2F4A5 once the firmware runs */
#define REG_HOST_CAUSE	(HOST_REGS + 0x1C)	/* interrupts from the host, write 0 bits to clear */
#define REG_HOST_MASK	(HOST_REGS + 0x20)	/* their mask */
#define REG_HOST_IRQ	(HOST_REGS + 0x2C)	/* raise an interrupt of the host: bit 1 command done, 8 bad key, 12 accounting, 15 off-channel, 18 frames received, 19 radar, 20 channel switched */
#define REG_HOST_COMMAND_LEN	(HOST_REGS + 0x40)	/* its length */
#define REG_TX_HEAD	(HOST_REGS + 0xD0)	/* the frames to send: write index of the host */
#define REG_TX_TAIL	(HOST_REGS + 0xD4)	/* our read index */
#define REG_TXDONE_HEAD	(HOST_REGS + 0xD8)	/* the frames sent: our write index */
#define REG_TXDONE_TAIL	(HOST_REGS + 0xDC)	/* read index of the host */
#define REG_RX_HEAD	(HOST_REGS + 0xE0)	/* the empty buffers: write index of the host */
#define REG_RX_TAIL	(HOST_REGS + 0xE4)	/* our read index */
#define REG_RXDONE_HEAD	(HOST_REGS + 0xE8)	/* the frames received: our write index */
#define REG_RXDONE_TAIL	(HOST_REGS + 0xEC)	/* read index of the host */
#define REG_ACNT_HEAD	(HOST_REGS + 0xF0)	/* the accounting records: our write offset */
#define REG_ACNT_TAIL	(HOST_REGS + 0xF4)	/* read offset of the host */
#define REG_OFFCHAN_HEAD	(HOST_REGS + 0xF8)	/* the off-channel requests: write index of the host */
#define REG_OFFCHAN_TAIL	(HOST_REGS + 0xFC)	/* our read index */
#define REG_PUSH_LAST	(COPY_REGS + 0x54)	/* last descriptor of the ring from the device to the host; a write starts it */
#define REG_POST_TAKEN_0	(COPY_REGS + 0xE0)	/* descriptor the engine is at, first ring */
#define REG_PUSH_TAKEN	(COPY_REGS + 0xE4)	/* the same, ring to the host */
#define REG_POST_TAKEN_1	(COPY_REGS + 0xE8)	/* the same, second ring */
#define REG_ECU_TX_CTRL	(DMA_REGS + 0x100)	/* size of the ring; bit 30 = pause */
#define REG_ECU_RX_CTRL	(DMA_REGS + 0x104)
#define REG_ECU_TX_STATE	(DMA_REGS + 0x120)	/* bit 30 = paused */
#define REG_ECU_RX_STATE	(DMA_REGS + 0x124)
#define REG_ECU_TX_RING	(DMA_REGS + 0x140)
#define REG_ECU_RX_RING	(DMA_REGS + 0x144)
#define REG_ECU_TEST_RING	(DMA_REGS + 0x148)
#define REG_ECU_TX_START	(DMA_REGS + 0x160)	/* bit 31 + number of new descriptors */
#define REG_ECU_RX_START	(DMA_REGS + 0x164)
#define REG_ECU_TEST_START	(DMA_REGS + 0x168)
#define REG_ECU_RX_STATUS	(DMA_REGS + 0x184)	/* address of the status words */
#define REG_ECU_TEST_STATUS	(DMA_REGS + 0x188)
#define REG_ECU_TX_ACK	(DMA_REGS + 0x1A0)	/* bit 31 + number of descriptors taken back */
#define REG_ECU_RX_ACK	(DMA_REGS + 0x1A4)
#define REG_ECU_TEST_ACK	(DMA_REGS + 0x1A8)
#define REG_ECU_TX_DONE	(DMA_REGS + 0x1C0)	/* low half: descriptors done and not taken back */
#define REG_ECU_RX_DONE	(DMA_REGS + 0x1C4)
#define REG_ECU_TEST_DONE	(DMA_REGS + 0x1C8)

/* the radar detector */
#define RADAR_WRITE_LAP	(RADAR_STATE + 0x1)	/* byte: flips at each lap of the write index */
#define RADAR_READ_LAP	(RADAR_STATE + 0x2)	/* byte: the same for the read index */
#define RADAR_UNIT	(RADAR_STATE + 0x3)	/* byte: unit of the pulse intervals */
#define COUNT_RADAR_POLLS	(RADAR_STATE + 0x4)	/* word */
#define COUNT_RADARS	(RADAR_STATE + 0x8)	/* word: radars found */
#define COUNT_RADAR_LONG	(RADAR_STATE + 0xC)	/* word: long pulses that are a radar */
#define COUNT_RADAR_SHORT	(RADAR_STATE + 0x10)	/* word: trains of short pulses that are a radar */
#define COUNT_RADAR_NONE	(RADAR_STATE + 0x14)	/* word: looks that found nothing */
#define COUNT_RADAR_REFUSED	(RADAR_STATE + 0x18)	/* word: long pulses that are none */
#define RADAR_PERIOD	(RADAR_STATE + 0x28)	/* word: least time between two looks, in microseconds */
#define RADAR_LAST_LOOK	(RADAR_STATE + 0x50)	/* word: clock of the last one */
#define RADAR_PULSES	(RADAR_STATE + 0x54)	/* word: the ring the hardware fills, 64 bytes a pulse */
#define RADAR_PULSES_MAX	(RADAR_STATE + 0x58)	/* word: entries of that ring */
#define RADAR_CALLBACK	(RADAR_STATE + 0x5C)	/* word: function called with the result, or 0 */
#define RADAR_FCC	(RADAR_STATE + 0x60)	/* 6 patterns of 10 bytes: shortest and longest interval, shortest and longest pulse */
#define RADAR_ETSI	(RADAR_STATE + 0x9C)	/* 7 patterns */
#define RADAR_JAPAN_LOW	(RADAR_STATE + 0xE2)	/* 2 patterns, channels 52 to 64 */
#define RADAR_JAPAN_HIGH	(RADAR_STATE + 0xF6)	/* 7 patterns, channels 100 to 140 */

/* settings of the host, load and noise, registers of the MAC */
#define DWDS_MODE	(PWR_STATE + 0x14)	/* word, DWDS of the host */
#define DP_STARTED	(PWR_STATE + 0x2C)	/* word: DMATHREAD_START was done */
#define LED_ENABLED	(PWR_STATE + 0x44)	/* word, LED_CTRL of the host */
#define LOAD_BUSY_TOTAL	(LOAD_STATE + 0x4)	/* word: total time at work, at the last tick */
#define LOAD_SNAPSHOT	(LOAD_STATE + 0x3C)	/* word: which of the two sets of counters is the last one, 0 or 1 */
#define NOISE_MIN	(LOAD_STATE + 0x48)	/* byte: lowest noise of the last 60 ticks */
#define NOISE_MIN_LEFT	(LOAD_STATE + 0x4C)	/* word: ticks before that minimum starts again */
#define NOISE_MEAN	(LOAD_STATE + 0x50)	/* word: running mean of the noise, times 16 */
#define NOISE_LAST	(RADIO_CFG + 0x8A)	/* byte: last noise reading, 0 = none since the last tick */
#define REG_INDIRECT_ADDR	(MAC_REGS + 0x310)	/* address of the inner table, + 0x200 = read, + 0x400 = write; bit 16 = under way */
#define REG_INDIRECT_LOW	(MAC_REGS + 0x314)
#define REG_INDIRECT_HIGH	(MAC_REGS + 0x318)
#define REG_EV_RING_START	(MAC_REGS + 0x9B0)	/* the event ring */
#define REG_EV_RING_END	(MAC_REGS + 0x9B4)
#define REG_RADAR_CTRL	(MAC_REGS + 0xF80)	/* bit 0 = on */
#define REG_RADAR_PULSES	(MAC_REGS + 0xF88)	/* address of the ring of the pulses */
#define REG_RADAR_PULSES_MAX	(MAC_REGS + 0xF8C)	/* its entries */
#define REG_RADAR_WRITE	(MAC_REGS + 0xF90)	/* bits 0 to 9 = index, bit 10 = lap */
#define REG_RADAR_READ	(MAC_REGS + 0xF94)	/* the same */

/* the rate control (os_rate_tick) and the tables of rates; a rate word: RTE_WORD in records.h */
#define RATE_YOUNG	(RATE_LINK + 0x0)	/* byte: 1 = less than a second since the start: RCT_LOWEST is avoided; it is 0 from the start and nothing sets it */
#define RATE_FLOOR	(RATE_LINK + 0x1)	/* byte: the slowest rate given to a station: its number, or its MCS */
#define RATE_FLOOR_KIND	(RATE_LINK + 0x2)	/* byte: its kind, 0 = legacy, else HT */
#define RATE_START_MODE	(RATE_LINK + 0x3)	/* byte, host command 0x119C: where a station starts in its rates: 0 by its signal, 1 the fastest, 2 half way, 3 a quarter, 4 the slowest */
#define RATE_YOUNG_MS	(RATE_LINK + 0x4)	/* halfword: the milliseconds counted for RATE_YOUNG */
#define RATE_TRIES	(RATE_LINK + 0xC)	/* byte: the last rate of a list gets that many tries less 8, the seven others one each */
#define RATE_SETUP	(RATE_LINK + 0x10)	/* word: 1 = a record is being set up, no step meanwhile */
#define RATE_KEEP_ALL	(RATE_LINK + 0x14)	/* word, host command 0x119F: not 0 = the VHT rates usually left out at 80 and 160 MHz are given too */
#define RATE_MU_MCS	(RATE_LINK + 0x18)	/* word: VHT MCS under which a station is too slow for its MU group */
#define RATE_LISTS	(RATE_LINK + 0x24)	/* word: address of the lists given to the queues, 128 bytes a station (RCE) */
#define RATE_MU_LOW_MAX	(RATE_LINK + 0x28)	/* two words: times in a row that it may be too slow before it is left out, in a group of two and of three */
#define RATE_MU_LOW_MS	(RATE_LINK + 0x30)	/* two words: milliseconds after which it gets the rate RCT_MU_INDEX to come back, the same way */
#define RATE_ENOUGH	(RATE_LINK + 0x38)	/* four lines of three words: tries for a sure verdict, for a likely one, for a hint; the lines: see os_rate_verdict */
#define RATE_WAITS	(RATE_LINK + 0x68)	/* four lines of three words, the same lines: milliseconds to keep a rate that came from a better trial above, below, or that stayed */
#define RATE_BAD	0xC00011E8	/* four lines of three words, as RATE_ENOUGH: failures out of 100 from which a rate is bad: sure verdict, likely one, hint */
#define RATE_LEGACY_BITS 0x55E84		/* pairs of halfwords: a legacy rate in units of 500 kbit/s, its bit in PEER_RATES; the end is 0xFF */
#define RATE_STBC	(DEV_STATE + 0x34)	/* word, host command 0x0141: 1 = STBC for the rates of one stream, when more than one chain is in use */
#define RATE_BIT_15	(DEV_STATE + 0x38)	/* byte: bit 15 of the HT and VHT rate words; nothing sets it */
#define RATE_GUARD	(DEV_STATE + 0x3C)	/* word, HT_GUARD_INTERVAL of the host: 1 = long guard interval only, 2 = short, 3 = both */
#define RATE_LDPC	(DEV_STATE + 0x40)	/* word: 1 = LDPC for the stations that have it */
#define RATE_NUMBERS	0x55FF8		/* pairs of bytes: a legacy rate in units of 500 kbit/s, its number in the rate words; the end is 0xFF */
#define SIGNAL_RATES	0x55FB4		/* five lines of four bytes: the rate made for a signal (sta_plan.c) */
#define RATE_CHAINS	(RATE_STATE + 0x0)	/* byte: map of the transmit chains in use */
#define RATE_COLUMN	(RATE_STATE + 0x2)	/* halfword: column of the maps of RATE_MAPS, 0 or 1; nothing changes it */
#define RATE_SILENT_MAX	(RATE_STATE + 0x4)	/* two bytes: units in a row without an acknowledgment from which all their tries count as failed; the second for a MU group */
#define RATE_LAST_CLEARED	(RATE_LINK + 0x8)	/* word: only cleared */
#define RATE_STARTED	(RATE_STATE + 0x8)	/* word: 1 = the tables of RATE_GOODPUT_ are filled */
#define RATE_TICK	(RATE_STATE + 0xC)	/* word: ticks counted */
#define RATE_TURN	(RATE_STATE + 0x10)	/* word: the station whose turn it is */
#define RATE_MODE	(RATE_STATE + 0x14)	/* word: 1 = the firmware chooses the rates, 2 = the one of index RATE_FIXED_INDEX, 3 = RATE_FIXED, 4 = ASSOC_RATE */
#define RATE_FIXED_INDEX	(RATE_STATE + 0x18)	/* word */
#define RATE_FIXED	(RATE_STATE + 0x1C)	/* word: a rate word */
#define RATE_PERIOD	(RATE_STATE + 0x20)	/* word, host command 0x119E: ticks from a station to the next */
#define RATE_RECORDS	(RATE_STATE + 0x24)	/* word: address of the records of the stations (RCT), 1228 bytes for each */
#define RATES_VHT	0x489EC		/* the rates the MAC can send at (RTE): 1120 VHT ones */
#define RATES_HT	0x515EC		/* 452 HT ones */
#define RATES_LEGACY	0x54E6C		/* 64 of 6 to 54 Mbit/s, then the 16 of 1 to 11 Mbit/s, short preamble first */
#define RATES_CCK_ALT	0x5568C		/* those 16 without the first one */
#define RATE_KBPS_HT	0x47B20		/* words: speed in kbit/s of the HT rates: [MCS][40 MHz][short guard interval] */
#define RATE_KBPS_VHT	0x47D30		/* the VHT ones: [width][streams - 1][MCS][short guard interval], 0 = no such rate */
#define RATE_KBPS_LEGACY	0x480F0		/* the legacy ones */
#define RATE_GOODPUT_LEGACY	0x55EBC		/* words: kbit/s of data that a rate brings when nothing is lost (os_rate_goodput_init): the legacy ones */
#define RATE_GOODPUT_HT	0x55EF4		/* the HT ones: [MCS][40 MHz] */
#define RATE_GOODPUT_VHT	0x7CF00		/* the VHT ones, as RATE_KBPS_VHT */
#define TRIED_RATES	0x7CEB8		/* four rate words with their tries (RCE) and TRIED_RATES_2, two more: filled at the start and by os_tried_rates_chains, nothing sends with them */
#define TRIED_RATES_2	0x7CED8
#define OFDM_NUMBERS	0x4881C		/* bytes: for the three low bits of the rate field of the legacy signal field, the number of the rate in RATES_LEGACY */
#define VHT_PREAMBLES	0x487B2		/* bytes: microseconds before the data of a MU unit, by its number of streams */
#define VHT_BYTES_MAX	0x487BC		/* words, by the width: the most bytes in a VHT unit, 5.4 ms on the air */
#define VHT_BYTES_MAX_MU	0x487CC		/* the same in a MU unit */
#define GROUP_RATE	0x7CEE8		/* the rate of the frames to a group, set by the host: its rate word; at +8 its entry (RTE) */
#define MGMT_RATE	0x7CEF4		/* the one of the management frames, the same way */
#define RATE_MAPS	0xC0001000	/* maps of the rates that may be given: a bit for each MCS */
/* ---- the settings of the radio and of the first interface (RADIO_CFG), from the start data or from the host */
#define CFG_STATS	(RADIO_CFG + 0x0)	/* halfword: what STATS_ENABLED takes at a change of channel */
#define CFG_START_A	(RADIO_CFG + 0x2)	/* halfword: BSR_A; nobody reads it */
#define CFG_ADDR	(RADIO_CFG + 0x4)	/* 6 bytes: our address */
#define CFG_ADDR_2	(RADIO_CFG + 0x8)	/* halfword: its end */
#define CFG_BSSID	(RADIO_CFG + 0xC)	/* 6 bytes: the address of the first interface: the same */
#define CFG_BSSID_2	(RADIO_CFG + 0x10)	/* halfword: its end */
#define CFG_START_TABLE	(RADIO_CFG + 0x12)	/* 16 bytes: BSR_TABLE; nobody reads them */
#define CFG_RATES	(RADIO_CFG + 0x22)	/* 12 bytes: the rates, units of 500 kbit/s, bit 7 = every station must know it */
#define CFG_FLASH_2928	(RADIO_CFG + 0x2E)	/* byte: 1 = a board of kind 2 whose flash word 0x2928 is 1, 3, 4 or 5; nobody reads it */
#define CFG_CHANNEL_DONE	(RADIO_CFG + 0x2F)	/* byte: 1 = a channel has been set; nobody reads it */
#define CFG_MODE_RATE_NUMBER	(RADIO_CFG + 0x34)	/* byte: number of CFG_MODE_RATE; nobody reads it */
#define CFG_MODE_RATE	(RADIO_CFG + 0x35)	/* byte: rate of the command os_cmd_slot_preamble; nobody reads it */
#define CFG_OFDM_FIRST	(RADIO_CFG + 0x36)	/* byte: number of the first basic OFDM rate, 0 = a slower one is basic; nobody reads it */
#define CFG_ADDR_LEARNT	(RADIO_CFG + 0x38)	/* halfword: 1 = our address is in the table of the receiver */
#define CFG_START_28	(RADIO_CFG + 0x3A)	/* halfword: BSR_28; nobody reads it */
#define CFG_ANSWER_US	(RADIO_CFG + 0x3E)	/* halfword: time that 24 bytes take at the rate of CFG_ANSWER_WORD, us; nobody reads it */
#define CFG_ANSWER_US_2	(RADIO_CFG + 0x40)	/* halfword: the same */
#define CFG_START_2C	(RADIO_CFG + 0x48)	/* byte: BSR_2C; nobody reads it */
#define CFG_ANSWER_WORD	(RADIO_CFG + 0x4C)	/* word: rate word of the first basic rate, with its antennas (bits 24..) and its power (bits 16..); nobody reads it */
#define CFG_ANSWER_WORD_2	(RADIO_CFG + 0x50)	/* word: the same */
#define CFG_START_AID	(RADIO_CFG + 0x58)	/* halfword: BSR_AID, even; nobody reads it */
#define CFG_ACK_US	(RADIO_CFG + 0x5A)	/* halfword: AIR_SIFS and an acknowledgment at the rate of the register 0x8000A13C, us; nobody reads it */
#define CFG_FLAGS	(RADIO_CFG + 0x64)	/* halfword: flags of the channel: bit 7 it is the one of the interfaces (CFG_CHANNEL_WANTED), bit 6 TRACE_STATE + 0x64 is computed */
#define CFG_NODE_CHANNEL	(RADIO_CFG + 0x66)	/* halfword: channel of the node of kind 1 under way, 0 = none; nobody reads it */
#define CFG_NODE_WIDTH	(RADIO_CFG + 0x68)	/* byte: its width */
#define CFG_NODE_FLAGS	(RADIO_CFG + 0x6A)	/* halfword: its flags */
#define CFG_TX_CHAINS	(RADIO_CFG + 0x6C)	/* word: transmit antennas less one; nobody reads it */
#define CFG_TX_ANTENNAS	(RADIO_CFG + 0x74)	/* word: TX_ANTENNAS as it was at the start: those of the 802.11b rates */
#define CFG_TX_ANTENNAS_2	(RADIO_CFG + 0x78)	/* word: the same */
#define CFG_OFDM_ANTENNAS	(RADIO_CFG + 0x7C)	/* word: 4 bits for each OFDM rate: its transmit antennas at 5 GHz */
#define CFG_START_3C	(RADIO_CFG + 0x80)	/* word: BSR_3C; nobody reads it */
#define CFG_START_40	(RADIO_CFG + 0x84)	/* word: BSR_40; nobody reads it */
#define CFG_CLEARED_88	(RADIO_CFG + 0x88)	/* halfword: 0 */
#define CFG_ATTENUATION	(RADIO_CFG + 0x8D)	/* byte: of the receiver, the last one a command asked for */
#define CFG_NOISE_GIVEN	(RADIO_CFG + 0x94)	/* word: the noise to report while CFG_NOISE_FIXED */
#define CFG_LONG_PREAMBLE	(RADIO_CFG + 0xA0)	/* byte: not 0 = long preamble in use for the 802.11b rates */
#define CFG_LONG_PREAMBLE_WANTED	(RADIO_CFG + 0xA1)	/* byte: the one asked for: os_answer_rates_set makes it the one in use */
#define CFG_START_B	(RADIO_CFG + 0xA2)	/* byte: BSR_B; nobody reads it */
#define CFG_SIFS	(RADIO_CFG + 0xA8)	/* byte: AIR_SIFS; nobody reads it */
#define CFG_SIGNAL_US	(RADIO_CFG + 0xA9)	/* byte: what follows an OFDM frame at 2.4 GHz: 6 us, 0 at 5 GHz */
#define CFG_POWER_NUMBERS	(RADIO_CFG + 0x21A)	/* 14 bytes: power number of each legacy rate; nobody writes them */
#define CFG_BANK_A088	(RADIO_CFG + 0x233)	/* byte: bits 28..31 of the register 0x8000A088; nobody writes it */
#define CFG_ACCESS_US	(RADIO_CFG + 0x388)	/* word: mean wait before a frame of the third queue: half its shortest window, two slots and AIR_SIFS, us */
#define CFG_TEXT_390	(RADIO_CFG + 0x390)	/* 12 bytes given back by os_cmd_firmware_info; nobody writes them, nor the two that follow */
#define CFG_TEXT_39C	(RADIO_CFG + 0x39C)	/* 20 bytes */
#define CFG_TEXT_3B0	(RADIO_CFG + 0x3B0)	/* 4 bytes */
#define CFG_START_47	(RADIO_CFG + 0x3B6)	/* byte: BSR_47; nobody reads it */
#define CFG_NOISE_FIXED	(RADIO_CFG + 0x3B7)	/* byte: not 0 = the noise reported is CFG_NOISE_GIVEN */
#define CFG_START_4A	(RADIO_CFG + 0x3B8)	/* byte: BSR_4A; nobody reads it */
#define CFG_START_73	(RADIO_CFG + 0x3DA)	/* byte: BSR_73; nobody reads it */
#define CFG_HT_CAPS	(RADIO_REF + 0xBE)	/* 28 bytes: BSR_HT_CAPS; nobody reads them */
#define CFG_FLAGS_WANTED	(RADIO_REF + 0xBC)	/* halfword: CFG_FLAGS of CFG_CHANNEL_WANTED */
/* ---- the times on the air (AIR_STATE), us */
#define TEST_EDCA	(SQRAM + 0x25C)	/* word: not 0 = the second queue takes the three values that follow; nobody sets it */
#define TEST_CW_MIN	(SQRAM + 0x260)	/* word: 3 */
#define TEST_CW_MAX	(SQRAM + 0x264)	/* word: 7 */
#define TEST_AIFS	(SQRAM + 0x268)	/* word: 25 us */
#define AIR_TXOP	(AIR_STATE + 0x0)	/* 4 words: longest burst of each queue, units of 32 us */
#define AIR_ANSWER_RATE	(AIR_STATE + 0x20)	/* 13 bytes: for each legacy rate, the number of the one the answer comes at */
#define AIR_ACK_US	(AIR_STATE + 0x30)	/* 13 halfwords: for each legacy rate, AIR_SIFS and the acknowledgment (14 bytes) at that rate */
#define AIR_ACK_US_2	(AIR_STATE + 0x50)	/* 10 halfwords: the same for the ten rates of the list RATE_KEYS; nobody reads them, nor the two that follow */
#define AIR_28_US	(AIR_STATE + 0x64)	/* 10 halfwords: the same with 28 bytes */
#define AIR_28_US_MORE	(AIR_STATE + 0x78)	/* 10 halfwords: 40 more */
#define AIR_SLOT	(AIR_STATE + 0x8C)	/* halfword: a slot: 9, or 20 at 2.4 GHz */
#define AIR_DISTANCE	(AIR_STATE + 0x8E)	/* halfword: to the farthest station and back: 20 / 3 for a km */
#define AIR_SLOT_MORE	(AIR_STATE + 0x90)	/* halfword: added to AIR_SLOT */
#define AIR_SIFS	(AIR_STATE + 0x92)	/* halfword: between a frame and its answer: 16, or 10 at 2.4 GHz */
#define AIR_94	(AIR_STATE + 0x94)	/* halfword: 5, or 3 at 2.4 GHz; nobody reads it */
#define AIR_SLOT_USED	(AIR_STATE + 0x96)	/* halfword: AIR_SLOT + AIR_SLOT_MORE */
#define AIR_AIFSN	(AIR_STATE + 0x98)	/* 4 halfwords: slots that each queue waits after AIR_SIFS */
#define AIR_SLOWEST_ACK	(AIR_STATE + 0xA0)	/* halfword: AIR_SIFS and an acknowledgment at the slowest rate: 60, or 314 at 2.4 GHz */
/* ---- the state of the device (DEV_STATE) */
#define DEV_FOUR	(DEV_STATE + 0x4)	/* word: 4; nobody reads it */
#define HOST_LIFETIME	(DEV_STATE + 0x20)	/* halfword, bit 10 of SET_HW_SPEC; nobody reads it */
#define HOST_PROBES	(DEV_STATE + 0x45)	/* byte, bit 5 of SET_HW_SPEC: the host answers the probe requests */
#define TX_ANTENNAS_WANTED	(DEV_STATE + 0x48)	/* word: the transmit antennas as the start data gave them; the two words that follow are the same */
#define TX_ANTENNAS_WANTED_1	(DEV_STATE + 0x4C)	/* word */
#define TX_ANTENNAS_WANTED_2	(DEV_STATE + 0x50)	/* word */
#define DEV_CLEARED_58	(DEV_STATE + 0x58)	/* word: 0 */
#define BSS_STARTED	(BSS_START + 0x0)	/* byte: 1 = the radio has been started (os_radio_first_start) */
#define TX_RESETS_A	(BSS_START + 0x4)	/* word: count of os_tx_restart_irq_a: resets asked by the bit 1 of REG_IRQ_CAUSE_A */
#define TX_RESETS_B	(BSS_START + 0x8)	/* word: count of os_tx_restart_irq_b: by its bit 19 */
#define TX_RESET_ON	(BSS_START + 0xC)	/* word: 1 = such a reset is under way; nobody reads it */
#define ADDR_IN_USE	(BSS_START + 0x10)	/* word: address of the 6 bytes of ADDR_PAIRS that go with our own */
#define START_STATS	(BSS_START + 0x1C)	/* record: CFG_STATS at the start, in its byte + 4 */
#define ADDR_PAIRS	(BSS_START + 0x24)	/* 4 pairs of 6-byte addresses, those of the test benches of the maker */
#define START_EDCA	(BSS_START + 0x5C)	/* record: the four queues at the start (EDP, from + 4 on) */
#define START_RADIO	(BSS_START + 0x90)	/* record: the radio at the start (BSR) */
#define BOARD_ADDR	(BOARD_STATE + 0x0)	/* 6 bytes: our address, from the flash, then from the host */
#define BOARD_ADDR_1	(BOARD_STATE + 0x2)	/* halfword: its middle */
#define BOARD_ADDR_2	(BOARD_STATE + 0x4)	/* halfword: its end */
#define BOARD_BAND	(BOARD_STATE + 0x6)	/* byte: the band of this radio, from a pin: 1 = 5 GHz, 2 = 2.4 GHz; 3 is foreseen */
#define BOARD_ONE_7	(BOARD_STATE + 0x7)	/* byte: 1; 0 = AIR_SLOT_MORE is not used */
#define BOARD_FLASH_BITS	(BOARD_STATE + 0x9)	/* byte: bits 5 to 7 of the flash word 0x28EE */
#define BOARD_FLASH_BIT_2	(BOARD_STATE + 0xA)	/* byte: its bit 2 */
#define BOARD_ADDR_FILTER	(BOARD_STATE + 0xC)	/* word: 1 = the receiver has the table of our address */
#define BOARD_ONE_10	(BOARD_STATE + 0x10)	/* byte: 1 */
#define BOARD_CHIP	(BOARD_STATE + 0x12)	/* halfword: number of the chip */
#define BOARD_CHIP_REVISION	(BOARD_STATE + 0x14)	/* byte */
#define BOARD_REGION	(BOARD_STATE + 0x16)	/* halfword: the region, from the flash (0x2928): 0xFF = none; 0x23 = channels up to 27 are at 5 GHz */
#define BOARD_NOTE_18	(BOARD_STATE + 0x18)	/* byte: kept by os_cmd_region; nobody reads it */
#define BOARD_KIND_COPY	(BOARD_STATE + 0x1C)	/* word: BOARD_KIND */
#define BOARD_FUSES_COPY	(BOARD_STATE + 0x20)	/* word: BOARD_FUSES; nobody reads it */
#define FLASH_TEMP_MODE	(FLASH_STATE + 0x0)	/* word: from 0x28F0 */
#define FLASH_LOCKED	(FLASH_STATE + 0x8)	/* word: from 0x2509: not 0 = the region cannot be changed */
#define FLASH_C	(FLASH_STATE + 0xC)	/* word: from 0x2505, 0x90 without it */
#define FLASH_10	(FLASH_STATE + 0x10)	/* word: the same, 0x64 */
#define FLASH_2900	(FLASH_STATE + 0x14)	/* word: 4 bits of 0x2900 */
#define FLASH_ADDR	(FLASH_STATE + 0x18)	/* word: our address, its first 4 bytes */
#define FLASH_ADDR_2	(FLASH_STATE + 0x1C)	/* word: the two others */
#define BSS_DTIM	(DEV_STATE + 0x1A0)	/* 16 bytes: DTIM period of each interface; those from 8 on take the one of the interface 8 below */
#define BSS_DTIM_LAST	(DEV_STATE + 0x1D7)	/* 16 bytes: the same less one */
#define CHIP_ONE_RADIO	(DEV_STATE + 0x1C)	/* halfword: 1 = the register 0xB0000418 reads 0xCC; nobody reads it */
#define CHIP_BANDS	(DEV_STATE + 0x1E)	/* halfword: bands the chip may use: 1 = 5 GHz alone, 2 = 2.4 GHz alone, 0 = both */
#define CFG_REGION_2	(RADIO_REF + 0xB4)	/* halfword: from the flash (0x292A), or os_cmd_region_2 */
#define EDCA	(DEV_STATE + 0x5C)	/* 8 records (EDC), one a queue: the access to the channel as the host gave it */
#define CUR_FREQUENCY	(DEV_STATE + 0xE4)	/* word: units of 125 kHz, 0 = CUR_CHANNEL says it: nobody sets another value */
#define DEV_CLEARED_FC	(DEV_STATE + 0xFC)	/* word: 0 */
#define RADAR_CHECK	(DEV_STATE + 0x100)	/* word, DETECT_RADAR of the host: 1 = the channel is listened to for a radar */
#define HOOK_104	(DEV_STATE + 0x104)	/* the functions that the setting of a channel calls with DEV_STATE (os_radio_hooks_2, os_radio_hooks_cal): this one 0xE678 */
#define HOOK_108	(DEV_STATE + 0x108)	/* word: 0xE7E0 */
#define HOOK_10C	(DEV_STATE + 0x10C)	/* word: 0xEAF0, which does nothing */
#define HOOK_BANK	(DEV_STATE + 0x110)	/* word: 0xEAF8: the registers of the bank for the band and the width */
#define HOOK_LIST_80	(DEV_STATE + 0x114)	/* word: 0xE8E8: gives a list of registers */
#define HOOK_LIST	(DEV_STATE + 0x118)	/* word: 0xEA6C: gives a list of registers */
#define HOOK_RADAR	(DEV_STATE + 0x11C)	/* word: 0xE970: only while RADAR_CHECK */
#define HOOK_120	(DEV_STATE + 0x120)	/* word: 0xEE78 */
#define HOOK_CAL_1	(DEV_STATE + 0x124)	/* word: 0x1D3BC; this one and the four others do nothing */
#define HOOK_CAL_4	(DEV_STATE + 0x128)	/* word: 0x1D3C0 */
#define HOOK_CAL_2	(DEV_STATE + 0x12C)	/* word: 0x1D3C4 */
#define HOOK_CAL_3	(DEV_STATE + 0x130)	/* word: 0x1D3C8 */
#define HOOK_CAL_5	(DEV_STATE + 0x134)	/* word: 0x1D3CC */
#define CUR_CHANNEL_SET	(DEV_STATE + 0x138)	/* word: the channel the radio was last tuned to */
#define HOST_1146	(DEV_STATE + 0x17C)	/* word, host command 0x1146: 1 = bit 16 of REG_CTRL; nobody reads it */
#define BSS_ON	(DEV_STATE + 0x1B0)	/* 16 bytes: bit 0 = the interface is on */
#define BSS_INTERVAL_LOG	(DEV_STATE + 0x1C0)	/* 16 bytes: its beacon interval over the shortest one, as a power of 2 */
#define BSS_INTERVAL_MIN	(DEV_STATE + 0x1D0)	/* halfword: the shortest beacon interval, 1000 at most */
#define BSS_LOWEST	(DEV_STATE + 0x1D5)	/* byte: the first interface on, among 0 to 7; only without BSS_SLOTS_20 */
#define BSS_LOWEST_8	(DEV_STATE + 0x1D6)	/* byte: the same among 8 to 15 */
#define BSS_SLOTS_20	(DEV_STATE + 0x1F4)	/* byte: 1 = 20 beacon slots in an interval, whatever the interfaces; nobody changes it */
#define BSS_AMSDU	(DEV_STATE + 0x1F5)	/* 16 bytes, BSS_START of the host; nobody reads them */
#define HOST_1188	(DEV_STATE + 0x208)	/* word, host command 0x1188; nobody reads it */
#define CHIP_KIND	(DEV_STATE + 0x20C)	/* byte: 0x91 = a board of its own kind */
/* ---- the beacon slots (SLOTS_STATE) */
#define BSS_HIGHEST	(SLOTS_STATE + 0x0)	/* byte: number of the last interface on, plus 1; 0 = none */
#define BSS_HIGHEST_16	(SLOTS_STATE + 0x1)	/* byte: the same among the bits 16 to 31 of REG_BSS_MAP */
#define BCN_MAP_KEPT	(SLOTS_STATE + 0x4)	/* word: REG_BEACON_MAP to put back while BCN_STOPPED */
#define BCN_STOPPED	(SLOTS_STATE + 0x8)	/* word: 1 = no beacon goes out: the radio is about to change of channel */
#define CAU_FILL_FAILED	(SLOTS_STATE + 0x10)	/* word: count of os_cau_fill that did not answer 1 */
#define CAU_LOAD_FAILED	(SLOTS_STATE + 0x14)	/* word: the same of os_cau_load */
#define CAU_TAB_FAILED	(SLOTS_STATE + 0x18)	/* word: the same of os_cau_tab */
#define ECU_WAIT_US	(SLOTS_STATE + 0x1C)	/* word: longest wait for the cipher unit, us */
#define BCN_REALIGN	(SLOTS_STATE + 0x20)	/* word: 1 = the intervals changed: os_tsf_align puts the beacons back on a multiple of theirs */
#define REG_BSS_LOG	(MAC_REGS + 0x2F0)	/* 4 bits for each interface, 0 to 7: BSS_INTERVAL_LOG */
#define REG_BSS_LOG_8	(MAC_REGS + 0x12C4)	/* the same, 8 to 15 */
#define REG_CW_MIN(k)	(MAC_REGS + 0xA0 + 8 * (k))	/* shortest window of the queue k, slots: 1 to 4 those of the host */
#define REG_CW_MAX(k)	(MAC_REGS + 0xA4 + 8 * (k))	/* longest one */
#define REG_AIFS(k)	(MAC_REGS + 0x680 + 4 * (k))	/* wait of the queue k before its window, us */
#define REG_SLOT	(MAC_REGS + 0x670)	/* length of a slot, us */
#define REG_SIFS	(MAC_REGS + 0x674)	/* us */
#define REG_PIFS	(MAC_REGS + 0x678)	/* SIFS and a slot */
#define REG_EIFS	(MAC_REGS + 0x67C)	/* wait after a frame received with errors */
#define REG_OWN_ADDR	(MAC_REGS + 0x528)	/* our address, its first 4 bytes */
#define REG_OWN_ADDR_2	(MAC_REGS + 0x52C)	/* the two others */
#define REG_BSSID	(MAC_REGS + 0x530)	/* the address of the first interface, its first 4 bytes */
#define REG_BSSID_2	(MAC_REGS + 0x534)	/* the two others */
#define REG_BEACON_MAP	(MAC_REGS + 0x12C0)	/* one bit for each interface whose beacons go out, with BSS_SLOTS_20 */
#define REG_BSS_GROUP	(MAC_REGS + 0x2F4)	/* without BSS_SLOTS_20: bits 0..7 the interfaces of the slots; bits 8 and 9 REG_BEACON_MAP counts */

/* registers whose use is read in the code; the others stay an address and an offset */
#define REG_CLOCK_HIGH	(MAC_REGS + 0x604)	/* high word of CLOCK_US, set by the beacons like it */
#define REG_BEACON_NEXT_HIGH	(MAC_REGS + 0x60C)	/* high word of REG_BEACON_NEXT */
#define REG_DTIM_COUNT	(MAC_REGS + 0x610)	/* beacons left before the next DTIM */
#define REG_DTIM_PERIOD	(MAC_REGS + 0x620)	/* in beacons */
#define REG_TIMER_LOAD	(MAC_REGS + 0x640)	/* the values written are taken: bit 0 the clock, 1 the next beacon, 3 the word + 0x614, 4 the interval */
#define REG_TIMER_ON	(MAC_REGS + 0x644)	/* bit 0: the beacons are timed */
#define REG_DTIM_BSS	(MAC_REGS + 0x648)	/* the interface REG_DTIM_COUNT and REG_DTIM_PERIOD are for */
#define REG_CLOCK_FREE	(MAC_REGS + 0x66C)	/* a clock nobody sets, us */
#define REG_TIME_BUSY	(MAC_REGS + 0x6A0)	/* bits 0 to 30: time the channel was busy, us; cleared when read */
#define REG_TIME_BUSY_2	(MAC_REGS + 0x6A4)	/* a time that adds to it in the share of BCN_LOAD */
#define REG_TIME_ALL	(MAC_REGS + 0x6A8)	/* the time these shares are out of */
#define REG_TIME_BUSY_3	(MAC_REGS + 0x3E8)	/* the busy time of BCN_LOAD_2 */
#define REG_CTRL	(MAC_REGS + 0x2D4)	/* bit 2 beacons, 4 and 5 the transmitter waits (REG_BUSY tells when it does), 25 the beacons are spread over the interval */
#define REG_CTRL_BAND	(MAC_REGS + 0x2D0)	/* bit 14 5 GHz, bit 15 2.4 GHz; bits 16 to 30 by pairs, widths allowed */
#define REG_RX_CTRL	(MAC_REGS + 0x300)	/* bit 3: the receiver is on */
#define REG_RX_RING_SIZE	(MAC_REGS + 0x3F0)	/* written: entries of the ring; read: from bit 19, the entry the receiver is at */
#define REG_RX_RING	(MAC_REGS + 0x3F4)	/* address of the ring of the frames received */
#define REG_RX_POSTED	(MAC_REGS + 0x390)	/* from bit 3: the entry after the last empty buffer */
#define REG_RX_RESET	(MAC_REGS + 0x480)	/* bit 31 written when the receiver starts again */
#define REG_RX_ENABLE	(MAC_REGS + 0x500)	/* bits 0 and 1 */
#define REG_IRQ_MASK_B	(MAC_REGS + 0x544)	/* mask of REG_IRQ_CAUSE_B; bits 3 and 4 the radar */
#define REG_IRQ_MASK_C	(MAC_REGS + 0x9E4)	/* mask of REG_IRQ_CAUSE_C */
#define REG_FILTER_0	(MAC_REGS + 0x35C)	/* the addresses the receiver answers to, a byte for each interface: the data of an entry */
#define REG_FILTER_1	(MAC_REGS + 0x360)
#define REG_FILTER_2	(MAC_REGS + 0x364)
#define REG_FILTER_3	(MAC_REGS + 0x368)
#define REG_FILTER_WRITE	(MAC_REGS + 0x36C)	/* 0x208 or 0x210 + the number of the byte in the address: the entry is written */
#define REG_FILTER_CTRL	(MAC_REGS + 0x370)	/* bit 1 BSS_HIGHEST_16 is not 0, bit 2 BSS_HIGHEST is not 0 */
#define REG_FILTER_ON	(MAC_REGS + 0x37C)	/* 1 = used */
#define REG_SSID_LEN	(MAC_REGS + 0x550)	/* length of the SSID, 0 = none */
#define REG_SSID	(MAC_REGS + 0x554)	/* its 32 bytes */
#define REG_RESTART	(MAC_REGS + 0x800)	/* bit 1 the transmitter, bit 2 the receiver, bit 9 the reports of the beamforming start again */
#define REG_TX_CTRL	(MAC_REGS + 0x820)	/* 0x14000 when the transmitter runs; bit 16 is cleared while a radar is looked for */
#define REG_RADIO_CTRL	(MAC_REGS + 0x824)	/* bit 2: no frame goes out (radio off, change of channel, radar looked for); 5 and 13 the test tone; the others are not known */
#define REG_RADIO_CTRL_2	(MAC_REGS + 0x828)	/* bits 7 to 9: source of the test tone */
#define REG_RADIO_CTRL_3	(MAC_REGS + 0x924)	/* bits 4 to 11 and 20 to 27: level of the test tone */
#define REG_BUSY	(MAC_REGS + 0x8D8)	/* bits 18, 28 and 29: a transmission is under way */
#define REG_STA_ADDR_CMD	(MAC_REGS + 0x974)	/* table of the addresses of the stations: bits 0 to 7 the entry, bit 16 read, 17 write; bit 31 = under way */
#define REG_STA_ADDR	(MAC_REGS + 0x978)	/* bytes 0 to 3 of the address */
#define REG_STA_ADDR_2	(MAC_REGS + 0x97C)	/* bytes 4 and 5, flags above */
#define REG_PAIRS_CTRL	(MAC_REGS + 0xAC0)	/* a table of 320 pairs of words, all 0 here */
#define REG_PAIRS_LOW	(MAC_REGS + 0xAE0)	/* the pair */
#define REG_PAIRS_HIGH	(MAC_REGS + 0xAE4)
#define REG_PAIRS_INDEX	(MAC_REGS + 0xAE8)
#define REG_CAU_CMD	(MAC_REGS + 0xC14)	/* the memory os_cau_xfer fills: bit 16 read, 17 write, from bit 18 the channel; bit 31 = under way */
#define REG_CAU_LOW	(MAC_REGS + 0xC18)	/* the words of even number */
#define REG_CAU_HIGH	(MAC_REGS + 0xC1C)	/* those of odd number */
#define REG_MU_REPORTS	(MAC_REGS + 0xD64)	/* address of the ring of the sounding reports, 0x1000 bytes each */
#define REG_MU_REPORTS_AT	(MAC_REGS + 0xD6C)	/* bits 0 to 12: where the MAC writes; 16 to 28: up to where we took them, bit 12 the lap */
#define REG_MU_REPORTS_SEQ	(MAC_REGS + 0xD70)	/* number of the pass, 0x80 more at each */
#define REG_BF_CTRL	(MAC_REGS + 0xD78)	/* the beamforming; bits 20 to 22: a report is written */
#define REG_BF_REPORT_CTRL	(MAC_REGS + 0xD7C)	/* bit 0 start; bits 4 to 7 under way */
#define REG_BF_REPORT	(MAC_REGS + 0xD80)	/* address the report goes to */
#define REG_TX_RING_0	(MAC_REGS + 0x0)	/* address of the descriptors of the queues */
#define REG_BEACON_MEMORY	(MAC_REGS + 0x4)	/* address of the slots of the beacons */
#define REG_RATE(n)	(MAC_REGS + 0x100 + 4 * (n))	/* the legacy rate n, 0 to 13: low byte its rate, 16 to 19 its length class */
#define REG_WAIT_1	(MAC_REGS + 0x20C)	/* how long an answer is waited for, us, with AIR_DISTANCE; of which frames is not known */
#define REG_WAIT_2	(MAC_REGS + 0x210)
#define REG_WAIT_3	(MAC_REGS + 0x214)
#define REG_ECU_CTRL	(DMA_REGS + 0x0)	/* bit 31: runs */
#define REG_ECU_STATE	(DMA_REGS + 0x4)	/* 2 = nothing under way */
#define REG_ECU_KEYS	(DMA_REGS + 0x14)	/* address of KEY_MEMORY */
#define REG_INTR_ACK	(INTR_REGS + 0x14)	/* read: the interrupt is taken */
#define REG_COPY_MODE	(COPY_REGS + 0x80)	/* 1 single copies, 2 a ring */
#define REG_KEY	(SEC_REGS + 0x0)	/* the key, 16 bytes */
#define REG_SEC_ADDR2	(SEC_REGS + 0x10)	/* the transmitter, 6 bytes in two words */
#define REG_SEC_DEST	(SEC_REGS + 0x24)	/* the destination, the same */
#define REG_SEC_SOURCE	(SEC_REGS + 0x2C)	/* the source, the same */
#define REG_SEC_COUNT	(SEC_REGS + 0x1C)	/* the 6 bytes of the counter of the frame, the same */
#define REG_SEC_BYTES	(SEC_REGS + 0x3C)	/* bytes to work on */
#define REG_SEC_FROM	(SEC_REGS + 0x38)	/* address of the body */
#define REG_SEC_TO	(SEC_REGS + 0x40)	/* where the result goes */
#define REG_SEC_MODE	(SEC_REGS + 0x18)
#define REG_SEC_MIC	(SEC_REGS + 0x98)	/* the 5 words of the check carried from the fragment before */
#define REG_SEC_START	(SEC_REGS + 0x100)	/* bit 20 always, bit 0 starts, bit 2 encrypts, bit 3 last fragment */
#define REG_SEC_STATE	(SEC_REGS + 0x134)	/* bit 0 under way, bits 1 to 3 the errors */
#define REG_SEC_ACK	(SEC_REGS + 0x150)	/* 1 = the result is taken */
#define REG_TIMER_MATCH	(TIMER_REGS + 0x0)	/* timer 0: its period; + 4 timer 1, + 0xC timer 3 */
#define REG_TIMER_MATCH_1	(TIMER_REGS + 0x4)
#define REG_TIMER_MATCH_3	(TIMER_REGS + 0xC)
#define REG_TIMER_CTRL	(TIMER_REGS + 0x10)	/* 4 bits for each timer */
#define REG_TIMER_CAUSE	(TIMER_REGS + 0x24)	/* one bit for each timer that ended, write 0 bits to clear */
#define REG_TIMER_MASK	(TIMER_REGS + 0x28)	/* one bit for each timer that interrupts */
#define REG_INTR_PENDING	(INTR_REGS + 0x0)	/* one bit for each source */
#define REG_INTR_ENABLE	(INTR_REGS + 0x8)	/* write 1 bits: these sources are served */
#define REG_INTR_DISABLE	(INTR_REGS + 0xC)	/* write 1 bits: no longer */
#define REG_INTR_SOFT	(INTR_REGS + 0x10)	/* 2 = the software interrupt, 0 clears it */
#define REG_CHIP_ID	(SYS_REGS + 0x18)	/* bits 0 to 7 the revision, 16 to 31 the number of the chip */
#define REG_COPY_BYTES	(COPY_REGS + 0x0)	/* single copies, 4 registers of each kind, + 4 * the channel: the length */
#define REG_COPY_FROM	(COPY_REGS + 0x10)
#define REG_COPY_TO	(COPY_REGS + 0x20)
#define REG_COPY_START	(COPY_REGS + 0x40)
#define REG_COPY_DONE	(COPY_REGS + 0xA0)	/* bit 0: finished */
/* ---- the visits of another channel */
#define OFFCHAN_WAITING	(OFFCHAN_QUEUES + 0x0)	/* word: how many requests wait */
#define OFFCHAN_QUEUE_0	(OFFCHAN_QUEUES + 0x4)	/* 6 records (VQU), one a priority */
#define OFFCHAN_BUSY	(OFFCHAN_STATE + 0x0)	/* byte: 1 = a visit is under way */
#define OFFCHAN_QUEUE	(OFFCHAN_STATE + 0x2)	/* byte: the queue to look at first next time */
#define OFFCHAN_WIDTH	(OFFCHAN_STATE + 0x3)	/* byte: width of the channel, as CFG_WIDTH */
#define OFFCHAN_END_SAID	(OFFCHAN_STATE + 0x4)	/* byte: 1 = the host knows that it is over */
#define OFFCHAN_TIMER_MADE	(SWITCH_STATE + 0x0)	/* byte: 1 = OFFCHAN_TIMER exists */
#define OFFCHAN_BANK_70	(SWITCH_STATE + 0x1)	/* byte: the bank register 0x70, to put back after a frame sent off channel */
#define OFFCHAN_NO_REQUEST	(SWITCH_STATE + 0xC)	/* word: count of visits without a request */
/* ---- the spectral measure */
#define SPEC_FLAG_0	(SPEC_STATE + 0x0)	/* byte: 0 */
#define SPEC_CENTER	(SPEC_STATE + 0x1)	/* byte: 1 = the centre frequency is given at each change of channel, to a function that does nothing */
#define SPEC_CONTROL	(SPEC_STATE + 0x4)	/* word: address of its control block, from the host command 0x1175 */
#define SPEC_READY	(SPEC_STATE + 0x8)	/* word: 1 = its clocks are on */
#define SPEC_GATE_RADIO	(SPEC_STATE + 0xC)	/* word: not 0 = the clocks of the radio are to be put back at the end; nobody sets it */
#define SPEC_CLEARED_10	(SPEC_STATE + 0x10)	/* word: 0 */
#define SPEC_BEGAN	(SPEC_STATE + 0x14)	/* word: TICKS at its start, 0 = none */
#define SPEC_ENDED	(SPEC_STATE + 0x18)	/* word: TICKS at its end */
#define SPEC_RUNNING	(SPEC_STATE + 0x1C)	/* signed word: 0 = none, 1 = under way, -1 = being stopped */
/* ---- what several host commands set */
#define TEST_WIDTHS	(PWR_STATE + 0x0)	/* byte, host command 0x1163: with TEST_MODE 3, one bit for each width; tx_build.c reads the whole word, with RTS_RETRY (2 at the start), so that none of its cases holds */
#define STA_TABLES_MADE	(PWR_STATE + 0x1)	/* byte: 1 = os_sta_tab_init ran, at the first interface started */
#define RTS_RETRY	(PWR_STATE + 0x2)	/* halfword, SET_RTS_RETRY of the host; nobody reads it */
#define HOST_BLOCK_TYPE	(PWR_STATE + 0x6)	/* halfword: type of the block of bytes kept for the host (0x1193) */
#define ERP_FROM_HOST	(PWR_STATE + 0x8)	/* word: not 0 = the host command 0x010F sets the ERP element: 1, nobody changes it */
#define HOST_010F	(PWR_STATE + 0xC)	/* word: bit 1 of that command; nobody reads it */
#define HOST_1131	(PWR_STATE + 0x10)	/* word; nobody reads it */
#define RTS_ALLOWED	(PWR_STATE + 0x1C)	/* word: 0 after RTS_THSD 0; nobody reads it */
#define HW_SPEC_SET	(PWR_STATE + 0x20)	/* word: 1 after SET_HW_SPEC; nobody reads it */
#define REGISTERS_REFUSED	(PWR_STATE + 0x24)	/* word: not 0 = the register commands are refused; nobody sets it */
#define LISTEN_ONLY	(PWR_STATE + 0x30)	/* word: 1 = the host asks for all the received frames (QUOTAS_ASKED): nothing is sent, not even beacons */
#define BF_ON	(PWR_STATE + 0x34)	/* word, SET_BFTYPE of the host */
#define STA_DELETE_HOST	(PWR_STATE + 0x38)	/* word: 1 = SET_NEW_STN is deleting a station; nobody reads it */
#define AMSDU_LIMIT	(PWR_STATE + 0x3C)	/* word: most frames that share an A-MSDU, whatever the station: 28, nobody changes it */
#define SOUNDING_COUNT	(PWR_STATE + 0x48)	/* word: the number carried by the sounding announcements */
#define RX_CTL_KEPT	(PWR_STATE + 0x4C)	/* word: the register REG_RX_ENABLE as it was before SET_RF_CHANNEL */
#define HOST_BLOB	(PWR_STATE + 0x50)	/* word: where the host command of os_power_codes_pull puts 0x6A0 bytes, 0 = nowhere */
#define PINS_TO_SET	(PWR_STATE + 0x54)	/* word: 1 = the pins of the lights are still to be set up */
/* the same as offsets, for the functions of the radio, which take the address of DEV_STATE as a parameter */
#define DEV_TONE 0x140	/* record: TON */
#define DEV_REVISION (CHIP_REVISION - DEV_STATE)
#define DEV_RX_ANTENNAS (RX_ANTENNAS_WANTED - DEV_STATE)
#define DEV_CHANNEL (CUR_CHANNEL - DEV_STATE)
#define DEV_FREQUENCY (CUR_FREQUENCY - DEV_STATE)
#define DEV_BAND (CUR_BAND - DEV_STATE)
#define DEV_WIDTH (CUR_WIDTH - DEV_STATE)
#define DEV_SECOND_ABOVE (CUR_SECOND_ABOVE - DEV_STATE)
#define DEV_PRIMARY_POS (CUR_PRIMARY_POS - DEV_STATE)
#define DEV_REGION (REGION_CODE - DEV_STATE)
#define DEV_CHANNEL_SET (CUR_CHANNEL_SET - DEV_STATE)
#define DEV_KIND (CHIP_KIND - DEV_STATE)
#define DEV_BANDS (CHIP_BANDS - DEV_STATE)
#define DEV_ONE_RADIO (CHIP_ONE_RADIO - DEV_STATE)
#define DEV_MAC_ADDR (MAC_ADDR - DEV_STATE)
#define DEV_RADAR (RADAR_CHECK - DEV_STATE)
#define DEV_HOOK(name) (HOOK_##name - DEV_STATE)

#define CORE_LETTER	(CORE_STATE + 0x4)	/* word: 1 when START_LETTER is 'a'; nobody reads it */
#define CORE_PAGE_TABLE	(CORE_STATE + 0x8)	/* word: address of the page table */
#define RETUNE_STOPPED	(RETUNE_STATE + 0x0)	/* byte: 1 = the radio waits for its new setting */
#define CHAN_US_40	(RETUNE_STATE + 0x4)	/* word: 1 = 40 MHz below channel 28, region other than 0x23 */
#define TIME_BUSY_TOTAL	(RETUNE_STATE + 0x8)	/* word: total of REG_TIME_BUSY, which is cleared when read */
#define BUS_MAPPED	(BUS_STATE + 0x4)	/* word: 1 = the registers of the radio are read at 0xA0000000, 0 = through the serial bus */
#define FLASH_ADDR_BYTES	(BUS_STATE + 0x8)	/* word: 2 or 3, bytes of an address of the flash */
#define FLASH_IDENTITY	(BUS_STATE + 0xC)	/* word: what the flash answers to 0xAB */
#define CRYSTAL_SLOT_1	(CRYSTAL_SLOTS + 0x1)	/* byte */
#define CRYSTAL_SLOTS_MASK	(CRYSTAL_SLOTS + 0x2)	/* byte */
#define BAND_SLOT_1	(CRYSTAL_SLOTS + 0x4)	/* byte */
#define BAND_SLOTS_MASK	(CRYSTAL_SLOTS + 0x5)	/* byte */
#define ENTER_RANGE	(CRYSTAL_SLOTS + 0x8)	/* word: the last call of os_slot_enter_value */
#define ENTER_S0	(CRYSTAL_SLOTS + 0xC)	/* word */
#define ENTER_S1	(CRYSTAL_SLOTS + 0x10)	/* word */
#define ENTER_VALUE	(CRYSTAL_SLOTS + 0x14)	/* word */
#define CAL_LOADED	(CRYSTAL_SLOTS + 0x1C)	/* word: 1 = the calibration was read; then the crystal is read before its setting is changed */
#define STA_ADDR_COUNT	(STA_ADDR_STATE + 0x4)	/* word: entries used */
#define CHAINS_CHOSEN	(CHAINS_CHOICE + 0x4)	/* word: the chains they are sent on */
#define ANTENNAS_READ_1	(ANTENNAS_READ + 0x1)	/* byte: 1 or 3 */
#define START_LETTER	(ANTENNAS_READ + 0x2)	/* byte: in the image: not 'a' */
#define TRACE_START	(TRACE_RING + 0x0)	/* word */
#define TRACE_END	(TRACE_RING + 0x4)	/* word */
#define TRACE_WRITE	(TRACE_RING + 0x8)	/* word: where the next record goes */
#define TRACE_LEFT	(TRACE_RING + 0xC)	/* word: records before the traces stop, 0 = no limit */
#define CAL_HEADER_F	(CAL_HEADER + 0xF)	/* byte */
#define CAL_HEADER_FLAGS	(CAL_HEADER + 0x11)	/* byte: bit 0 = the crystal keeps its setting 0 */
#define WORK_ON	(AIR_WORK + 0x4)	/* word: not 0 = under way */
#define WORK_TIME	(AIR_WORK + 0xC)	/* word: us since the last tick */
#define WORK_SINCE	(AIR_WORK + 0x10)	/* word: clock when it started */
#define AIR_COUNT_1	(AIR_COUNTS + 0x4)	/* word */
#define AIR_COUNT_2	(AIR_COUNTS + 0x8)	/* word */
#define RATE_ANSWERS_READ_AT	(RATE_ANSWERS_READ + 0x230)	/* 14 words */
#define RADAR_LEVELS_1	(RADAR_LISTS + 0x118)	/* 10 words, cleared */
#define RADAR_LEVELS_1_KEPT	(RADAR_LISTS + 0x140)	/* their copy at the last radar */
#define COUNT_QUEUE_END	(COUNT_QUEUE_BASE + 0x4)	/* word */
#define COUNT_CMD_LAST	(COUNT_CMDS + 0x0)	/* word: code of the last command */
#define COUNT_CMD_BEGUN	(COUNT_CMDS + 0x4)	/* word: commands taken */
#define COUNT_CMD_ENDED	(COUNT_CMDS + 0x8)	/* word: commands answered */
#define COUNT_CMD_CHANNEL	(COUNT_CMDS + 0xC)	/* word: changes of channel */
#define COUNT_CMD_GAIN	(COUNT_CMDS + 0x10)	/* word: settings of the gain */
#define COUNT_CMD_GAIN_ENDED	(COUNT_CMDS + 0x14)	/* word: the ones that went to their end */
#define MEASURE_START_BUSY	(MEASURE_START + 0x4)	/* word */
#define MEASURE_NUMBER	(MEASURE_ASKED + 0x4)	/* halfword */
#define COUNT_ECU_TX_LATE	(COUNT_ECU_LATE + 0x14)	/* word: of an encryption */
#define COUNT_ECU_RX_LATE	(COUNT_ECU_LATE + 0x28)	/* word: decryptions finished */
#define STAT_REST	(STAT_TOTALS + 0x18)	/* word: what words 0x58 less 0x14, 0x1C and 0x5C gained */
#define STAT_REG_830	(STAT_TOTALS + 0x1C)	/* word: register MAC_REGS + 0x830, added at each tick */
#define STAT_REG_834	(STAT_TOTALS + 0x20)	/* word: register MAC_REGS + 0x834 */
#define STAT_REGS_SUM	(STAT_TOTALS + 0x24)	/* word: their sum */
#define SINCE_14	(STAT_SINCE + 0x14)	/* word */
#define SINCE_REST	(STAT_SINCE + 0x18)	/* word */
#define SINCE_REG_830	(STAT_SINCE + 0x1C)	/* word */
#define SINCE_REG_834	(STAT_SINCE + 0x20)	/* word */
#define SINCE_REGS_SUM	(STAT_SINCE + 0x24)	/* word */
#define SINCE_58	(STAT_SINCE + 0x58)	/* word */
#define SINCE_5C	(STAT_SINCE + 0x5C)	/* word */
#define REG_BUS_MODE	(BUS_PORT + 0x4)	/* halfword: bit 14 = whole blocks */
#define REG_BUS_BLOCK	(BUS_PORT + 0x30)	/* halfword: 7 while a block is sent */
#define REG_PINS_MODE	(PIN_REGS + 0x4)	/* word */
#define REG_PINS_IN	(PIN_REGS + 0x8)	/* word: 1 = the pin is read */
#define REG_PINS_OUT	(PIN_REGS + 0xC)	/* word: level of the others */
#define REG_PINS	(PIN_REGS + 0x10)	/* word: level read */
#define COUNT_PUMP	(SQRAM + 0x100)	/* word: rounds of os_cmd_pump */
#define CMD_STACK_TOP	(SQRAM + 0x108)	/* word: end of the stack of the task of the host commands */
#define TRACE_WRITE_COPY	(SQRAM + 0x10C)	/* word: TRACE_WRITE */
#define TRACE_START_COPY	(SQRAM + 0x110)	/* word: TRACE_START */
#define TRACE_END_COPY	(SQRAM + 0x114)	/* word: TRACE_END */
#define TRACE_ON	(SQRAM + 0x118)	/* word: 0 = nothing is written in the ring */
#define IRQ_PENDING	(SQRAM + 0x140)	/* word: the interrupts served last */
#define DEBUG_OPEN	(SQRAM + 0x150)	/* word: not 0 = DEBUG_BLOCK is good */
#define DEBUG_BLOCK	(SQRAM + 0x154)	/* word: address of a block the host may write through os_region_read */
#define COUNT_PUMP_WAITS	(SQRAM + 0x15C)	/* word: long waits of os_cmd_pump */
#define PUMP_IRQ_MASK	(SQRAM + 0x1A8)	/* word: REG_IRQ_MASK_A as it was */
#define PUMP_RX_CTRL	(SQRAM + 0x1AC)	/* word: REG_RX_CTRL as it was */
#define POOL_0_LEFT	(SQRAM + 0x1B0)	/* word: bytes free in POOL_0 */
#define POOL_1_LEFT	(SQRAM + 0x1B4)	/* word */
#define POOL_2_LEFT	(SQRAM + 0x1B8)	/* word */
#define POOL_3_LEFT	(SQRAM + 0x1BC)	/* word */
#define COUNT_HOST_IRQ_1	(SQRAM + 0x1E0)	/* word: interrupts of the host, bit 1 */
#define COUNT_HOST_IRQ_0	(SQRAM + 0x1E4)	/* word: bit 0, the host commands */
#define COUNT_RETURNS	(SQRAM + 0x248)	/* word: returns from another channel */
#define COUNT_RETURNS_SHORT	(SQRAM + 0x24C)	/* word: those less than SLOW after the last output */
#define RETURN_SHORTEST	(SQRAM + 0x250)	/* word: us */
#define COUNT_NODES	(SQRAM + 0x258)	/* word: nodes looked at */
#define COUNT_NODES_OUT	(SQRAM + 0x3D8)	/* word: nodes put in the output ring */
#define COUNT_NODES_OUT_2	(SQRAM + 0x3E0)	/* word: those of the kind N_KIND2 */
#define REG_MARK	(SQRAM + 0x3F4)	/* word: 0x0FFC0FFC at each tick */
#define TICK_ASKED	(SQRAM + 0x3F8)	/* word: not 0 = the host gets the interrupt 15 at each tick */
#define HOST_IRQ_AT	(SQRAM + 0x478)	/* word: clock of the last interrupt of the host */
#define HOST_IRQ_BEFORE	(SQRAM + 0x47C)	/* word: of the one before */
#define STARTED_MARK	(SQRAM + 0x4D8)	/* word: 0xFA1A1AFA */
#define CMD_RECORD_CLOCK	(SQRAM + 0x4DC)	/* word: clock given by the host with os_cmd_counters */
#define CMD_RECORD_AT	(SQRAM + 0x4E0)	/* word: ours at that time */
#define IRQ_PENDING_2	(SQRAM + 0x4F0)	/* word: the same as IRQ_PENDING */
#define HOST_CMD_AT	(SQRAM + 0x4F8)	/* word: clock of the last host command */
#define IRQ_START	(SQRAM + 0x4FC)	/* word: clock when the interrupts were served */
#define IRQ_END	(SQRAM + 0x500)	/* word: and when it was over */
#define SYNC_START	(SQRAM + 0x50C)	/* word: clock, os_clk_sync */
#define SYNC_END	(SQRAM + 0x510)	/* word */
#define STOP_START	(SQRAM + 0x514)	/* word: clock, os_radio_pause */
#define STOP_MASKED	(SQRAM + 0x518)	/* word: with the interrupts masked */
#define STOP_END	(SQRAM + 0x51C)	/* word */
#define RETUNE_START	(SQRAM + 0x520)	/* word: clock, os_clk_retune */
#define RETUNE_END	(SQRAM + 0x524)	/* word */
#define WATCH_0	(SQRAM + 0x570)	/* word: 0 */
#define WATCH_4	(SQRAM + 0x574)	/* word: 0xA55A6996 */
#define TX_WAIT_FIRST	(SQRAM + 0x614)	/* word: us a queue waits for more frames after its first one, 1000 */
#define TX_WAIT_LAST	(SQRAM + 0x618)	/* word: us after its last one, 1000 */
#define TRACE_MEMORY	(SQRAM + 0x61C)	/* the ring of the traces, up to KEPT_ZONE */
#define TEMP_FLAGS	(RADIO_IO + 0x1)	/* byte, host commands 0x1192 and 0x1193, type 9: what follows the temperature: bit 0 a register of each chain, 1 the RSSI, 2 a new calibration, 3 the crystal */
#define RSSI_ON	(RADIO_IO + 0x2)	/* halfword: not 0 = the RSSI is corrected */
#define PHY_UP	(RADIO_IO + 0x4)	/* word: 1 = the radio was started once */
#define LISTS_KEPT	(RADIO_IO + 0x14)	/* word: 1 = LIST_KEPT is good */
#define WIDTH_5	(RADIO_IO + 0x18)	/* word: not 0 = 5 MHz */
#define WIDTH_10	(RADIO_IO + 0x1C)	/* word: not 0 = 10 MHz */
#define GAIN_FORCED	(RADIO_IO + 0x20)	/* word, host command 0x119D: not 0 = GAIN_FREQUENCY is used */
#define GAIN_FREQUENCY	(RADIO_IO + 0x24)	/* word: in place of the frequency */
#define COUNT_TEMP	(RADIO_IO + 0x2C)	/* word: measures */
#define TEMP_LAST	(RADIO_IO + 0x30)	/* word: the last one */
#define TEMP_MAX	(RADIO_IO + 0x34)	/* word: above it a new calibration is needed */
#define TEMP_MIN	(RADIO_IO + 0x38)	/* word: below it too */
#define TEMP_CAL_ASKED	(RADIO_IO + 0x3C)	/* word: 1 = that calibration is under way */
#define TEMP_PERIOD	(RADIO_IO + 0x40)	/* word: us between the two last calls of os_temp_period */
#define TEMP_CALL_AT	(RADIO_IO + 0x44)	/* word: clock of the last one */
#define TEMP_CALL_NOW	(RADIO_IO + 0x48)	/* word: the same */
#define COUNT_TEMP_CALLS	(RADIO_IO + 0x4C)	/* word */
#define TIMER_ON_KEPT	(RADIO_IO + 0x58)	/* word: REG_TIMER_ON while the radio is stopped */
#define TEMP_REF	(RADIO_IO + 0x5C)	/* word: the temperature of the record of the chain */
#define TEMP_FACTOR	(RADIO_IO + 0x60)	/* word: a byte of TEMP_ROW */
#define TEMP_DIVIDER_LOW	(RADIO_IO + 0x64)	/* word: another one */
#define TEMP_DIVIDER	(RADIO_IO + 0x68)	/* word: another one */
#define TONE_RATE	(CONT_TX + 0x4)	/* word: the rate word (RTE_WORD) of the frames sent */
#define CONT_TX_ON	(CONT_TX + 0x8)	/* word: not 0 = each frame sent goes out again */
#define TONE_BAND_BIT	(CONT_TX + 0xC)	/* byte: bit 0 of REG_CTRL_BAND, put back at the end */
#define OFFSETS_KNOWN	(PHY_CAL + 0xC)	/* word: not 0 = CAL_OFFSETS is good */
#define REQUEST_0	(TX_PAIR + 0x1)	/* byte: os_req(0) is waiting */
#define REQUEST_1	(TX_PAIR + 0x2)	/* byte: os_req(1) is waiting */
#define RATE_START	(TX_PAIR + 0x6)	/* halfword: the number of the rate of a new station */
#define GROUP_LOAD_START	(TX_PAIR + 0x8)	/* word: MUG_LOAD_MAX of a new group */
#define HOST_RINGS_ON	(TX_PAIR + 0x10)	/* word: 1 = the rings of the host are known */
#define REQUEST_KEPT	(TX_PAIR + 0x14)	/* word: a register of the MAC while the transmitter is stopped (chips before revision 3) */
#define REQUEST_KEPT_2	(TX_PAIR + 0x18)	/* word: the next one */
#define GROUP_WIDTH	(TX_PAIR + 0x1C)	/* word: width of the last station put in a group */
#define GROUP_STREAMS	(TX_PAIR + 0x20)	/* word: its streams */
#define GROUP_MCS_MAP	(TX_PAIR + 0x24)	/* word: its MCS map */
#define TX_DURATION_GIVEN	(TX_PAIR + 0x4)	/* halfword: TX_DURATION_MAX at the start, 5484 us at most */
#define STARTED	(TASK_STATE + 0x4)	/* word: 1 = os_init ran */
#define NOTIFY_AT	(TASK_STATE + 0x18)	/* word: REG_NOTIFY_AT */
#define NOTIFY_VALUE	(TASK_STATE + 0x1C)	/* word: REG_NOTIFY_VALUE */
#define MEMORY_MAP	(TASK_STATE + 0x20)	/* word: the list of the memories given to the host (os_memmap_init) */
#define TICK_START	(TICK_STATE + 0x4)	/* word: clock when the ticks were started */
#define LOAD_AT	(LOAD_STATE + 0x0)	/* word: clock at the last tick */
#define LOAD_MEAN	(LOAD_STATE + 0x8)	/* word: running mean of the load, times 16 */
#define LOAD_BUSY	(LOAD_STATE + 0xC)	/* word: share of the busy time, % */
#define LOAD_NOW	(LOAD_STATE + 0x10)	/* word: load, % */
#define LOAD_BITS_TX	(LOAD_STATE + 0x40)	/* word: TRACE_BITS_TX_ALL */
#define LOAD_BITS_RX	(LOAD_STATE + 0x44)	/* word: TRACE_BITS_RX */
#define TRACE_NOISE	(TRACE_STATE + 0x8)	/* word: noise */
#define TRACE_NOISE_MEAN	(TRACE_STATE + 0xC)	/* word */
#define TRACE_NOISE_MIN	(TRACE_STATE + 0x10)	/* word */
#define TRACE_LOAD_MEAN	(TRACE_STATE + 0x14)	/* word: %, LOAD_MEAN / 16 */
#define TRACE_SHARE_0	(TRACE_STATE + 0x18)	/* word: %, AIR_COUNTS */
#define TRACE_SHARE_1	(TRACE_STATE + 0x1C)	/* word: %, AIR_COUNT_1 */
#define TRACE_BUSY	(TRACE_STATE + 0x24)	/* word: %, busy time */
#define TRACE_RATE_1	(TRACE_STATE + 0x2C)	/* word: what the first counter of the snapshot gained */
#define TRACE_RATE_TIME	(TRACE_STATE + 0x30)	/* word: the same with CFG_ACCESS_US for each of the others */
#define TRACE_RATE_LOST	(TRACE_STATE + 0x34)	/* word: what is missing in it */
#define TRACE_RATE_2	(TRACE_STATE + 0x38)	/* word: the third counter */
#define TRACE_RATE_3	(TRACE_STATE + 0x3C)	/* word: the fourth one */
#define TRACE_LOAD	(TRACE_STATE + 0x40)	/* word: % */
#define TRACE_CACHE_FULL	(TRACE_STATE + 0x44)	/* word: 1 = no room left for another setting of os_cal_tlv */
#define TRACE_WORK	(TRACE_STATE + 0x64)	/* word: %, WORK_TIME */
#define MEASURE_INDEX	(ENT_STATE + 0x0)	/* halfword: 0 */
#define MEASURE_NEXT	(ENT_STATE + 0x2)	/* halfword: next record of REPORT_STATIONS to send */
#define MEASURE_FOUND	(ENT_STATE + 0x4)	/* word: records left to send */
#define MEASURE_ADDRS	(ENT_STATE + 0x8)	/* word: addresses in ENT_ADDRS, 0 = every station */
#define MEASURE_WANTED	(ENT_STATE + 0xC)	/* word: 1 load, 2 levels, 4 stations, 0x8000 = the report goes on */
#define MEASURE_RING	(ENT_STATE + 0x10)	/* word: the ring of the frames heard */
#define MEASURE_RING_MEMORY	(ENT_STATE + 0x14)	/* word: its memory */
#define MEASURE_TIME	(ENT_STATE + 0x18)	/* word: length asked, us */
#define MEASURE_AT	(ENT_STATE + 0x1C)	/* word: clock when it was asked */
#define PROF_PORT_COUNT	(PROFILE_STATE + 0x4)	/* word: records of PROF_PORTS */
#define PROF_WIDTH_BYTE	(PROFILE_STATE + 0x0)	/* byte: of the record in use, by width */
#define PROF_BYTES	(PROFILE_STATE + 0x18)	/* 4 bytes of it */
#define PROF_BYTE_1	(PROFILE_STATE + 0x19)	/* byte */
#define PROF_BYTE_2	(PROFILE_STATE + 0x1A)	/* byte */
#define PROF_BYTE_3	(PROFILE_STATE + 0x1B)	/* byte */
#define QUEUE_MEMORY	(DP_STATE + 0xC)	/* word: 0x460C bytes: the rings of the hardware queues */
#define UNIT_MEMORY	(DP_STATE + 0x10)	/* word: 0x22600 bytes: their descriptors */
#define BF_REPORT_BYTES	(DP_STATE + 0x22A)	/* halfword: 0xA8C */
#define CTS_RATE	(DP_STATE + 0x820)	/* word: the rate (RTE) of the CTS before the group frames */
#define RTS_RATE	(DP_STATE + 0x824)	/* word: the rate of the RTS */
#define NDPA_FIRST	(NDPA_STATE + 0x0)	/* byte: 1 at the start; nobody reads it */
#define NDPA_PASSES	(NDPA_STATE + 0x4)	/* word: passes of the data task between two announcements */
#define NDPA_STATION	(NDPA_STATE + 0x8)	/* word: the next station, 300 at most */
#define NDPA_COUNT	(NDPA_STATE + 0xC)	/* word: passes since the last one */
#define CONT_TX_QUEUES	(CONT_TX + 0x10)	/* 4 records of 12 bytes, one an access category: byte: frames under way; two words cleared at the end */
#define KEPT_RADIO_CTRL_3	(PHY_CAL + 0x18)	/* word: the registers of the MAC kept by os_setup_save */
#define KEPT_RX_CTRL	(PHY_CAL + 0x1C)	/* word */
#define KEPT_RADIO_CTRL	(PHY_CAL + 0x20)	/* word */
#define KEPT_RADIO_CTRL_2	(PHY_CAL + 0x24)	/* word */
#define KEPT_710	(PHY_CAL + 0x28)	/* word */
#define KEPT_7E0	(PHY_CAL + 0x2C)	/* word */
#define SETUP_A_COUNT	(RADIO_SETUP + 0x0)	/* halfword */
#define SETUP_A	(RADIO_SETUP + 0x2)	/* records of 10 bytes: number of a radio register, its value in the 4 chains (banks 0xA00 to 0xD00) */
#define SETUP_B_COUNT	(RADIO_SETUP + 0xA2)	/* halfword */
#define SETUP_B	(RADIO_SETUP + 0xA4)	/* the same, banks 0x100 to 0x400 */
#define SETUP_BANK_COUNT	(RADIO_SETUP + 0x20C)	/* halfword */
#define SETUP_BANK	(RADIO_SETUP + 0x20E)	/* records of 4 bytes: number of a bank register, its value */
#define SETUP_2CE	(RADIO_SETUP + 0x2CE)	/* halfword: 0 */
#define SETUP_2E0	(RADIO_SETUP + 0x2E0)	/* halfword: 0 */
#define TICK_DIVIDER_2	(TICK_DIVIDERS + 0x4)	/* word */
#define TICK_DIVIDER_3	(TICK_DIVIDERS + 0x8)	/* word */

#endif
