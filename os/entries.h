/* entries.h - the functions reached by their address in the stock image: hooks and callbacks kept in memory, threads, work given to the worker.
 *
 * AT_X is the address where the stock had the function that is os_x here: the builder puts a jump to os_x there, and the number that is kept in memory
 * is the one of the stock. A name without a function (see the comment) is a few instructions of os/stubs.S. */
#ifndef ENTRIES_H
#define ENTRIES_H

/* to stop and to start */
#define AT_GIVE_UP	0x16C	/* the registers are kept, then the command pump for ever */
#define AT_GIVE_UP_2	0xD480B1D4	/* the same */
#define AT_MMU_ON	0x248
#define AT_CACHE_ON	0x290

/* threads */
#define AT_IDLE	0x1480	/* waits for interrupts */
#define AT_CMD_TASK	0x1490
#define AT_DP_TASK	0x220B8
#define AT_RING_TASK	0xD4804BC8
#define AT_MU_TASK	0xD48092CC

/* timers */
#define AT_EVENT_SET_80	0x10FC
#define AT_PERIODIC_IRQ	0x2CEC
#define AT_TEMP_PERIOD	0xC26C
#define AT_LOAD_TIMER_BODY	0x3B988
#define AT_VISIT_END	0x3E54C
#define AT_EVT_POST	0xD4809310

/* hooks of the radio (HOOK_...) */
#define AT_RADIO_BANK_LOAD	0x537C
#define AT_HOOK_NOTHING	0x6BC4	/* does nothing */
#define AT_HOOK_YES	0x6BC8	/* answers 1 */
#define AT_BANK_REGS_SINGLE	0xE678
#define AT_BANK_REGS_PAIR	0xE7E0
#define AT_TAB_PICK_HALF	0xE8E8
#define AT_BANK_LISTS	0xE970
#define AT_TAB_PICK_MODE	0xEA6C
#define AT_ONE	0xEAF0
#define AT_RATE_TAB	0xEAF8
#define AT_SLOT_MODE	0xEE78
#define AT_CAL_NOTHING_1	0x1D3BC	/* does nothing */
#define AT_CAL_NOTHING_2	0x1D3C0	/* the same */
#define AT_CAL_NOTHING_3	0x1D3C4	/* the same */
#define AT_CAL_NOTHING_4	0x1D3C8	/* the same */
#define AT_CAL_NOTHING_5	0x1D3CC	/* the same */

/* called when a copy to or from the host is over (COPY_CALL) */
#define AT_POST_DONE_TX	0x21DFC
#define AT_POST_DONE_RX	0x21E24
#define AT_TX_DESC_POST	0x23C28
#define AT_TX_HDR_FILL	0x245CC
#define AT_FRAMES_POST_BATCH	0x24F98
#define AT_HOST_TXDONE_SENT	0x25568
#define AT_HOST_RX_PULLED	0x2D22C
#define AT_HOST_RXDONE_SENT	0x2D388
#define AT_RX_ENTRY_FREE	0x2F8B4
#define AT_VISIT_QUEUED	0x3DDFC
#define AT_ACNT_SENT	0x3EDF8
#define AT_POWER_CODES_APPLY	0x3F604
#define AT_MU_REPORT_SENT	0xD480987C

/* called when a frame of our own is sent (HTX_CALL) */
#define AT_NDP_DONE	0x33EB4
#define AT_NDPA_SENT	0x33F30
#define AT_TXCONT_DONE	0x342C0
#define AT_VISIT_FRAME_DONE	0x3E470

/* run by the worker for a host command */
#define AT_RETUNE	0x1CF34
#define AT_IFACE_QUEUES_EMPTY	0x28DD4
#define AT_BLOCK_ACK_CMD	0x349A8
#define AT_KEY_CMD	0x34D2C
#define AT_RX_QUOTA_CMD	0x34FF0
#define AT_HOST_ACNT_RING_SET	0x35228
#define AT_STA_WORK	0x3523C
#define AT_RATE_MODE_CMD	0x35664
#define AT_FIXED_RATE_CMD	0x3577C
#define AT_TAIL_ELEMENT_CMD	0x359B8
#define AT_CMD_1178	0x359F0
#define AT_PEER_ENTER_CMD	0x359F8
#define AT_POWER_CODES_PULL	0x35A64
#define AT_MU_GROUP_CMD	0x35AD0
#define AT_RATE_DECODE_CMD	0x35AF4
#define AT_STA_WIDTH_CMD	0x35BA0
#define AT_STA_AMSDU_CMD	0x35D6C
#define AT_CMD_CHANNEL_INFO	0x35EF0
#define AT_ATTENUATION_SET	0x35F9C
#define AT_OFFCHAN_POWER_SET	0x36130
#define AT_BEACON_WIDTH_CMD	0x361A8
#define AT_NDPA_RATE_MODE_SET	0x361FC
#define AT_RATE_RECORD_CMD	0x36228
#define AT_CMD_1176	0xD4805674	/* does nothing */
#define AT_SPECTRAL_SETUP	0xD48056A4

/* called by the C at their stock address */
#define AT_CMD_1182	0x4341C	/* does nothing */
#define AT_NODE_IDLE	0x44008	/* relay of 0xD4802588 */
#define AT_SPECTRAL_STOP	0xD4808300
#define AT_MEMMOVE_LIB	0xD480A678
#define AT_MEMSET_LIB	0xD480A6B8
#define AT_MEMCMP_LIB	0xD480A6DC
#endif
