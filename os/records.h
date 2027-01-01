#ifndef OS_RECORDS_H
#define OS_RECORDS_H
/* The records of the firmware: one name for each field, given as its offset; the record itself is the address of its first byte.  The first word of a comment is
 * the width of the field, "or" before it when the same bytes have another use; a narrower access reads the low part of the field.  A list link holds 0 at the end of the list and, where the comment says so, 1 when the record is not in
 * the list. */

/* --- TXQ: a transmit queue, one for each traffic class of a station (STA_ROWS).  Frames wait as cells; they are packed in slots, one slot for each
 * MPDU (a frame, or several in an A-MSDU), the slots are posted to the packet memory, then a unit (one A-MPDU) of them goes on the air --- */
#define TXQ_SIZE	0x20A0	/* size of the record */
#define TXQ_FIRST	0x00	/* word: first cell held */
#define TXQ_LAST	0x04	/* word: last one */
#define TXQ_UNPACKED	0x08	/* word: first cell that is in no slot yet */
#define TXQ_REAP_NEXT	0x0C	/* word: next queue of TX_REAP_LIST */
#define TXQ_REAP	0x10	/* byte: work asked from os_dp_queue: 0 none, 1 give back the finished slots, 2 and above give back everything (the value says why) */
#define TXQ_CONTROL	0x11	/* byte: frame to send before the data: bit 7 block ack request (frames were given up), bit 6 null frame that ends a service period */
#define TXQ_BAR_TRIES	0x12	/* byte: block ack requests sent in a row */
#define TXQ_PKT		0x14	/* word: the packet block of that frame */
#define TXQ_LOST	0x18	/* word: frames refused or given up */
#define TXQ_FRAMES	0x1C	/* word: frames held */
#define TXQ_WORDS	0x20	/* word: their size, in words of 4 bytes */
#define TXQ_FULL_FRAMES	0x24	/* word: frames held from which TXQ_LEVEL has to be worked out again */
#define TXQ_FULL_WORDS	0x28	/* word: the same for the size */
#define TXQ_STA		0x2C	/* word: its station */
#define TXQ_BSS		0x30	/* word: its interface */
#define TXQ_TID		0x34	/* byte: traffic class, 0..7 */
#define TXQ_CELL_FLAGS	0x35	/* byte: flags of all the cells held */
#define TXQ_NUMBER	0x36	/* halfword: number of the queue */
#define TXQ_SEQ		0x38	/* halfword: sequence control of the next frame (QoS stations; the others have one for all their queues) */
#define TXQ_DENSITY	0x3A	/* byte: least time between two MPDUs of an A-MPDU, as in the HT capabilities */
#define TXQ_AMPDU_MAX	0x3B	/* byte: MPDUs of an A-MPDU, 1 = no aggregation */
#define TXQ_AMPDU_BYTES	0x3C	/* word: bytes of an A-MPDU */
#define TXQ_AMSDU_MAX	0x40	/* byte: frames of an A-MSDU, 1 = none */
#define TXQ_MPDU_BYTES	0x42	/* halfword: bytes of an MPDU */
#define TXQ_LIMITS	0x44	/* word: its entry of TX_LIMITS, 0 = every frame is refused */
#define TXQ_HWQ		0x48	/* word: the hardware queue it is on, 0 = none */
#define TXQ_NOTE	0x4C	/* word: the report asked for the unit on the air */
#define TXQ_AIR_SLOTS	0x50	/* byte: slots of the unit on the air */
#define TXQ_AIR_LEFT	0x51	/* byte: requests of that unit still to finish */
#define TXQ_AIR_FLAGS	0x52	/* halfword: what is known of it: bit 0 an answer is awaited before the data (RTS), 5 MU, 8 acknowledged, 10 a block ack is awaited, 14 an A-MPDU, 15 frames of a
				 * group */
#define TXQ_DROP_LEVEL	0x54	/* byte: chance out of 256 to refuse a frame between the two limits */
#define TXQ_AIR_HEAD	0x55	/* byte: index of the first slot not finished */
#define TXQ_POSTED	0x56	/* byte: slots posted, from TXQ_SLOT_HEAD on */
#define TXQ_SLOT_HEAD	0x57	/* byte: index of the first slot in use (modulo 128) */
#define TXQ_SLOT_COUNT	0x58	/* byte: slots in use */
#define TXQ_SLOT_FRAMES	0x5A	/* halfword: frames in them */
#define TXQ_SLOT_BYTES	0x5C	/* word: bytes in them */
#define TXQ_POST_BYTES	0x60	/* word: bytes of those that are posted */
#define TXQ_FILL_NEXT	0x64	/* word: next queue of a list of TX_WHEEL_AGG, 1 = not there */
#define TXQ_AGE_NEXT	0x68	/* word: next queue of a list of TX_WHEEL, 1 = not there */
#define TXQ_LEVEL_NEXT	0x6C	/* word: next queue of TX_LEVEL_LIST, 1 = not there */
#define TXQ_READY_NEXT	0x70	/* word: next queue of its ready list or of its MU group, 1 = not there */
#define TXQ_RECLAIM_NEXT 0x74	/* word: next queue of TX_RECLAIM_FIRST, 1 = not there */
#define TXQ_RECLAIM_PREV 0x78	/* word: the one before */
#define TXQ_STA_NEXT	0x7C	/* word: next queue of the list of its station for the sleep mode it uses */
#define TXQ_LAST_POST	0x80	/* word: last slot posted */
#define TXQ_READY_LIST	0x84	/* word: its ready list */
#define TXQ_MU_UNIT	0x88	/* word: the MU transmission it is in, 0 = none */
#define TXQ_LEVEL	0x8C	/* byte: units it has frames for: 0 wait, 1, 2 */
#define TXQ_SCHEDULED	0x8D	/* byte: units scheduled */
#define TXQ_FILLED	0x8E	/* byte: units of these whose slots are filled */
#define TXQ_AIR_BIT	0x8F	/* byte: the bit of the unit on the air in its hardware queue, bit 7 = nothing to hand over */
#define TXQ_AGE_MAX	0x90	/* halfword: age at which the frames are given up, in units of 4096 us, 0 = none */
#define TXQ_TRIES_MAX	0x92	/* byte: tries of a slot */
#define TXQ_MODE	0x93	/* byte: bit 0 = give up all when the tries are spent, bit 2 = delivered on a trigger (U-APSD), bit 3 = frames of a group */
#define TXQ_MORE	0x94	/* byte: units that follow in the same service period */
#define TXQ_SEEN	0x98	/* word: clock when its last frame came in, OS_QUIET_FIRST only; free in the stock */
#define TXQ_SLOTS	0xA0	/* record: the 128 slots of 64 bytes */
#define TXQ_SLOT(q, i)	((q) + (((i) & 0x7F) << 6) + TXQ_SLOTS)	/* the slot of index i */

/* --- SLOT: an MPDU to send, one frame or an A-MSDU: the ring of a queue (TXQ_SLOTS), and single ones for the control frames (PKT_FREE, TXQ_PKT) --- */
#define SLOT_SIZE	0x40	/* size of the record */
#define SLOT_NEXT	0x00	/* word: next slot of the ring, or of the free list */
#define SLOT_PREV	0x04	/* word: the one before */
#define SLOT_TXQ	0x08	/* word: its queue */
#define SLOT_FIRST	0x0C	/* word: its first cell */
#define SLOT_LAST	0x10	/* word: its last cell */
#define SLOT_BUFFER	0x14	/* word: its transmit buffer, 0 = none */
#define SLOT_POST	0x18	/* byte: 0 free, 1 packed, 3 being copied to the packet memory, 4 being encrypted, 2 ready there, 5 given to the hardware */
#define SLOT_FRAMES	0x19	/* byte: frames in it */
#define SLOT_WORDS	0x1A	/* halfword: their size, in words of 4 bytes */
#define SLOT_BYTES	0x1C	/* halfword: bytes of the MPDU */
#define SLOT_SEQ	0x1E	/* halfword: its sequence control */
#define SLOT_CLOSED	0x20	/* byte: why no more frames were added: 0 number, 1 length, 2 a frame that goes alone, 3 none left (still open), 4 given to the hardware */
#define SLOT_TRIES	0x21	/* byte: tries that failed; one that waits for its block ack counts already */
#define SLOT_FLAGS	0x22	/* byte: the CELL_FLAGS of its cells together: bit 0 = a frame with its 802.11 header, alone in it; and SLOT_ACKED */
#define SLOT_STATE	0x23	/* byte: 0 new, 1 posted once, 2 sent, 3 finished */
#define SLOT_KEY	0x24	/* byte: key of the station, signed, below 0 = none */
#define SLOT_TAG	0x28	/* word: numbers of the hardware queue and unit that wait for it, 8 bits each */
#define SLOT_FC_BITS	0x2C	/* halfword: frame control bits the firmware added to its header, to change them only when they differ */
#define SLOT_PN_LOW	0x2E	/* halfword: packet number of the cipher */
#define SLOT_PN_HIGH	0x30	/* word: its upper part, or the IV of WEP */

/* --- STN: a station: a client, a mesh neighbour, or the AP we are associated with (STA_NODES from + 0x1E00 on, by number); the 17 first entries of STA_NODES are
 * the interfaces themselves, for the frames to a group --- */
#define STN_SIZE	0x1E0	/* size of the record */
#define STN_ADDR	0x00	/* halfword: its address, the first of three halfwords */
#define STN_ADDR_1	0x02	/* halfword: the second */
#define STN_ADDR_2	0x04	/* halfword: the third */
#define STN_BSSID	0x06	/* halfword: the BSSID of the frames exchanged with it, a mesh neighbour: its own address; the first of three halfwords */
#define STN_BSSID_1	0x08	/* halfword: the second */
#define STN_BSSID_2	0x0A	/* halfword: the third */
#define STN_FRAMES	0x0C	/* word: frames held in its queues */
#define STN_WORDS	0x10	/* word: their size, in words of 4 bytes */
#define STN_SEQ		0x14	/* halfword: sequence control of its next frame without QoS */
#define STN_AID		0x16	/* halfword: its association number, its bit in the TIM: 0 = the frames to a group, 0xFFFF = the entry is free */
#define STN_NUMBER	0x18	/* halfword: its number */
#define STN_VHT_ID	0x1A	/* halfword: group number (63) and partial AID of the VHT frames sent to it */
#define STN_RX_FC	0x1C	/* halfword: frame control bits of the frames it sends: direction (0x300), protected (0x4000) */
#define STN_TX_DS	0x1E	/* byte: direction bits of those sent to it: 1 to the AP, 2 from the AP, 3 four addresses, 0 neither */
#define STN_QOS		0x1F	/* byte: not 0 = they have a QoS field */
#define STN_KEY		0x20	/* byte: index of the key they are encrypted with, signed, below 0 = none */
#define STN_DROP_LEVEL	0x21	/* byte: chance out of 256 to refuse a frame between the two limits */
#define STN_STEERING	0x22	/* byte: entry of its steering matrix, 0xFF = none: its rates lose their beamforming bit (23).  Always 0xFF, the service that gives an entry is empty */
#define STN_FLAGS	0x23	/* byte: bit 7 = one spatial stream at most in a group */
#define STN_NOTE_AGE	0x24	/* byte: reports since its last request for one, stops at 255 */
#define STN_STREAMS	0x25	/* byte: spatial streams it can receive */
#define STN_AMSDU_SET	0x26	/* byte: not 0 = the host chose the length of its A-MSDUs; a block ack agreement does not change it */
#define STN_GROUP_ID	0x27	/* byte: number of its MU group (the VHT group ID), 0 = in none */
#define STN_RATE_ENTRY	0x28	/* byte: number of its rate in the rate table, for the reports */
#define STN_MU_RATE_ENTRY	0x29	/* byte: the same for its rate in a group */
#define STN_GROUP_COUNT	0x2A	/* byte: stations of that group */
#define STN_GROUP_LOW	0x2C	/* word: times in a row its rate was too low for a group */
#define STN_TX_KEYS	0x30	/* word: the key of index 0 for the frames sent to it (KEY_TABLE), the three others follow */
#define STN_RX_KEYS	0x40	/* word: the same for those received */
#define STN_BSS		0x50	/* word: its interface */
#define STN_RATE	0x54	/* word: the rate entry that bounds the length of an MPDU (5.484 ms) */
#define STN_MU_RATE	0x58	/* word: its rate entry in a group */
#define STN_LIMITS	0x5C	/* word: its entry of TX_LIMITS, 0 = every frame is refused */
#define STN_QUEUES	0x60	/* word: the first of its 8 transmit queues */
#define STN_RXQ		0x64	/* word: its receive record of the traffic class 0, the 15 others follow */
#define STN_RXQ_PLAIN	0xA4	/* word: the one of the frames without QoS */
#define STN_RXQ_GROUP	0xA8	/* word: the same 17 for its frames to a group */
#define STN_RXQ_GROUP_PLAIN 0xE8 /* word: the last of them */
#define STN_DEL_NEXT	0xEC	/* word: next station of STA_DEL_DONE */
#define STN_HELD_NEXT	0xF0	/* word: next station of its interface that sleeps while frames are held for it (the TIM), 1 = not there */
#define STN_HELD_PREV	0xF4	/* word: the one before */
#define STN_GROUP	0xF8	/* word: its MU group, 0 = none */
#define STN_READY_NEXT	0xFC	/* word: next station of a list of BSS_READY_LISTS, 1 = not there */
#define STN_POLL_QUEUES	0x100	/* word: its queues delivered on a PS-Poll, linked by TXQ_STA_NEXT */
#define STN_TRIGGER_QUEUES 0x104 /* word: those delivered on a trigger (U-APSD) */
#define STN_POLL_LEVEL	0x108	/* byte: sum of TXQ_LEVEL over the first list; the two lists, and the two sums, are for the states 2 and 3 of STN_SLEEP */
#define STN_TRIGGER_LEVEL 0x109	/* byte: over the second one */
#define STN_AIR		0x10A	/* byte: units scheduled for it while it sleeps and not finished */
#define STN_SERVICE_MAX	0x10B	/* byte: frames of a service period that it opens with a trigger */
#define STN_SERVICE_LEFT 0x10C	/* byte: frames left to give it in this service period */
#define STN_SERVICE_TRIES 0x10D	/* byte: tries that failed in this period, 3 = it is given up */
#define STN_SLEEP	0x10E	/* byte: 0 awake, 1 asleep, 2 served after a PS-Poll, 3 in a service period (U-APSD) */
#define STN_NDPA	0x110	/* record: the request that sends its sounding announcement */
#define STN_NDPA_FRAME	0x130	/* record: that frame */
#define STN_NDPA_BUSY	0x160	/* byte: 1 = it is under way */
#define STN_MIC		0x164	/* record: five words, what the TKIP engine needs from one fragment of a frame to the next (os_sec_hdr) */
#define STN_SOUNDING	0x178	/* record: its beamforming reports (SND) */

/* --- SND: what the beamforming reports of a station say, to choose the pairs of a MU group; a part of its record --- */
#define SND_SIZE	0x4C	/* size of the record */
#define SND_NEXT	0x00	/* word: next one of MU_STATE, the stations that are measured, 0 = not there or last */
#define SND_PENDING_NEXT 0x04	/* word: next one of MU_PENDING, sorted by SND_INDEX; the links of that list point to this field */
#define SND_ENERGY	0x08	/* word: energy of its first stream in the first of 4 directions; 3 streams for each direction */
#define SND_PASS	0x38	/* word: the pass of os_sounding_scan that measured it, plus 1 */
#define SND_REPORT	0x3C	/* word: a report whose number of streams was not the expected one, used when no other comes, 0 = none */
#define SND_INDEX	0x40	/* halfword: its entry in the report to the host, 0xFFFF = none */
#define SND_AGE		0x42	/* halfword: passes since it was measured, 0xFF = it left MU_PENDING */
#define SND_STREAMS	0x44	/* halfword: spatial streams, 1 or 2: a report with fewer columns is refused */
#define SND_LOAD	0x46	/* halfword: mean of the frames held for it, 0 = it is not measured */
#define SND_COUNT	0x48	/* halfword: times it was measured since the last report to the host */
#define SND_BSS		0x4A	/* byte: number of its interface */
#define SND_GROUP	0x4B	/* byte: group it shares with another one, 0xFF = none */

/* --- BSS: an interface: an AP, a mesh point or the one we are a client with (BSS_TABLE, 16 of them and one more for our own station) --- */
enum {
	CLIENT_BSS = 0x10	/* number in BSS_TABLE of the interface that is a client */
};
#define BSS_SIZE	0x40	/* size of the record */
#define BSS_ADDR	0x00	/* halfword: its address, the first of three halfwords */
#define BSS_ADDR_1	0x02	/* halfword: the second */
#define BSS_ADDR_2	0x04	/* halfword: the third */
#define BSS_FRAMES	0x08	/* word: frames held in the queues of its stations */
#define BSS_WORDS	0x0C	/* word: their size, in words of 4 bytes */
#define BSS_SEQ		0x10	/* halfword: sequence control of its next management frame */
#define BSS_LIMITS	0x14	/* word: its entry of TX_LIMITS, 0 = every frame is refused */
#define BSS_DROP_LEVEL	0x18	/* byte: chance out of 256 to refuse a frame between the two limits */
#define BSS_NUMBER	0x19	/* byte: its number */
#define BSS_GROUP_STA	0x1C	/* word: the station that stands for its frames to a group: asleep as long as one of the others is; 0 = none */
#define BSS_HELD_FIRST	0x20	/* word: first station that sleeps while frames are held for it (STN_HELD_NEXT), the TIM is made of them */
#define BSS_HELD_LAST	0x24	/* word: last one */
#define BSS_ASLEEP	0x28	/* halfword: stations asleep, the one of the groups included */
#define BSS_DTIM_PERIOD	0x2A	/* byte: beacons from one DTIM to the next */
#define BSS_DTIM_COUNT	0x2B	/* byte: beacons before the next one */

/* --- HWQ: a hardware queue: 8 for the frames of one station, 6 for the ports that send to a MU group (QUEUE_BLOCKS, 14 of them).  The scheduler gives it at most two
 * units ahead; each is filled with cells, started, then finished, and the four indexes that count these steps run in a ring of four units --- */
#define HWQ_SIZE	0x40	/* size of the record */
#define HWQ_TABLE	0x00	/* word: the addresses of its 128 descriptors (MACD), one word each */
#define HWQ_DESC	0x04	/* word: the first of these descriptors */
#define HWQ_ON_AIR	0x08	/* word: queue whose unit is on the air, 0 = none */
#define HWQ_BEHIND	0x0C	/* word: queue whose unit is posted behind it, 0 = none */
#define HWQ_DOORBELL	0x10	/* word: its register in the MAC that takes the index of the next descriptor */
#define HWQ_TIME	0x14	/* word: clock when the unit on the air was started */
#define HWQ_INDEX	0x18	/* byte: next descriptor to write, free running */
#define HWQ_MASK	0x19	/* byte: what is kept of this index to find the descriptor */
#define HWQ_BELL_MASK	0x1A	/* byte: what is kept of it for the register */
#define HWQ_BELL_SHIFT	0x1B	/* byte: and its place in the register */
#define HWQ_NUMBER	0x1C	/* byte: its number */
#define HWQ_UNITS	0x20	/* word: queues of the units given to it, the first of a ring of four */
#define HWQ_LISTS	0x30	/* word: its ready lists (RLIST), the first to serve first */
#define HWQ_BIT		0x34	/* halfword: its bit in the masks of the scheduler */
#define HWQ_WAKE	0x36	/* halfword: bits of the queues to start again when the port is free; not 0 = a MU unit is under way */
#define HWQ_GIVEN	0x38	/* byte: number of units given to it, the index of the next one in HWQ_UNITS */
#define HWQ_FILLED	0x39	/* byte: number of those that were filled */
#define HWQ_STARTED	0x3A	/* byte: number of those that were started or refused */
#define HWQ_FINISHED	0x3B	/* byte: number of those that were finished */
#define HWQ_TO_START	0x3C	/* byte: units filled that can start, a bit for each place of HWQ_UNITS */
#define HWQ_DONE	0x3D	/* byte: units finished or refused */
#define HWQ_AHEAD	0x3E	/* byte: units given and not finished, 2 at most */

/* --- RLIST: a list of queues ready to send (READY_LISTS, 13 of them): the lists of one hardware queue are served one after the other --- */
#define RLIST_SIZE	0x14	/* size of the record */
#define RLIST_NEXT	0x00	/* word: next list of the hardware queue */
#define RLIST_TOP	0x04	/* word: first list of the hardware queue */
#define RLIST_FIRST	0x08	/* word: first queue (TXQ_READY_NEXT) */
#define RLIST_LAST	0x0C	/* word: last one */
#define RLIST_BIT	0x10	/* halfword: the bit of the hardware queue in the masks of the scheduler */
#define RLIST_SLEEPERS	0x12	/* byte: bit 0 = a list for the stations that sleep: the queue goes on with TXQ_READY_LIST */

/* --- MACD: a transmit descriptor, read by the MAC: one MPDU (HWQ_DESC, 128 for each hardware queue); those of an A-MPDU follow each other --- */
#define MACD_SIZE	0x64	/* size of the record */
#define MACD_RESULT	0x00	/* word: 1 for a new one, 2 for the first of an A-MPDU behind an RTS; the MAC writes byte 0: tries left, byte 1: not 0 = the frame went on the air,
				 * byte 2: bit 0 = no acknowledgment came */
#define MACD_FRAME	0x04	/* word: the frame in the packet memory */
#define MACD_SOUNDING	0x08	/* halfword: 0x200 for an NDP announcement */
#define MACD_QUEUE	0x0A	/* byte: number of the hardware queue + 0x80, 0 for the continuous frame of the tests */
#define MACD_CLEARED_B	0x0B	/* byte: set to 0 for a beacon */
#define MACD_NDP_2	0x0C	/* byte: bits 16..21 of the rate word of an NDP of two streams */
#define MACD_NDP_3	0x0D	/* byte: the same for three streams */
#define MACD_TIM	0x0D	/* or byte: of a beacon: where its TIM is in the frame, as it is sent */
#define MACD_NDP_4	0x0E	/* byte: the same for four */
#define MACD_TIME	0x10	/* word: written by the MAC: clock when the frame was sent */
#define MACD_DELAY	0x10	/* or word: of a beacon: when it is sent in the interval, us (BCN_SPREAD) */
#define MACD_CLEARED	0x14	/* word: set to 0 */
#define MACD_OPTIONS	0x18	/* word: 0x03000000; 0x08000000 for a beacon */
#define MACD_CONTROL	0x1C	/* word: bit 5 RTS first, bit 7 CTS to self first, bit 8 frame to a group, bits 2, 26 and 27 cyclic delay left out, bit 31 an NDP follows */
#define MACD_FLAGS	0x20	/* halfword: bit 5 no acknowledgment is awaited, bit 7 an A-MSDU */
#define MACD_CLEARED_22	0x22	/* halfword: set to 0 for a beacon */
#define MACD_GROUP_ID	0x24	/* halfword: VHT group ID of a MU transmission; else 0x3F for a group address, STN_VHT_ID for a station */
#define MACD_NDP_FLAGS	0x26	/* byte: of the NDP: bits 6 and 7 cyclic delay left out */
#define MACD_ANSWER	0x27	/* byte: 2 at the start of the firmware, 0 for an NDP announcement and the continuous frame */
#define MACD_RATE	0x28	/* word: its rate word */
#define MACD_NOTE	0x2C	/* word: the pair of words behind the ring of the finished descriptors */
#define MACD_NDP_RATE	0x30	/* word: rate word of the NDP */
#define MACD_PEER_1	0x34	/* word: first 4 bytes of the address of the first station sounded */
#define MACD_PEER_1_END	0x3C	/* halfword: its 2 last ones */
#define MACD_NDP_GROUP	0x3E	/* halfword: group ID of the stations sounded */
#define MACD_PEER_2	0x44	/* word: the same for the second station */
#define MACD_MEMBER	0x48	/* halfword: bit 2 a protected frame, bit 10 member of a MU transmission; for the announcement to a group: the stations, less one, from bit 8, the port in bit 7 */
#define MACD_LENGTH	0x4C	/* word: bits 0..19 bytes of the A-MPDU, bits 20..31 least length of an MPDU in it; for the announcement to a group: 2 last bytes of the second address, 2 first ones of the third */
#define MACD_PROTECTION	0x50	/* word: rate word of the RTS or of the CTS to self */
#define MACD_PEER_3_END	0x58	/* word: for the announcement to a group: the 4 last bytes of the third address */
#define MACD_NEXT	0x5C	/* word: next descriptor of the ring */
#define MACD_SLOT	0x60	/* word: its slot, 0 = finished */

/* --- CSI: a sounding report as the hardware writes it, in one of the 256 places of its ring (MU_REPORTS): the channel seen on the training fields of a frame --- */
#define CSI_SIZE	0x1000	/* size of the record: of its place in the ring */
#define CSI_MARK	0x00	/* word: 0xABCD in the high half, bit 14 = valid, bit 13 = CSI_SKIP is used */
#define CSI_FROM	0x16	/* halfword: address of the sender, three of them */
#define CSI_FORMAT	0x20	/* word: bits 0..1 the preamble: 0 legacy, 1 HT, 3 VHT; 5..6 the width; 7 the line of the table of the tones; 11..13 our antennas less one; 14..15 the width of a legacy frame */
#define CSI_SIGNAL_1	0x28	/* word: first half of its HT-SIG or VHT-SIG-A field, 24 bits, the first one sent is the highest */
#define CSI_SIGNAL_2	0x2C	/* word: the second */
#define CSI_SKIP	0x70	/* byte: words to leave out before the length and the values */
#define CSI_LENGTH	0x70	/* or halfword: after these words: bits 0..8 = length of the values, words of 4 bytes, plus one */
#define CSI_VALUES	0x74	/* record: signed bytes, real and imaginary part, for each tone, antenna and stream */

/* --- MRP: the report to the host on the stations measured for multi-user (MU_REPORT_BUF), all of it on unaligned addresses: 62 groups proposed (MRG), 300 stations (MRS) and
 * what each two of them have in common (MRL) --- */
#define MRP_SIZE	0x59662	/* size of the record */
#define MRP_BYTES	0x00	/* word: the bytes sent */
#define MRP_CLEARED_4	0x04	/* word: 0 */
#define MRP_PASS	0x08	/* word: MU_PAIR_PASS */
#define MRP_GROUP_COUNT	0x0C	/* halfword: groups proposed */
#define MRP_GROUPS	0x0E	/* record: the first of them */
#define MRP_IRQS	0x2F6	/* halfword: MU_IRQS when it was asked for */
#define MRP_STATION_COUNT 0x306	/* halfword: stations */
#define MRP_STATIONS	0x308	/* record: the first of them */
#define MRP_PAIR_COUNT	0x1CD0	/* halfword: pairs compared at the last pass */
#define MRP_PAIRS	0x1CD2	/* record: the first of them: stations 0 and 1, then 0 and 2.. */
#define MRP_STATION(m, i) ((m) + MRP_STATIONS + MRS_SIZE * (i))	/* the station i (SND_INDEX) */
#define MRP_PAIR(m, n)	((m) + MRP_PAIRS + MRL_SIZE * (n))	/* the pair n; that of the stations a < b: n = (599 - a) * a / 2 + b - a - 1 */

/* --- MRG: a group of two or three stations proposed to the host --- */
#define MRG_SIZE	0x0C	/* size of the record */
#define MRG_STATION	0x00	/* halfword: number of its first station, the lowest */
#define MRG_STATION_2	0x02	/* halfword: the second */
#define MRG_STATION_3	0x04	/* halfword: the third, 0 = none */
#define MRG_VALUE	0x06	/* halfword: frames that wait for them (MRS_FRAMES), raised for a group that exists and for the last ones of the list */
#define MRG_FLAGS	0x08	/* byte: bit 0 = they already are a group */
#define MRG_SET_FF	0x09	/* byte: 0xFF */
#define MRG_BSS		0x0A	/* byte: number of their interface */

/* --- MRS: a station in that report --- */
#define MRS_SIZE	0x16	/* size of the record */
#define MRS_NUMBER	0x00	/* halfword: its number */
#define MRS_FRAMES	0x02	/* halfword: frames that wait for it (STN_FRAMES) */
#define MRS_STREAMS	0x04	/* byte: spatial streams */
#define MRS_BSS		0x05	/* byte: number of its interface */
#define MRS_ADDR	0x06	/* record: its address */
#define MRS_BEST	0x0C	/* word: the pair (MRL) it disturbs least, bit 31 = none */
#define MRS_MEASURED	0x10	/* halfword: times it was measured since the last report */
#define MRS_AGE		0x12	/* byte: SND_AGE */
#define MRS_WIDE	0x13	/* byte: 1 = 160 MHz */
#define MRS_TRIPLES	0x14	/* byte: groups of three proposed with it at this pass */
#define MRS_PAIRS	0x15	/* byte: groups of two */

/* --- MRL: two stations compared --- */
#define MRL_SIZE	0x08	/* size of the record */
#define MRL_FIRST	0x00	/* halfword: SND_INDEX of the first */
#define MRL_SECOND	0x02	/* halfword: of the second */
#define MRL_LEAK	0x04	/* word: how much their directions have in common, out of 0x4000: the less, the better they go together */

/* --- MUG: a MU group: two or three stations that can be sent to at the same time (MU_GROUPS, the group of VHT group ID n at n - 1) --- */
#define MUG_SIZE	0x38	/* size of the record */
#define MUG_ID		0x00	/* byte: its VHT group ID */
#define MUG_STATE	0x01	/* byte: 0 free, 1 active, 2 to free when its last transmission ends */
#define MUG_NEW_RATE	0x02	/* byte: not 0 = the rate of a station changed since the port was loaded */
#define MUG_STATIONS	0x04	/* word: its stations, the first of three, 0 = none */
#define MUG_RATES	0x10	/* word: the rate records of these stations, the first of three */
#define MUG_LOAD_MAX	0x1C	/* word: longest time a port keeps what it was loaded with */
#define MUG_SOUNDED	0x20	/* word: clock when its stations were last sounded */
#define MUG_PORT	0x24	/* word: port that is loaded with it (MUP), 0 = none */
#define MUG_FIRST	0x28	/* word: first of its queues that wait for their turn (TXQ_READY_NEXT) */
#define MUG_LAST	0x2C	/* word: last one */
#define MUG_CURRENT	0x30	/* word: the queue whose turn it is, 0 = none */
#define MUG_UNDER_WAY	0x34	/* byte: transmissions not finished */
#define MUG_CHANGED	0x35	/* byte: not 0 = its queues have to be put in order again */

/* --- MUX: a MU transmission: up to three units sent at the same time, one for each station of a group (ten of them, the free ones in MU_GROUP_FREE) --- */
#define MUX_SIZE	0x34	/* size of the record */
#define MUX_NEXT	0x00	/* word: next free one */
#define MUX_GROUP	0x04	/* word: its group (MUG) */
#define MUX_QUEUES	0x08	/* word: the queues of its units, in the order of the stations of the group: the first of three, 0 = none */
#define MUX_RATES	0x14	/* word: their rate records, the first of three */
#define MUX_WAITING	0x20	/* byte: while its slots are filled, the next queue to fill; then the queues with slots not posted yet */
#define MUX_STREAMS	0x21	/* byte: spatial streams, all stations together */
#define MUX_ANSWERED	0x22	/* byte: units whose block ack came or was given up, the first ones: the next one is awaited */
#define MUX_RATE	0x24	/* word: bits 16..25 of the rate word that all share */
#define MUX_LEADER	0x28	/* word: the queue that started it: its slot carries the announcement of the sounding */
#define MUX_HWQ		0x2C	/* word: its hardware queue */
#define MUX_WIDTH	0x30	/* byte: the narrowest channel width of its stations, 0 = 20 MHz to 3 = 160 MHz */
#define MUX_SHORT_GI	0x31	/* byte: 1 = all of them take the short guard interval */

/* --- MUP: one of the two ports of the MAC that send a MU transmission (SPARE_UNIT_0 and SPARE_UNIT_1): it keeps the steering of the group it was loaded with --- */
#define MUP_SIZE	0x1C	/* size of the record */
#define MUP_HWQS	0x00	/* word: its three hardware queues, one for each station of the group */
#define MUP_SENDS	0x04	/* word: transmission under way (MUX), 0 = free */
#define MUP_GROUP	0x08	/* word: group it is loaded with, 0 = none */
#define MUP_LOADED	0x0C	/* word: clock when it was loaded */
#define MUP_RATE	0x10	/* word: rate word it was loaded for */
#define MUP_STREAMS	0x14	/* halfword: streams of the three stations at that time, 3 bits each */
#define MUP_MEMBERS	0x16	/* byte: bits 0..2 = stations that take part, bit 7 = their sounding is not finished */
#define MUP_NUMBER	0x17	/* byte: its number, 0 or 1 */
#define MUP_TIME	0x18	/* word: clock when it was last taken */

/* --- HTX: a frame given by the host, an entry of its ring (HOST_TX_RING); struct pcie_tx_desc_ndp in the driver --- */
#define HTX_SIZE	0x20	/* size of the record */
#define HTX_DST		0x00	/* halfword: destination address */
#define HTX_ADDRS	0x00	/* or word: the two addresses, 12 bytes; for a frame with its 802.11 header: CELL_RATE_CODE to CELL_CALL */
#define HTX_RATE_CODE	0x00	/* or halfword: for a frame with its 802.11 header: CELL_RATE_CODE */
#define HTX_SRC		0x06	/* halfword: source address */
#define HTX_CALL		0x08	/* or word: for the same: CELL_CALL */
#define HTX_CONTROL	0x0C	/* word: bits 0..13 length of the data, 14..25 number of its queue (0xC00 and above: of its MC2UC group), 26..31 its CELL_FLAGS */
#define HTX_DATA	0x10	/* word: address of the data */
#define HTX_USER	0x14	/* word: given back to the host when the frame is finished */
#define HTX_TCP_PORTS	0x18	/* word: of a TCP acknowledgment: its two ports */
#define HTX_TCP_SEQ	0x1C	/* word: and its sequence number; all ones in both = a later one goes in its place */

/* --- HBLK: entries of a ring of the host that are copied together; they follow the record.  Three blocks of 32 frames to send (HOST_TX_BLOCK), three of 64 words
 * given back (HOST_TXDONE_BLOCK), five of 32 empty buffers (HOST_RX_BLOCK, RO_POOL), three of 64 frames received (HOST_RXDONE_BLOCK) --- */
#define HBLK_SIZE	0x20	/* size of the record */
#define HBLK_NEXT	0x00	/* word: next block, the last one leads to the first */
#define HBLK_COUNT	0x04	/* word: entries in it; below 0 = they are being copied */
#define HBLK_INDEX	0x08	/* word: index of the ring behind them, told to the host once they are copied */
#define HBLK_TIME	0x0C	/* word: clock when the frames to send were asked for; when the first of the words given back came in (OS_TX_STATUS) */

/* --- CELL: a frame that waits to be sent, its data are still in the memory of the host (TX_CELL_FREE, 0x40000 of them) --- */
#define CELL_SIZE	0x20	/* size of the record */
#define CELL_NEXT	0x00	/* word: next cell of the queue, or of the list of free ones */
#define CELL_DST	0x04	/* halfword: destination address */
#define CELL_DST_1	0x06	/* halfword: the second */
#define CELL_DST_2	0x08	/* halfword: the third */
#define CELL_SRC	0x0A	/* halfword: source address */
#define CELL_SRC_1	0x0C	/* halfword: the second */
#define CELL_SRC_2	0x0E	/* halfword: the third */
#define CELL_ADDRS	0x04	/* or word: the two addresses, 12 bytes */
#define CELL_RATE_CODE	0x04	/* or halfword: of a frame with its 802.11 header: its rate, 0xFFFF = the one of the station */
#define CELL_TRIES_MAX	0x06	/* or byte: the same: how many times it is tried */
#define CELL_SENT	0x04	/* or word: the same: clock when it was sent */
#define CELL_ANSWERED	0x08	/* or word: the same: clock of the acknowledgment */
#define CELL_CALL	0x0C	/* or word: of a frame of the firmware: function called when it is finished, with CELL_USER and the address of CELL_SENT (0 = no answer came) */
#define CELL_DATA	0x10	/* word: address of the data; set to 0 by the acknowledgment of a frame of the firmware */
#define CELL_BYTES	0x14	/* halfword: their length */
#define CELL_FLAGS	0x16	/* byte: bit 0 it has its 802.11 header, bit 1 EAPOL, bit 2 a TCP acknowledgment, bit 6 its data are in the memory of the firmware, bit 7 a frame of the firmware */
#define CELL_COPIES	0x17	/* byte: of a frame sent to each station of a MC2UC group: the copies not finished; 1 in the cell of a copy */
#define CELL_USER	0x18	/* word: given back to the host; in the cell of a copy: the cell of the frame */
#define CELL_TIME	0x1C	/* word: clock when it was queued */

/* --- CAST: a group whose frames are sent to each of its stations (MC2UC_GROUPS, 512 of them); all zero, no code of the firmware fills it --- */
#define CAST_SIZE	0x440	/* size of the record */
#define CAST_BURST	0x00	/* word: how many periods of 1024 us the two levels may hold */
#define CAST_RATE	0x04	/* word: what CAST_LEVEL loses in a period */
#define CAST_RATE_BYTES	0x08	/* word: the same for CAST_LEVEL_BYTES */
#define CAST_TIME	0x0C	/* word: clock of their last decrease */
#define CAST_LEVEL	0x10	/* word: 8 for each frame, less what time took off */
#define CAST_LEVEL_BYTES 0x14	/* word: the bytes, the same way */
#define CAST_FRAMES	0x18	/* word: frames to send that came */
#define CAST_BYTES	0x1C	/* word: their bytes */
#define CAST_REFUSED	0x20	/* word: those above a level */
#define CAST_QUEUED	0x24	/* word: copies that a queue took */
#define CAST_QUEUED_BYTES 0x28	/* word: their bytes */
#define CAST_LOST	0x2C	/* word: copies that a queue refused */
#define CAST_COUNT	0x30	/* byte: number of its queues */
#define CAST_QUEUES	0x34	/* word: the first of them, the others follow */

/* --- TXB: a transmit buffer: where the frame of a slot is in the packet memory (TX_BUFFER_FREE) --- */
#define TXB_SIZE	0x20	/* size of the record */
#define TXB_NEXT	0x00	/* word: next free one */
#define TXB_CLEAR	0x04	/* word: the frame as it is copied from the host (HDR), before the cipher unit */
#define TXB_FRAME	0x08	/* word: the frame behind the cipher unit, the one the MAC sends (HDR) */

/* --- COPY: a copy between the memory of the host and the one of the firmware, a descriptor of the PCIe engine: two rings from the host (POST_RING_LAST_0, _1), one to it (PUSH_LAST) --- */
#define COPY_SIZE	0x20	/* size of the record */
#define COPY_CONTROL	0x00	/* word: bits 0..15 length, bit 16 the source is in the memory of the host, bit 17 the destination is */
#define COPY_FROM	0x04	/* word: source */
#define COPY_TO		0x08	/* word: destination */
#define COPY_NEXT	0x0C	/* word: next one of the ring */
#define COPY_LATER	0x10	/* word: next one posted, in the two rings together (POST_FIRST) */
#define COPY_CALL	0x14	/* word: function called when it is done, 0 = none */
#define COPY_USER	0x18	/* word: its argument */
#define COPY_NUMBER	0x1C	/* word: how many copies with a function were posted, with it */

/* --- HDR: a frame to send in the packet memory: the 802.11 header takes 32 bytes, whatever its kind, and the body follows; struct pcie_dma_data in the driver --- */
#define HDR_SIZE	0x20	/* size of the record */
#define HDR_BYTES	0x00	/* halfword: length of the body; in TXB_CLEAR: bit 15 = the cipher unit has read it, its place can be used again */
#define HDR_CONTROL	0x02	/* halfword: frame control */
#define HDR_DURATION	0x04	/* halfword: */
#define HDR_ADDR1	0x06	/* halfword: receiver address */
#define HDR_ADDR1_1	0x08	/* halfword: the second */
#define HDR_ADDR1_2	0x0A	/* halfword: the third */
#define HDR_ADDR2	0x0C	/* halfword: transmitter address */
#define HDR_ADDR2_1	0x0E	/* halfword: the second */
#define HDR_ADDR2_2	0x10	/* halfword: the third */
#define HDR_ADDR3	0x12	/* halfword: third address */
#define HDR_ADDR3_1	0x14	/* halfword: the second */
#define HDR_ADDR3_2	0x16	/* halfword: the third */
#define HDR_SEQ		0x18	/* halfword: sequence control */
#define HDR_ADDR4	0x1A	/* halfword: fourth address */
#define HDR_ADDR4_1	0x1C	/* halfword: the second */
#define HDR_ADDR4_2	0x1E	/* halfword: the third */

enum {				/* frame control: the kind of the frame, then the flags */
	FC_BAR = 0x84, FC_BLOCK_ACK = 0x94, FC_PS_POLL = 0xA4, FC_RTS = 0xB4, FC_CTS = 0xC4, FC_ACK = 0xD4,
	FC_AUTHENTICATION = 0xB0, FC_ACTION = 0xD0, FC_ACTION_NO_ACK = 0xE0,
	FC_TO_DS = 0x100, FC_FROM_DS = 0x200, FC_MORE_FRAGMENTS = 0x400, FC_RETRY = 0x800, FC_SLEEPS = 0x1000, FC_MORE_DATA = 0x2000, FC_PROTECTED = 0x4000
};

/* --- BAQ: the body of a block ack request, behind its header (HDR) --- */
#define BAQ_SIZE	0x04	/* size of the record */
#define BAQ_CONTROL	0x00	/* halfword: bits 12..15 the traffic class */
#define BAQ_SEQ		0x02	/* halfword: sequence control where the window must begin */

/* --- PRB: the body of a beacon or of a probe response, behind its header --- */
#define PRB_SIZE	0x2E	/* size of the record, for a name of 32 bytes */
#define PRB_STAMP	0x00	/* double: clock of the network, put in by the hardware */
#define PRB_INTERVAL	0x08	/* halfword: beacon interval, units of 1024 us */
#define PRB_CAPABILITY	0x0A	/* halfword: capability information */
#define PRB_NAME_ID	0x0C	/* byte: 0, the element of the name */
#define PRB_NAME_BYTES	0x0D	/* byte: its length */
#define PRB_NAME	0x0E	/* record: the name, 32 bytes at most; the other elements follow it */

/* --- IE: an element of a management frame, as the standard has it --- */
#define IE_SIZE		0x101	/* size of the record, for the longest body */
#define IE_ID		0x00	/* byte: what it is */
#define IE_BYTES	0x01	/* byte: length of its body */
#define IE_BODY		0x02	/* byte: its body */
#define IE_HT_SECOND	0x03	/* or byte: HT operation (0x3D): bits 0..1 place of the second channel, bit 2 wider than 20 MHz */
#define IE_HT_PROTECTION	0x04	/* or byte: HT operation: bits 0..1 protection, bit 2 a station does not know the HT greenfield format */
#define IE_CSA_MODE	0x02	/* or byte: change of channel (0x25): 1 = the stations send nothing until then */
#define IE_CSA_CHANNEL	0x03	/* or byte: the new channel */
#define IE_CSA_LEFT	0x04	/* or byte: beacons before the change */
#define IE_WIDE_WIDTH	0x02	/* or byte: width of the new channel (0xC2): 0 = 20 or 40 MHz, 1 = 80, 2 = 160 */
#define IE_WIDE_CENTRE	0x03	/* or byte: channel number of its middle */
#define IE_WIDE_CENTRE_2	0x04	/* or byte: 0 */
#define IE_LIMIT_COUNT	0x02	/* or byte: highest power (0xC3): bits 0..2 widths given less one, bits 3..5 unit, 0 = 0.5 dBm */
#define IE_LIMIT_20	0x03	/* or byte: the power at 20 MHz */
#define IE_LIMIT_40	0x04	/* or byte: at 40 */
#define IE_LIMIT_80	0x05	/* or byte: at 80 */
#define IE_LIMIT_160	0x06	/* or byte: at 160 */
#define IE_STATIONS	0x02	/* or halfword: BSS load (0x0B): stations associated */
#define IE_LOAD		0x04	/* or byte: share of the time when the channel is busy, out of 255 */
#define IE_ADMISSION	0x05	/* or byte: time left to the stations (BCN_ADMISSION) */
#define IE_ADMISSION_1	0x06	/* or byte: its high byte */
#define IE_OUI		0x02	/* or byte: element of a maker (0xDD): its number, 3 bytes */
#define IE_OUI_TYPE	0x05	/* or byte: then what it is for that maker */
#define IE_OUI_HT_SECOND	0x07	/* or byte: HT operation of the maker BCN_OUI_HT: as IE_HT_SECOND */
#define IE_OUI_HT_PROTECTION	0x08	/* or byte: as IE_HT_PROTECTION */
#define IE_OUI_HT_SECOND_2	0x08	/* or byte: the same of the maker BCN_OUI_HT_2 */
#define IE_OUI_HT_PROTECTION_2	0x09	/* or byte: */

/* --- TIM: the element that tells the stations asleep what is held for them (BCN_TIMS, one for each interface) --- */
#define TIM_SIZE	0x100	/* size of the record */
#define TIM_ID		0x00	/* byte: 5 */
#define TIM_BYTES	0x01	/* byte: length of what follows */
#define TIM_COUNT	0x02	/* byte: beacons before the next DTIM, 0 = this one */
#define TIM_PERIOD	0x03	/* byte: beacons from one DTIM to the next */
#define TIM_CONTROL	0x04	/* byte: bit 0 frames to a group are held, bits 1..7 half the number of the first byte of TIM_MAP */
#define TIM_MAP		0x05	/* byte: the bits of the stations, by association number, without the bytes at both ends that are 0 */

/* --- APB: an interface that sends beacons, as the host describes it (data of the command 0x1101, APB_RECORDS; the driver calls it start_cmd) --- */
#define APB_SIZE	0x13F	/* size of the record */
#define BSS_PARAMS(n)	(APB_RECORDS + APB_SIZE * (n))	/* the one of the interface n */
#define APB_ADDR	0x00	/* halfword: its address, the first of three halfwords */
#define APB_ADDR_1	0x02	/* halfword: the second */
#define APB_ADDR_2	0x04	/* halfword: the third */
#define APB_NAME	0x06	/* byte: the name of the network, 32 bytes, ended by a 0 when it is shorter */
#define APB_TYPE	0x26	/* byte: 1 */
#define APB_INTERVAL	0x27	/* byte: beacon interval, units of 1024 us */
#define APB_INTERVAL_1	0x28	/* byte: its high byte */
#define APB_DTIM_PERIOD	0x29	/* byte: beacons from one DTIM to the next */
#define APB_CF		0x2A	/* record: 8 bytes, not used */
#define APB_PHY		0x32	/* byte: the element (IE) of the channel: 3 = its number, 2 = frequency hopping */
#define APB_PHY_BYTES	0x33	/* byte: its length */
#define APB_CHANNEL	0x34	/* byte: the channel */
#define APB_PROBE_DELAY	0x39	/* record: 2 bytes, not used */
#define APB_CAPABILITY	0x3B	/* byte: capability information: bit 4 ciphered */
#define APB_CAPABILITY_1	0x3C	/* byte: its high byte: bit 0 spectrum management, bit 2 short slots, bit 4 radio measurements */
#define APB_BASIC_RATES	0x3D	/* byte: 14 rates that every station must know, units of 500 kbit/s */
#define APB_RATES	0x4B	/* byte: 14 rates of the interface */
#define APB_WPA		0x59	/* byte: its WPA element (IE), 24 bytes, 0xDD first; else there is none */
#define APB_RSN		0x71	/* byte: its RSN element (IE), 48 bytes, 0x30 first; else there is none */
#define APB_WMM		0xA1	/* byte: its WMM element (IE), 26 bytes, 0xDD first; else there is none */
#define APB_COUNTRY	0xBB	/* record: 125 bytes, not used: see BCN_COUNTRY */

/* --- BEL: the elements the host gives for the beacons and the probe responses of an interface (command 0x0127, BCN_ELEMENTS) --- */
#define BEL_SIZE	0x11F	/* size of the record */
#define BEL_HT_BYTES	0x00	/* byte: length of BEL_HT */
#define BEL_VHT_BYTES	0x01	/* byte: length of BEL_VHT */
#define BEL_MAKER_BYTES	0x02	/* byte: length of BEL_MAKER */
#define BEL_HT		0x03	/* record: 148 bytes: the HT capabilities, then the HT operation and others */
#define BEL_HT_RATES	0x08	/* or word: the MCS of the HT capabilities */
#define BEL_VHT		0x97	/* record: 24 bytes: the VHT capabilities, then the VHT operation */
#define BEL_VHT_RATES	0xA1	/* or byte: the 4 last bytes of the VHT capabilities: map of the MCS it sends, highest rate */
#define BEL_VHT_RATES_1	0xA2	/* or byte: */
#define BEL_VHT_RATES_2	0xA3	/* or byte: */
#define BEL_VHT_RATES_3	0xA4	/* or byte: */
#define BEL_MAKER	0xAF	/* record: 112 bytes: the elements of the makers */

/* --- XEL: an element that the host adds at the end (command 0x1136): one for the beacons (BCN_LAST_ELEMENT), one for the probe responses (BCN_LAST_ELEMENT_PRB) --- */
#define XEL_SIZE	0x4E	/* size of the record; 0xFD for the probe responses */
#define XEL_BYTES	0x00	/* byte: length of XEL_DATA */
#define XEL_BYTES_1	0x01	/* byte: its high byte */
#define XEL_DATA	0x02	/* record: the element (IE) */

/* --- ROB: a buffer for the decrypted copy of a frame that does not go in the memory of the copies (ROF_BUFFER) --- */
#define ROB_SIZE	0x240	/* size of the record */
#define ROB_NEXT	0x00	/* word: next one of RO_BUF_FREE */
#define ROB_CLEAR	0x20	/* record: the header (HDR) and the body */

/* --- RXF: a received frame, as the MAC writes it (RX_BUF_START): what was measured, then the frame laid out as in HDR and its body, over one or several blocks of
 * RXF_SIZE bytes; struct rx_info in the driver --- */
#define RXF_SIZE	0x400	/* size of a block */
#define RXF_STAMP	0x00	/* word: 0xBEEFDCBA written by the MAC, then RX_STAMP when the frame came */
#define RXF_MARKS	0x02	/* or halfword: of the stamp: bit 0 no frame here, the block is skipped; bit 1 the radio was not on the channel of the interfaces */
#define RXF_RSSI	0x0B	/* byte: signal, all antennas together, the opposite of the dBm */
#define RXF_PLCP_LENGTH	0x0C	/* halfword: length given by the signal field: bytes, or us for 11b */
#define RXF_SIG_1	0x14	/* word: first part of the HT or VHT signal field */
#define RXF_SIG_2	0x18	/* word: its second part; bits 24..31 of a legacy frame: its rate, as in the signal field */
#define RXF_WIDTH	0x1C	/* word: bits 16..17: 3 = the second set of the signal offsets is used */
#define RXF_POWER	0x28	/* word: not known, kept with the bits 24..31 of the next three words of the last frame to us (RX_LAST_LEVELS) */
#define RXF_RSSI_AB	0x2C	/* word: signal of the antennas A (bits 12..23) and B (bits 0..11), signed */
#define RXF_RSSI_CD	0x30	/* word: of the antennas C and D */
#define RXF_NOISE_AB	0x34	/* word: noise of the antennas A and B */
#define RXF_START	0x4C	/* word: clock when its PPDU began, the same for all the frames of an A-MPDU */
#define RXF_TIME	0x50	/* word: clock of the frame, given to the host */
#define RXF_FORMAT	0x54	/* byte: bit 0 short preamble (11b), bits 3..5 the format: 0 OFDM, 1 11b, 2 HT, 3 HT greenfield, 4 VHT; bit 6 the FCS is right */
#define RXF_QOS		0x58	/* halfword: QoS control: bits 0..3 traffic class, 5..6 kind of acknowledgment (1 = none), 7 an A-MSDU */
#define RXF_BYTES	0x60	/* halfword: length of the body; bit 15 = the frame was read, the MAC can have its blocks again */
#define RXF_CONTROL	0x62	/* halfword: frame control */
#define RXF_DURATION	0x64	/* halfword: duration, or the AID of a PS-Poll */
#define RXF_ADDR1	0x66	/* halfword: receiver address */
#define RXF_ADDR1_1	0x68	/* halfword: the second */
#define RXF_ADDR1_2	0x6A	/* halfword: the third */
#define RXF_ADDR2	0x6C	/* halfword: transmitter address; an ACK or a CTS has none: its first byte is 0xFF until it is known whom it answers */
#define RXF_ADDR2_1	0x6E	/* halfword: the second */
#define RXF_ADDR2_2	0x70	/* halfword: the third */
#define RXF_ADDR3	0x72	/* halfword: third address */
#define RXF_ADDR3_1	0x74	/* halfword: the second */
#define RXF_ADDR3_2	0x76	/* halfword: the third */
#define RXF_SEQ		0x78	/* halfword: sequence control */
#define RXF_ADDR4	0x7A	/* halfword: fourth address */
#define RXF_BODY	0x80	/* record: the body, with the header of its cipher */
#define RXF_KEY_INDEX	0x83	/* or byte: of a protected frame: bits 6..7 the index of its key, bit 5 the header of the cipher has 8 bytes */
#define RXF_CATEGORY	0x80	/* or byte: of an action frame: its category */
#define RXF_ACTION	0x81	/* or byte: and the action */
#define RXF_ACTION_DATA	0x82	/* or byte: and what follows: the SM power save field, or the 3 bytes of the MIMO control and a sounding report */
#define RXF_BA_CONTROL	0x80	/* or halfword: of a block ack or a request: bits 12..15 traffic class, bit 2 compressed, bit 1 several classes */
#define RXF_BA_SEQ	0x82	/* or halfword: sequence control of its first frame */
#define RXF_BA_MAP	0x84	/* or word: the frames received, 64 bits */
/* the bytes of the blocks of a frame whose body has n bytes */
#define RXF_SPAN(n)	(((n) + RXF_BODY + RXF_SIZE - 1) & 0x7C00)

/* --- PPDU: what the frames of one PPDU have in common, while they are read (RX_PPDUS, a ring of four) --- */
#define PPDU_SIZE	0x20	/* size of the record */
#define PPDU_NEXT	0x00	/* word: next one of the ring */
#define PPDU_PREV	0x04	/* word: the one before; 0 in the fourth, which the stock forgets */
#define PPDU_RECORD	0x08	/* word: the record made of its first good frame for the host (ACR), 0 = none yet */
#define PPDU_BAD	0x0C	/* word: a frame with a wrong FCS, kept to make the record of it if no good one comes */
#define PPDU_START	0x10	/* word: RXF_START of its frames */
#define PPDU_USED	0x14	/* byte: 1 = in use */
#define PPDU_FIRST	0x15	/* byte: 1 = none of its frames has changed the sleep state of its station yet */
#define PPDU_AIR_TIME	0x16	/* halfword: its length, us */
#define PPDU_RATE	0x18	/* halfword: its rate code */

/* --- QUO: what the host asks of the frames that are for no station of ours: the kinds it wants and how many (QUOTA, and the next one in QUOTA_NEXT) --- */
#define QUO_SIZE	0x20	/* size of the record */
#define QUO_DATA	0x00	/* halfword: data frames, a bit for each subtype */
#define QUO_KINDS	0x00	/* or word: the four pairs: data, management, control, others */
#define QUO_DATA_BYTES	0x02	/* halfword: the bytes of them that the host gets */
#define QUO_MANAGEMENT	0x04	/* halfword: management frames, the same way */
#define QUO_MANAGEMENT_BYTES 0x06 /* halfword: */
#define QUO_CONTROL	0x08	/* halfword: control frames */
#define QUO_CONTROL_BYTES 0x0A	/* halfword: */
#define QUO_OTHER	0x0C	/* halfword: the others */
#define QUO_OTHER_BYTES	0x0E	/* halfword: */
#define QUO_PERIOD	0x10	/* word: periods of 1024 us after which what was used is forgotten; times the rate = the limit */
#define QUO_RATE	0x14	/* word: what a period gives back; a frame takes 64 */
#define QUO_STAMP	0x18	/* word: it is for the frames with this stamp and the later ones */
#define QUO_TIME	0x1C	/* word: clock when it was given */

/* --- ROF: a received frame on its way to the host, through the cipher unit and the window of its traffic class (RO_FRAME_FREE, 100 of them) --- */
#define ROF_SIZE	0x40	/* size of the record */
#define ROF_NEXT	0x00	/* word: next one, free or waiting (RO_PENDING) */
#define ROF_WINDOW	0x04	/* word: its window (RXQ) */
#define ROF_FRAME	0x08	/* word: the frame as it came (RXF) */
#define ROF_CLEAR	0x0C	/* word: the frame behind the cipher unit (HDR) */
#define ROF_KEY		0x10	/* word: its key (KEYR), 0 = none */
#define ROF_CTRL	0x14	/* word: RXD_CTRL of what the host gets */
#define ROF_BYTES_MAX	0x18	/* halfword: the bytes of it that the host gets at most */
#define ROF_FORM	0x1A	/* byte: what the host gets: the RXF and the frame, an Ethernet frame, an Ethernet frame for each part of the A-MSDU, the news that the station is
				 * deleted, or nothing (FORM_*) */
#define ROF_SPECIAL	0x1B	/* byte: SPECIAL_BAR = a block ack request: it moves the window; SPECIAL_BUFFER = the frame is in ROF_BUFFER; 0 = neither */
#define ROF_STA		0x1C	/* word: station of a block ack request, of a deletion, or whose TKIP key is used */
#define ROF_BUFFER	0x20	/* word: memory to give back at the end, 0 = none */
#define ROF_CALL	0x24	/* word: function that takes it back, for SPECIAL_BUFFER */

enum {				/* ROF_FORM */
	FORM_FRAME, FORM_ETHERNET, FORM_AMSDU, FORM_DELETED, FORM_NOTHING
};
enum {				/* ROF_SPECIAL */
	SPECIAL_BAR = 1, SPECIAL_BUFFER
};

/* --- RXD: a frame, or a part of an A-MSDU, given to the host (RO_DESC_FREE, 0x4000 of them) --- */
#define RXD_SIZE	0x20	/* size of the record */
#define RXD_NEXT	0x00	/* word: next one that waits for a frame before it (RO_WAIT, the oldest first) */
#define RXD_PREV	0x04	/* word: the one before */
#define RXD_OUT		0x08	/* word: next one to give to the host (RO_OUT_FIRST), next part of the A-MSDU, or next free one */
#define RXD_WINDOW	0x0C	/* word: its window (RXQ) */
#define RXD_USER	0x10	/* word: the word the host gave with the buffer; this word and the next two are struct rx_ring_done in the driver */
#define RXD_TIME	0x14	/* word: RXF_TIME */
#define RXD_CTRL	0x18	/* word: bits 0..4 what it is (CASE_*), 5..13 number of the station (STA_*), 14..17 traffic class, 18..21 cipher (9 = no key for it), 31 it was cut */
enum {				/* RXRING_CASE_* in the driver */
	CASE_DATA,		/* data of a station, an Ethernet frame */
	CASE_BAD_AMSDU,		/* what is left of an A-MSDU behind a wrong header */
	CASE_NO_WINDOW,		/* data of a traffic class without a window */
	CASE_NOT_READY,		/* a fragment, or data whose protection or direction is not the one of the station */
	CASE_GROUP,		/* data to a group address that we receive (RXG) */
	CASE_BAD_STA,		/* not used */
	CASE_BAD_MIC,		/* could not be decrypted */
	CASE_BAD_PN,		/* its packet number is not above the last one: a replay */
	CASE_MANAGEMENT,	/* a management frame */
	CASE_OTHER,		/* asked for by the quota */
	CASE_DELETED,		/* no frame: the station is deleted, nothing of it is left in the firmware */
	CASE_NOTHING		/* no frame: a buffer given back */
};
enum {
	STA_FROM_DS = 0x1FE << 5,	/* in the place of the number of the station: a frame to a group sent by our AP */
	STA_UNKNOWN = 0x1FF << 5
};

/* --- RXQ: the window of a traffic class of a station: puts the frames of a block ack session in order and refuses the replayed ones (UNIT_BLOCKS).  Bit 63 of the
 * three maps is the first place of the window --- */
#define RXQ_SIZE	0x460	/* size of the record */
#define RXQ_PARKED	0x00	/* double: map of the places whose frames wait for one before them */
#define RXQ_RECEIVED	0x08	/* double: map of the places whose frame came */
#define RXQ_PN_MAP	0x10	/* double: map of the places whose packet number was not kept yet in RXQ_PN */
#define RXQ_START	0x18	/* halfword: sequence control of its first place */
#define RXQ_LAST_SEQ	0x1A	/* halfword: sequence control of the last frame, to know a repeated one */
#define RXQ_PNS	0x1C	/* or word: the packet numbers of the four keys, 8 bytes each: RXQ_PN and RXQ_PN_HIGH of the first one */
#define RXQ_PN		0x1C	/* halfword: last packet number for the key of index 0, its low part; 8 bytes for each of the four */
#define RXQ_PN_HIGH	0x1E	/* word: and its upper part */
#define RXQ_PN_KEY	0x3C	/* byte: index of the key of the packet numbers of RXQ_PN_MAP */
#define RXQ_FLAGS	0x3D	/* byte: WINDOW_* */
#define RXQ_TID		0x3E	/* byte: its traffic class */
#define RXQ_PLACES	0x44	/* record: its 64 places (RXP), the one of a frame is given by the 6 low bits of its sequence number */
enum {				/* RXQ_FLAGS */
	WINDOW_WAITS = 1,	/* a frame waits for those before it: a block ack session is open */
	WINDOW_CHECKS_PN = 2,	/* the packet numbers must go up */
	WINDOW_FOLLOWED = 4,	/* the maps are kept and the window moves */
	WINDOW_TRIGGERS = 8	/* a frame of this class starts a service period (U-APSD) */
};

/* --- RXP: a place of a window: the frames given to the host for one MPDU --- */
#define RXP_SIZE	0x10	/* size of the record */
#define RXP_FIRST	0x00	/* word: the first one (RXD) */
#define RXP_LAST	0x04	/* word: the last one */
#define RXP_COUNT	0x08	/* halfword: how many */
#define RXP_PN		0x0A	/* halfword: packet number of the MPDU, its low part */
#define RXP_PN_HIGH	0x0C	/* word: its upper part */

/* --- RXG: a group address whose data frames would be received under a number of their own (in the hash table; there is one, 01:0B:85:00:00:00). os_rx_task asks for it with
 * os_hash_find_exact, which never finds a group: they are received as the others --- */
#define RXG_SIZE	0x18	/* size of the record */
#define RXG_ADDR	0x00	/* halfword: the address */
#define RXG_ADDR_1	0x02	/* halfword: the second */
#define RXG_ADDR_2	0x04	/* halfword: the third */
#define RXG_NUMBER	0x06	/* halfword: given to the host in the place of the number of the station */
#define RXG_KEYS	0x08	/* word: its keys (KEYR), one for each index */

/* --- HNODE: an entry of the hash table of the addresses (HASH_BUCKETS, HASH_FREE) --- */
#define HNODE_SIZE	0x10	/* size of the record */
#define HNODE_NEXT	0x00	/* word: next one with the same hash, or next free one */
#define HNODE_VALUE	0x04	/* word: what the address leads to: a station, or a group address (RXG) */
#define HNODE_ADDR	0x08	/* halfword: the address */
#define HNODE_ADDR_1	0x0A	/* halfword: the second */
#define HNODE_ADDR_2	0x0C	/* halfword: the third */
#define HNODE_KIND	0x0E	/* byte: 1 a station, 2 a group address */

/* --- ACN: what the accounting records have in common. The host reads them in the order of the ring; the struct acnt_* of the driver have the same layout. The codes:
 * 0 not filled yet, 1 nothing up to the next 4 KB page, 3 a unit sent (ACT), 4 a PPDU received (ACR), 5 a queue emptied (ACD), 6 the receiver starts again, 7 the
 * transmitter starts again, 8 the step of os_tx_quota_step, 10 the verdict on a rate (ACV), 11 a block ack (ACA), 12 a sounding report (ACB) --- */
#define ACN_SIZE	0x0C	/* size of the largest without a layout of its own */
#define ACN_CODE	0x00	/* halfword: written last: the record is complete */
#define ACN_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACN_DETAIL	0x03	/* byte: 7: the queue number reached; 8: the step, bit 7 = it is the first one */
#define ACN_TIME	0x04	/* word: clock */
#define ACN_VALUE	0x08	/* word: 6: the new time of the clock */

/* --- ACT: what the host gets of each unit given to the transmitter; struct acnt_tx_s in the driver --- */
#define ACT_SIZE	0xA8	/* size of the record; up to 0x100 bytes of the body follow */
#define ACT_CODE	0x00	/* halfword: 3, written last */
#define ACT_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACT_HWQ		0x03	/* byte: number of its hardware queue */
#define ACT_TIME	0x04	/* word: clock */
#define ACT_MAP		0x08	/* double: its MPDUs: bit n = n sequence numbers after the first one */
#define ACT_MAP_HIGH	0x0C	/* or word: the second half */
#define ACT_AIR_TIME	0x10	/* halfword: its length, us */
#define ACT_FRAMES	0x12	/* halfword: frames of the host in it */
#define ACT_TXQ		0x14	/* halfword: number of its queue */
#define ACT_WAITED	0x16	/* halfword: how long its oldest frame waited, in 128 us, 0xFFFF at most; 0 for a frame built here */
#define ACT_RATE	0x18	/* halfword: its rate code (RTE_CODE), 0x2000 = short guard interval */
#define ACT_PROTECTION	0x1A	/* halfword: the one of the RTS or of the CTS to self, 0xFFFF = none */
#define ACT_RATE_ENTRY	0x1C	/* byte: STN_RATE_ENTRY */
#define ACT_MU		0x1D	/* byte: 1 = it is part of a MU transmission */
#define ACT_CLEARED_1E	0x1E	/* byte: 0 */
#define ACT_TRIES	0x1F	/* byte: tries of its first slot that failed before */
#define ACT_MPDUS	0x20	/* word: its MPDUs */
#define ACT_DESCRIPTOR	0x24	/* record: its first descriptor (MACD) */
#define ACT_FRAME	0x88	/* record: its first frame (HDR), then the start of the body */

/* --- ACD: what the host gets of the frames thrown away with their queue --- */
#define ACD_SIZE	0x10	/* size of the record */
#define ACD_CODE	0x00	/* halfword: 5, written last */
#define ACD_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACD_DETAIL	0x03	/* byte: TXQ_REAP, why it was emptied */
#define ACD_TIME	0x04	/* word: clock */
#define ACD_FRAMES	0x08	/* word: how many frames */
#define ACD_TXQ		0x0C	/* halfword: number of the queue */
#define ACD_CLEARED_E	0x0E	/* halfword: 0 */

/* --- ACV: what the host gets of each verdict on a rate; struct acnt_ra_s in the driver --- */
#define ACV_SIZE	0x14	/* size of the record */
#define ACV_CODE	0x00	/* halfword: 10 */
#define ACV_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACV_FAILED	0x03	/* byte: MPDUs that failed, out of 100 */
#define ACV_TIME	0x04	/* word: clock */
#define ACV_STATION	0x08	/* halfword: the station number */
#define ACV_MU		0x0A	/* byte: 1 = a rate in a group */
#define ACV_NUMBER	0x0B	/* byte: index of the rate in RCT_RATES, 0xFF = RATE_FIXED */
#define ACV_RATE	0x0C	/* word: its rate word (RTE_WORD) */
#define ACV_TRIES	0x10	/* word: MPDUs sent, those that count for the verdict */

/* --- ACA: what the host gets of each block ack, come or not; struct acnt_ba_s in the driver --- */
#define ACA_SIZE	0x10	/* size of the record */
#define ACA_CODE	0x00	/* halfword: 11 */
#define ACA_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACA_FAILED	0x03	/* byte: MPDUs that it does not acknowledge */
#define ACA_TIME	0x04	/* word: clock */
#define ACA_STATION	0x08	/* halfword: the station number */
#define ACA_NONE	0x0A	/* byte: 1 = it did not come */
#define ACA_MPDUS	0x0B	/* byte: MPDUs that it was to acknowledge */
#define ACA_MU		0x0C	/* byte: 1 = for a unit of a MU transmission */

/* --- TXL: an entry of TX_LIMITS: above the high ones a frame is refused, below the low ones it is taken, between them chance decides (os_frame_queue) --- */
#define TXL_SIZE	0x10	/* size of the record */
#define TXL_FRAMES_LOW	0x00	/* word: frames held */
#define TXL_FRAMES_HIGH	0x04	/* word */
#define TXL_WORDS_LOW	0x08	/* word: their length */
#define TXL_WORDS_HIGH	0x0C	/* word */
#define TXL_ENTRY(t, n)	((t) + TXL_SIZE * (n))	/* the entry n of the table t: 0 to 7 the queues of a station, by priority, 8 to 15 those of a group address, 16 no limit */

/* --- ACR: what the host gets of each PPDU, in the ring of the accounting records; struct acnt_rx_s in the driver --- */
#define ACR_SIZE	0x94	/* size of the record; up to 0x100 bytes of the body follow */
#define ACR_CODE	0x00	/* halfword: 4, written last: the record is complete */
#define ACR_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACR_FLAGS	0x03	/* byte: bit 0 a frame repeated or 64 frames away from the first one, bit 1 a frame with a wrong FCS */
#define ACR_TIME	0x04	/* word: clock */
#define ACR_MAP		0x08	/* double: its good frames: bit n = n frames after the first one */
#define ACR_AIR_TIME	0x10	/* halfword: its length, us */
#define ACR_RATE	0x12	/* halfword: its rate code (RATECODE_* in the driver) */
#define ACR_FRAME	0x14	/* record: the RXF of its first good frame */

/* --- ACB: what the host gets of a sounding report, in the same ring; struct acnt_bf_mimo_ctrl_s in the driver --- */
#define ACB_SIZE	0x20	/* size of the record */
#define ACB_CODE	0x00	/* halfword: 12, written last */
#define ACB_WORDS	0x02	/* byte: its length, in words of 4 bytes */
#define ACB_MU		0x03	/* byte: 1 = for a MU group */
#define ACB_TIME	0x04	/* word: clock */
#define ACB_ADDR	0x08	/* halfword: the station that made it */
#define ACB_ADDR_1	0x0A	/* halfword: the second */
#define ACB_ADDR_2	0x0C	/* halfword: the third */
#define ACB_CONTROL	0x10	/* word: the 3 bytes of its MIMO control */
#define ACB_REPORT	0x18	/* record: its first 8 bytes */

/* --- BFS: the MU group sounded last, whose reports are awaited (BF_STATIONS) --- */
#define BFS_SIZE	0x28	/* size of the record */
#define BFS_PORT	0x00	/* byte: number of its port + 1 */
#define BFS_CAME	0x01	/* byte: the reports that came, a bit for each station */
#define BFS_COUNT	0x02	/* byte: how many are awaited */
#define BFS_ADDR	0x03	/* halfword: address of the first station; the ones of the two others follow it, 6 bytes each */
#define BFS_ADDR_1	0x05	/* halfword: the second */
#define BFS_ADDR_2	0x07	/* halfword: the third */
#define BFS_CLEARED	0x15	/* halfword: set to 0; its first byte: 1 = the matrices are scaled by the second one / 256 */
#define BFS_REPORTS	0x18	/* word: the report of the first station, those of the two others follow */
#define BFS_ANGLES	0x24	/* word: the memory where their angles are read (BF_ANGLES) */

/* --- KEYR: a key of the cipher unit (KEY_TABLE): the bytes of the key are in KEY_MEMORY, in the place of the same number --- */
#define KEYR_SIZE	0x20	/* size of the record */
#define KEYR_NUMBER	0x00	/* halfword: its number, its place in KEY_MEMORY */
#define KEYR_PN_LOW	0x02	/* halfword: packet number of the last frame encrypted with it */
#define KEYR_PN_HIGH	0x04	/* word: its upper part */
#define KEYR_CIPHER	0x08	/* byte: 0 none, 1 WEP 40 bits, 2 WEP 104 bits, 3 TKIP, 4 CCMP, 5 CCMP 256 bits, 6 WAPI, 7 GCMP, 8 GCMP 256 bits, 9 another one: not supported */
#define KEYR_PRIORITY	0x09	/* byte: not 0 = the management frames have the priority 0xFF in the nonce, not 0x10.  No code writes it */

/* --- ECUD: a frame given to the cipher unit, a descriptor of its two rings (ECU_TX_RING, ECU_RX_RING) --- */
#define ECUD_SIZE	0x1C	/* size of the record */
#define ECUD_COMMAND	0x00	/* word: bit 28 encrypt (0 = decrypt), bits 16..27 the algorithm (0x032 = copy the frame as it is), bits 0..7 bytes its header takes in the packet memory */
#define ECUD_FROM	0x04	/* word: the frame (HDR) */
#define ECUD_TO		0x08	/* word: where the result goes */
#define ECUD_KEY	0x0C	/* word: bits 0..14 KEYR_NUMBER, bit 15 a key of 256 bits, bits 16..23 bytes of the header of the cipher in the frame */
#define ECUD_AAD	0x14	/* word: what the MIC covers: bits 0..15 the frame control under this mask, bits 16..19 the traffic class */
#define ECUD_NONCE	0x18	/* word: bits 0..7 the priority in the nonce, 8..15 its flags (0x59 = MIC of 8 bytes, 0x79 = 16), bits 16..31 mask of the sequence control for the MIC */

/* --- NOTE: what became of a unit, for the choice of the rate (REQ_FREE, 32 of them) --- */
#define NOTE_SIZE	0x20	/* size of the record */
#define NOTE_NEXT	0x00	/* word: next one, free or finished (REQ_DONE_FIRST) */
#define NOTE_STA	0x04	/* word: the station */
#define NOTE_RATE	0x08	/* word: the rate record of the unit */
#define NOTE_PROTECTION	0x0C	/* word: the one of the RTS or of the CTS to self, 0 = none */
#define NOTE_TIME	0x10	/* word: clock when it was started */
#define NOTE_CONTROL	0x14	/* halfword: frame control of its first frame */
#define NOTE_AIR_FLAGS	0x16	/* halfword: TXQ_AIR_FLAGS at the end */
#define NOTE_TRIES	0x18	/* byte: tries of its first slot that failed before */
#define NOTE_MPDUS	0x19	/* byte: its MPDUs */
#define NOTE_FAILED	0x1A	/* byte: those that were not acknowledged */
#define NOTE_SILENT	0xFF	/* in NOTE_FAILED, step sil1: no answer came, all are lost (64 MPDUs at most: no other count is that high) */
#define NOTE_RSSI	0x1B	/* byte: signal of the answer, signed, dBm; 0x80 = none came */
#define NOTE_MU		0x1C	/* byte: 1 = it was part of a MU transmission */
#define NOTE_MU_MPDUS	0x1D	/* byte: NOTE_MPDUS for the rate of the station in its group */
#define NOTE_MU_FAILED	0x1E	/* byte: NOTE_FAILED for it */

/* --- ASSOC: a station as the host declared it (STA_RECORDS, by station number) --- */
#define ASSOC_SIZE	0x6C	/* size of the record */
#define ASSOC_STATE	0x00	/* byte: 8 = the station is there, 0 = the place is free */
#define ASSOC_ID	0x02	/* halfword: the station number given by the host */
#define ASSOC_AID	0x04	/* halfword: its association number, 0 or 0xFFFF = none */
#define ASSOC_HT	0x06	/* byte: 4 = it has HT rates, else 0 */
#define ASSOC_NUMBER	0x08	/* halfword: number of the place */
#define ASSOC_ONE_STREAM 0x0A	/* byte: 1 = it listens with one chain to save power: its rates have one spatial stream */
#define ASSOC_PEER	0x0B	/* record: what the host said of it (PEER) */
#define ASSOC_STA	0x34	/* word: its station (STN), 0 = none */
#define ASSOC_FILTER	0x38	/* word: kind of its entry in the address table of the MAC (os_cam_add), 5 = none */
#define ASSOC_HT_ELEMENT 0x3C	/* record: its HT capabilities element, 28 bytes; the driver sends none */
#define ASSOC_VHT_ELEMENT 0x58	/* record: its VHT capabilities element, 14 bytes; the driver sends none */
#define ASSOC_VHT_MU	0x5C	/* or byte: the third byte of these capabilities: bit 4 = it can be in a MU group */
#define ASSOC_BSS	0x66	/* byte: number of its interface */
#define ASSOC_RATE	0x68	/* word: its rate word when RATE_MODE is 4 */

/* --- PEER: what the host says of a station (ASSOC_PEER, and the command that declares it); struct peer_info_sc4 in the driver --- */
#define PEER_SIZE	0x27	/* size of the record */
#define PEER_RATES	0x00	/* word: map of its legacy rates: bits 0..4 = 1, 2, 5.5, 11 and 22 Mbit/s, bits 5..12 = 6 to 54 Mbit/s */
#define PEER_RATES_1	0x01	/* or byte: the second byte */
#define PEER_HT_RATES	0x04	/* word: map of its HT rates, MCS 0 to 31 */
#define PEER_HT_RATES_1	0x05	/* or word: from the second byte on */
#define PEER_CAPS	0x08	/* halfword: its capabilities: bit 5 = short preamble */
#define PEER_HT_CAPS	0x0A	/* byte: its HT capabilities: bit 0 LDPC, 1 40 MHz, 2..3 how it saves power (0 = it listens with one chain, 3 = with all), 5 and 6 short guard interval at 20
				 * and 40 MHz */
#define PEER_HT_CAPS_1	0x0B	/* byte: the second byte: bits 0..1 STBC, bit 3 A-MSDUs of 7935 bytes, not 3839 */
#define PEER_HT_BEAMFORMING 0x14 /* word: its HT beamforming capabilities: bit 3 = it receives a sounding */
#define PEER_VHT_RATES	0x18	/* word: the VHT rates it receives, two bits for each number of streams from 1 to 8: 0 = up to MCS 7, 1 = 8, 2 = 9, 3 = none */
#define PEER_VHT_RATES_1 0x19	/* or word: from the second byte on */
#define PEER_VHT_RATES_2 0x1A	/* or byte: the third */
#define PEER_VHT_RATES_3 0x1B	/* or byte: the fourth */
#define PEER_VHT_CAPS	0x1C	/* word: its VHT capabilities, 0 = none: bits 0..1 bytes of an MPDU (0 = 3895, 1 = 7991, 2 = 11454), 4 LDPC, 5 and 6 short guard interval at 80 and 160 MHz,
				 * 8..10 STBC, 12 it answers a sounding, 13..15 with so many streams, less one, 20 it can be in a MU group */
#define PEER_VHT_CAPS_1	0x1D	/* or byte: the second byte */
#define PEER_VHT_CAPS_2	0x1E	/* or byte: the third */
#define PEER_VHT_CAPS_3	0x1F	/* or byte: the fourth */
#define PEER_WIDTH	0x20	/* byte: widest channel it receives: 0 = 20 MHz, 1 = 40, 2 = 80, 3 = 160 */
#define PEER_SIGNAL	0x26	/* byte: its signal when it associated, in -dBm: from 70 on it starts lower in its rates; the driver leaves it at 0 */

/* --- RTE: a rate the MAC can send at, with what is needed to work out how long a frame lasts (RATES_LEGACY, RATES_HT, RATES_VHT); os_rate_entry finds the entry of a rate word --- */
#define RTE_SIZE	0x20	/* size of the record */
#define RTE_WORD	0x00	/* word: the rate word: bits 0..1 kind (0 legacy, 1 HT, 2 VHT), 2 STBC, 4..5 width (0 = 20 MHz, 1 = 40, 2 = 80, 3 = 160), 6 short guard interval, 8..14 the rate:
				 * number of a legacy one, HT MCS, or VHT MCS and, in bits 12..13, streams - 1; 15 short preamble, 16..21 its number in the power tables, 22 LDPC, 23 beamforming,
				 * 24..27 the chains */
#define RTE_CONTROL	0x04	/* word: what it adds to MACD_CONTROL */
#define RTE_SYMBOLS	0x08	/* word: symbols that a bit takes, times 2 to the power 35 */
#define RTE_TAIL	0x0C	/* word: symbols that the service field and the tail bits take, times 2 to the power 32 */
#define RTE_BITS	0x10	/* word: bits of a symbol, times 2 to the power 17 */
#define RTE_TAIL_BITS	0x14	/* word: service field and tail bits, times 2 to the power 17 */
#define RTE_SPEED	0x18	/* halfword: in units of 500 kbit/s */
#define RTE_PREAMBLE	0x1A	/* byte: microseconds before the data; from 0x60 on it is a DSSS or CCK rate, whose symbol is one microsecond and not four */
#define RTE_ANSWER	0x1B	/* byte: number in RATES_LEGACY of the rate of the control frames that go with it */
#define RTE_CODE	0x1C	/* halfword: the rate as the reports give it to the host: bits 14..15 kind, 11 STBC, 10 beamforming, 8..9 streams - 1, 4..7 MCS or number, 2..3 width, 1 LDPC,
				 * 0 short guard interval */

/* --- RCT: the choice of the rate of a station (RATE_RECORDS): two records for each, for the units sent to it alone, then for those it gets in a MU group.  A trial goes on: the rate in
 * use, then the one below or above for a while; os_rate_step keeps the best --- */
#define RCT_SIZE	0x264	/* size of the record */
#define RCT_STATION	0x00	/* word: the station number */
#define RCT_TRIES_ALL	0x04	/* word: counted as RCT_TRIES, nothing reads it */
#define RCT_TRIES	0x08	/* word: MPDUs sent since the last verdict */
#define RCT_FAILED	0x0C	/* word: those that were not acknowledged */
#define RCT_CLEARED_10	0x10	/* word: only cleared */
#define RCT_SILENCE	RCT_CLEARED_10	/* the same word, step sil1: units since the last verdict (bits 24..31, 255 at most), those without an answer (16..23), their MPDUs that RCT_FAILED leaves out (0..15) */
#define SILENCE_UNITS(w)	((w) >> 24)
#define SILENCE_LOST_UNITS(w)	((w) >> 16 & 0xFF)
#define SILENCE_MPDUS(w)	((w) & 0xFFFF)
#define RCT_CLEARED_14	0x14	/* word: only cleared */
#define RCT_TRIES_OUT	0x18	/* word: tries to leave out when RCT_SESSIONS is not 0; nothing counts them, it stays at 0 */
#define RCT_USED	0x1C	/* word: MPDUs sent since the rates were given to the queues */
#define RCT_VERDICT_MS	0x20	/* word: milliseconds since the last verdict */
#define RCT_RATE_MS	0x24	/* word: milliseconds since the rates were given to the queues */
#define RCT_WAIT_MS	0x28	/* word: milliseconds to keep a good rate before the one above is tried */
#define RCT_INDEX	0x2C	/* word: index in RCT_RATES of its rate */
#define RCT_TRIAL	0x30	/* word: index of the one in the queues, the one on trial */
#define RCT_RESULTS	0x34	/* record: result of each state of the trial (RCS), 12 bytes each */
#define RCT_LAST	0x58	/* word: index of its best rate, 0xFF = it has none */
#define RCT_VERDICTS	0x5C	/* word: verdicts since the trial began */
#define RCT_STATE	0x60	/* word: 0 the rate in use, 1 the one below is tried, 2 the one above */
#define RCT_CLEARED_64	0x64	/* word: only cleared */
#define RCT_RATES	0x68	/* record: its rates (RCE), the slowest first, 58 at most */
#define RCT_CLEARED_238	0x238	/* word: only cleared */
#define RCT_LOWEST	0x23C	/* byte: index of its slowest rate; the four next bytes: of those made for a signal of -40, -50, -60 and -70 dBm, nothing reads them */
#define RCT_CLEARED_241	0x241	/* byte: only cleared */
#define RCT_SESSIONS	0x242	/* byte: its block ack sessions, a bit for each number of queue given by the host */
#define RCT_HT_FIRST	0x243	/* byte: index of its first HT rate, 0xFF = none; nothing reads it, nor the two next */
#define RCT_HT_INDEX	0x244	/* word: the same */
#define RCT_VHT_INDEX	0x248	/* word: the same for its VHT rates */
#define RCT_STEPS_DOWN	0x24C	/* word: rates to go down in the list of the queues to find the one that bounds an MPDU (STN_RATE): it grows with the failures */
#define RCT_SILENT	0x250	/* word: units in a row of which nothing was acknowledged */
#define RCT_CLEARED_254	0x254	/* word: only cleared */
#define RCT_MU		0x258	/* byte: 1 = the record of its rates in a group */
#define RCT_MEMBERS	0x259	/* byte: stations of that group, 2 or 3 */
#define RCT_MU_INDEX	0x25C	/* word: index of the slowest rate that keeps it in a group (RATE_MU_MCS) */
#define RCT_MU_LOW_MS	0x260	/* word: milliseconds it has been out of its group for a rate too low */
#define RCT_IN(t, n)	((t) + 0x4CC * (n))	/* the first record of the station n in the table t (RATE_RECORDS) */
#define RCT_OF(n)	RCT_IN(R32(RATE_RECORDS), n)	/* the first record of the station n; the second is at + RCT_SIZE, and a word that is only cleared follows it */
#define RCT_RATE(r, i)	((r) + RCT_RATES + 8 * (i))	/* the rate i (RCE) of the record r */
#define RCT_RESULT(r, s) ((r) + RCT_RESULTS + 12 * (s))	/* the result (RCS) of the state s */

/* --- RCS: what a rate gave during a trial --- */
#define RCS_SIZE	0x0C	/* size of the record */
#define RCS_INDEX	0x00	/* word: its index in RCT_RATES */
#define RCS_FAILED	0x04	/* word: failures out of 100 */

/* --- RCE: a rate, in the table of a station (RCT_RATES) or in the lists given to the queues (RATE_LISTS, 16 for each station: 8 for the units sent to it alone, from the first tries to the
 * last, and 8 for its MU group) --- */
#define RCE_SIZE	0x08	/* size of the record */
#define RCE_WORD	0x00	/* word: its rate word (RTE_WORD) */
#define RCE_CHAINS	0x03	/* or byte: the chains of this word */
#define RCE_NUMBER	0x04	/* word: bits 0..7 its index in RCT_RATES, bits 16..19 tries (in a list) */

/* EDC: the access of a queue to the channel (802.11 EDCA) */
#define EDC_SIZE	0x10	/* size of the record */
#define EDC_CW_MIN	0x00	/* word: shortest window, slots */
#define EDC_CW_MAX	0x04	/* word: longest one */
#define EDC_AIFSN	0x08	/* word: slots of wait before it */
#define EDC_TXOP	0x0C	/* word: longest burst, units of 32 us */

/* EDP: the same as the start data give it (BSS_START + 0x5C, from + 4 on) */
#define EDP_SIZE	0x0C	/* size of the record */
#define EDP_CW_MIN	0x00	/* halfword: shortest window, slots */
#define EDP_AIFSN	0x02	/* halfword: slots of wait before it */
#define EDP_CW_MAX	0x04	/* halfword: longest one */
#define EDP_TXOP	0x08	/* halfword: longest burst, us */

/* BSR: the start of the radio: the data at BSS_START + 0x90; the values in brackets are those of the stock */
#define BSR_SIZE	0x74	/* size of the record */
#define BSR_ADDR	0x04	/* record: 6 bytes: our address */
#define BSR_A		0x0A	/* byte: (0xFF) */
#define BSR_B		0x0B	/* byte: (0) */
#define BSR_TABLE	0x0C	/* record: 16 bytes: (16 to 1) */
#define BSR_RATES	0x1C	/* record: 12 bytes: CFG_RATES (6 to 54 Mbit/s, all basic) */
#define BSR_28		0x28	/* halfword: (0x66) */
#define BSR_2C		0x2C	/* byte: (1) */
#define BSR_AID		0x2E	/* halfword: (0x92A) */
#define BSR_RX_ANTENNAS	0x30	/* halfword: RX_ANTENNAS (4 of them) */
#define BSR_TX_ANTENNAS	0x32	/* halfword: TX_ANTENNAS (4 of them) */
#define BSR_OFDM_ANTENNAS	0x38	/* word: CFG_OFDM_ANTENNAS (the fourth one alone, for every rate) */
#define BSR_3C		0x3C	/* word: (0xEEEEEEEE) */
#define BSR_40		0x40	/* word: (0xEEEEEEEE) */
#define BSR_KM		0x44	/* halfword: distance of the farthest station, km (0) */
#define BSR_LONG_PREAMBLE	0x46	/* byte: CFG_LONG_PREAMBLE_WANTED (0) */
#define BSR_47		0x47	/* byte: (0) */
#define BSR_NOISE_FIXED	0x48	/* byte: CFG_NOISE_FIXED (0) */
#define BSR_4A		0x4A	/* byte: (0) */
#define BSR_HT_CAPS	0x4B	/* record: 28 bytes: the element (IE) HT capabilities */
#define BSR_73		0x73	/* byte: (0) */

/* VIS: a request for a visit of another channel, from the host (56 bytes from VIS_TAG on) or from os_visit_own */
#define VIS_SIZE	0x44	/* size of the record */
#define VIS_NEXT	0x00	/* word: the next one of its queue, or of OFFCHAN_FREE */
#define VIS_PREVIOUS	0x04	/* word */
#define VIS_TAG		0x0C	/* word: given back to the host with VIS_STEP: 2 when the visit begins, 1 or 0 at its end */
#define VIS_FROM_HOST	0x0C	/* or record: the 56 bytes of the host */
#define VIS_CHANNEL	0x10	/* word: the channel */
#define VIS_MS		0x1C	/* word: how long, ms */
#define VIS_WIDTH	0x20	/* word: its width, as CFG_WIDTH */
#define VIS_KIND	0x29	/* byte: 0 = stay there for VIS_MS, 1 = send VIS_FRAME, 2 = spectral measure on the channel of the interfaces */
#define VIS_QUEUE	0x2A	/* byte: its priority, 0 to 5: one of OFFCHAN_QUEUES */
#define VIS_STEP	0x2B	/* byte: 4 = not begun, 5 = about to begin, 2 = there, 1 = over, 0 = given up */
#define VIS_FRAME	0x2C	/* record: the frame to send (HTX), with its 802.11 header; its end is over that of the record: nobody uses it */

/* VRG: the rings shared with the host for the visits: the requests, 32 of 56 bytes, and the answers, 128 of 8 (VIS_TAG, VIS_STEP) */
#define VRG_SIZE	0x24	/* size of the record */
#define VRG_REQUESTS	0x00	/* word: address of the requests, in the memory of the host */
#define VRG_ANSWERS	0x04	/* word: address of the answers */
#define VRG_READ_DONE	0x0C	/* word: VRG_READ as the host sees it */
#define VRG_INDEX	0x18	/* word: address of two words: index of the next answer, ours, then the one of the host */
#define VRG_READ	0x1C	/* word: index of the next request to read */
#define VRG_ON		0x20	/* word: 1 = the host has given the rings (os_visit_rings_set) */

/* LST: a list of records whose words 0 and 4 are the links */
#define LST_SIZE	0x0C	/* size of the record */
#define LST_FIRST	0x00	/* word */
#define LST_LAST	0x04	/* word */
#define LST_COUNT	0x08	/* word */

/* VQU: one of OFFCHAN_QUEUES, whose record 0 begins 4 bytes after the block */
#define VQU_SIZE	0x0C	/* size of the record */
#define VQU_COUNT	0x00	/* word */
#define VQU_FIRST	0x04	/* word */
#define VQU_LAST	0x08	/* word */

/* RNG: a ring of records in our memory: that of the frames heard during a measure (MEASURE_RING) */
#define RNG_SIZE	0x1C	/* size of the record */
#define RNG_START	0x00	/* word: its first record (HRD) */
#define RNG_END		0x04	/* word: its end */
#define RNG_WRITE	0x08	/* word: where the next one goes */
#define RNG_READ	0x0C	/* word: the next one to read; the ring is empty when it is RNG_WRITE */
#define RNG_COUNT	0x10	/* word: records read */
#define RNG_CLEARED_14	0x14	/* word: 0 */
#define RNG_BUSY	0x18	/* word: 1 = os_stations_heard reads it */

/* HRD: a frame heard during a measure */
#define HRD_SIZE	0x14	/* size of the record */
#define HRD_ADDR	0x00	/* record: 6 bytes: who sent it */
#define HRD_ADDR_5	0x05	/* or byte: the last one: the place where HST is looked for first */
#define HRD_BSSID	0x06	/* word: its BSSID */
#define HRD_BSSID_2	0x0A	/* halfword: its end */
#define HRD_RSSI	0x0F	/* byte: its level: index in RSSI_POWERS */
#define HRD_KIND	0x13	/* byte: bits 0..1: only the ones with 1 count */

/* HST: a station heard (REPORT_STATIONS): the entry of a frame report of 802.11k */
#define HST_SIZE	0x0E	/* size of the record */
#define HST_ADDR	0x00	/* word: its address */
#define HST_ADDR_2	0x04	/* halfword: its end */
#define HST_BSSID	0x06	/* record: 6 bytes: its BSSID */
#define HST_LEVEL	0x0C	/* byte: mean level, dBm */
#define HST_FRAMES	0x0D	/* byte: frames heard, 0 = free place */

/* MRF: the report of the measures, one part at a time (os_measure_report) */
#define MRF_SIZE	0x108	/* size of the record */
#define MRF_BYTES	0x04	/* halfword: length of its data, 0 = nothing yet */
#define MRF_STATE	0x06	/* halfword: 0 not ready, 1 another part follows, 2 the last one */
#define MRF_DATA	0x08	/* record: a frame of 802.11k: up to 0x100 bytes */

/* RVL: a list of settings: pairs of halfwords, register and value */
#define RVL_SIZE	0x04	/* size of the record */
#define RVL_REGISTER	0x00	/* halfword */
#define RVL_VALUE	0x02	/* halfword */
#define RVL_VALUE_OF(n)	(RVL_SIZE * (n) + RVL_VALUE)	/* the value of the pair n */

/* CGN: the gains of a chain (CHAIN_GAINS), signed */
#define CGN_SIZE	0x04	/* size of the record */
#define CGN_RSSI	0x00	/* byte: for GAINS_RSSI */
#define CGN_RSSI_2	0x01	/* byte: for GAINS_RSSI_2 */
#define CGN_RSSI_OF(c)	(CGN_SIZE * (c) + CGN_RSSI)	/* those of the chain c */
#define CGN_RSSI_2_OF(c) (CGN_SIZE * (c) + CGN_RSSI_2)

/* TON: the test tone (DEV_STATE + DEV_TONE): the registers it changes, as they were */
#define TON_SIZE	0x30	/* size of the record */
#define TON_MODE	0x00	/* word: the mode of os_tone_mode */
#define TON_ON		0x04	/* word: 1 = the tone is there */
#define TON_SAVED	0x08	/* word: 1 = the registers below, down to TON_6BC, are kept */
#define TON_SAVED_2	0x0C	/* word: 1 = the ones after them are */
#define TON_REG_94	0x10	/* record: 4 bytes: the radio register 0x94 of each chain */
#define TON_REG_95	0x14	/* record: 4 bytes: 0x95 */
#define TON_REG_97	0x18	/* record: 4 bytes: 0x97 */
#define TON_REG_96	0x1C	/* record: 4 bytes: 0x96 */
#define TON_1D88	0x21	/* byte: RADIO_REGS + 0x1D88, low 6 bits */
#define TON_1D8C	0x22	/* byte: RADIO_REGS + 0x1D8C, the same */
#define TON_1D90	0x23	/* byte: RADIO_REGS + 0x1D90, the same */
#define TON_6B8		0x24	/* byte: RADIO_REGS + 0x6B8, low 3 bits */
#define TON_6BC		0x25	/* byte: RADIO_REGS + 0x6BC */
#define TON_20		0x26	/* byte: RADIO_REGS + 0x20, under 0x37 */
#define TON_1AC		0x27	/* byte: RADIO_REGS + 0x1AC */
#define TON_1B0		0x28	/* byte: RADIO_REGS + 0x1B0 */
#define TON_560		0x29	/* byte: RADIO_REGS + 0x560 */
#define TON_564		0x2A	/* byte: RADIO_REGS + 0x564 */
#define TON_1E8		0x2B	/* byte: RADIO_REGS + 0x1E8 */
#define TON_1EC		0x2C	/* byte: RADIO_REGS + 0x1EC */
#define TON_C98		0x2D	/* byte: RADIO_REGS + 0xC98 */

/* MML: the memories of the chip that the host may read (MEMORY_MAP), 20 at most: an address and a length each */
#define MML_SIZE	0x418	/* size of the record */
#define MML_VERSION	0x00	/* byte: version of the firmware: 4.24.1.1 */
#define MML_VERSION_1	0x01	/* byte */
#define MML_VERSION_2	0x02	/* byte */
#define MML_VERSION_3	0x03	/* byte */
#define MML_COUNT	0x04	/* byte: how many */
#define MML_ADDR	0x08	/* word: address of the first one, the next one 8 bytes further */
#define MML_BYTES	0x0C	/* word: its length */

/* MRQ: the host reads one of them (os_region_read) */
#define MRQ_SIZE	0x10	/* size of the record */
#define MRQ_CURSOR	0x00	/* word: where to go on: bits 28..31 the memory, the others the offset in it; 0 = the start, and at the end */
#define MRQ_TO		0x04	/* word: where the bytes go */
#define MRQ_BYTES	0x08	/* word: how many */
#define MRQ_ROOM	0x0C	/* halfword: what the host can hold, KB */
#define MRQ_FLAGS	0x0E	/* byte: bit 1 = our data are to be listed too */

/* DBA: one access asked by the host (os_dbg_access) */
#define DBA_SIZE	0x10	/* size of the record */
#define DBA_WRITE	0x00	/* word: 0 = read */
#define DBA_SPACE	0x04	/* word: 0 our memory, 1 a register of the radio by os_bank_*, 2 by os_reg_*, 3 the flash, 4 as 1, or a byte for a read */
#define DBA_ADDR	0x08	/* word */
#define DBA_VALUE	0x0C	/* word: written, or read */

/* INF: what the firmware says of itself and of the board (os_cmd_firmware_info) */
#define INF_SIZE	0x5C	/* size of the record */
#define INF_ADDR	0x04	/* record: 6 bytes: the address of the board */
#define INF_REGION_2	0x0A	/* halfword: CFG_REGION_2 */
#define INF_VERSION	0x0C	/* byte: version of the firmware: 4.24.1 */
#define INF_VERSION_1	0x0D	/* byte */
#define INF_VERSION_2	0x0E	/* byte */
#define INF_TEXT_390	0x10	/* record: 12 bytes: CFG_TEXT_390 */
#define INF_TEXT_39C	0x1C	/* record: 20 bytes: CFG_TEXT_39C */
#define INF_TEXT_3B0	0x30	/* record: 4 bytes: CFG_TEXT_3B0 */
#define INF_ONE_7	0x34	/* byte: BOARD_ONE_7 */
#define INF_BAND	0x35	/* byte: BOARD_BAND */
#define INF_FLASH_BITS	0x36	/* byte: BOARD_FLASH_BITS */
#define INF_REGION	0x38	/* halfword: BOARD_REGION */
#define INF_3C		0x3C	/* word: 0x19533 */
#define INF_ONE_10	0x40	/* word: BOARD_ONE_10 */
#define INF_CHIP	0x44	/* halfword: BOARD_CHIP */
#define INF_REVISION	0x46	/* byte: BOARD_CHIP_REVISION */
#define INF_MAC_BLOCK	0x48	/* word: os_const_mac_block() + 0x3FFFFF00 */
#define INF_226		0x4C	/* word: os_const_226() */
#define INF_KIND	0x50	/* word: BOARD_KIND_COPY */
#define INF_FLASH_BIT_2	0x54	/* word: BOARD_FLASH_BIT_2 */
#define INF_NUMBER	0x58	/* word: the number read in VERSION_TEXT */

/* BFM: the matrices of a MU group, as the hardware takes them (BF_MATRIX) */
#define BFM_SIZE	0x1600	/* size of the record */
#define BFM_CLEARED	0x00	/* word: 0 */
#define BFM_PORT	0x04	/* word: bits 16..20 BFS_PORT */
#define BFM_SHAPE	0x08	/* word: bits 0..2 set to 7 (3 for the hardware), 3..5 antennas, 6..8 streams of all the stations, 9 tones grouped, 12..15 width */
#define BFM_GROUP	0x0C	/* word: bits 0..2 streams of the first station, 18..20 the second, 21..23 the third, 8..17 then 3..6 the length, 24 grouping, 25..30 the group ID, 31 valid */
#define BFM_MATRICES	0x10	/* byte: the matrices, pairs of bytes: rows, then columns */

/* ECT: the descriptor of the cipher unit for one computation asked alone (ECU_TEST_DESC); as ECUD, but it gives the nonce itself */
#define ECT_SIZE	0x48	/* size of the record */
#define ECT_COMMAND	0x00	/* word: ECUD_COMMAND */
#define ECT_FROM	0x04	/* word: source */
#define ECT_TO		0x08	/* word: destination */
#define ECT_KEY		0x0C	/* word: ECUD_KEY */
#define ECT_LENGTHS	0x14	/* word: bits 0..15 bytes of the frame, 16.. bytes of the additional data */
#define ECT_NONCE	0x18	/* record: 16 bytes: the nonce, with its flags and the length for CCM */
#define ECT_AAD		0x28	/* record: 32 bytes: the additional data, with their length first for CCM */

/* HPT: a part of a copy to the memory of the host (a list of them, until HPT_BYTES 0): it is cut in posts of 0x800 bytes */
#define HPT_SIZE	0x0C	/* size of the record */
#define HPT_BYTES	0x00	/* word */
#define HPT_FROM	0x04	/* word */
#define HPT_TO		0x08	/* word */

/* PRT: the settings of a range of channels, read in the flash (PROF_PORTS) */
#define PRT_SIZE	0x48	/* size of the record */
#define PRT_CHANNEL	0x00	/* byte: the last channel it is for */
#define PRT_BANK_57	0x01	/* byte: goes to the radio register 0x57 */
#define PRT_VALUES	0x04	/* word: four bytes, for PROF_BYTES and the next ones */
#define PRT_VALUE_1	0x05	/* or byte */
#define PRT_VALUE_2	0x06	/* or byte */
#define PRT_VALUE_3	0x07	/* or byte */
#define PRT_WIDTHS	0x08	/* word: four bytes, one a width of the channel */
#define PRT_WIDTH_OTHER	0x08	/* or byte: the other widths */
#define PRT_WIDTH_0	0x09	/* or byte: CFG_WIDTH_SET 0 */
#define PRT_WIDTH_3	0x0A	/* or byte: CFG_WIDTH_SET 3 */
#define PRT_WIDTH_4	0x0B	/* or byte: CFG_WIDTH_SET 4 */
#define PRT_CURVES	0x0C	/* record: five times 12 bytes: the points of POWER_CURVES */

/* TRB: the trace block that the host reads (TASK_TRACE), 0x420 bytes; from TRB_STEP on, 16 bytes for each command of the mailbox */
#define TRB_SIZE	0x420	/* size of the record */
#define TRB_MARK	0x00	/* word: 0xFA1A1AFA = the block is in use */
#define TRB_COMMAND	0x04	/* word: the last command */
#define TRB_CLEARED_18	0x18	/* word: 0 each time the radio is set */
#define TRB_ASKED	0x20	/* word: 1 = the last tick told the host something */
#define TRB_STEP	0x24	/* word: how far the command 0 is: 2 begun, 3 run, 4 being answered, 5 over */
#define TRB_HOST_TIME	0x28	/* word: clock of the host then; only for the command 22 */
#define TRB_TIME	0x2C	/* word: ours when it began */

/* LSN: the counters of a tick (LOAD_SNAPSHOT); nothing in the stock writes them: they stay 0 */
#define LSN_SIZE	0x14	/* size of the record */
#define LSN_ACCESSES	0x00	/* word: CFG_ACCESS_US is counted for each */
#define LSN_TIME	0x04	/* word: us; TRACE_RATE_1 is its gain */
#define LSN_TIME_2	0x08	/* word: the same for TRACE_RATE_2 */
#define LSN_TIME_3	0x0C	/* word: the same for TRACE_RATE_3 */
#define LSN_TIME_ALL	0x10	/* word: what exceeds LSN_TIME in it is TRACE_RATE_LOST */

/* RDP: a pulse seen by the radar unit (RADAR_PULSES) */
#define RDP_SIZE	0x40	/* size of the record */
#define RDP_FLAGS	0x00	/* word: bit 0 a pulse, bits 1 and 2 a long one, whose RDP_SAMPLES are given */
#define RDP_SAMPLE_COUNT	0x01	/* or byte: how many samples */
#define RDP_WIDTH	0x02	/* or byte: its width */
#define RDP_LEVEL	0x04	/* byte: 0x42 and more: not a radar */
#define RDP_INTERVAL	0x07	/* byte: time since the one before, in RADAR_UNIT, 0xFF = more */
#define RDP_SAMPLES	0x08	/* record: 56 bytes */

/* RDT: a kind of radar (RADAR_FCC, RADAR_ETSI, RADAR_JAPAN_*) */
#define RDT_SIZE	0x0A	/* size of the record */
#define RDT_INTERVAL_MIN	0x00	/* halfword: shortest time between two pulses, us */
#define RDT_INTERVAL_MAX	0x02	/* halfword: longest one */
#define RDT_WIDTH_MIN	0x04	/* byte: shortest pulse */
#define RDT_WIDTH_MAX	0x05	/* byte: longest one */

/* AMH: the header of a frame in an A-MSDU */
#define AMH_SIZE	0x0E	/* size of the record */
#define AMH_DST		0x00	/* halfword: destination */
#define AMH_DST_1	0x02	/* halfword: the second */
#define AMH_DST_2	0x04	/* halfword: the third */
#define AMH_SRC		0x06	/* halfword: source */
#define AMH_SRC_1	0x08	/* halfword: the second */
#define AMH_SRC_2	0x0A	/* halfword: the third */
#define AMH_BYTES	0x0C	/* halfword: length of what follows, high byte first */

/* CIH: the header of the cipher in a frame received: TKIP, CCMP or GCMP */
#define CIH_SIZE	0x08	/* size of the record */
#define CIH_PN_LOW	0x00	/* halfword: low half of the packet number; for TKIP the byte 0 is the high one */
#define CIH_TKIP_LOW	0x02	/* byte: the low byte for TKIP */
#define CIH_KEY		0x03	/* byte: bits 6..7 index of the key */
#define CIH_PN_HIGH	0x04	/* word: upper part of the packet number */

/* OCP: the power of a frame sent off channel (OFFCHAN_POWERS) */
#define OCP_SIZE	0x03	/* size of the record */
#define OCP_POWER	0x00	/* byte: its number */
#define OCP_ANTENNAS	0x01	/* byte */
#define OCP_CHANNEL	0x02	/* byte */

/* CBC: the values of the calibration block for a channel (CAL_BLOB_BUF) */
#define CBC_SIZE	0x4C	/* size of the record */
#define CBC_CHANNEL	0x00	/* byte */
#define CBC_VALUES	0x01	/* byte: the first of 0x27: bits 16..23 of the words of each list */
#define CBC_CODES	0x28	/* record: 32 signed bytes: the code table */
#define CBC_HIGH	0x49	/* byte: bits 24..31 of all these words */

/* CWL: the words sent to the radio by os_power_codes_set */
#define CWL_SIZE	0x08	/* size of the record, for one word */
#define CWL_COUNT	0x02	/* halfword: how many */
#define CWL_WORDS	0x04	/* word: the first one */

/* GNS: the lists of values they are made of: a count, then as many halfwords */
#define GNS_SIZE	0x04	/* size of the record, for one value */
#define GNS_COUNT	0x00	/* halfword */
#define GNS_VALUES	0x02	/* halfword: the first one */

/* HCH: the head of a host command, struct hostcmd_header in the driver */
#define HCH_SIZE	0x0C	/* size of the record: the head, 8 bytes, and the first word of the command */
#define HCH_CODE	0x00	/* halfword: its code, bit 15 = answered */
#define HCH_CODE_LENGTH	0x00	/* or word: with HCH_LENGTH in the high half */
#define HCH_LENGTH	0x02	/* halfword: its length, the head included */
#define HCH_NUMBER	0x04	/* byte: its number, for the host */
#define HCH_BSS		0x05	/* byte: number of the interface it is for */
#define HCH_RESULT	0x06	/* halfword: 0 done, 1 failed, 2 and more refused */
#define HCH_DATA	0x08	/* byte: the first one of the command */

#endif
