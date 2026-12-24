/* host_txs.h - what the open firmware tells the host of the frames it was given (OS_TX_STATUS, 9.3.240.4).
 * The stock gives the word of each frame (HTX_USER) back as it came, 64 frames at a time, however long that takes, and raises no interrupt: the
 * host polls, and never learns whether a frame was acknowledged.  Here:
 *   - a frame whose word has bit 31 set comes back with bit 30 set when it was acknowledged, clear when it was given up, refused or flushed, and with the
 *     number of tries that failed in bits 16..23;
 *   - a block goes to the host when it is full, or TXDONE_AGE microseconds after its first frame;
 *   - the interrupt TXDONE_IRQ follows each block;
 *   - a frame that is nothing but the header the host made (a null frame) is sent: the stock refuses it. */
#ifndef HOST_TXS_H
#define HOST_TXS_H

#define TXDONE_WANTED	0x80000000u	/* in the word of a frame, by the host */
#define TXDONE_ACKED	0x40000000u	/* the same, by the firmware */
#define TXDONE_TRIES	16		/* shift of the tries that failed */
#define TXDONE_IRQ	(1u << 10)
#define TXDONE_AGE	500
#define SLOT_ACKED	0x20		/* bit of SLOT_FLAGS, free in the stock: the slot was acknowledged */

#endif
