/* the rules of our own steps, not in the stock, that several files share.  Include os/records.h first */
#ifndef OS_RULES_H
#define OS_RULES_H

#define NOTE_SILENT	0xFF	/* in NOTE_FAILED, step sil1: no answer came, all are lost (64 MPDUs at most: no other count is that high) */
/* the parts of RCT_SILENCE, step sil1 */
#define SILENCE_UNITS(w)	((w) >> 24)
#define SILENCE_LOST_UNITS(w)	((w) >> 16 & 0xFF)
#define SILENCE_MPDUS(w)	((w) & 0xFFFF)

/* steps swt1 and swt2, trial images only: a bit set in this word, by the host while it runs, cuts one of the last rules */
#define RULE_ON(bit)	1
#define RULE_SIL1	1
#define RULE_QUIET1	2
#define RULE_SIL2	4
#define RULE_CLIMB1	8
#define RULE_AHEAD1	16

/* the most bytes of a unit of the queue q.  Step vary1, not in the stock: half of what the host leaves in the queue (TXQ_HELD), less AGG_MARGIN, so that two units are always there, one on
 * the air and one ready; never under AGG_SHORT, the bound of step agg1, which a host that leaves 256 frames still gets.  One that leaves 512 gets units of 2.4 ms instead of 1.05 */
#define AGG_SHORT	0x28000
#define AGG_MARGIN	0x8000
static inline unsigned int unit_bytes_of(unsigned int most, unsigned int half)
{
	half = half > AGG_SHORT + AGG_MARGIN ? half - AGG_MARGIN : AGG_SHORT;
	return half < most ? half : most;
}
#define unit_bytes(q)	unit_bytes_of(R32((q) + TXQ_AMPDU_BYTES), 2 * R32((q) + TXQ_HELD))

#endif
