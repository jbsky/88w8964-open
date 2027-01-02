/* fw_version.h - the release number this firmware gives in GET_HW_SPEC (0x0003), one byte each: major.minor.sub.patch.
 * The stock answers 9.3.2.12 (0x0903020C).  9.3.240.N is the open firmware: a driver masks the patch level N (12 bits, as for the 88W8864, 7.2.240.N)
 * and asks for the N that brought what it needs.  It is the one difference from the stock that no option governs.
 *   N = 1: an encrypted mesh peer (0x1111 wds = 7) has its own group keys;
 *   N = 2: the host gives whole beacons (0x11A0, os/bcn_host.c);
 *   N = 3: a frame lost for good holds up the ones after it once, 100 ms (os/rx_reorder.c); nothing for a driver to ask for;
 *   N = 4: the host learns the fate of its frames (os/host_txs.h) soon and by an interrupt, and its null frames go out;
 *   N = 5: a unit for a fast VHT client is cut so that the next one is ready behind it (os/block_limits.c); nothing for a driver to ask for;
 *   N = 6: the data of a station still come after its pairwise key was renewed (os/sta_hash.c); nothing for a driver to ask for;
 *   N = 7: an interface that is a client hears the frames to a group again, lost since N = 1 (os/rx_task.c); nothing for a driver to ask for;
 *   N = 8: GET_HW_SPEC sent again no longer stops the beacons (os/node_slots.c); nothing for a driver to ask for;
 *   N = 9: the first frame of a station is taken even when it had to be sent again (os/phy_bringup.c); nothing for a driver to ask for;
 *   N = 10: the host can leave out some of the rates of a station, or change its width, at any time (0x11F0, os/sta_rows.c);
 *   N = 11: each interface is heard at its own address (os/rx_task.c); nothing for a driver to ask for;
 *   N = 12: the RTS threshold of the host counts for the aggregates too (os/tx_build.c); nothing for a driver to ask for;
 *   N = 13: the frames built here announce the ERP element once, that of the host if it gives one (os/beacon.c); nothing for a driver to ask for;
 *   N = 14: a change of channel no longer hangs after the clock went back to zero (os/cau.c); nothing for a driver to ask for;
 *   N = 15: a unit without an answer counts as lost for its rate (os/rate_node.c), and a lone frame no longer waits for others (os/tx_sched_pass.c); nothing for a driver to ask for;
 *   N = 16: a unit takes half of what the host leaves here (os/rules.h), which may leave 512 frames; a lost rate is judged on more units and tried again sooner (os/rate_node.c). */
#define OS_FW_VERSION 0x0903F010
