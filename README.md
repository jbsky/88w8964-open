# Open firmware for the Marvell 88W8964

An open-source replacement for the closed firmware of the Marvell (now NXP) 88W8964
802.11ac radio, the chip in the Linksys WRT3200ACM and WRT32X.  It is loaded by the Linux
`mwlwifi` driver in place of `88W8964.bin` and speaks the same host interface.

Release 9.3.240.15.  All the code of the image is built from this tree.  One thing stays the
vendor's: the microcode of the radio (12,680 bytes, and its version string), which the build
reads from the vendor's firmware file and checks by its sha256.  It is not in this repository.

## What works

Every line below was tried on a WRT3200ACM (OpenWrt 25.12, `mwlwifi`), on both bands unless it says
otherwise, and compared with the vendor's firmware: nothing that works with the vendor's fails with
this one.  At the other end: Qualcomm QCA9880, MediaTek MT7986, Marvell 88W8887 and Ralink RT5370.

| | |
|---|---|
| Access point | up to 16 BSS per radio, each with any address, hidden name, WMM parameters, power save of the clients, U-APSD (2.4 GHz) |
| Client | joins another access point, alone or beside its own |
| 4 addresses (WDS) | access point and client |
| 802.11s mesh | encrypted by the chip, beside access points |
| Ciphers | none, TKIP, CCMP-128 and 256, GCMP-128 and 256; WPA, WPA2, WPA3 (SAE) |
| 802.11w | the four integrity ciphers: AES-128-CMAC, BIP-GMAC-128, BIP-GMAC-256, BIP-CMAC-256 |
| Renewed keys | group and pairwise, under traffic |
| Widths | 20 and 40 MHz; 80 and 160 MHz at 5 GHz; 802.11a, b and g only |
| Rates | block ack, A-MSDU, rate adaptation, up to 4 antennas |
| For the administrator | scan with the access point up, survey, monitor interface, channel switch announced to the clients (2.4 GHz) |

It is developed with a fork of `mwlwifi`, the branch
[`open-firmware`](https://github.com/jbsky/mwlwifi/tree/open-firmware), which some features need:
hardware encryption of a mesh, beacons made by mac80211, the fate of each frame given back to
mac80211, U-APSD.  With the upstream driver, the access point works, a little
slower (see below).

### Limits

- **It was tested on a bench**, with one router and a handful of clients, not in many homes.
- **Radar detection is proven in part.**  Pulses of the European tables, written where the chip notes
  the ones it receives, are recognised, and the access point leaves the channel; several minutes of
  full traffic on a radar channel gave no false alarm.  The bench has no radar: that the antenna
  hears a real one is not shown.  It takes a driver that turns the detector on: with recent kernels the
  upstream one does not, the `open-firmware` branch does.
- **MU-MIMO works, and is not used.**  With two clients that decode it: 0 to 9 % more with one stream
  each, 13 % less with two and one, and the firmware refuses a group of clients with more.  The driver
  makes no group.
- **No TDLS**: the driver does not handle a direct link between two clients, opening one cuts the link to
  the access point.  The `wpad` package of OpenWrt is built without it.
- **`iw set bitrates`**: the firmware takes the rates of a station at any time since 9.3.240.10, but no
  published driver sends them to this chip yet.
- **A mesh radio takes up to 18 peers.**  Its clients use the same places: with many of them, it takes fewer.
- **About one beacon in ten is skipped** at 2.4 GHz while the radio sends at full speed, as with the
  vendor's firmware.
- **TKIP** is held to 54 Mbit/s by the 802.11n standard, and deprecated: use CCMP or better.
- **The RTS threshold** counts for aggregates too, unlike with the vendor's firmware.  But cfg80211 of
  Linux 6.18 before 6.18.67, that of OpenWrt 25.12.6, forgets the one set with `iw`, for every card
  with one radio.
- **As with the vendor's firmware**: the transmit power comes from the calibration data of the router,
  a setting made with `iw` or LuCI changes nothing.

Measured on the test bench (TCP, iperf3, 5 GHz, 80 MHz, a client with 3 streams), with the
same driver:

| | open firmware | vendor's firmware |
|---|---|---|
| to the client, 4 connections | 816 to 824 Mbit/s | 668 to 688 Mbit/s |
| to the client, 1 connection | 755 to 769 Mbit/s | 505 to 517 Mbit/s |
| from the client | 840 to 861 Mbit/s | 845 to 847 Mbit/s |
| ping to the client, meanwhile | 7 to 8 ms | 12 to 13 ms |

With the upstream driver, to the same client: 733 to 769 Mbit/s with 4 connections and
545 Mbit/s with one, against 683 and 455 Mbit/s for the vendor's firmware.

## Build

Requirements: `make`, `python3`, `curl` and the `arm-none-eabi` GNU toolchain (tested with
gcc 14.2).

```sh
make            # build 88W8964.bin
make check      # compare it with release.md5
```

The first build downloads the vendor's firmware (9.3.2.12), for the microcode; the variable
`STOCK` names a copy you already have.  The build is reproducible bit for bit with the
toolchain above; the CI (`.github/workflows/build.yml`) checks it on every push and keeps
the image as an artifact.

Install the result as `/lib/firmware/mwlwifi/88W8964.bin` and cold-boot the board (a driver
reload does not reload the chip).

## Layout

| Path | Content |
|---|---|
| `os/` | the firmware: C, and a little assembly |
| `named/` | hardware tables (see below), and the address, size and sha256 of the microcode |
| `tools/compose.py` | the builder: places and frames the image for the chip's boot ROM; `link.py`, `os_build.py` and `flat.py` are its parts |
| `tools/gendata.py` | the tables a rule gives: rates, channels, sines |
| `tools/named.py` | writes the tables of `named/` at their address |
| `tools/steps.json` | the open functions, with the address each one had in the original firmware |
| `tools/relays.tsv`, `tools/thumb.tsv` | the long jumps between the two memories of the chip, and the entries called in Thumb state |

The project replaced the original firmware one function at a time.  A jump to the open
function is still at the address the original one had, and the variables shared with the
host driver and the boot ROM are where they were (`os/map.h`).

## Hardware tables

`named/` holds register and calibration values (RF, MAC, SoC initialisation, power limits).
They describe the chip, not the logic of the firmware, and were extracted from the original
firmware image.  Marvell's redistribution terms for its firmware are included as
`Marvell_license.txt`.

## License

GPL-2.0, see `LICENSE`.  `Marvell_license.txt` covers the hardware tables above, and the
microcode in the image.
