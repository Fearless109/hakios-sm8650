# The Xiaomi 14 Pro's Wi-Fi: a WCN7850 on PCIe0

`hakios.wlan_shennong.c` is the phone's own radio driver (WLAN_S, `CONFIG_HAKIOS_WLAN_S`). It is not the common
`WIFI` driver: shennong has no WPSS, so its WCN7850 is an ordinary PCIe device whose firmware is loaded over
MHI. The driver does the whole of the phone's side, step by step, and then hands the radio to Linux's ath12k:

| Step | What |
|---|---|
| 1 | reads the pins, GCC's clocks and power domains, TCSR's reference clock gate, RPMh's supplies |
| 2 | the radio's supplies and reference clock on, PERST# low, wlan-en high |
| 3 | PCIe0's power domains, clocks, resets; the controller and the PHY out of reset |
| 4 | root complex mode, the PHY's sequence, PERST# released, link training |
| 5 | the endpoint through the iATU: IDs, BARs, link speed and width |
| 6 | BAR 0, the memory window, bus mastering; MHI/BHI registers |
| 7 | the apps SMMU: PCIe0's streams (0x1400 root port, 0x1401 radio) |
| 8 | the radio's SMMU context and page tables, its DMA addresses from 0x98000000 |
| 9 | the first 512 KB of `fw/amss20.bin` through BHI (the PBL runs it as SBL) |
| 10 | the MHI host: channels, event rings, the command ring, M0 |
| 11 | the whole AMSS image through BHIe; wait for the AMSS execution environment |
| 12 | IPCR channels 20/21 over MHI, QRTR's HELLO, the services the radio tells of |
| 13 | QMI with WLFW: phy cap, host cap, the radio's memory, target cap |
| 14 | the board data, the regulatory database and M3 through QMI; "firmware ready" |

With `wlan_driver=1` step 13 is instead the driver: `hakios_lx_start()` starts ath12k on the link the steps
brought up. The driver's own side for ath12k is `wifi/lx12` (where the driver's `pci.c` and `mhi.c` would be),
built with Linux's ath12k by `tools/mk-ath12k.sh`.

## Building

```sh
tools/mk-ath12k.sh                       # Linux 7.0.14's ath12k + FreeBSD 15.1's LinuxKPI, on wifi/lx12
LX_OBJECT=$PWD/xnu-deps/build/ath12k/out/ath12k.o make kernel
```

Neither the ath12k sources nor the object are in this repository (they are BSD-3-Clause-Clear and
BSD-2-Clause; `NOTICE` says where they come from). Without `LX_OBJECT` the kernel is built as before, and
`wlan_driver=1` says the driver is not built in.

## Running

```
wlan=13 wlan_driver=1 wifi_join=1
```

`wlan=N` stops after step N (1 to 14) and is the way to find where a start goes wrong. `wlan=5` only brings the
link up; `wlan=13 wlan_driver=1` is Wi-Fi in use. The configuration `devices/shennong/configs/shennong.config`
sets these three; `make phone` therefore runs it. The common `WIFI` driver is still built (its `hakios.lx.c`,
station and Apple80211 are the layer ath12k uses), but its WCN6750 `wifi=1` path is not set for shennong.
`wifi_station=1` instead of `wifi_join=1` leaves the station to Darwin's `wifid`.

More boot arguments: `wlan_pause=MS` (a pause after each group of writes, default 2200; the loader watches the
log from another core), `wlan_keep=1`, `wlan_mac=A` (or `fw-wifi/mac`, which `xl` adds), `wlan_regdb=NAME`,
`wlan_bdf=NAME`, `wlan_m3=NAME`, `wlan_board2=NAME`, `wlan_fw=NAME`, `wlan_tcs=N` (which RPMh command set is
ours, default 2).

## Status (verified on hardware, 2026-12-05)

With `wlan=13 wlan_driver=1 wifi_join=1`: the PCIe link trains (LTSSM 0x11), BHI/BHIe load AMSS, QRTR and
WLFW come up, and ath12k registers the radio about 1.1 s after its start; `en0` attaches before the system runs
and Darwin's `wifid` sees a radio (2.4/5/6 GHz).

Joining was verified on 2026-12-05: the scan heard 52 access points, the wanted network was heard at 2.4 GHz
(-20 dBm) and 5 GHz (-28 dBm), the 5 GHz one on channel 36 was chosen; authentication and association were
accepted; the WPA2 four-way handshake completed (message 3 verified with the key) and the keys were installed
824 ms after association; `lx: the network is joined: en0 is the radio's`. No DHCP or traffic follows: the
bring-up userland has no IP stack. The name and passphrase are `fw-wifi/network` (first line, second line;
`SHARE=1` leaves them out of an image).

The firmware matters. **Linux's** `amss.bin` (kept as `fw/amss_lf.bin`), `board-2.bin` and `m3.bin` are what
works. The phone's own `amss20.bin` boots the radio through QMI but the firmware asserts as soon as the data path
starts (`RDDM: cmnos_thread_patch.c:1240 ... line#386`). The driver tries `amss_lf.bin`, then `amss20.bin`, then
`amss.bin`; `wlan_fw=` overrides it. `userland/build.sh` puts all three into `fw/` when `fw-wifi/` has them.


The firmware is pulled from the phone (`devices/shennong/pull-firmware.sh`): `amss20.bin` (or `amss.bin`),
`bdwlan.e*`, `regdb_xiaomi.bin`, `phy_ucode20.elf`, and optionally `board-2.bin`. It lives in the small image
under `fw/` (`fw-wifi/` in the repository is that directory). For ath12k, put Linux's WCN7850 firmware in
`fw-wifi/` too, as `amss_lf.bin`, `board-2.bin` and `m3.bin`:

```
https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git/plain/ath12k/WCN7850/hw2.0/amss.bin
https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git/plain/ath12k/WCN7850/hw2.0/board-2.bin
https://git.kernel.org/pub/scm/linux/kernel/git/firmware/linux-firmware.git/plain/ath12k/WCN7850/hw2.0/m3.bin
```

`userland/build.sh` copies them into `fw/` (and the phone's `amss20.bin` stays there for the fallback).

Ported from `mariqnetr/hakios-shennong` (Russell Adler); the register sequences and their provenance are in the
header of `hakios.wlan_shennong.c`.
