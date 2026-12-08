# Xiaomi 14 Pro (shennong, SM8650)

A HakiOS device repository: what is true of this device and of no other. The kernel, the loader, the drivers and the tools are
the common repository's; the `sm8650` family's facts are in `soc/`, carried with the device. How the three are put together:
[docs/porting/repositories.md](https://github.com/oosexgang/hakios-xnu-kernel/blob/main/docs/porting/repositories.md).

## Device

- **Codename:** shennong
- **Model:** Xiaomi 14 Pro (23116PN5BC)
- **SoC:** Qualcomm SM8650 "pineapple" (Snapdragon 8 Gen 3), 8 cores, Adreno 750
- **Panel:** 6.73" 1440x3200 LTPO AMOLED, 120 Hz, DSC cmd
- **Reference bring-up (UniXNU):** <https://github.com/YX2748198202-lab/UniXNU-shennong>

## Repository layout

| File | What |
|---|---|
| `device.conf` | what the device is, and how far each part of it works (status is HakiOS-specific) |
| `configs/shennong_defconfig` | `#include common_defconfig`, `#include sm8650.config`, `#include shennong.config` |
| `configs/shennong.config` | what is this device's own: all phone drivers enabled (common ones with `soc_*` from `soc.args`, device ones where the controller differs) |
| `drivers/` | device drivers, where the controller differs from the reference: `input/hakios.synaptics.c` (Synaptics S3910P), `gpu/hakios.adreno750.c` (Adreno 750), `audio/hakios.speaker_shennong.c` (WCD939x), `haptic/hakios.haptic_shennong.c`, `camera/` (CCI + PM8550B flash) |
| `soc/` | its SM8650 "pineapple" layer (`soc.conf`, `configs/sm8650.config`), carried with this device |
| `soc.args` | the modem/IPA/SoC addresses of this phone, from its device tree (`tools/soc-args.py` + hand checks) |
| `metal.args` | arguments for `tools/metal-run.sh` |
| `uefi/` | the Mu-Silicium platform (`shennongPkg`, FD at 0xA7100000), `apply.sh`/`README.md` |
| `u-boot/` | `files/`: DTS (`sm8650-xiaomi-shennong.dts`), `hakios_shennong_defconfig`, environment |
| `prebuilt/` | `device-tree.dtb` (from the phone's tree), `mkbootimg.py`, `BootShim.bin` |

## The SoC addresses

The common drivers carry the reference phone's (redwood, SM7325) addresses as defaults and take any
that differ from boot-args `soc_*`. The ones this phone differs at are in `soc.args` (modem/IPA
via `tools/soc-args.py` on the phone's own tree, the hand-checked ones from `dts/shennong.dts`):
SMEM at 0x81d00000, command DB at 0x81c60000, ADSP memory at 0x9df00000, EPSS at 0x17d91000,
RSC at 0x17a20000, TSENS at 0xc228000/c229000/c22a000, the PMIC arbiter at 0xc42d000/0xc400000/
0xc440000, TLMM at 0xf000000, GPU GMU at 0x3d68000 (RSCC 0x3d50000, PDC 0xb280000). The UFS
controller stays at 0x1d84000, the apps SMMU at 0x15000000 and the GIC at 0x17100000 (new
platform in `xnuloader/loader.c`).

## GPU / Metal

The kernel wakes the A750 with `HAKIOS_ADRENO750` (the `gpu=1` boot-arg); all 22 bring-up
steps pass on hardware (12-06, `logs/012210-run.log`): the GMU's firmware (gen70900) runs, its
message queues are up, it powers the 3D core, the zap shader is authenticated, the command
processor takes commands and the GPU draws a picture on the panel. What was wrong: the GMU's
register offsets are words from the GPU's start (Linux subtracts the GMU's 0x68000; the driver
carried redwood's 0x6a000 and read everything 0x2000 low), the RSCC program is at the A7xx offset
and runs before the GMU starts, the A750's gmu_chipid is 0x7090100, and the phone's gen70900
firmware is the one whose ACD interface the GMU speaks (`a750_*` in fw-gpu are gen71100's).
`hakios-metal/` now carries the A750 (its tables' chip id is 0x43051401; the register file is a6xx.xml's,
which a7xx extends, and every offset the driver writes exists on the A750 too). What is still the A635's,
until it is measured on the A750: the per-chip magic values and the CCU/GMEM layout -- the public A750
records say a gen7_9_1 CCU/cache behaviour wedges graphics draws, and image clear and compute are what
worked there. So on this phone Metal's device, buffers, command buffers and the GPU's blits are the A750's: with
`metal=1 gpu=1` the device is made (not refused by the chip id), the GPU is kept on for the system,
and `metal_test` opens it (`the GPU: Adreno 0x43051401`), makes a queue, buffers at GPU addresses
0x20000000/0x20100000, a command buffer and a copy and a fill done by the GPU -- `blits WORK` in
80 ms (`logs/214506-run.log`). That first submission used to hang until the GPU was marked
unanswering; what fixed it is the A7xx command processor's two threads: every submission is wrapped
in `CP_THREAD_CONTROL` (both threads together, each command buffer under BR, the fence event under
BR with `EVENT_WRITE_ENABLED`) as the reference port does, and the processor is initialized with
Linux's `a7xx_cp_init` words. A draw has run on the A750 too (`hakios-metal/tools/phone-draw.cpp`,
in the image with the Mesa build of `xnu-deps/build/mesa`, in a keep-on run, `logs/235029-run.log`):
tri_flat's triangle, its two stages compiled on the phone (`tri_flat_vs+tri_flat_fs`, 64 + 32
words), drawn into a 64x64 target the CPU read back -- 128 pixels in the triangle's colour, the
rest the clear colour, none wrong. But the command buffer ends in error: the command processor
stops before the closing fence event (`ring: read up to 140, written up to 158`, status 0x800005),
which is the gen7_9_1 CCU/cache behaviour the public A750 records warn about -- the offsets and
cache sizes still go to the A6xx `RB_CCU_CNTL` where the A7xx has `RB_CCU_CNTL2` (Mesa's A750
values are in `a6xx.hpp` now), so the cache clean the fence waits for never finishes; and 128
pixels is fewer than the triangle covers, so the raster's setup is not right yet either. The `gpu=1` keep-on path data-aborted intermittently in the GMU's register windows when the kernel ran
on the firmware's first (small) core; run on the big core (`bootcpu=7`, the device's own configuration)
it did not fault in 9 runs of 9 -- the hypervisor's emulation of those windows is timing-sensitive and
the small core's is the wrong timing. `xl`'s default is the small core. The `adreno=22` bring-up
draws a picture every run (the verified path). The window server itself still draws through
OpenGL ES via Mesa (which supports A750); Metal for the window server (`METAL_PLUGIN=ca`) wants
the measured magic values first.

## Status

Every part is `partial`: the port (drivers, addresses, firmware paths and the UEFI/U-Boot
platform) is written for SM8650, and nothing is marked `works` until it has been seen on this
device under HakiOS. UniXNU-shennong (above) has reached UEFI display and XNU early boot with
UFS on real hardware; HakiOS validation re-runs each driver on this phone one at a time
(docs/devices/shennong.md records what has been seen).

Check with `tools/hakios-device.py check shennong`.
Build the kernel with `make shennong_defconfig && make kernel`; start it with `./xl` (docs/windows.md).

## Known unfixable limitations (HakiOS 26 / Darwin 25)

The following are blocked by the phone's firmware (Gunyah hypervisor / VMID
policy) and cannot be fixed from HLOS. They are documented here so they are not
re-investigated.

- **GPU Metal / Adreno 750**: Gunyah XPU windows close the GPU ITCM at 0x1bff
  and the fuse TZ path. HLOS cannot reach the GPU's internal registers. Metal
  stays on OpenGL ES via Mesa. Status: partial.
- **PCIe / Wi-Fi (WCN7850)**: TCSRCC clkref (0x1f40000+0x31100) hangs the
  bus watchdog on first read under HLOS; sealed by hypervisor policy. SerDes PHY
  stays off. Wi-Fi link does not come up. Status: partial.
- **Modem (MPSS)**: AUTH_AND_RESET rejected with -3145796 (VMID policy).
  `modem_share_off=1` bypasses the DSM/rmtfs crash. Status: partial.
- **ADSP**: AUTH succeeds but the DSP stays silent. No audio offload. Status: partial.
- **Camera (titan top)**: rail/FSM stuck; HLOS cannot read ARC voltage. Status: partial.
- **Charging control**: routed through ADSP (PMIC_GLINK), so it follows ADSP.
  Gauge-only mode works. Status: partial.
- **Loader image assembly**: new loader binaries built from source cannot be
  booted via `fastboot boot` (ABL rejects them). The prebuilt loader image
  (boot_final20.img) must be used. Persistent storage via darwin partition is
  available (`xl sysimg`) but requires the prebuilt loader. Status: partial.

- **iOS 26 (26.6.2) userland**: The 26.6.2 userland is arm64e (PAC). HakiOS
  kernel is arm64 (no PAC/SPTM/CTRR). Building an arm64e kernel requires a
  PAC-capable compiler and SPTM implementation, which HakiOS does not have yet.
  The 16.5 userland (arm64) works with the current kernel. Status: blocked on
  arm64e kernel support.

## Persistent storage (xl sysimg)

The system image can be stored permanently on the darwin partition (12 GiB offset,
above the var store) using `xl sysimg FILE`. The loader reads it from flash on
every boot, eliminating the need for `xl ramdisk` uploads. The working boot image
with sysimg support is `boot_final20_sysimg.img` (use with `fastboot boot`).
