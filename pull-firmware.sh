#!/bin/bash
# Pull the phone's own firmware out of its Android into the fw-*/ directories at the top of the
# repository (never committed: it is the vendor's). The phone is on adb, in Android.
# Model: Xiaomi 14 Pro (shennong, 23116PN5BC), SM8650, HyperOS V816/OS4.0.0.12.
# Paths verified on HyperOS:
#  GPU  : /vendor/firmware/gen70900_*/gen71100_* (gen7, not a750_* - driver maps via rename)
#  ADSP : /vendor/firmware_mnt/image/adsp.* (b00-b54, 54 files + .mdt)
#  WiFi : /vendor/firmware_mnt/image/kiwi/amss.bin, amss20.bin, bdwlan.e*, bd_*.elf (amss, not wpss.mdt)
#  Modem: /vendor/modem_firmware/image/modem.* (NOT /vendor/firmware_mnt/image/modem.* on HyperOS)
set -e
cd "$(dirname "$0")/../.."
pull() { # DIR SOURCE...  (missing files are told, not fatal)
	local dir=$1; shift
	mkdir -p "$dir"
	for f in "$@"; do adb pull "$f" "$dir/" >/dev/null 2>&1 || echo "pull-firmware.sh: $f: not on the phone"; done
	echo "pull-firmware.sh: $dir: $(ls -1 "$dir" | wc -l | tr -d ' ') files"
}
adb get-state >/dev/null
# GPU: Adreno 750 (gen70900/gen71100_*), from /vendor/firmware (devices/shennong/drivers/gpu/: ADRENO750);
# zap shaders live in /odm/firmware as .mbn (PIL-split into a750_zap.mdt/.b02 below)
pull fw-gpu /vendor/firmware/gen70900_sqe.fw /vendor/firmware/gen71100_gmu.bin /vendor/firmware/gen71100_sqe.fw /vendor/firmware/gmu_gen70900.bin /vendor/firmware/gen70900_aqe.fw
adb pull /odm/firmware/gen71100_zap.mbn fw-gpu/ >/dev/null 2>&1
adb pull /odm/firmware/gen70900_zap.mbn fw-gpu/ >/dev/null 2>&1
# gen71100 = Adreno 750: the names drivers/shennong/drivers/gpu/ asks for (a750_*); the .mbn is PIL-split
python3 -c "
d = open('fw-gpu/gen71100_zap.mbn','rb').read()
open('fw-gpu/a750_zap.mdt','wb').write(d[:148] + d[0x2000:0x2000+3896])
open('fw-gpu/a750_zap.b02','wb').write(d[0x1000:0x1000+1012])
import shutil
shutil.copy('fw-gpu/gen71100_gmu.bin','fw-gpu/a750_gmu.bin')
shutil.copy('fw-gpu/gen71100_sqe.fw','fw-gpu/a750_sqe.fw')
" 2>/dev/null || true
echo "pull-firmware.sh: fw-gpu: $(ls -1 fw-gpu | wc -l | tr -d ' ') files (a750_* mapped from gen71100_*)"
# Wi-Fi + Bluetooth: WCN7850 (kiwi, CNSS, ath11k) firmware -- HyperOS uses amss.bin + bdwlan.e* + bd_*.elf
# driver expects wpss.mdt/wpss.b* - this is a known mismatch, map amss.bin -> wpss.mdt on host side if needed
pull fw-wifi /vendor/firmware_mnt/image/kiwi/amss.bin /vendor/firmware_mnt/image/kiwi/amss20.bin /vendor/firmware_mnt/image/kiwi/Data.msc /vendor/firmware_mnt/image/kiwi/Data20.msc
adb shell "ls /vendor/firmware_mnt/image/kiwi/bd_*.elf /vendor/firmware_mnt/image/kiwi/bdwlan.e* /vendor/firmware_mnt/image/kiwi/phy_ucode*.elf 2>/dev/null" | tr -d '\r' | xargs -r adb pull 2>/dev/null || true
# pull kiwi dir as-is for fidelity
adb pull /vendor/firmware_mnt/image/kiwi fw-wifi/kiwi >/dev/null 2>&1 || true
echo "pull-firmware.sh: fw-wifi: $(ls -1 fw-wifi | wc -l | tr -d ' ') files (amss, not wpss)"
# Audio DSP + battery: HyperOS has adsp.mdt + b00-b54 (54 files)
pull fw-audio /vendor/firmware_mnt/image/adsp.mdt $(adb shell "ls /vendor/firmware_mnt/image/adsp.b* 2>/dev/null" | tr ' ' '\n' | grep -E 'adsp\.b[0-9]+$' | tr -d '\r')
# ... and the DSP's device tree image (PAS id 0x24, q6_adsp_dtb_region): adsp_dtb.mdt + adsp_dtb.b*
pull fw-audio /vendor/firmware_mnt/image/adsp_dtb.mdt $(adb shell "ls /vendor/firmware_mnt/image/adsp_dtb.b* 2>/dev/null" | tr ' ' '\n' | grep -E 'adsp_dtb\.b[0-9]+$' | tr -d '\r')
# ... and the audio domain's ("audiopd") files, which the DSP asks for over FastRPC (sound_rpc=1;
# devices/shennong/drivers/audio/hakios.audiorpc_shennong.c serves them out of fw/audio.tar of the
# small image). From Android: /vendor/lib/rfsa/adsp (and the like).
# The DSP opens them by their full names, so the tar's are the same without the leading '/'
# ("vendor/lib/rfsa/adsp/..."), in ustar: the kernel's tar reader knows no GNU long names.
# userland/build.sh copies fw-audio/audio.tar into the image as fw/audio.tar.
rm -rf fw-audio/stage fw-audio/audio.tar
mkdir -p fw-audio/stage/vendor/lib/rfsa
adb pull /vendor/lib/rfsa/adsp fw-audio/stage/vendor/lib/rfsa/ >/dev/null 2>&1 ||
	echo "pull-firmware.sh: /vendor/lib/rfsa/adsp: not on the phone (adb root?)"
if [ -n "$(find fw-audio/stage -type f | head -n 1)" ]; then
	tar --format=ustar -C fw-audio/stage -cf fw-audio/audio.tar vendor
	echo "pull-firmware.sh: fw-audio/audio.tar: $(tar -tf fw-audio/audio.tar | wc -l | tr -d ' ') entries, $(du -h fw-audio/audio.tar | cut -f1)"
else
	echo "pull-firmware.sh: fw-audio/audio.tar: nothing pulled, not made"
fi
rm -rf fw-audio/stage
# Modem: HyperOS modem is at /vendor/modem_firmware/image/modem.* (54 files) - NOT firmware_mnt
pull fw-modem $(adb shell "ls /vendor/modem_firmware/image/modem.* 2>/dev/null" | tr ' ' '\n' | grep -E 'modem\.(mdt|b[0-9]+)$' | tr -d '\r')
pull fw-modem $(adb shell "ls /vendor/modem_firmware/image/modem_dtb.* 2>/dev/null" | tr ' ' '\n' | grep -E 'modem_dtb\.(mdt|b[0-9]+)$' | tr -d '\r')
mkdir -p fw-modem/image && adb pull /vendor/modem_firmware/image fw-modem/ >/dev/null 2>&1 && echo "pull-firmware.sh: fw-modem/image: modem TFTP from modem_firmware"
# Cameras (the CCI sensors' tables, pulled by the sensor names the kernels use; on HyperOS
# they live in /odm/lib64/camera, with /vendor/lib64/camera holding only symlinks there)
pull fw-camera $(adb shell ls /odm/lib64/camera/com.qti.sensormodule.shennong_*.bin /odm/lib64/camera/com.qti.tuned.shennong_*.bin /vendor/lib64/camera/com.qti.sensormodule.shennong_*.bin /vendor/lib64/camera/com.qti.tuned.shennong_*.bin 2>/dev/null | tr -d '\r')
# Sensors: the registry and the chips' configuration, which the DSP's sensors' framework reads from
# the application processor over FastRPC (snsrpc=N; devices/shennong/drivers/sensors/
# hakios.snsrpc_shennong.c serves them out of fw/sns.tar of the small image). From Android:
#   /mnt/vendor/persist/sensors   the registry (the persist partition: adb needs root to read it)
#   /vendor/etc/sensors         the chips' configuration, the framework's json and its tables
# The DSP opens them by their full names, so the tar's are the same without the leading '/'
# ("mnt/vendor/persist/sensors/...", "vendor/etc/sensors/..."), in ustar: the kernel's tar reader
# knows no GNU long names. userland/build.sh copies fw-sensors/sns.tar into the image as fw/sns.tar.
rm -rf fw-sensors/stage fw-sensors/sns.tar
mkdir -p fw-sensors/stage/mnt/vendor/persist fw-sensors/stage/vendor/etc
adb pull /mnt/vendor/persist/sensors fw-sensors/stage/mnt/vendor/persist/ >/dev/null 2>&1 ||
	echo "pull-firmware.sh: /mnt/vendor/persist/sensors: not on the phone (adb root?)"
adb pull /vendor/etc/sensors fw-sensors/stage/vendor/etc/ >/dev/null 2>&1 ||
	echo "pull-firmware.sh: /vendor/etc/sensors: not on the phone"
if [ -n "$(find fw-sensors/stage -type f | head -n 1)" ]; then
	tar --format=ustar -C fw-sensors/stage -cf fw-sensors/sns.tar mnt vendor
	echo "pull-firmware.sh: fw-sensors/sns.tar: $(tar -tf fw-sensors/sns.tar | wc -l | tr -d ' ') entries, $(du -h fw-sensors/sns.tar | cut -f1)"
else
	echo "pull-firmware.sh: fw-sensors/sns.tar: nothing pulled, not made"
fi
rm -rf fw-sensors/stage
echo "pull-firmware.sh: done; Wi-Fi also wants fw-wifi/mac (the radio's address) and fw-wifi/network (the network's name and passphrase)"
