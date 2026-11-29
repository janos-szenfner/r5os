#!/bin/bash
# SPDX-License-Identifier: MIT
# Copyright 2026 R5OS Contributors
#
# The DisplayPort reference capture (docs/HARDWARE-BRINGUP.md,
# docs/DISPLAY-DCN.md "DisplayPort over USB-C"). Run on the Linux live stick
# with amdgpu blacklisted, with a monitor on a USB-C port (a USB-C to DP or
# USB-C to HDMI adapter, or a USB-C monitor) BEFORE amdgpu loads:
#   mount /dev/disk/by-label/R5TRACE /mnt && bash /mnt/dp.sh
# It wraps the unchanged capture-trace.sh (on the stick as /mnt/trace.sh):
#   1. before amdgpu: the USB-C (typec) state and the DP PHY's Alt Mode
#      register (RDPCSTXn_RDPCSTX_PHY_CNTL6), BAR5 reads only;
#   2. drm.debug 0x106 (DRIVER, KMS, DP: every AUX transaction and the link
#      training) into dmesg-live.txt while trace.sh records the mmiotrace of
#      amdgpu's load, which then includes the AUX init, DPCD, EDID over AUX,
#      training and the DP stream for that port;
#   3. after: per DP connector the DPCD (read only, /dev/drm_dp_aux*), the
#      link and PHY settings from debugfs, the EDID, the PHY registers again;
#   4. hotplug: the owner unplugs and plugs the monitor once while dmesg
#      keeps logging (mmiotrace cannot see mappings made before it starts,
#      so this part is the DRM debug log only).
# Output in /mnt/out/dp/ next to trace.sh's /mnt/out/.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT=/mnt/out/dp
mkdir -p "$OUT"
PCI=0000:04:00.0
echo "R5 DP capture $(date -u) kernel $(uname -r)" | tee "$OUT/run.txt"

# The DCN 2.1 PHY Alt Mode register of all five PHYs (dpcs_2_1_0_offset.h
# mmRDPCSTXn_RDPCSTX_PHY_CNTL6 0x2946 + 0xd8 n, DMU segment 2 0x34c0) and the
# HPD and AUX state of HPD1..5 / AUX0..4 (dcn_2_1_0_offset.h). Reads only.
read_dp_regs() {
	python3 - "$1" <<'PY'
import mmap, os, sys
path = "/sys/bus/pci/devices/0000:04:00.0/resource5"
seg2 = 0x34c0
regs = []
for n in range(5):
	regs.append(("RDPCSTX%d_PHY_CNTL6" % n, (seg2 + 0x2946 + 0xd8 * n) * 4))
for n in range(5):
	regs.append(("HPD%d_INT_STATUS" % n, (seg2 + 0x1f14 + 8 * n) * 4))
	regs.append(("HPD%d_CONTROL" % n, (seg2 + 0x1f16 + 8 * n) * 4))
	regs.append(("HPD%d_TOGGLE_FILT" % n, (seg2 + 0x1f18 + 8 * n) * 4))
for n in range(5):
	base = seg2 + 0x1f50 + 0x1c * n
	regs.append(("DP_AUX%d_CONTROL" % n, base * 4))
	regs.append(("DP_AUX%d_DPHY_TX_CONTROL" % n, (base + 9) * 4))
	regs.append(("DP_AUX%d_DPHY_RX_CONTROL0" % n, (base + 10) * 4))
	regs.append(("DP_AUX%d_DPHY_RX_CONTROL1" % n, (base + 11) * 4))
for n in range(5):
	regs.append(("DIG%d_BE_CNTL" % n, (seg2 + 0x20af + 0x100 * n) * 4))
	regs.append(("DIG%d_BE_EN_CNTL" % n, (seg2 + 0x20b0 + 0x100 * n) * 4))
	regs.append(("DP%d_LINK_CNTL" % n, (seg2 + 0x2108 + 0x100 * n) * 4))
	regs.append(("DP%d_CONFIG" % n, (seg2 + 0x210b + 0x100 * n) * 4))
	regs.append(("DP%d_VID_STREAM_CNTL" % n, (seg2 + 0x210c + 0x100 * n) * 4))
for n in range(4):
	regs.append(("OTG%d_PIXEL_RATE_CNTL" % n, (0xc0 + 0x80 + 4 * n) * 4))
	regs.append(("DP_DTO%d_PHASE" % n, (0xc0 + 0x81 + 4 * n) * 4))
	regs.append(("DP_DTO%d_MODULO" % n, (0xc0 + 0x82 + 4 * n) * 4))
fd = os.open(path, os.O_RDONLY | os.O_SYNC)
m = mmap.mmap(fd, 0x80000, mmap.MAP_SHARED, mmap.PROT_READ)
with open(sys.argv[1], "w") as f:
	for name, off in regs:
		v = int.from_bytes(m[off:off + 4], "little")
		line = "%-26s 0x%05x = 0x%08x" % (name, off, v)
		print(line)
		f.write(line + "\n")
PY
}

typec_state() {
	{
		for p in /sys/class/typec/*; do
			[ -e "$p" ] || continue
			echo "== $p"
			for a in data_role power_role orientation preferred_role \
					usb_power_delivery_revision; do
				[ -r "$p/$a" ] && echo "$a: $(cat "$p/$a")"
			done
			for mode in "$p"/*/mode* "$p"/*.*; do
				[ -d "$mode" ] || continue
				for a in svid vdo active description mode; do
					[ -r "$mode/$a" ] && echo "$mode $a: $(cat "$mode/$a")"
				done
			done
		done
		ls -l /sys/class/typec 2>&1
		dmesg | grep -iE "typec|ucsi|altmode|displayport" | tail -50
	} > "$1" 2>&1
}

echo "== before amdgpu" | tee -a "$OUT/run.txt"
typec_state "$OUT/typec-before.txt"
read_dp_regs "$OUT/regs-before.txt" | tee -a "$OUT/run.txt"

# DRM debug before the load: the DP bit logs every AUX transfer and the
# link training, KMS and DRIVER the detection.
modprobe drm 2>/dev/null
echo 0x106 > /sys/module/drm/parameters/debug 2>/dev/null \
	|| echo "drm.debug not writable; add drm.debug=0x106 log_buf_len=16M to the boot entry" \
	| tee -a "$OUT/run.txt"
dmesg -w > "$OUT/dmesg-live.txt" 2>&1 &
DMESG=$!

# trace.sh loads amdgpu under mmiotrace (unchanged, docs/HARDWARE-BRINGUP.md).
if [ -r "$HERE/trace.sh" ]; then
	bash "$HERE/trace.sh"
else
	echo "no trace.sh next to dp.sh: loading amdgpu without mmiotrace" \
		| tee -a "$OUT/run.txt"
	modprobe amdgpu
	sleep 20
fi

echo "== after amdgpu" | tee -a "$OUT/run.txt"
read_dp_regs "$OUT/regs-after.txt" | tee -a "$OUT/run.txt"
typec_state "$OUT/typec-after.txt"
D=""
for d in /sys/kernel/debug/dri/*; do
	[ -e "$d/amdgpu_regs" ] && D="$d"
done
for c in /sys/class/drm/card*-DP-*; do
	[ -e "$c" ] || continue
	n=$(basename "$c")
	short=${n#card*-}
	{
		echo "status: $(cat "$c/status")"
		echo "enabled: $(cat "$c/enabled" 2>/dev/null)"
		cat "$c/modes" 2>/dev/null
		if [ -n "$D" ] && [ -d "$D/$short" ]; then
			for f in link_settings phy_settings dp_dsc_fec_support \
					lttpr_status hdcp_sink_capability; do
				[ -r "$D/$short/$f" ] && echo "-- $f" && cat "$D/$short/$f"
			done
		fi
	} > "$OUT/$short.txt" 2>&1
	cp "$c/edid" "$OUT/$short.edid" 2>/dev/null
	# DPCD over the AUX character device, read only.
	aux=$(ls -d "$c"/drm_dp_aux* 2>/dev/null | head -1)
	if [ -n "$aux" ]; then
		dev=/dev/$(basename "$aux")
		python3 - "$dev" "$OUT/$short.dpcd.txt" <<'PY'
import os, sys
ranges = [(0x000, 16), (0x020, 16), (0x080, 16), (0x090, 16), (0x100, 16),
	(0x200, 16), (0x2002, 14), (0x2200, 16), (0x2210, 8), (0x300, 12),
	(0x400, 12), (0x500, 12), (0x600, 1), (0xf0000, 8)]
fd = os.open(sys.argv[1], os.O_RDONLY)
with open(sys.argv[2], "w") as f:
	for start, size in ranges:
		try:
			data = os.pread(fd, size, start)
			f.write("%05x: %s\n" % (start, " ".join("%02x" % b for b in data)))
		except OSError as e:
			f.write("%05x: error %s\n" % (start, e))
PY
	fi
done
ls /dev/drm_dp_aux* > "$OUT/aux-devices.txt" 2>&1

echo
echo "Now the hotplug test: UNPLUG the USB-C cable, wait 5 seconds, PLUG it"
echo "back in, wait until the picture is back, then press Enter (60 s max)."
read -t 60 _ || true
read_dp_regs "$OUT/regs-after-hotplug.txt" > /dev/null
typec_state "$OUT/typec-after-hotplug.txt"
sleep 2
kill $DMESG 2>/dev/null
echo 0 > /sys/module/drm/parameters/debug 2>/dev/null
dmesg > "$OUT/dmesg.txt"
sync
echo "dp capture done in $OUT. Type: poweroff" | tee -a "$OUT/run.txt"
