#!/usr/bin/env bash
# setup_udev.sh — detect ob15 USB device serials and install udev rules.
#
# Run with all cables plugged in (both Feetech buses, all cameras).
# The script will print the serial numbers it finds and then offer to
# patch config/99-ob15.rules and install it to /etc/udev/rules.d/.
#
# Usage:
#   cd ~/ros2_ws/src/bob_1
#   bash scripts/setup_udev.sh

set -euo pipefail

RULES_TEMPLATE="$(dirname "$0")/../config/99-ob15.rules"
RULES_DEST="/etc/udev/rules.d/99-ob15.rules"

echo "============================================================"
echo " ob15 udev setup"
echo "============================================================"
echo ""

# ── Feetech serial buses ─────────────────────────────────────────────────────
echo "── Feetech serial buses (ttyACM*) ──"
ACM_DEVICES=()
for dev in /dev/ttyACM*; do
    [ -e "$dev" ] || continue
    vendor=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{idVendor}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    product=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{idProduct}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    serial=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{serial}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    echo "  $dev  vendor=$vendor  product=$product  serial=$serial"
    ACM_DEVICES+=("$dev:$serial")
done
if [ ${#ACM_DEVICES[@]} -eq 0 ]; then
    echo "  (no ttyACM devices found — plug in both Feetech adapters)"
fi

echo ""
echo "── V4L2 cameras ──"
for dev in /dev/video*; do
    [ -e "$dev" ] || continue
    caps=$(udevadm info "$dev" 2>/dev/null | grep "ID_V4L_CAPABILITIES" | cut -d= -f2)
    [ "$caps" = ":capture:" ] || continue   # skip metadata nodes
    vendor=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{idVendor}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    product=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{idProduct}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    serial=$(udevadm info -a "$dev" 2>/dev/null | grep "ATTRS{serial}" | head -1 | tr -d ' ' | cut -d'"' -f2)
    name=$(udevadm info "$dev" 2>/dev/null | grep "ID_V4L_PRODUCT" | cut -d= -f2)
    echo "  $dev  vendor=$vendor  product=$product  serial=$serial  name=$name"
done

echo ""
echo "============================================================"
echo " Next steps:"
echo "============================================================"
echo ""
echo "  1. Identify which serial -> bus1 (left arm + base)"
echo "     and which serial -> bus2 (right arm + lift)."
echo ""
echo "  2. Edit $RULES_TEMPLATE"
echo "     Replace each REPLACE_WITH_* placeholder with the"
echo "     serial numbers printed above."
echo ""
echo "  3. Run this script again with --install to copy the rules:"
echo "       bash scripts/setup_udev.sh --install"
echo ""

if [ "${1:-}" = "--install" ]; then
    echo "Installing $RULES_TEMPLATE → $RULES_DEST ..."
    if grep -q "REPLACE_WITH" "$RULES_TEMPLATE"; then
        echo "ERROR: rules file still has unfilled REPLACE_WITH placeholders."
        echo "Fill them in first, then re-run --install."
        exit 1
    fi
    sudo cp "$RULES_TEMPLATE" "$RULES_DEST"
    sudo udevadm control --reload-rules
    sudo udevadm trigger
    echo ""
    echo "Rules installed. Verifying symlinks:"
    sleep 1
    for link in /dev/ob15_bus1 /dev/ob15_bus2 /dev/ob15_cam_head \
                /dev/ob15_cam_left_wrist /dev/ob15_cam_right_wrist; do
        if [ -L "$link" ]; then
            echo "  OK  $link -> $(readlink -f $link)"
        else
            echo "  MISSING  $link"
        fi
    done
fi
