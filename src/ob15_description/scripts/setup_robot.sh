#!/usr/bin/env bash
# setup_robot.sh — one-time OB15 robot (Jetson) setup.
#
# Run once on a freshly-flashed Jetson after cloning ros2_ws/src, or any time
# after adding a new user account that needs to drive the robot.
#
#   cd ~/ros2_ws/src/ob15_description
#   bash scripts/setup_robot.sh
#
# What it does:
#   1. Installs rosdep dependencies and builds the workspace.
#   2. Adds the current user to dialout/i2c/video/plugdev (serial, I2C IMU,
#      cameras) — required for hardware access without sudo.
#   3. Creates ~/ros_maps (RTAB-Map database directory).
#   4. Appends an idempotent, clearly-marked block to ~/.bashrc that sources
#      ROS 2 Humble + this workspace's install/setup.bash on every new shell.
#   5. Reminds you to run setup_udev.sh separately (it needs devices plugged
#      in and a human to read back serial numbers — not safe to automate here).
#
# Safe to re-run: rosdep/build are idempotent, group adds are idempotent,
# the .bashrc block is replaced in place (not duplicated) on re-run.

set -euo pipefail

WS_DIR="${ROS2_WS_DIR:-${HOME}/ros2_ws}"
ROS_DISTRO_SETUP="/opt/ros/humble/setup.bash"
BASHRC="${HOME}/.bashrc"
MARK_BEGIN="# >>> ob15 ros2 setup >>>"
MARK_END="# <<< ob15 ros2 setup <<<"

echo "============================================================"
echo " OB15 robot setup — workspace: ${WS_DIR}"
echo "============================================================"

if [[ ! -f "${ROS_DISTRO_SETUP}" ]]; then
    echo "ERROR: ${ROS_DISTRO_SETUP} not found. Install ROS 2 Humble first." >&2
    exit 1
fi

# ── 1. rosdep + build ────────────────────────────────────────────────────────
# shellcheck disable=SC1091
source "${ROS_DISTRO_SETUP}"

if [[ ! -d "${WS_DIR}/src" ]]; then
    echo "ERROR: ${WS_DIR}/src not found. Clone the workspace first." >&2
    exit 1
fi

cd "${WS_DIR}"
echo ""
echo "── rosdep install ──"
if ! command -v rosdep >/dev/null; then
    echo "  rosdep not found, installing..."
    sudo apt-get update -qq && sudo apt-get install -y python3-rosdep
    sudo rosdep init 2>/dev/null || true
fi
rosdep update
rosdep install --from-paths src --ignore-src -r -y

echo ""
echo "── colcon build ──"
if ! command -v colcon >/dev/null; then
    echo "ERROR: colcon not found. Install python3-colcon-common-extensions." >&2
    exit 1
fi
colcon build --symlink-install

# ── 2. hardware access groups ────────────────────────────────────────────────
echo ""
echo "── User groups (serial / I2C / camera access) ──"
NEEDED_GROUPS=(dialout i2c video plugdev)
for grp in "${NEEDED_GROUPS[@]}"; do
    if getent group "${grp}" >/dev/null 2>&1; then
        if id -nG "${USER}" | grep -qw "${grp}"; then
            echo "  ${USER} already in ${grp}"
        else
            echo "  adding ${USER} to ${grp} (takes effect on next login)"
            sudo usermod -aG "${grp}" "${USER}"
        fi
    else
        echo "  group ${grp} does not exist on this system, skipping"
    fi
done

# ── 3. RTAB-Map maps directory ───────────────────────────────────────────────
mkdir -p "${HOME}/ros_maps"
echo ""
echo "── ${HOME}/ros_maps ready (RTAB-Map database directory) ──"

# ── 4. ~/.bashrc block (idempotent) ──────────────────────────────────────────
echo ""
echo "── Updating ${BASHRC} ──"
BLOCK="$(cat <<EOF
${MARK_BEGIN}
# Added by ob15_description/scripts/setup_robot.sh — do not hand-edit between
# the markers, re-run the script instead; it replaces this block in place.
source ${ROS_DISTRO_SETUP}
if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source "${WS_DIR}/install/setup.bash"
fi
export LIDAR_PORT="\${LIDAR_PORT:-/dev/ttyTHS1}"
${MARK_END}
EOF
)"

touch "${BASHRC}"
if grep -qF "${MARK_BEGIN}" "${BASHRC}"; then
    echo "  existing ob15 block found, replacing it"
    # Delete the old block (inclusive of markers), then append the new one.
    TMP_BASHRC="$(mktemp)"
    awk -v begin="${MARK_BEGIN}" -v end="${MARK_END}" '
        $0 == begin { skip = 1 }
        skip != 1 { print }
        $0 == end  { skip = 0 }
    ' "${BASHRC}" > "${TMP_BASHRC}"
    mv "${TMP_BASHRC}" "${BASHRC}"
else
    echo "  no existing ob15 block, appending"
fi
printf '\n%s\n' "${BLOCK}" >> "${BASHRC}"

echo ""
echo "============================================================"
echo " Done. Next steps:"
echo "============================================================"
echo "  1. Log out and back in (or 'newgrp dialout' etc.) for group changes"
echo "     to take effect."
echo "  2. Open a new shell (or 'source ~/.bashrc') to pick up ROS sourcing."
echo "  3. Plug in all hardware and run udev setup separately (needs a human"
echo "     to read back serial numbers, not automated here):"
echo "       bash scripts/setup_udev.sh"
echo "       bash scripts/setup_udev.sh --install"
echo "  4. Verify sensors: bash scripts/verify_sensors.sh"
