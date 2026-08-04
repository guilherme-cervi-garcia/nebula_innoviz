#!/bin/bash
# run.sh — Build, configure, and launch the nebula_innoviz driver.
# Must be run from the nebula_innoviz package directory.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="${SCRIPT_DIR}/nebula_innoviz"
INNOVIZ_LIB_DIR="${PKG_DIR}/innoviz_api/lib/linux_x86"
LDCONF_FILE="/etc/ld.so.conf.d/nebula_innoviz.conf"
ROS2_LIB_DIR="/opt/ros/humble/lib"
ROS2_LDCONF_FILE="/etc/ld.so.conf.d/ros2-humble.conf"
COMPONENT_CONTAINER="$(which component_container 2>/dev/null || find /opt/ros -name component_container 2>/dev/null | head -1)"

# ── Detect workspace root ─────────────────────────────────────────────────────
WS_DIR="${SCRIPT_DIR}"
while [[ "${WS_DIR}" != "/" ]]; do
    if [[ -d "${WS_DIR}/build" && -d "${WS_DIR}/install" ]]; then
        break
    fi
    WS_DIR="$(dirname "${WS_DIR}")"
done

if [[ "${WS_DIR}" == "/" ]]; then
    echo "WARNING: Could not find workspace root (no build/ and install/ found). Assuming one level up."
    WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
fi

# Request sudo upfront
sudo -v

# ── 1. Register library paths via ldconfig ────────────────────────────────────
echo "[1/5] Configuring system libraries..."

if [ ! -f "${LDCONF_FILE}" ] || ! grep -q "${INNOVIZ_LIB_DIR}" "${LDCONF_FILE}"; then
    echo "${INNOVIZ_LIB_DIR}" | sudo tee "${LDCONF_FILE}" > /dev/null
fi

if [ ! -f "${ROS2_LDCONF_FILE}" ] || ! grep -q "${ROS2_LIB_DIR}" "${ROS2_LDCONF_FILE}"; then
    echo "${ROS2_LIB_DIR}" | sudo tee "${ROS2_LDCONF_FILE}" > /dev/null
fi

sudo ldconfig

# ── 2. Search for sensor ──────────────────────────────────────────────────────
echo "[2/5] Searching for sensor..."

# Reset all Ethernet interfaces
for iface in $(ip link show | awk '/^[0-9]+: e/{print $2}' | tr -d ':'); do
    sudo ip addr flush dev "$iface" 2>/dev/null || true
    sudo ip link set "$iface" down 2>/dev/null || true
done

# Bring up all Ethernet interfaces temporarily
for iface in $(ip link show | awk '/^[0-9]+: e/{print $2}' | tr -d ':'); do
    sudo ip link set "$iface" up
done

sleep 2

ETH_IFACE=""
MAX_ATTEMPTS=3

for attempt in $(seq 1 $MAX_ATTEMPTS); do
    echo "      Attempt $attempt of $MAX_ATTEMPTS..."
    for iface in $(ip link show | awk '/^[0-9]+: e/{print $2}' | tr -d ':'); do
        echo "         Testing interface $iface..."
        sudo ip addr add 192.168.0.2/24 dev "$iface" 2>/dev/null || true
        sudo ip link set "$iface" up
        sleep 2
        if ping -c 1 -W 1 -I "$iface" 192.168.0.3 &>/dev/null; then
            ETH_IFACE="$iface"
            echo "         Sensor found on $iface"
            break 2
        else
            echo "         Not found on $iface"
            sudo ip addr del 192.168.0.2/24 dev "$iface" 2>/dev/null || true
            sudo ip link set "$iface" down 2>/dev/null || true
        fi
    done
    if [ -z "$ETH_IFACE" ] && [ "$attempt" -lt "$MAX_ATTEMPTS" ]; then
        echo "         Sensor not found, retrying..."
    fi
done

if [ -z "$ETH_IFACE" ]; then
    echo "ERROR: Sensor not found on any Ethernet interface. Make sure the sensor is connected and powered on."
    exit 1
fi

# ── 3. Build ──────────────────────────────────────────────────────────────────
echo "[3/5] Building..."
source /opt/ros/humble/setup.bash
cd "${WS_DIR}"
colcon build --packages-select nebula_innoviz_common nebula_innoviz \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug

# ── 4. Apply setcap ───────────────────────────────────────────────────────────
echo "[4/5] Applying CAP_NET_RAW capability..."
if [ -z "${COMPONENT_CONTAINER}" ]; then
    echo "ERROR: component_container binary not found."
    exit 1
fi
sudo setcap cap_net_raw,cap_net_admin=eip "${COMPONENT_CONTAINER}"

echo "Waiting for the sensor to be ready..."
sleep 15

# ── 5. Source and launch ──────────────────────────────────────────────────────
echo "[5/5] Launching..."
source "${WS_DIR}/install/setup.bash"
ros2 launch nebula_innoviz nebula_innoviz.launch.xml "$@"
