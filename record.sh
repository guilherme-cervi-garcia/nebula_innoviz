#!/bin/bash
# record.sh — Launch the nebula_innoviz driver and record all point cloud topics.
# Must be run from the nebula_innoviz package directory.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="${SCRIPT_DIR}/nebula_innoviz"
INNOVIZ_LIB_DIR="${PKG_DIR}/innoviz_api/lib/linux_x86"
LDCONF_FILE="/etc/ld.so.conf.d/nebula_innoviz.conf"
ROS2_LIB_DIR="/opt/ros/humble/lib"
ROS2_LDCONF_FILE="/etc/ld.so.conf.d/ros2-humble.conf"
COMPONENT_CONTAINER="$(which component_container 2>/dev/null || find /opt/ros -name component_container 2>/dev/null | head -1)"
OUTPUT_DIR="${HOME}/recordings"
WAIT_TIMEOUT=60

# ── Detect workspace root ─────────────────────────────────────────────────────
WS_DIR="${SCRIPT_DIR}"
while [[ "${WS_DIR}" != "/" ]]; do
    if [[ -d "${WS_DIR}/build" && -d "${WS_DIR}/install" ]]; then
        break
    fi
    WS_DIR="$(dirname "${WS_DIR}")"
done

if [[ "${WS_DIR}" == "/" ]]; then
    echo "WARNING: Could not find workspace root. Assuming one level up."
    WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
fi

DRIVER_PID=""
RECORD_PID=""

cleanup() {
    echo ""
    echo "[record.sh] Stopping..."
    if [ -n "${RECORD_PID}" ]; then
        echo "[record.sh] Stopping recorder (PID ${RECORD_PID})..."
        kill -INT "${RECORD_PID}" 2>/dev/null || true
        wait "${RECORD_PID}" 2>/dev/null || true
    fi
    if [ -n "${DRIVER_PID}" ]; then
        echo "[record.sh] Stopping driver (PID ${DRIVER_PID})..."
        kill "${DRIVER_PID}" 2>/dev/null || true
        wait "${DRIVER_PID}" 2>/dev/null || true
    fi
    echo "[record.sh] Done."
}
trap cleanup EXIT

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

for iface in $(ip link show | awk '/^[0-9]+: e/{print $2}' | tr -d ':'); do
    sudo ip addr flush dev "$iface" 2>/dev/null || true
    sudo ip link set "$iface" down 2>/dev/null || true
done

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
    echo "ERROR: Sensor not found on any Ethernet interface."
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

# ── 5. Interactive topic selection ───────────────────────────────────────────
echo ""
echo "Record which topics?"
echo "  1) /points only"
echo "  2) All point cloud topics"
read -rp "Choice [1/2]: " topic_choice

echo ""
echo "Include debug topics? (debug/decode_duration_ms, debug/publish_duration_ms)"
read -rp "Choice [y/n]: " debug_choice

TOPICS=("/points")

if [ "${topic_choice}" = "2" ]; then
  TOPICS+=(
    "/points_reflection_0"
    "/points_reflection_1"
    "/points_reflection_2"
    "/points_summation"
  )
fi

if [ "${debug_choice}" = "y" ]; then
  TOPICS+=(
    "/debug/decode_duration_ms"
    "/debug/publish_duration_ms"
  )
fi

echo ""
echo "[record.sh] Topics to record: ${TOPICS[*]}"

# ── 6. Start recorder in background before launching driver ───────────────────
echo "[6/6] Starting recorder..."
source "${WS_DIR}/install/setup.bash"

mkdir -p "${OUTPUT_DIR}"
BAG_NAME="innoviz_recording_$(date +%Y%m%d_%H%M%S)"
BAG_PATH="${OUTPUT_DIR}/${BAG_NAME}"

echo "[record.sh] Recording to: ${BAG_PATH}"

DEBUG_FLAG=""
if [ "${debug_choice}" = "y" ]; then
  DEBUG_FLAG="--log-level debug"
fi

ros2 bag record \
  "${TOPICS[@]}" \
  ${DEBUG_FLAG} \
  -o "${BAG_PATH}" &
RECORD_PID=$!

sleep 2

# ── 7. Launch driver in background ───────────────────────────────────────────
echo "[record.sh] Launching driver..."
ros2 launch nebula_innoviz nebula_innoviz.launch.xml &
DRIVER_PID=$!

# ── 8. Wait for /points ───────────────────────────────────────────────────────
echo "[record.sh] Waiting for /points (timeout: ${WAIT_TIMEOUT}s)..."

ELAPSED=0
until ros2 topic hz /points --window 1 2>/dev/null | grep -q "average rate"; do
    sleep 1
    ELAPSED=$((ELAPSED + 1))
    if [ "${ELAPSED}" -ge "${WAIT_TIMEOUT}" ]; then
        echo "ERROR: /points did not start publishing within ${WAIT_TIMEOUT}s."
        exit 1
    fi
done

echo "[record.sh] /points is publishing."
echo "[record.sh] Press Ctrl+C to stop."

wait "${RECORD_PID}"
