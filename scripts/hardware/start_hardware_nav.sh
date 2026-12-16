#!/usr/bin/env bash
# ==============================================================================
# start_hardware_nav.sh
# ==============================================================================
# Master Physical Hardware Navigation Launch Script
# Runs AMCL Localization, Topological Roadmap Routing, 10 Hz MPPI Control,
# and RViz2 on Laptop connected to Raspberry Pi 5.
#
# Usage:
#   ./scripts/hardware/start_hardware_nav.sh [PI_IP] [MAP_NAME_OR_YAML] [MAX_SPEED]
#
# Examples:
#   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208
#   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 prakash_room
#   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 prakash_room 0.10
#   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 final_map
#   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 maps/yaml/prakash_room.yaml
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "$SCRIPT_DIR/pi_defaults.sh" ]; then
    source "$SCRIPT_DIR/pi_defaults.sh"
fi

PI_IP="${1:-${AMR_PI_IP:-${AMR_DEFAULT_PI_IP:-100.94.180.64}}}"
MAP_INPUT="${2:-prakash_room}"
MAX_SPEED="${3:-0.28}"
CRUISE_SPEED="${CRUISE_SPEED:-0.20}"
MAX_ANGULAR_SPEED="${MAX_ANGULAR_SPEED:-0.45}"
SPEED_CAP_RATIO="${SPEED_CAP_RATIO:-0.70}"

IS_LOCAL_PI=0
if [ -z "$PI_IP" ] || [ "$PI_IP" = "127.0.0.1" ] || [ "$PI_IP" = "localhost" ] || [ "$PI_IP" = "::1" ]; then
    IS_LOCAL_PI=1
fi

if [ -z "${USE_RVIZ:-}" ]; then
    if [ "$IS_LOCAL_PI" = "1" ] || { [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; }; then
        USE_RVIZ="false"
    else
        USE_RVIZ="true"
    fi
fi

# Detect laptop IP on the route to the Pi (skip loopback lock-in for local Pi mode)
LAPTOP_IP=""
if [ "$IS_LOCAL_PI" = "0" ]; then
    LAPTOP_IP=$(ip route get "$PI_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' || true)
    if [ -z "$LAPTOP_IP" ]; then
        LAPTOP_IP=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
    fi
fi

echo "=================================================================="
echo "  AMR Physical Hardware Autonomous Navigation Session"
echo "  Target Pi IP      : $PI_IP (local=$IS_LOCAL_PI)"
echo "  Laptop Host IP    : ${LAPTOP_IP:-auto}"
echo "  Selected Map      : $MAP_INPUT"
echo "  USE_RVIZ          : $USE_RVIZ"
echo "  Linear Speed Cap  : $MAX_SPEED m/s (cruise=$CRUISE_SPEED m/s, w_max=$MAX_ANGULAR_SPEED rad/s, cap_ratio=$SPEED_CAP_RATIO)"
echo "=================================================================="

# 1. Source ROS 2 Core
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
    echo "[OK] Sourced ROS 2 Jazzy"
else
    echo "[ERROR] /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

# 2. Build packages if missing or source files updated
NEEDS_BUILD=0
if [ ! -f "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_navigation.launch.py" ] || \
   [ "$WS_DIR/src/agv_description/launch/hardware_navigation.launch.py" -nt "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_navigation.launch.py" ] || \
   [ "$WS_DIR/src/agv_description/config/nav2_params_hardware.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/nav2_params_hardware.yaml" ] || \
   [ "$WS_DIR/src/agv_description/config/agv_hardware_nav.rviz" -nt "$WS_DIR/install/agv_description/share/agv_description/config/agv_hardware_nav.rviz" ]; then
    NEEDS_BUILD=1
fi
if [ ! -f "$WS_DIR/install/agv_navigation/lib/agv_navigation/route_runner" ]; then
    NEEDS_BUILD=1
else
    for pyf in "$WS_DIR"/src/agv_navigation/agv_navigation/*.py \
               "$WS_DIR"/src/agv_navigation/agv_navigation/ml_perception/*.py \
               "$WS_DIR"/src/agv_navigation/agv_navigation/ml_control/*.py \
               "$WS_DIR"/src/agv_navigation/agv_navigation/ml_agents/*.py \
               "$WS_DIR"/src/agv_description/urdf/*; do
        [ -f "$pyf" ] || continue
        if [ "$pyf" -nt "$WS_DIR/install/agv_navigation/lib/agv_navigation/route_runner" ]; then
            NEEDS_BUILD=1
            break
        fi
    done
    if [ "$NEEDS_BUILD" = "0" ]; then
        for mf in "$WS_DIR"/src/agv_navigation/models/*.npz; do
            [ -f "$mf" ] || continue
            INST_MF="$WS_DIR/install/agv_navigation/share/agv_navigation/models/$(basename "$mf")"
            if [ ! -e "$INST_MF" ] || [ "$mf" -nt "$INST_MF" ]; then
                NEEDS_BUILD=1
                break
            fi
        done
    fi
fi
if [ "$NEEDS_BUILD" = "1" ]; then
    echo "[INFO] Updating package installation..."
    (cd "$WS_DIR" && colcon build --packages-select agv_description agv_navigation --symlink-install)
fi

if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
    echo "[OK] Sourced AMR workspace"
fi

# 3. Configure CycloneDDS (Domain 7) — bypass loopback lock-in in local Pi mode
export ROS_DOMAIN_ID=7
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset ROS_LOCALHOST_ONLY

if [ "$IS_LOCAL_PI" = "1" ]; then
    LOCAL_DDS_XML="/tmp/cyclonedds_local_pi.xml"
    if declare -f amr_write_local_cyclonedds_xml >/dev/null 2>&1; then
        amr_write_local_cyclonedds_xml "$LOCAL_DDS_XML"
    else
        cat <<'EOF' > "$LOCAL_DDS_XML"
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="7">
    <General>
      <Interfaces>
        <NetworkInterface address="127.0.0.1"/>
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Internal>
      <SocketReceiveBufferSize max="10MB"/>
    </Internal>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
    fi
    export CYCLONEDDS_URI="file://$LOCAL_DDS_XML"
    echo "[OK] Local Pi mode ($PI_IP): unified local CycloneDDS ($LOCAL_DDS_XML, multicast disabled)"
else
    CFG_FILE="/tmp/cyclonedds_nav_$$.xml"
    if [ -n "$LAPTOP_IP" ] && [ "$LAPTOP_IP" != "127.0.0.1" ]; then
        NET_IFACE_XML="<NetworkInterface address=\"$LAPTOP_IP\"/>"
    else
        NET_IFACE_XML="<NetworkInterface autodetermine=\"true\"/>"
    fi
    cat <<EOF > "$CFG_FILE"
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="7">
    <General>
      <Interfaces>
        $NET_IFACE_XML
      </Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Internal>
      <SocketReceiveBufferSize max="10MB"/>
    </Internal>
    <Discovery>
      <Peers>
        <Peer Address="127.0.0.1"/>
        <Peer Address="$PI_IP"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
    export CYCLONEDDS_URI="file://$CFG_FILE"
    trap "rm -f $CFG_FILE 2>/dev/null || true" EXIT
fi

# 0. Inter-machine system clock synchronization & WSL2 time-step / skew guard
MAX_CLOCK_SKEW_MS="${MAX_CLOCK_SKEW_MS:-50}"
ABORT_ON_CLOCK_SKEW="${ABORT_ON_CLOCK_SKEW:-0}"

_measure_pi_clock_skew() {
    python3 - "$PI_IP" <<'PYEOF'
import subprocess, sys, time
pi_ip = sys.argv[1]
t0 = time.time()
try:
    res = subprocess.run(
        ["ssh", "-o", "ConnectTimeout=3", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new",
         f"amr@{pi_ip}", "python3 -c 'import time; print(f\"{time.time():.6f}\")' 2>/dev/null || date +%s.%N"],
        capture_output=True, text=True, timeout=4.5
    )
except Exception:
    sys.exit(2)
t1 = time.time()
if res.returncode != 0 or not res.stdout.strip():
    sys.exit(2)
try:
    pi_t = float(res.stdout.strip().splitlines()[-1])
except ValueError:
    sys.exit(2)
rtt_ms = max(0.0, (t1 - t0) * 1000.0)
laptop_mid = t0 + 0.5 * (t1 - t0)
skew_ms = (pi_t - laptop_mid) * 1000.0
print(f"{skew_ms:.2f} {rtt_ms:.2f}")
PYEOF
}

if [ "$IS_LOCAL_PI" = "1" ]; then
    echo "[INFO] Local Pi mode ($PI_IP) — skipping SSH clock sync."
else
    echo "[INFO] Measuring & synchronizing system clock with Raspberry Pi ($PI_IP)..."

    # Non-blocking NTP / time-sync diagnostics (no interactive sudo)
    if command -v chronyc >/dev/null 2>&1; then
        CHRONY_LINE=$(timeout 2 chronyc tracking 2>/dev/null | grep -E "System time|Last offset|Leap status" | tr '\n' ';' || true)
        [ -n "$CHRONY_LINE" ] && echo "  [TIME] Laptop chronyc: $CHRONY_LINE"
    elif command -v timedatectl >/dev/null 2>&1; then
        SYNC_STAT=$(timeout 2 timedatectl show -p NTPSynchronized --value 2>/dev/null || true)
        [ -n "$SYNC_STAT" ] && echo "  [TIME] Laptop systemd-timesyncd NTPSynchronized=$SYNC_STAT"
    fi

    PRE_SKEW_OUT=$(_measure_pi_clock_skew || true)
    HALF_RTT_SEC="0"
    if [ -n "$PRE_SKEW_OUT" ]; then
        read -r PRE_SKEW_MS PRE_RTT_MS <<< "$PRE_SKEW_OUT"
        echo "  [TIME] Pre-sync Pi-Laptop skew: ${PRE_SKEW_MS} ms (SSH RTT: ${PRE_RTT_MS} ms)"
        HALF_RTT_SEC=$(python3 -c "print(f'{float(\"${PRE_RTT_MS}\") / 2000.0:.6f}')")
    fi

    TARGET_EPOCH=$(python3 -c "import time; print(f'{time.time() + float(\"${HALF_RTT_SEC}\"):.6f}')")
    CLOCK_SYNC_OK=0
    if ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=accept-new "amr@$PI_IP" "sudo -n date -s '@${TARGET_EPOCH}'" 2>/dev/null; then
        CLOCK_SYNC_OK=1
        echo "  ✅ Clock synchronized successfully with Raspberry Pi!"
    else
        echo "  ⚠️  Could not auto-sync clock over SSH without passwordless sudo."
    fi

    POST_SKEW_OUT=$(_measure_pi_clock_skew || true)
    if [ -n "$POST_SKEW_OUT" ]; then
        read -r POST_SKEW_MS POST_RTT_MS <<< "$POST_SKEW_OUT"
        echo "  [TIME] Post-sync Pi-Laptop skew: ${POST_SKEW_MS} ms (SSH RTT: ${POST_RTT_MS} ms)"
        SKEW_EXCEEDED=$(python3 -c "print('1' if abs(float('${POST_SKEW_MS}')) > float('${MAX_CLOCK_SKEW_MS}') else '0')")
        if [ "$SKEW_EXCEEDED" = "1" ]; then
            echo ""
            echo "  🚨 [CRITICAL CLOCK SKEW WARNING] |skew| = ${POST_SKEW_MS} ms > ${MAX_CLOCK_SKEW_MS} ms!"
            echo "     Large Pi-to-Laptop skew causes AMCL scan extrapolation errors & TF drops."
            echo "     - On Raspberry Pi run : sudo date -s \"$(date -u +'%Y-%m-%d %H:%M:%S')\""
            echo "     - On WSL2 Laptop run  : sudo hwclock -s   (fixes WSL2 sleep/resume clock drift)"
            if command -v chronyc >/dev/null 2>&1; then
                echo "     - Check Pi chrony     : ssh amr@$PI_IP 'chronyc tracking'"
            fi
            echo ""
            if [ "$ABORT_ON_CLOCK_SKEW" = "1" ]; then
                echo "[ERROR] Aborting launch because ABORT_ON_CLOCK_SKEW=1 and skew > ${MAX_CLOCK_SKEW_MS} ms."
                exit 1
            fi
        fi
    elif [ "$CLOCK_SYNC_OK" = "0" ]; then
        echo "     If scans are dropped in AMCL, run on Pi: sudo date -s \"$(date -u +'%Y-%m-%d %H:%M:%S')\""
        echo "     On WSL2 after host sleep/resume, run  : sudo hwclock -s"
    fi
fi

# 4. Kill any lingering SLAM or static transform publishers
if pgrep -f "slam_toolbox|static_transform_publisher.*map.*odom" >/dev/null 2>&1; then
    echo "[WARN] Found lingering SLAM / static TF processes. Terminating them so AMCL owns 'map -> odom'..."
    pkill -f "slam_toolbox|static_transform_publisher.*map.*odom" || true
    sleep 0.5
fi

# 5. Check topic discovery to the Raspberry Pi
echo "[INFO] Verifying ROS 2 connection to Raspberry Pi ($PI_IP)..."
sleep 1.0

TOPICS=$(ros2 topic list --no-daemon 2>/dev/null || true)

if echo "$TOPICS" | grep -q "/scan"; then
    echo "  ✅ LiDAR /scan topic detected from Raspberry Pi!"
else
    echo "  ⚠️  LiDAR /scan topic not yet detected."
    echo "     Ensure the hardware stack is running on the Pi:"
    echo "       ssh amr@$PI_IP"
    echo "       cd ~/AMR && ./scripts/hardware/start_hardware.sh $LAPTOP_IP"
fi

if echo "$TOPICS" | grep -q "/odom\|/odometry/filtered"; then
    echo "  ✅ Odometry topic detected!"
else
    echo "  ⚠️  Odometry topic not yet detected."
fi

# Prepare run logging directory
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LAUNCH_LOG="$LOG_DIR/hardware_nav_${TIMESTAMP}.log"
LATEST_LAUNCH_LOG="$LOG_DIR/latest_launch.log"
ln -sf "$LAUNCH_LOG" "$LATEST_LAUNCH_LOG"

echo ""
echo "=================================================================="
echo "  Launching AMR Navigation Stack with Automatic Global Localization"
echo "  - Fixed Frame : map"
echo "  - Map Topic   : /map"
echo "  - Laser Topic : /scan"
echo "  - Auto-Pose   : ZERO-PRIOR SCAN MATCHER (Auto-detects robot position)"
echo "  - Goal Topic  : /goal_pose (Click '2D Goal Pose' in RViz)"
echo "  - Run Logs    : $LAUNCH_LOG (and latest_launch.log)"
echo "  - Telemetry   : $LOG_DIR/navigation_run_${TIMESTAMP}.csv"
echo ""
echo "  ✅ The robot will auto-identify its starting location anywhere in the room."
echo "  ✅ To re-localize after picking up / moving the robot at any time:"
echo "       ros2 service call /trigger_auto_relocalization std_srvs/srv/Trigger"
echo "  ✅ Or click '2D Pose Estimate' in RViz to set position manually."
echo "  ✅ Once cyan scan snaps onto the black walls, click '2D Goal Pose' to navigate!"
echo "=================================================================="
echo ""

# 6. Launch Hardware Navigation Stack and tee all output to log file
# Keep all ML/RL modules disabled by default unless explicitly overridden via env vars
ENABLE_ML_PERCEPTION="${ENABLE_ML_PERCEPTION:-false}"
ENABLE_ML_DRIFT="${ENABLE_ML_DRIFT:-false}"
ENABLE_RL_MPPI_TUNER="${ENABLE_RL_MPPI_TUNER:-false}"
ENABLE_CONGESTION_AWARE_ROUTING="${ENABLE_CONGESTION_AWARE_ROUTING:-false}"

ros2 launch agv_description hardware_navigation.launch.py \
    map:="$MAP_INPUT" \
    max_linear_speed:="$MAX_SPEED" \
    cruise_linear_speed:="$CRUISE_SPEED" \
    max_angular_speed:="$MAX_ANGULAR_SPEED" \
    speed_cap_ratio:="$SPEED_CAP_RATIO" \
    lookahead_dist:="0.25" \
    enable_ml_perception:="$ENABLE_ML_PERCEPTION" \
    enable_ml_drift:="$ENABLE_ML_DRIFT" \
    enable_rl_mppi_tuner:="$ENABLE_RL_MPPI_TUNER" \
    enable_congestion_aware_routing:="$ENABLE_CONGESTION_AWARE_ROUTING" \
    use_bt:="${USE_BT:-false}" \
    use_rviz:="$USE_RVIZ" 2>&1 | tee "$LAUNCH_LOG"
