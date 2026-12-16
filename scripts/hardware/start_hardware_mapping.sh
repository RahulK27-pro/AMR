#!/usr/bin/env bash
# ==============================================================================
# start_hardware_mapping.sh
# ==============================================================================
# Master SLAM Mapping Launch Script for AMR Physical Hardware
# Runs SLAM Toolbox and RViz2 on Laptop connected to Raspberry Pi 5.
#
# Usage:
#   ./scripts/hardware/start_hardware_mapping.sh [PI_IP]
#
# Example:
#   ./scripts/hardware/start_hardware_mapping.sh 10.73.81.208
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "$SCRIPT_DIR/pi_defaults.sh" ]; then
    source "$SCRIPT_DIR/pi_defaults.sh"
fi

PI_IP="${1:-${AMR_PI_IP:-${AMR_DEFAULT_PI_IP:-100.94.180.64}}}"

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

# Automatically detect laptop IP on the route to the Pi (skip loopback lock-in in local Pi mode)
LAPTOP_IP=""
if [ "$IS_LOCAL_PI" = "0" ]; then
    LAPTOP_IP=$(ip route get "$PI_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' || true)
    if [ -z "$LAPTOP_IP" ]; then
        LAPTOP_IP=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
    fi
fi

echo "=================================================================="
echo "  AMR Physical Hardware SLAM Mapping Session (SLAM Toolbox)"
echo "  Pi IP     : $PI_IP (local=$IS_LOCAL_PI)"
echo "  Laptop IP : ${LAPTOP_IP:-auto}"
echo "  USE_RVIZ  : $USE_RVIZ"
echo "=================================================================="

# 1. Source ROS 2 Jazzy Core
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
    echo "[OK] Sourced ROS 2 Jazzy"
else
    echo "[ERROR] /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

# 2. Build agv_description / agv_navigation / explore_lite if config, launch, or source changed
if [ ! -f "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_mapping.launch.py" ] || \
   [ ! -f "$WS_DIR/install/agv_description/share/agv_description/config/nav2_params_hardware_explore.yaml" ] || \
   [ ! -f "$WS_DIR/install/agv_description/share/agv_description/config/nav2_explore_bt.xml" ] || \
   [ "$WS_DIR/src/agv_description/launch/hardware_mapping.launch.py" -nt "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_mapping.launch.py" ] || \
   [ "$WS_DIR/src/agv_description/config/agv_hardware_mapping.rviz" -nt "$WS_DIR/install/agv_description/share/agv_description/config/agv_hardware_mapping.rviz" ] || \
   [ "$WS_DIR/src/agv_description/config/mapper_params_hardware.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/mapper_params_hardware.yaml" ] || \
   [ "$WS_DIR/src/agv_description/config/nav2_params_hardware_explore.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/nav2_params_hardware_explore.yaml" ] || \
   [ "$WS_DIR/src/agv_description/config/nav2_explore_bt.xml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/nav2_explore_bt.xml" ]; then
    echo "[INFO] Updating agv_description installation..."
    (cd "$WS_DIR" && colcon build --packages-select agv_description --symlink-install)
fi

if [ -d "$WS_DIR/src/m-explore-ros2/explore" ]; then
    EXPLORE_BIN="$WS_DIR/install/explore_lite/lib/explore_lite/explore"
    EXPLORE_STAMP="$WS_DIR/install/explore_lite/share/explore_lite/package.dsv"
    EXPLORE_MSGS_STAMP="$WS_DIR/install/explore_lite_msgs/share/explore_lite_msgs/package.dsv"
    if [ ! -f "$EXPLORE_MSGS_STAMP" ] || [ ! -f "$EXPLORE_STAMP" ] || [ ! -x "$EXPLORE_BIN" ] || \
       [ -n "$(find "$WS_DIR/src/m-explore-ros2/explore" "$WS_DIR/src/m-explore-ros2/explore_lite_msgs" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$EXPLORE_STAMP" 2>/dev/null | head -n 1)" ]; then
        echo "[INFO] Updating explore_lite_msgs & explore_lite installation..."
        (cd "$WS_DIR" && colcon build --packages-select explore_lite_msgs explore_lite --symlink-install)
    fi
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
    echo "[INFO] Local Pi mode ($PI_IP) — skipping SSH clock sync and remote pkill."
else
    CFG_FILE="/tmp/cyclonedds_mapping_$$.xml"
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

    # Clean up temporary DDS config on exit
    trap "rm -f $CFG_FILE 2>/dev/null || true" EXIT

    # 3b. Best-effort RTT-compensated sub-second clock sync & remote Pi SLAM collision check
    echo "[INFO] Synchronizing system clock with Raspberry Pi ($PI_IP)..."
    T0=$(date +%s.%N)
    if ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=accept-new "amr@$PI_IP" "true" 2>/dev/null; then
        T1=$(date +%s.%N)
        TARGET_EPOCH=$(python3 -c "t0=float('$T0'); t1=float('$T1'); print(f'{t1 + 0.5*(t1-t0):.6f}')" 2>/dev/null || date +%s.%N)
        if ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=accept-new "amr@$PI_IP" "sudo -n date -u -s '@${TARGET_EPOCH}'" 2>/dev/null; then
            M0=$(date +%s.%N)
            PI_EPOCH=$(ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=accept-new "amr@$PI_IP" "python3 -c 'import time; print(f\"{time.time():.6f}\")' 2>/dev/null || date +%s.%N" 2>/dev/null || true)
            M1=$(date +%s.%N)
            if [ -n "$PI_EPOCH" ]; then
                SKEW_MS=$(python3 -c "m0=float('$M0'); m1=float('$M1'); pe=float('$PI_EPOCH'); mid=0.5*(m0+m1); print(f'{(pe-mid)*1000.0:.1f}')" 2>/dev/null || true)
                OVER_50=$(python3 -c "print(1 if abs(float('${SKEW_MS:-0}')) > 50.0 else 0)" 2>/dev/null || echo 0)
                if [ -n "$SKEW_MS" ] && [ "$OVER_50" = "1" ]; then
                    echo "  ⚠️  [WARN] Residual Pi-to-Laptop clock skew is ${SKEW_MS} ms (> 50 ms) — SLAM TF scan drops possible!"
                elif [ -n "$SKEW_MS" ]; then
                    echo "  ✅ Clock synchronized successfully with Raspberry Pi (skew=${SKEW_MS} ms)!"
                else
                    echo "  ✅ Clock synchronized successfully with Raspberry Pi!"
                fi
            else
                echo "  ✅ Clock synchronized successfully with Raspberry Pi!"
            fi
        else
            echo "  ⚠️  [WARN] Could not auto-sync clock over SSH (sudo -n date -u -s failed; check passwordless sudo or chrony)."
        fi
    else
        echo "  ⚠️  [WARN] Could not reach Raspberry Pi ($PI_IP) over passwordless SSH for clock sync."
    fi
    ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=accept-new "amr@$PI_IP" \
        "pkill -INT -f '[s]lam_toolbox|[a]sync_slam_toolbox_node|[s]tatic_transform_publisher.*map.*odom' 2>/dev/null || true" 2>/dev/null || true
fi

# 4. CRITICAL: Kill any lingering local localization / static transform publishers (map -> odom)
# and leftover SLAM / Nav2 / exploration nodes so SLAM Toolbox exclusively owns map -> odom!
LINGERING_PAT="static_transform_publisher.*map.*odom|nav2_amcl|amcl|[e]xplore_node|[c]ontroller_server|[v]elocity_smoother|[c]ollision_monitor|[p]lanner_server|[b]t_navigator|[s]lam_toolbox|[a]sync_slam_toolbox_node"
if pgrep -f "$LINGERING_PAT" >/dev/null 2>&1; then
    echo "[WARN] Found lingering local AMCL / SLAM / Nav2 / explore processes. Terminating cleanly..."
    pkill -INT -f "$LINGERING_PAT" || true
    sleep 0.5
    if pgrep -f "$LINGERING_PAT" >/dev/null 2>&1; then
        pkill -TERM -f "$LINGERING_PAT" || true
        sleep 0.4
    fi
fi

# 5. Check topic discovery to the Raspberry Pi
echo "[INFO] Verifying ROS 2 connection to Raspberry Pi ($PI_IP)..."
sleep 1.5

TOPICS=$(ros2 topic list --no-daemon 2>/dev/null || true)

if echo "$TOPICS" | grep -q "/scan"; then
    echo "✅ LiDAR /scan topic detected from Raspberry Pi!"
else
    echo "⚠️  LiDAR /scan topic not yet detected."
    echo "   Ensure the hardware stack is running on the Pi:"
    echo "     ssh amr@$PI_IP"
    echo "     cd ~/AMR && ./scripts/hardware/start_hardware.sh $LAPTOP_IP"
fi

if echo "$TOPICS" | grep -q "/odom\|/odometry/filtered"; then
    echo "✅ Odometry topic detected!"
else
    echo "⚠️  Odometry topic not yet detected. (Will attach once Pi starts)"
fi

echo ""
echo "=================================================================="
echo "  Launching SLAM Toolbox (Real Hardware Parameters) + RViz2"
echo "  - Fixed Frame : map"
echo "  - Map Topic   : /map"
echo "  - Laser Topic : /scan"
echo "  - Odom Frame  : odom"
echo "=================================================================="
echo ""

# 6. Launch Hardware SLAM Mapping
exec ros2 launch agv_description hardware_mapping.launch.py \
    use_sim_time:=false \
    slam_params_file:="$WS_DIR/src/agv_description/config/mapper_params_hardware.yaml" \
    rviz_config:="$WS_DIR/src/agv_description/config/agv_hardware_mapping.rviz" \
    use_rviz:="$USE_RVIZ"
