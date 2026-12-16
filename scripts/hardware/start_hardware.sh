#!/usr/bin/env bash
# ==============================================================================
# AMR Master Physical Hardware Startup Script (Raspberry Pi 5)
# ==============================================================================
# Usage:
#   ./scripts/hardware/start_hardware.sh [LAPTOP_IP]
#
# Examples:
#   ./scripts/hardware/start_hardware.sh                # Local domain 7 multicast
#   ./scripts/hardware/start_hardware.sh 10.73.81.140   # Connects unicast to remote Laptop RViz
# ==============================================================================

set -e

LAPTOP_IP=""
if [[ "$1" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
    LAPTOP_IP="$1"
    shift
fi

echo "=================================================================="
echo "  Starting AMR Hardware Stack (Pi 5 + RMCS-2305 + MPU-6500 + X2)  "
if [ -n "$LAPTOP_IP" ]; then
echo "  Target Remote Laptop RViz : $LAPTOP_IP"
fi
echo "=================================================================="

# 1. Source ROS 2 Core
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
    echo "[OK] Sourced ROS 2 Jazzy"
else
    echo "[ERROR] /opt/ros/jazzy/setup.bash not found!"
    exit 1
fi

# 2. Source YDLIDAR Workspace if present
if [ -f "$HOME/ydlidar_ws/install/setup.bash" ]; then
    source "$HOME/ydlidar_ws/install/setup.bash"
    echo "[OK] Sourced YDLIDAR driver workspace"
fi

# 3. Source AMR Workspace
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

# Auto-build if installed files are missing or source files were updated
if [ ! -f "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_bringup.launch.py" ] || \
   [ ! -f "$WS_DIR/install/agv_description/share/agv_description/config/ydlidar_x2.yaml" ] || \
   [ "$WS_DIR/src/agv_description/urdf/warehouse_agv.urdf" -nt "$WS_DIR/install/agv_description/share/agv_description/urdf/warehouse_agv.urdf" ] || \
   [ "$WS_DIR/src/agv_description/launch/hardware_bringup.launch.py" -nt "$WS_DIR/install/agv_description/share/agv_description/launch/hardware_bringup.launch.py" ] || \
   [ "$WS_DIR/src/agv_description/config/ekf_hardware.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/ekf_hardware.yaml" ] || \
   [ "$WS_DIR/src/agv_description/config/mapper_params_hardware.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/mapper_params_hardware.yaml" ] || \
   [ "$WS_DIR/src/agv_description/config/ydlidar_x2.yaml" -nt "$WS_DIR/install/agv_description/share/agv_description/config/ydlidar_x2.yaml" ] || \
   ( [ -f "$WS_DIR/src/agv_description/config/motor_feedforward.json" ] && \
     ( [ ! -f "$WS_DIR/install/agv_description/share/agv_description/config/motor_feedforward.json" ] || \
       [ "$WS_DIR/src/agv_description/config/motor_feedforward.json" -nt "$WS_DIR/install/agv_description/share/agv_description/config/motor_feedforward.json" ] ) ) || \
   [ "$WS_DIR/src/agv_description/scripts/amr_hardware_drive_node.py" -nt "$WS_DIR/install/agv_description/lib/agv_description/amr_hardware_drive_node.py" ] || \
   [ "$WS_DIR/src/agv_description/scripts/amr_imu_node.py" -nt "$WS_DIR/install/agv_description/lib/agv_description/amr_imu_node.py" ] || \
   [ "$WS_DIR/src/agv_description/scripts/amr_lidar_node.py" -nt "$WS_DIR/install/agv_description/lib/agv_description/amr_lidar_node.py" ]; then
    echo "[INFO] Build or source update detected. Building agv_description package..."
    (cd "$WS_DIR" && colcon build --packages-select agv_description --symlink-install)
fi

if [ -d "$WS_DIR/src/agv_navigation" ]; then
    AGV_NAV_STAMP="$WS_DIR/install/agv_navigation/share/agv_navigation/package.dsv"
    if [ ! -f "$AGV_NAV_STAMP" ] || \
       [ "$WS_DIR/src/agv_navigation/setup.py" -nt "$AGV_NAV_STAMP" ] || \
       [ -n "$(find "$WS_DIR/src/agv_navigation/agv_navigation" -maxdepth 2 -name '*.py' -newer "$AGV_NAV_STAMP" 2>/dev/null)" ]; then
        echo "[INFO] Build or source update detected. Building agv_navigation package..."
        (cd "$WS_DIR" && colcon build --packages-select agv_navigation --symlink-install)
    fi
fi

if [ -d "$WS_DIR/src/m-explore-ros2/explore" ]; then
    EXPLORE_BIN="$WS_DIR/install/explore_lite/lib/explore_lite/explore"
    EXPLORE_STAMP="$WS_DIR/install/explore_lite/share/explore_lite/package.dsv"
    EXPLORE_MSGS_STAMP="$WS_DIR/install/explore_lite_msgs/share/explore_lite_msgs/package.dsv"
    if [ ! -f "$EXPLORE_MSGS_STAMP" ] || [ ! -f "$EXPLORE_STAMP" ] || [ ! -x "$EXPLORE_BIN" ] || \
       [ -n "$(find "$WS_DIR/src/m-explore-ros2/explore" "$WS_DIR/src/m-explore-ros2/explore_lite_msgs" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$EXPLORE_STAMP" 2>/dev/null | head -n 1)" ]; then
        echo "[INFO] Build or source update detected. Building explore_lite_msgs & explore_lite..."
        (cd "$WS_DIR" && colcon build --packages-select explore_lite_msgs explore_lite --symlink-install)
    fi
fi

if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
    echo "[OK] Sourced AMR workspace"
else
    echo "[ERROR] $WS_DIR/install/setup.bash not found! Run colcon build first."
    exit 1
fi

# Set ROS Domain ID (stack uses domain 7)
export ROS_DOMAIN_ID=7
echo "[OK] ROS_DOMAIN_ID=7"

# 4. Configure CycloneDDS (Domain 7): unified local loopback when onboard, or unicast peer to Laptop
unset ROS_LOCALHOST_ONLY
if dpkg -s ros-jazzy-rmw-cyclonedds-cpp >/dev/null 2>&1; then
    if [ -n "$LAPTOP_IP" ]; then
        CFG_FILE="/tmp/cyclonedds_pi.xml"
        PI_MY_IP=$(ip route get "$LAPTOP_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' || true)
        if [ -z "$PI_MY_IP" ]; then
            PI_MY_IP=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
        fi
        if [ -n "$PI_MY_IP" ]; then
            NET_IFACE_XML="<NetworkInterface address=\"$PI_MY_IP\"/>"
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
        <Peer Address="$LAPTOP_IP"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export CYCLONEDDS_URI="file://$CFG_FILE"
        echo "[OK] Configured CycloneDDS (rmw_cyclonedds_cpp) bound to ${PI_MY_IP:-auto} -> Peer $LAPTOP_IP"
    else
        CFG_FILE="/tmp/cyclonedds_local_pi.xml"
        if [ -f "$SCRIPT_DIR/pi_defaults.sh" ]; then
            source "$SCRIPT_DIR/pi_defaults.sh"
            amr_write_local_cyclonedds_xml "$CFG_FILE"
        else
            cat <<'EOF' > "$CFG_FILE"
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
        export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
        export CYCLONEDDS_URI="file://$CFG_FILE"
        echo "[OK] Configured unified local Pi CycloneDDS ($CFG_FILE, multicast disabled)"
    fi
else
    echo "[WARN] ros-jazzy-rmw-cyclonedds-cpp is not installed on Pi."
    echo "       If laptop RViz cannot see topics over Wi-Fi, install it on Pi via:"
    echo "         sudo apt update && sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp"
fi

# 5. Launch Master Hardware Stack
echo "Launching hardware_bringup.launch.py..."
ros2 launch agv_description hardware_bringup.launch.py "$@"
