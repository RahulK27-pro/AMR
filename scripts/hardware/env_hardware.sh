#!/usr/bin/env bash
# ==============================================================================
# env_hardware.sh
# ==============================================================================
# Source this file to configure your current terminal for the AMR robot:
#   source scripts/hardware/env_hardware.sh [PI_IP]
# ==============================================================================

unalias ros2 2>/dev/null || true

if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi

_ENV_HW_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_ENV_HW_WS_DIR="$(cd "$_ENV_HW_SCRIPT_DIR/../.." && pwd)"
if [ -f "$_ENV_HW_SCRIPT_DIR/pi_defaults.sh" ]; then
    source "$_ENV_HW_SCRIPT_DIR/pi_defaults.sh"
fi
if [ -f "$_ENV_HW_WS_DIR/install/setup.bash" ]; then
    source "$_ENV_HW_WS_DIR/install/setup.bash"
fi

DEFAULT_PI_IP="${AMR_DEFAULT_PI_IP:-100.94.180.64}"
# Only treat $1 as PI_IP if it matches an IPv4/localhost format
if [[ "$1" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || [ "$1" = "localhost" ] || [ "$1" = "::1" ]; then
    PI_IP="$1"
else
    PI_IP="${AMR_PI_IP:-$DEFAULT_PI_IP}"
fi

# Auto-detect local interface IP on route to PI_IP (fallback to autodetermine)
if [ "$PI_IP" = "127.0.0.1" ] || [ "$PI_IP" = "localhost" ] || [ "$PI_IP" = "::1" ]; then
    LOCAL_IP="127.0.0.1"
    NET_IFACE_XML="<NetworkInterface address=\"127.0.0.1\"/>"
    PEER_XML='        <Peer Address="127.0.0.1"/>'
else
    LOCAL_IP=$(ip route get "$PI_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' || true)
    if [ -z "$LOCAL_IP" ]; then
        LOCAL_IP=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
    fi
    if [ -n "$LOCAL_IP" ]; then
        NET_IFACE_XML="<NetworkInterface address=\"$LOCAL_IP\"/>"
    else
        NET_IFACE_XML="<NetworkInterface autodetermine=\"true\"/>"
    fi
    PEER_XML="        <Peer Address=\"127.0.0.1\"/>
        <Peer Address=\"$PI_IP\"/>"
fi

# Dynamically ensure CycloneDDS XML binds cleanly with multicast disabled
if [ "$PI_IP" = "127.0.0.1" ] || [ "$PI_IP" = "localhost" ] || [ "$PI_IP" = "::1" ]; then
    _CDDS_FILE="/tmp/cyclonedds_local_pi.xml"
else
    mkdir -p "$_ENV_HW_WS_DIR/config"
    _CDDS_FILE="$_ENV_HW_WS_DIR/config/cyclonedds.xml"
fi
cat <<EOF > "$_CDDS_FILE"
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
$PEER_XML
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

export ROS_DOMAIN_ID=7
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$_CDDS_FILE"

# Smart wrapper to bypass WSL2 loopback daemon socket timeouts
ros2() {
    if [ "$1" = "node" ] && [ "$2" = "list" ]; then
        shift 2
        command ros2 node list --no-daemon "$@"
    elif [ "$1" = "topic" ] && [ "$2" = "list" ]; then
        shift 2
        command ros2 topic list --no-daemon "$@"
    elif [ "$1" = "topic" ] && [ "$2" = "hz" ]; then
        shift 2
        command ros2 topic hz --no-daemon "$@"
    elif [ "$1" = "topic" ] && [ "$2" = "echo" ]; then
        shift 2
        command ros2 topic echo --no-daemon "$@"
    else
        command ros2 "$@"
    fi
}

echo "=================================================================="
echo "  [OK] Terminal configured for AMR Physical Robot Stack"
echo "  ROS_DOMAIN_ID       : 7"
echo "  RMW_IMPLEMENTATION  : rmw_cyclonedds_cpp"
echo "  Interface           : ${LOCAL_IP:-auto}"
echo "  CYCLONEDDS_URI      : $CYCLONEDDS_URI (Unicast -> $PI_IP)"
echo "=================================================================="
