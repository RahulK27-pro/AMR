#!/usr/bin/env bash
# ==============================================================================
# install_pi_services.sh — One-time Raspberry Pi 5 Dependency & Systemd Setup
# ==============================================================================
# Run this directly on the Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy):
#   ./scripts/hardware/install_pi_services.sh
#   ./scripts/hardware/install_pi_services.sh --no-apt
#   ./scripts/hardware/install_pi_services.sh --no-service
#   ./scripts/hardware/install_pi_services.sh --port 8000
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
PI_USER="${SUDO_USER:-$(id -un)}"
PI_HOME="$(eval echo "~${PI_USER}")"

DO_APT=true
DO_SERVICE=true
DO_OS_HARDENING=true
BRIDGE_PORT=8000

while [ $# -gt 0 ]; do
    case "$1" in
        --no-apt) DO_APT=false; shift ;;
        --no-service) DO_SERVICE=false; shift ;;
        --no-os-hardening) DO_OS_HARDENING=false; shift ;;
        --port)
            if [ $# -lt 2 ]; then echo "[FAIL] --port requires a port number" >&2; exit 1; fi
            BRIDGE_PORT="$2"; shift 2 ;;
        --port=*)
            BRIDGE_PORT="${1#--port=}"; shift ;;
        *)
            echo "[WARN] Ignoring unknown argument: $1" >&2
            shift ;;
    esac
done

if ! [[ "$BRIDGE_PORT" =~ ^[0-9]+$ ]] || [ "$BRIDGE_PORT" -lt 1 ] || [ "$BRIDGE_PORT" -gt 65535 ]; then
    echo "[FAIL] Invalid port: $BRIDGE_PORT" >&2
    exit 1
fi

CYAN='\033[0;36m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; RED='\033[0;31m'; NC='\033[0m'
info() { echo -e "${CYAN}[INFO]${NC} $*"; }
ok()   { echo -e "${GREEN}[OK]${NC}   $*"; }
warn() { echo -e "${YELLOW}[WARN]${NC} $*"; }
fail() { echo -e "${RED}[FAIL]${NC} $*"; }

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
    if command -v sudo >/dev/null 2>&1; then
        if sudo -n true >/dev/null 2>&1; then
            SUDO="sudo -n"
        elif [ -t 0 ]; then
            SUDO="sudo"
        else
            warn "Non-interactive shell without passwordless sudo (sudo -n). Privileged steps may be skipped."
            SUDO="sudo -n"
        fi
    else
        fail "Please run as root or install sudo."
        exit 1
    fi
fi

echo "=================================================================="
echo "  AMR Raspberry Pi 5 Standalone Setup & Systemd Installer"
echo "  Workspace : $WS_DIR"
echo "  User      : $PI_USER ($PI_HOME)"
echo "  Port      : $BRIDGE_PORT"
echo "=================================================================="

# 1. Verify / Install ROS 2 Jazzy + System Python packages
APT_PACKAGES=(
    ros-jazzy-nav2-map-server
    ros-jazzy-nav2-amcl
    ros-jazzy-nav2-lifecycle-manager
    ros-jazzy-nav2-msgs
    ros-jazzy-nav2-controller
    ros-jazzy-nav2-mppi-controller
    ros-jazzy-nav2-planner
    ros-jazzy-nav2-navfn-planner
    ros-jazzy-nav2-behaviors
    ros-jazzy-nav2-bt-navigator
    ros-jazzy-nav2-velocity-smoother
    ros-jazzy-nav2-collision-monitor
    ros-jazzy-nav2-waypoint-follower
    ros-jazzy-nav2-costmap-2d
    ros-jazzy-nav2-smoother
    ros-jazzy-slam-toolbox
    ros-jazzy-robot-localization
    ros-jazzy-rmw-cyclonedds-cpp
    ros-jazzy-tf2-ros
    ros-jazzy-py-trees
    python3-yaml
    python3-scipy
    python3-opencv
    python3-serial
    python3-smbus2
    python3-lgpio
    python3-pil
    python3-numpy
    python3-pip
    lsof
    logrotate
)

if [ "$DO_APT" = true ]; then
    MISSING_PKGS=()
    for pkg in "${APT_PACKAGES[@]}"; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            MISSING_PKGS+=("$pkg")
        fi
    done
    if [ "${#MISSING_PKGS[@]}" -gt 0 ]; then
        info "Installing missing apt packages: ${MISSING_PKGS[*]}"
        $SUDO apt-get update
        $SUDO apt-get install -y "${MISSING_PKGS[@]}"
        ok "System & ROS 2 apt packages installed."
    else
        ok "All required ROS 2 & system Python apt packages are already installed."
    fi
else
    info "--no-apt specified — skipping apt dependency installation."
fi

# 2. Verify / Install FastAPI Bridge Python requirements
REQ_FILE="$WS_DIR/app/bridge/requirements.txt"
if [ -f "$REQ_FILE" ]; then
    if ! python3 -c "import fastapi, uvicorn, pydantic, PIL, numpy, websockets" >/dev/null 2>&1; then
        info "Installing Python bridge dependencies from $REQ_FILE..."
        pip install --break-system-packages -r "$REQ_FILE" 2>/dev/null || pip install -r "$REQ_FILE"
        ok "Bridge Python dependencies installed."
    else
        ok "Bridge Python dependencies already available."
    fi
fi

# 3. Verify ROS 2 workspace build
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    fail "/opt/ros/jazzy/setup.bash not found! Install ROS 2 Jazzy first."
    exit 1
fi

EXPLORE_BIN="$WS_DIR/install/explore_lite/lib/explore_lite/explore"
EXPLORE_STAMP="$WS_DIR/install/explore_lite/share/explore_lite/package.dsv"
EXPLORE_MSGS_STAMP="$WS_DIR/install/explore_lite_msgs/share/explore_lite_msgs/package.dsv"
BUILD_PKGS=""
if [ ! -f "$EXPLORE_MSGS_STAMP" ] || [ ! -f "$EXPLORE_STAMP" ] || [ ! -x "$EXPLORE_BIN" ] || \
   ( [ -d "$WS_DIR/src/m-explore-ros2" ] && [ -n "$(find "$WS_DIR/src/m-explore-ros2/explore" "$WS_DIR/src/m-explore-ros2/explore_lite_msgs" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$EXPLORE_STAMP" 2>/dev/null | head -n 1)" ] ); then
    BUILD_PKGS="explore_lite_msgs explore_lite"
fi

AGV_DESC_STAMP="$WS_DIR/install/agv_description/share/agv_description/package.dsv"
AGV_NAV_STAMP="$WS_DIR/install/agv_navigation/share/agv_navigation/package.dsv"
if [ ! -f "$AGV_DESC_STAMP" ] || [ ! -f "$AGV_NAV_STAMP" ] || \
   [ -n "$(find "$WS_DIR/src/agv_description" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$AGV_DESC_STAMP" 2>/dev/null | head -n 1)" ] || \
   [ -n "$(find "$WS_DIR/src/agv_navigation" -maxdepth 3 -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$AGV_NAV_STAMP" 2>/dev/null | head -n 1)" ]; then
    BUILD_PKGS="${BUILD_PKGS:+$BUILD_PKGS }agv_description agv_navigation"
fi

if [ -n "$BUILD_PKGS" ]; then
    info "Building $BUILD_PKGS in $WS_DIR..."
    bash -c "source /opt/ros/jazzy/setup.bash && cd '$WS_DIR' && colcon build --packages-select $BUILD_PKGS --symlink-install"
    ok "ROS 2 workspace build complete."
else
    ok "ROS 2 workspace overlay up-to-date ($WS_DIR/install/)."
fi

# 4. Install & Enable amr-bridge.service
if [ "$DO_SERVICE" = true ]; then
    mkdir -p "$WS_DIR/logs"
    chmod +x "$WS_DIR/app/bridge/run_bridge.sh" "$WS_DIR/scripts/hardware/start_hardware.sh" 2>/dev/null || true

    SERVICE_PATH="/etc/systemd/system/amr-bridge.service"
    AFTER_UNITS="network-online.target"
    if systemctl list-unit-files tailscaled.service >/dev/null 2>&1; then
        AFTER_UNITS="$AFTER_UNITS tailscaled.service"
    fi

    info "Installing systemd unit $SERVICE_PATH..."
    $SUDO tee "$SERVICE_PATH" >/dev/null <<EOF
[Unit]
Description=AMR Control Bridge & Web Dashboard (Local Pi 5 Mode)
After=$AFTER_UNITS
Wants=network-online.target

[Service]
Type=simple
User=$PI_USER
WorkingDirectory=$WS_DIR
Environment=HOME=$PI_HOME
Environment=AMR_WS=$WS_DIR
Environment=NO_COLOR=1
Environment=RCUTILS_COLORIZED_OUTPUT=0
Environment=PYTHONUNBUFFERED=1
MemoryHigh=1536M
MemoryMax=2560M
TasksMax=512
LimitNOFILE=8192
ExecStartPre=+/bin/bash -c 'mkdir -p "$WS_DIR/logs" && touch "$WS_DIR/logs/bridge_service.log" && chown $PI_USER:$PI_USER "$WS_DIR/logs/bridge_service.log"'
ExecStart=/bin/bash $WS_DIR/app/bridge/run_bridge.sh 127.0.0.1 --port $BRIDGE_PORT
Restart=on-failure
RestartSec=3
TimeoutStopSec=15
StandardOutput=append:$WS_DIR/logs/bridge_service.log
StandardError=append:$WS_DIR/logs/bridge_service.log

[Install]
WantedBy=multi-user.target
EOF

    $SUDO systemctl daemon-reload
    $SUDO systemctl enable amr-bridge.service
    $SUDO systemctl restart amr-bridge.service
    ok "amr-bridge.service enabled and started."

    # Allow passwordless auto-restart of amr-bridge.service for sync_to_pi.sh
    SUDOERS_FILE="/etc/sudoers.d/amr-bridge"
    SYSCTL_BIN=$(readlink -f "$(command -v systemctl)" 2>/dev/null || echo "/usr/bin/systemctl")
    SUDOERS_LINE="$PI_USER ALL=(ALL) NOPASSWD: $SYSCTL_BIN restart amr-bridge.service, /bin/systemctl restart amr-bridge.service"
    info "Configuring passwordless service restart in $SUDOERS_FILE..."
    if echo "$SUDOERS_LINE" | $SUDO tee "$SUDOERS_FILE" >/dev/null && \
       $SUDO chmod 0440 "$SUDOERS_FILE" && \
       $SUDO visudo -cf "$SUDOERS_FILE" >/dev/null 2>&1; then
        ok "Configured passwordless restart for amr-bridge.service."
    else
        $SUDO rm -f "$SUDOERS_FILE" 2>/dev/null || true
        warn "Could not validate $SUDOERS_FILE — removed to keep sudoers safe."
    fi
else
    info "--no-service specified — skipping systemd unit installation."
fi

if [ "$DO_OS_HARDENING" = true ] && [ -f "$SCRIPT_DIR/harden_pi_os.sh" ]; then
    chmod +x "$SCRIPT_DIR/harden_pi_os.sh" 2>/dev/null || true
    if [ -t 0 ]; then
        bash "$SCRIPT_DIR/harden_pi_os.sh" --ws-dir "$WS_DIR" --user "$PI_USER" --interactive || true
    else
        bash "$SCRIPT_DIR/harden_pi_os.sh" --ws-dir "$WS_DIR" --user "$PI_USER" || true
    fi
fi

TS_IP=$(tailscale ip -4 2>/dev/null | head -n1 || true)
LAN_IP=$(hostname -I 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i !~ /^100\./ && $i !~ /^127\./) {print $i; exit}}' || true)

echo ""
echo "=================================================================="
echo "  Pi 5 Standalone Setup Complete!"
if [ -n "$TS_IP" ]; then
echo "  Phone URL (Tailscale) : http://$TS_IP:$BRIDGE_PORT"
fi
if [ -n "$LAN_IP" ]; then
echo "  Phone URL (Wi-Fi/LAN) : http://$LAN_IP:$BRIDGE_PORT"
fi
echo "  Local URL             : http://127.0.0.1:$BRIDGE_PORT"
echo "  Service logs          : $WS_DIR/logs/bridge_service.log"
echo "  Status check          : sudo systemctl status amr-bridge.service"
echo "=================================================================="
