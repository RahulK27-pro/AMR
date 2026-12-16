#!/bin/bash
# run_bridge.sh — Start the AMR control bridge server
# =====================================================
# Supports both Simulation (default) and Real Hardware modes:
#   ./run_bridge.sh                    # Simulation mode (ROS_LOCALHOST_ONLY=1, use_sim_time=true)
#   ./run_bridge.sh sim                # Simulation mode
#   ./run_bridge.sh hardware [PI_IP]   # Real Hardware mode (CycloneDDS Domain 7, use_sim_time=false)
#   ./run_bridge.sh 10.244.248.208     # Shorthand for hardware mode targeting PI_IP

set -e

BRIDGE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "$BRIDGE_DIR/../.." && pwd)"
if [ -f "$WS_ROOT/scripts/hardware/pi_defaults.sh" ]; then
    source "$WS_ROOT/scripts/hardware/pi_defaults.sh"
fi

AMR_MODE="${AMR_MODE:-sim}"
AMR_PI_IP="${AMR_PI_IP:-${AMR_DEFAULT_PI_IP:-100.94.180.64}}"
AMR_BRIDGE_PORT="${AMR_BRIDGE_PORT:-8000}"

_is_ip_or_local() {
    [[ "$1" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || [ "$1" = "localhost" ] || [ "$1" = "::1" ] || [ "$1" = "local" ] || [ "$1" = "pi" ]
}

POSITIONAL_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --port)
            if [ $# -lt 2 ]; then
                echo "[ERROR] --port requires a port number" >&2
                exit 1
            fi
            AMR_BRIDGE_PORT="$2"
            shift 2
            ;;
        --port=*)
            AMR_BRIDGE_PORT="${1#--port=}"
            shift
            ;;
        --mode)
            if [ $# -lt 2 ]; then
                echo "[ERROR] --mode requires 'sim' or 'hardware'" >&2
                exit 1
            fi
            AMR_MODE="$2"
            shift 2
            ;;
        --mode=*)
            AMR_MODE="${1#--mode=}"
            shift
            ;;
        --pi-ip)
            if [ $# -lt 2 ]; then
                echo "[ERROR] --pi-ip requires an address" >&2
                exit 1
            fi
            AMR_PI_IP="$2"
            shift 2
            ;;
        --pi-ip=*)
            AMR_PI_IP="${1#--pi-ip=}"
            shift
            ;;
        *)
            POSITIONAL_ARGS+=("$1")
            shift
            ;;
    esac
done

ARG1="${POSITIONAL_ARGS[0]:-}"
ARG2="${POSITIONAL_ARGS[1]:-}"

if [ -n "$ARG1" ] && _is_ip_or_local "$ARG1"; then
    AMR_MODE="hardware"
    if [ "$ARG1" = "local" ] || [ "$ARG1" = "pi" ]; then
        AMR_PI_IP="127.0.0.1"
    else
        AMR_PI_IP="$ARG1"
    fi
elif [ "$ARG1" = "hardware" ] || [ "$ARG1" = "hw" ]; then
    AMR_MODE="hardware"
    if [ -n "$ARG2" ] && _is_ip_or_local "$ARG2"; then
        if [ "$ARG2" = "local" ] || [ "$ARG2" = "pi" ]; then
            AMR_PI_IP="127.0.0.1"
        else
            AMR_PI_IP="$ARG2"
        fi
    fi
elif [ "$ARG1" = "sim" ] || [ "$ARG1" = "simulation" ]; then
    AMR_MODE="sim"
    if [ -n "$ARG2" ] && _is_ip_or_local "$ARG2"; then
        AMR_PI_IP="$ARG2"
    fi
fi

if [ "$AMR_MODE" = "hw" ]; then
    AMR_MODE="hardware"
elif [ "$AMR_MODE" = "simulation" ]; then
    AMR_MODE="sim"
fi

if ! [[ "$AMR_BRIDGE_PORT" =~ ^[0-9]+$ ]] || [ "$AMR_BRIDGE_PORT" -lt 1 ] || [ "$AMR_BRIDGE_PORT" -gt 65535 ]; then
    echo "[ERROR] Invalid bridge port: $AMR_BRIDGE_PORT" >&2
    exit 1
fi

echo "=============================================="
echo "  AMR Control Bridge Server v2.1"
echo "  Workspace : $WS_ROOT"
echo "  Mode      : $AMR_MODE"
if [ "$AMR_MODE" = "hardware" ]; then
echo "  Target Pi : $AMR_PI_IP"
fi
echo "  Port      : $AMR_BRIDGE_PORT"
echo "=============================================="

# Source ROS 2 if not already sourced
if [ -z "$ROS_DISTRO" ]; then
    echo "[bridge] Sourcing ROS 2 Jazzy..."
    source /opt/ros/jazzy/setup.bash
fi

# Source workspace overlay
if [ -f "$WS_ROOT/install/setup.bash" ]; then
    echo "[bridge] Sourcing workspace overlay: $WS_ROOT/install/setup.bash"
    source "$WS_ROOT/install/setup.bash"
else
    echo "[WARN] Workspace overlay not found. Run 'colcon build' first."
fi

# Export workspace root & mode config
export AMR_WS="$WS_ROOT"
export AMR_MODE="$AMR_MODE"
export AMR_PI_IP="$AMR_PI_IP"
export AMR_BRIDGE_PORT="$AMR_BRIDGE_PORT"

if [ "$AMR_MODE" = "hardware" ]; then
    unset ROS_LOCALHOST_ONLY
    if [ "$AMR_PI_IP" = "127.0.0.1" ] || [ "$AMR_PI_IP" = "localhost" ] || [ "$AMR_PI_IP" = "::1" ]; then
        # Local Pi 5 mode: unified loopback CycloneDDS config (multicast disabled, avoids lo multicast warning)
        export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
        export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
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
    elif [ -f "$WS_ROOT/scripts/hardware/env_hardware.sh" ]; then
        source "$WS_ROOT/scripts/hardware/env_hardware.sh" "$AMR_PI_IP"
    else
        export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
        export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
        if [ -f "$WS_ROOT/config/cyclonedds.xml" ]; then
            export CYCLONEDDS_URI="file://$WS_ROOT/config/cyclonedds.xml"
        fi
    fi
else
    # Ensure loopback isolation in simulation so external Wi-Fi/Ethernet changes never drop ROS 2 DDS
    export ROS_LOCALHOST_ONLY=1
    unset CYCLONEDDS_URI
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
fi

# Install Python bridge deps if missing; warn cleanly if ROS/vision packages need install_pi_services.sh
echo "[bridge] Checking Python dependencies..."
if ! python3 -c "import fastapi, uvicorn, pydantic, PIL, numpy, websockets" 2>/dev/null; then
    pip install --break-system-packages -q -r "$BRIDGE_DIR/requirements.txt" 2>/dev/null || \
    pip install -q -r "$BRIDGE_DIR/requirements.txt"
fi
if ! python3 -c "import yaml, scipy, cv2" 2>/dev/null; then
    echo "[WARN] Optional/ROS Python packages (yaml, scipy, cv2) missing. On Pi 5 run: $WS_ROOT/scripts/hardware/install_pi_services.sh"
fi

# Gracefully terminate any existing bridge server instances on AMR_BRIDGE_PORT (avoiding orphan leaks)
OLD_PID=$(lsof -Pi :"$AMR_BRIDGE_PORT" -sTCP:LISTEN -t 2>/dev/null || true)
if [ -n "$OLD_PID" ]; then
    echo "[bridge] Port $AMR_BRIDGE_PORT is already in use by PID $OLD_PID. Stopping previous instance gracefully..."
    kill -TERM $OLD_PID 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16; do
        STILL_ALIVE=""
        for p in $OLD_PID; do
            if kill -0 "$p" 2>/dev/null; then
                STILL_ALIVE="1"
                break
            fi
        done
        if [ -z "$STILL_ALIVE" ]; then
            break
        fi
        sleep 0.25
    done
    for p in $OLD_PID; do
        if kill -0 "$p" 2>/dev/null; then
            echo "[bridge] Previous bridge PID $p did not exit after SIGTERM; escalating to SIGKILL."
            kill -KILL "$p" 2>/dev/null || true
        fi
    done
fi

echo ""
echo "[bridge] Starting FastAPI bridge on http://0.0.0.0:$AMR_BRIDGE_PORT (mode=$AMR_MODE)"
echo "[bridge] WebSocket telemetry: ws://0.0.0.0:$AMR_BRIDGE_PORT/ws/telemetry"
echo "[bridge] Map endpoint:        http://0.0.0.0:$AMR_BRIDGE_PORT/api/map"
if [ "$AMR_MODE" = "hardware" ] && { [ "$AMR_PI_IP" = "127.0.0.1" ] || [ "$AMR_PI_IP" = "localhost" ] || [ "$AMR_PI_IP" = "::1" ]; }; then
    _TS_IP=$(tailscale ip -4 2>/dev/null | head -n1 || true)
    _LAN_IP=$(hostname -I 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i !~ /^100\./ && $i !~ /^127\./) {print $i; exit}}' || true)
    [ -n "$_TS_IP" ] && echo "[bridge] Tailscale URL:       http://$_TS_IP:$AMR_BRIDGE_PORT"
    [ -n "$_LAN_IP" ] && echo "[bridge] Wi-Fi / LAN URL:     http://$_LAN_IP:$AMR_BRIDGE_PORT"
fi
echo ""
echo "Open web dashboard at:  http://localhost:$AMR_BRIDGE_PORT  (or dev server http://localhost:5173)"
echo ""

export RCUTILS_LOGGING_SEVERITY_THRESHOLD=ERROR
export PYTHONUNBUFFERED=1
if [ ! -t 1 ]; then
    export NO_COLOR=1
    export RCUTILS_COLORIZED_OUTPUT=0
fi
if [ "$AMR_MODE" = "sim" ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    export MESA_GL_VERSION_OVERRIDE=3.3
else
    unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER
fi

exec python3 "$BRIDGE_DIR/bridge_server.py" --mode "$AMR_MODE" --pi-ip "$AMR_PI_IP" --port "$AMR_BRIDGE_PORT"
