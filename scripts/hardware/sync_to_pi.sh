#!/usr/bin/env bash
# ==============================================================================
# sync_to_pi.sh  —  Bidirectional sync between Laptop and Raspberry Pi
# ==============================================================================
#
# Usage:
#   ./scripts/hardware/sync_to_pi.sh [push|pull|both] [PI_IP_OR_HOST] [--no-build] [--no-ui-build] [--no-restart]
#   ./scripts/hardware/sync_to_pi.sh                       # Push src + scripts + maps + app to Pi (auto-builds UI/ROS if changed)
#   ./scripts/hardware/sync_to_pi.sh push [PI_IP_OR_HOST]  # Same as default
#   ./scripts/hardware/sync_to_pi.sh push --no-build       # Push without running remote colcon build
#   ./scripts/hardware/sync_to_pi.sh push --no-ui-build    # Skip automatic npm run build for web_dashboard
#   ./scripts/hardware/sync_to_pi.sh push --no-restart     # Skip restarting amr-bridge.service on Pi
#   ./scripts/hardware/sync_to_pi.sh pull [PI_IP_OR_HOST]  # Pull maps & logs saved on Pi back to laptop
#   ./scripts/hardware/sync_to_pi.sh both [PI_IP_OR_HOST]  # Push first, then pull
#   ./scripts/hardware/sync_to_pi.sh [PI_IP_OR_HOST]       # IP or MagicDNS host as first arg → push
#
# Examples:
#   ./scripts/hardware/sync_to_pi.sh                       # Push to 10.244.248.208
#   ./scripts/hardware/sync_to_pi.sh 192.168.1.50          # Push to custom IP
#   ./scripts/hardware/sync_to_pi.sh pull 192.168.1.50     # Pull maps from custom IP
#   ./scripts/hardware/sync_to_pi.sh both                  # Full bidirectional sync
#
# Pi-side workspace:   amr@<PI_IP>:~/AMR/
# Laptop workspace:    auto-detected (2 levels up from scripts/hardware/)
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
if [ -f "$SCRIPT_DIR/pi_defaults.sh" ]; then
    source "$SCRIPT_DIR/pi_defaults.sh"
fi

# ---------------------------------------------------------------------------
# Argument & environment configuration
# ---------------------------------------------------------------------------
DIRECTION="push"
DO_BUILD=true
DO_UI_BUILD=true
DO_RESTART=true
PI_IP="${PI_IP:-${AMR_PI_IP:-${AMR_DEFAULT_PI_IP:-100.94.180.64}}}"
PI_USER="${PI_USER:-${AMR_PI_USER:-amr}}"
PI_DIR="${PI_DIR:-${AMR_PI_DIR:-}}"

while [ $# -gt 0 ]; do
    case "$1" in
        push|pull|both) DIRECTION="$1"; shift ;;
        --no-build) DO_BUILD=false; shift ;;
        --no-ui-build) DO_UI_BUILD=false; shift ;;
        --no-restart) DO_RESTART=false; shift ;;
        --host)
            if [ $# -lt 2 ]; then echo "[FAIL] --host requires a value" >&2; exit 1; fi
            PI_IP="$2"; shift 2 ;;
        --host=*)
            PI_IP="${1#--host=}"; shift ;;
        --user)
            if [ $# -lt 2 ]; then echo "[FAIL] --user requires a value" >&2; exit 1; fi
            PI_USER="$2"; shift 2 ;;
        --user=*)
            PI_USER="${1#--user=}"; shift ;;
        --pi-dir)
            if [ $# -lt 2 ]; then echo "[FAIL] --pi-dir requires a path" >&2; exit 1; fi
            PI_DIR="$2"; shift 2 ;;
        --pi-dir=*)
            PI_DIR="${1#--pi-dir=}"; shift ;;
        --*)
            echo "[WARN] Ignoring unknown flag: $1" >&2
            shift ;;
        *)
            PI_IP="$1"; shift ;;
    esac
done

if ! [[ "$PI_IP" =~ ^[A-Za-z0-9._:-]+$ ]] || ! [[ "$PI_USER" =~ ^[A-Za-z0-9_.-]+$ ]]; then
    echo "[FAIL] Invalid PI_USER or PI_IP" >&2
    exit 1
fi

PI="$PI_USER@$PI_IP"
SSH_OPTS=(-o ConnectTimeout=4 -o BatchMode=yes -o StrictHostKeyChecking=accept-new)
RSYNC_SSH="ssh -o ConnectTimeout=4 -o BatchMode=yes -o StrictHostKeyChecking=accept-new"

_remote_ws_mkdir() {
    local sub_rel="$1"
    ssh "${SSH_OPTS[@]}" "$PI" bash -s -- "$PI_DIR" "$sub_rel" <<'EOF'
set -e
case "$1" in
    "~") PI_WS="$HOME" ;;
    "~/"*) PI_WS="$HOME/${1#~/}" ;;
    *) PI_WS="$1" ;;
esac
mkdir -p "$PI_WS/$2"
EOF
}

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
info()    { echo -e "${CYAN}[INFO]${NC} $*"; }
ok()      { echo -e "${GREEN}[OK]${NC}   $*"; }
warn()    { echo -e "${YELLOW}[WARN]${NC} $*"; }
fail()    { echo -e "${RED}[FAIL]${NC} $*"; }

echo "======================================================================"
echo "  AMR File Sync  |  Mode: $DIRECTION  |  Pi: $PI"
echo "======================================================================"

# ---------------------------------------------------------------------------
# 0. Reachability check & Pi workspace auto-detection
# ---------------------------------------------------------------------------
info "Checking Pi reachability..."
if ! ping -c1 -W2 "$PI_IP" &>/dev/null; then
    fail "Pi ($PI_IP) is not reachable. Check Wi-Fi / cable."
    exit 1
fi
ok "Pi is reachable."

if [ -z "$PI_DIR" ]; then
    PI_DIR=$(ssh "${SSH_OPTS[@]}" "$PI" \
        'if [ -d "$HOME/AMR/AMR-main/src" ] || [ -f "$HOME/AMR/AMR-main/scripts/hardware/start_hardware.sh" ]; then echo "~/AMR/AMR-main"; elif [ -d "$HOME/AMR/src" ] || [ -f "$HOME/AMR/scripts/hardware/start_hardware.sh" ]; then echo "~/AMR"; else echo "~/AMR"; fi' \
        2>/dev/null || echo "~/AMR")
fi
PI_DIR="${PI_DIR%/}"
if [ -z "$PI_DIR" ]; then
    PI_DIR="~/AMR"
fi

PI_AMR="$PI:$PI_DIR"
info "Target Pi workspace: $PI_DIR"

# ---------------------------------------------------------------------------
# 1. Clock sync (sub-second RTT-compensated to reduce SLAM TF message-filter drops)
# ---------------------------------------------------------------------------
info "Syncing system clock (sub-second RTT-compensated)..."
T0=$(date +%s.%N)
if ssh "${SSH_OPTS[@]}" "$PI" "true" &>/dev/null; then
    T1=$(date +%s.%N)
    TARGET_EPOCH=$(python3 -c "t0=float('$T0'); t1=float('$T1'); print(f'{t1 + 0.5*(t1-t0):.6f}')" 2>/dev/null || date +%s.%N)
    if [[ "$TARGET_EPOCH" =~ ^[0-9]+(\.[0-9]+)?$ ]] && ssh "${SSH_OPTS[@]}" \
           "$PI" bash -s -- "$TARGET_EPOCH" <<'EOF' &>/dev/null; then
sudo -n date -u -s "@$1"
EOF
        M0=$(date +%s.%N)
        PI_EPOCH=$(ssh "${SSH_OPTS[@]}" \
            "$PI" "python3 -c 'import time; print(f\"{time.time():.6f}\")' 2>/dev/null || date +%s.%N" 2>/dev/null || true)
        M1=$(date +%s.%N)
        if [ -n "$PI_EPOCH" ]; then
            SKEW_MS=$(python3 -c "m0=float('$M0'); m1=float('$M1'); pe=float('$PI_EPOCH'); mid=0.5*(m0+m1); print(f'{(pe-mid)*1000.0:.1f}')" 2>/dev/null || true)
            OVER_50=$(python3 -c "print(1 if abs(float('${SKEW_MS:-0}')) > 50.0 else 0)" 2>/dev/null || echo 0)
            if [ -n "$SKEW_MS" ] && [ "$OVER_50" = "1" ]; then
                warn "Clock synced, but residual skew is ${SKEW_MS} ms (> 50 ms)."
            elif [ -n "$SKEW_MS" ]; then
                ok "Clock synchronized (skew=${SKEW_MS} ms)."
            else
                ok "Clock synchronized."
            fi
        else
            ok "Clock synchronized."
        fi
    else
        warn "Could not sync clock (passwordless sudo may not be configured)."
        warn "  Run manually on Pi: sudo date -u -s '@$(date +%s.%N)'"
    fi
else
    warn "Could not reach Pi over passwordless SSH for clock sync."
fi

# ---------------------------------------------------------------------------
# PUSH — laptop → Pi
# ---------------------------------------------------------------------------
do_push() {
    echo ""
    echo "──────────────────────────────────────────────"
    info "PUSH  →  Laptop → Pi ($PI_IP:$PI_DIR)"
    echo "──────────────────────────────────────────────"

    # 1. ROS2 source packages (Python nodes, launch files, URDF, configs)
    info "[1/6] Syncing src/ (ROS2 packages)..."
    SRC_SYNC_OUT=$(rsync -avz -e "$RSYNC_SSH" --delete --itemize-changes \
        --exclude='build' --exclude='install' --exclude='log' \
        --exclude='.git' --exclude='*.pyc' --exclude='__pycache__' \
        --exclude='node_modules' --exclude='.venv*' \
        --exclude='cyclonedds.xml' \
        "$WS_DIR/src/" "$PI_AMR/src/")
    echo "$SRC_SYNC_OUT"
    SRC_CHANGED=0
    if echo "$SRC_SYNC_OUT" | grep -qE '^[<>ch.*]'; then
        SRC_CHANGED=1
    fi
    ok "src/ synced."

    # 2. Hardware & diagnostic scripts (exclude laptop-specific config/cyclonedds.xml)
    info "[2/6] Syncing scripts/hardware/ and scripts/diagnostics/ (excluding config/cyclonedds.xml)..."
    _remote_ws_mkdir "scripts/hardware"
    _remote_ws_mkdir "scripts/diagnostics"
    rsync -avz -e "$RSYNC_SSH" --exclude='__pycache__' --exclude='*.pyc' --exclude='.venv*' \
        "$WS_DIR/scripts/hardware/" "$PI_AMR/scripts/hardware/"
    rsync -avz -e "$RSYNC_SSH" --exclude='__pycache__' --exclude='*.pyc' --exclude='.venv*' \
        "$WS_DIR/scripts/diagnostics/" "$PI_AMR/scripts/diagnostics/"
    ok "Scripts synced (laptop-specific config/cyclonedds.xml excluded)."

    # 3. Maps (yaml + pgm/png + graph json across structured subdirectories)
    info "[3/6] Syncing maps/ to Pi..."
    rsync -avz -e "$RSYNC_SSH" --prune-empty-dirs \
        --include='*/' \
        --include='*.yaml' --include='*.pgm' --include='*.png' \
        --include='*.json' --exclude='*' \
        "$WS_DIR/maps/" "$PI_AMR/maps/"
    ok "maps/ synced."

    # 4. Navigation parameters / config files (optional agv_navigation/config if present)
    if [ -d "$WS_DIR/src/agv_navigation/config" ]; then
        info "[4/6] Syncing agv_navigation config files..."
        rsync -avz -e "$RSYNC_SSH" \
            --exclude='cyclonedds.xml' \
            --include='*.yaml' --include='*.xml' --include='*.rviz' --exclude='*' \
            "$WS_DIR/src/agv_navigation/config/" \
            "$PI_AMR/src/agv_navigation/config/"
        ok "Config files synced."
    else
        info "[4/6] Description configs already synced via src/."
    fi

    # 5. Bridge server (app/bridge/)
    BRIDGE_CHANGED=0
    if [ -d "$WS_DIR/app/bridge" ]; then
        info "[5/6] Syncing app/bridge/..."
        _remote_ws_mkdir "app/bridge"
        BRIDGE_SYNC_OUT=$(rsync -avz -e "$RSYNC_SSH" --delete --itemize-changes \
            --exclude='__pycache__' --exclude='*.pyc' \
            --exclude='node_modules' --exclude='.venv*' \
            --exclude='build' --exclude='install' --exclude='log' \
            "$WS_DIR/app/bridge/" "$PI_AMR/app/bridge/")
        echo "$BRIDGE_SYNC_OUT"
        if echo "$BRIDGE_SYNC_OUT" | grep -qE '^[<>ch.*]'; then
            BRIDGE_CHANGED=1
        fi
        ok "app/bridge/ synced."
    else
        warn "[5/6] app/bridge/ not found — skipped."
    fi

    # 6. Built Web Dashboard bundle (app/web_dashboard/dist/)
    UI_DIR="$WS_DIR/app/web_dashboard"
    if [ "$DO_UI_BUILD" = true ] && [ -f "$UI_DIR/package.json" ]; then
        UI_NEEDS_BUILD=0
        if [ ! -f "$UI_DIR/dist/index.html" ]; then
            UI_NEEDS_BUILD=1
        elif [ -n "$(find "$UI_DIR/src" "$UI_DIR/index.html" "$UI_DIR/package.json" "$UI_DIR/vite.config.js" -newer "$UI_DIR/dist/index.html" 2>/dev/null | head -n 1)" ]; then
            UI_NEEDS_BUILD=1
        fi
        if [ "$UI_NEEDS_BUILD" -eq 1 ]; then
            NPM_BIN=$(command -v npm 2>/dev/null || true)
            if [ -x "$UI_DIR/node_modules/.bin/vite" ] && command -v node >/dev/null 2>&1; then
                info "[6/6] Rebuilding app/web_dashboard/dist/ via vite (UI source changes detected)..."
                (cd "$UI_DIR" && ./node_modules/.bin/vite build)
                ok "Web dashboard build complete."
            elif [ -n "$NPM_BIN" ] && [[ "$NPM_BIN" != /mnt/* ]] && [ -d "$UI_DIR/node_modules" ]; then
                info "[6/6] Rebuilding app/web_dashboard/dist/ (UI source changes detected)..."
                (cd "$UI_DIR" && "$NPM_BIN" run build)
                ok "Web dashboard build complete."
            else
                warn "[6/6] Web UI changes detected, but Linux vite/npm missing in $UI_DIR — skipping auto-build."
            fi
        fi
    fi

    DIST_CHANGED=0
    if [ -d "$UI_DIR/dist" ]; then
        info "[6/6] Syncing app/web_dashboard/dist/..."
        _remote_ws_mkdir "app/web_dashboard/dist"
        DIST_SYNC_OUT=$(rsync -avz -e "$RSYNC_SSH" --delete --itemize-changes \
            --exclude='node_modules' --exclude='.venv*' \
            "$UI_DIR/dist/" "$PI_AMR/app/web_dashboard/dist/")
        echo "$DIST_SYNC_OUT"
        if echo "$DIST_SYNC_OUT" | grep -qE '^[<>ch.*]'; then
            DIST_CHANGED=1
        fi
        ok "app/web_dashboard/dist/ synced."
    else
        warn "[6/6] app/web_dashboard/dist/ not found — build UI first if serving from Pi."
    fi

    echo ""
    ok "PUSH complete."

    DID_BUILD=0
    if [ "$DO_BUILD" = true ]; then
        BUILD_PKGS=$(ssh "${SSH_OPTS[@]}" "$PI" bash -s -- "$SRC_CHANGED" "$PI_DIR" <<'EOF'
SRC_CHANGED_ARG="$1"
case "$2" in
    "~") PI_WS="$HOME" ;;
    "~/"*) PI_WS="$HOME/${2#~/}" ;;
    *) PI_WS="$2" ;;
esac
PKGS=""
EXPLORE_BIN="$PI_WS/install/explore_lite/lib/explore_lite/explore"
EXPLORE_STAMP="$PI_WS/install/explore_lite/share/explore_lite/package.dsv"
EXPLORE_MSGS_STAMP="$PI_WS/install/explore_lite_msgs/share/explore_lite_msgs/package.dsv"
NEED_EXPLORE=0
if [ ! -f "$EXPLORE_MSGS_STAMP" ] || [ ! -f "$EXPLORE_STAMP" ] || [ ! -x "$EXPLORE_BIN" ]; then
    NEED_EXPLORE=1
elif [ -d "$PI_WS/src/m-explore-ros2" ] && [ -n "$(find "$PI_WS/src/m-explore-ros2/explore" "$PI_WS/src/m-explore-ros2/explore_lite_msgs" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$EXPLORE_STAMP" 2>/dev/null | head -n 1)" ]; then
    NEED_EXPLORE=1
fi
if [ "$NEED_EXPLORE" -eq 1 ]; then
    PKGS="explore_lite_msgs explore_lite"
fi

NEED_AGV=0
AGV_DESC_STAMP="$PI_WS/install/agv_description/share/agv_description/package.dsv"
AGV_NAV_STAMP="$PI_WS/install/agv_navigation/share/agv_navigation/package.dsv"
if [ "$SRC_CHANGED_ARG" -eq 1 ] || [ ! -f "$AGV_DESC_STAMP" ] || [ ! -f "$AGV_NAV_STAMP" ]; then
    NEED_AGV=1
elif [ -n "$(find "$PI_WS/src/agv_description" -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$AGV_DESC_STAMP" 2>/dev/null | head -n 1)" ] || \
     [ -n "$(find "$PI_WS/src/agv_navigation" -maxdepth 3 -type f -not -path '*/__pycache__/*' -not -name '*.pyc' -newer "$AGV_NAV_STAMP" 2>/dev/null | head -n 1)" ]; then
    NEED_AGV=1
fi
if [ "$NEED_AGV" -eq 1 ]; then
    PKGS="${PKGS:+$PKGS }agv_description agv_navigation"
fi
echo "$PKGS"
EOF
        )
        BUILD_PKGS="$(echo "$BUILD_PKGS" | xargs || true)"
        if [ -n "$BUILD_PKGS" ]; then
            info "Running remote colcon build on Pi ($BUILD_PKGS)..."
            ssh "${SSH_OPTS[@]}" "$PI" bash -s -- "$PI_DIR" $BUILD_PKGS <<'EOF'
set -e
case "$1" in
    "~") PI_WS="$HOME" ;;
    "~/"*) PI_WS="$HOME/${1#~/}" ;;
    *) PI_WS="$1" ;;
esac
shift
source /opt/ros/jazzy/setup.bash
cd "$PI_WS"
colcon build --packages-select "$@" --symlink-install
EOF
            DID_BUILD=1
            ok "Remote colcon build complete ($BUILD_PKGS)."
        else
            info "No src/ changes or stale packages detected and install/ present — skipping remote colcon build."
        fi
    else
        info "--no-build specified — skipping remote colcon build."
    fi

    if [ "$DO_RESTART" = true ] && [ $((SRC_CHANGED + BRIDGE_CHANGED + DIST_CHANGED + DID_BUILD)) -gt 0 ]; then
        if ssh "${SSH_OPTS[@]}" \
                "$PI" "systemctl is-active --quiet amr-bridge.service" &>/dev/null; then
            info "Restarting amr-bridge.service on Pi..."
            if ssh "${SSH_OPTS[@]}" \
                    "$PI" "sudo -n systemctl restart amr-bridge.service" &>/dev/null; then
                ok "amr-bridge.service restarted on Pi."
            else
                warn "amr-bridge.service is active on Pi, but passwordless sudo failed."
                warn "  Run on Pi: sudo systemctl restart amr-bridge.service"
            fi
        fi
    fi
    echo ""
}

# ---------------------------------------------------------------------------
# PULL — Pi → laptop  (maps saved during hardware sessions)
# ---------------------------------------------------------------------------
do_pull() {
    echo ""
    echo "──────────────────────────────────────────────"
    info "PULL  ←  Pi ($PI_IP) → Laptop"
    echo "──────────────────────────────────────────────"

    # 1. Maps created on Pi (new SLAM sessions)
    info "[1/2] Pulling maps/ from Pi..."
    mkdir -p "$WS_DIR/maps"
    rsync -avz -e "$RSYNC_SSH" --prune-empty-dirs \
        --include='*/' \
        --include='*.yaml' --include='*.pgm' --include='*.png' \
        --include='*.json' --exclude='*' \
        "$PI_AMR/maps/" "$WS_DIR/maps/"
    ok "maps/ pulled."

    # 2. Any new logs or diagnostics (logs/)
    info "[2/2] Pulling logs/ from Pi (if exists)..."
    mkdir -p "$WS_DIR/logs/pi"
    rsync -avz -e "$RSYNC_SSH" \
        "$PI_AMR/logs/" "$WS_DIR/logs/pi/" 2>/dev/null \
    && ok "logs/ pulled." \
    || warn "No logs/ on Pi — skipped."

    echo ""
    ok "PULL complete. New maps are in: $WS_DIR/maps/"
}

# ---------------------------------------------------------------------------
# Dispatch
# ---------------------------------------------------------------------------
case "$DIRECTION" in
    push) do_push ;;
    pull) do_pull ;;
    both) do_push; do_pull ;;
    *)
        fail "Unknown direction: $DIRECTION (use push | pull | both)"
        exit 1
        ;;
esac

echo "======================================================================"
ok "Sync finished — direction=$DIRECTION  Pi=$PI_IP"
echo "======================================================================"
