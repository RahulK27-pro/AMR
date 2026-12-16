#!/usr/bin/env bash
# ==============================================================================
# harden_pi_os.sh — Idempotent Raspberry Pi 5 OS & Service Hardening
# ==============================================================================
# Configures:
#   1. Persistent wlan0 Wi-Fi power_save=off (NetworkManager + udev + systemd)
#   2. Persistent udev symlinks (/dev/amr_lidar, /dev/amr_mcu) + dialout/i2c
#   3. Bounded logrotate (/etc/logrotate.d/amr-bridge) + bridge_service.log NUL/ANSI cleanup
#   4. Disable noisy ubuntu-release-upgrader / motd-news CPU spike timers
#   5. 2G zstd zram swap (/dev/zram0) for OOM protection without SD wear
#   6. Hardened systemd unit limits/log env on amr-bridge.service if present
#
# Usage:
#   ./scripts/hardware/harden_pi_os.sh [--ws-dir DIR] [--user USER] [--interactive]
#
# Non-blocking SSH safety:
#   If running non-root without --interactive, tests `sudo -n true` first so it
#   never hangs waiting for a password.
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
PI_USER="${SUDO_USER:-$(id -un)}"
INTERACTIVE=false

while [ $# -gt 0 ]; do
    case "$1" in
        --ws-dir)
            WS_DIR="$2"; shift 2 ;;
        --ws-dir=*)
            WS_DIR="${1#--ws-dir=}"; shift ;;
        --user)
            PI_USER="$2"; shift 2 ;;
        --user=*)
            PI_USER="${1#--user=}"; shift ;;
        --interactive)
            INTERACTIVE=true; shift ;;
        *)
            echo "[WARN] Ignoring unknown argument: $1" >&2
            shift ;;
    esac
done

PI_HOME="$(eval echo "~${PI_USER}")"

CYAN='\033[0;36m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; RED='\033[0;31m'; NC='\033[0m'
info() { echo -e "${CYAN}[INFO]${NC} $*"; }
ok()   { echo -e "${GREEN}[OK]${NC}   $*"; }
warn() { echo -e "${YELLOW}[WARN]${NC} $*"; }

# Non-privileged log sanitization when writable by current user
BRIDGE_LOG="$WS_DIR/logs/bridge_service.log"
if [ -f "$BRIDGE_LOG" ] && [ -w "$BRIDGE_LOG" ]; then
    python3 - "$BRIDGE_LOG" <<'PYEOF' || true
import re, sys
p = sys.argv[1]
raw = open(p, "rb").read()
txt = raw.decode("utf-8", errors="replace").replace("\x00", "")
txt = re.sub(r"\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)", "", txt)
txt = re.sub(r"\x1b\[[0-9;?]*[ -/]*[@-~]", "", txt)
txt = re.sub(r"\x1b[@-Z\\-_]", "", txt).replace("\r\n", "\n").replace("\r", "")
cleaned = txt.encode("utf-8")
if cleaned != raw:
    with open(p, "r+b") as f:
        f.seek(0)
        f.write(cleaned)
        f.truncate()
PYEOF
    ok "Sanitized writable $BRIDGE_LOG"
fi

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
    if ! command -v sudo >/dev/null 2>&1; then
        warn "sudo not found; skipping privileged /etc/* hardening steps."
        echo "PRIVILEGED_SUDO_REQUIRED=1"
        exit 0
    fi
    if sudo -n true >/dev/null 2>&1; then
        SUDO="sudo -n"
    elif [ "$INTERACTIVE" = true ]; then
        SUDO="sudo"
    else
        warn "Passwordless sudo (sudo -n) is not enabled; skipping /etc/* OS hardening so SSH never blocks."
        echo "PRIVILEGED_SUDO_REQUIRED=1"
        echo "RUN_INTERACTIVE_CMD=sudo bash $WS_DIR/scripts/hardware/harden_pi_os.sh --ws-dir $WS_DIR --user $PI_USER"
        exit 0
    fi
fi

# 1. Persistent wlan0 Wi-Fi power_save=off
info "[1/6] Configuring persistent wlan0 power_save=off..."
IW_BIN=$(command -v iw || echo "/usr/sbin/iw")
if [ -x "$IW_BIN" ] && ip link show wlan0 >/dev/null 2>&1; then
    $SUDO "$IW_BIN" dev wlan0 set power_save off || true
fi

if [ -d /etc/NetworkManager/conf.d ]; then
    $SUDO tee /etc/NetworkManager/conf.d/99-amr-wifi-powersave.conf >/dev/null <<'EOF'
[connection]
wifi.powersave = 2
EOF
    if systemctl is-active --quiet NetworkManager 2>/dev/null; then
        $SUDO systemctl reload NetworkManager 2>/dev/null || true
    fi
fi

$SUDO tee /etc/udev/rules.d/70-amr-wifi-powersave.rules >/dev/null <<EOF
ACTION=="add", SUBSYSTEM=="net", KERNEL=="wlan0", RUN+="$IW_BIN dev wlan0 set power_save off"
EOF

$SUDO tee /etc/systemd/system/amr-wifi-powersave-off.service >/dev/null <<EOF
[Unit]
Description=Disable wlan0 Wi-Fi power saving for low-latency AMR telemetry
After=network-online.target NetworkManager.service
Wants=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/bash -c 'ip link show wlan0 >/dev/null 2>&1 && $IW_BIN dev wlan0 set power_save off || true'

[Install]
WantedBy=multi-user.target
EOF

# 2. Persistent udev hardware symlinks (/dev/amr_lidar, /dev/amr_mcu)
info "[2/6] Configuring persistent udev rules (/dev/amr_lidar, /dev/amr_mcu)..."
$SUDO tee /etc/udev/rules.d/99-amr-hardware.rules >/dev/null <<'EOF'
# YDLIDAR X2 (Silicon Labs CP210x UART Bridge)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="amr_lidar", MODE="0660", GROUP="dialout"
# Optional USB MCU / Motor/Sensor Bridges (CH340, FTDI, STM32, Arduino, RP2040)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="amr_mcu", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="amr_mcu", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", SYMLINK+="amr_mcu", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", SYMLINK+="amr_mcu", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", SYMLINK+="amr_mcu", MODE="0660", GROUP="dialout"
EOF
$SUDO usermod -aG dialout,i2c "$PI_USER" 2>/dev/null || true
$SUDO udevadm control --reload-rules 2>/dev/null || true
$SUDO udevadm trigger --subsystem-match=tty 2>/dev/null || true
ok "udev rules installed and triggered."

# 3. Bounded logrotate + immediate log sanitization & ownership
info "[3/6] Configuring bounded logrotate (/etc/logrotate.d/amr-bridge)..."
$SUDO mkdir -p "$WS_DIR/logs"
$SUDO tee /etc/logrotate.d/amr-bridge >/dev/null <<EOF
$WS_DIR/logs/*.log {
    daily
    rotate 7
    size 10M
    missingok
    notifempty
    compress
    delaycompress
    copytruncate
    create 0640 $PI_USER $PI_USER
}
EOF
if [ -f "$BRIDGE_LOG" ]; then
    $SUDO python3 - "$BRIDGE_LOG" <<'PYEOF' || true
import re, sys
p = sys.argv[1]
raw = open(p, "rb").read()
txt = raw.decode("utf-8", errors="replace").replace("\x00", "")
txt = re.sub(r"\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)", "", txt)
txt = re.sub(r"\x1b\[[0-9;?]*[ -/]*[@-~]", "", txt)
txt = re.sub(r"\x1b[@-Z\\-_]", "", txt).replace("\r\n", "\n").replace("\r", "")
cleaned = txt.encode("utf-8")
if cleaned != raw:
    with open(p, "r+b") as f:
        f.seek(0)
        f.write(cleaned)
        f.truncate()
PYEOF
    $SUDO chown "$PI_USER:$PI_USER" "$BRIDGE_LOG" || true
fi
ok "logrotate configured."

# 4. Disable noisy ubuntu-release-upgrader / motd-news CPU spikes
info "[4/6] Disabling noisy release-upgrade / motd-news background CPU spikes..."
if [ -f /etc/update-manager/release-upgrades ]; then
    $SUDO sed -i 's/^Prompt=.*/Prompt=never/' /etc/update-manager/release-upgrades || true
fi
for timer_unit in update-notifier-motd.timer update-notifier-download.timer motd-news.timer; do
    if systemctl list-unit-files "$timer_unit" >/dev/null 2>&1; then
        $SUDO systemctl disable --now "$timer_unit" >/dev/null 2>&1 || true
        $SUDO systemctl mask "$timer_unit" >/dev/null 2>&1 || true
    fi
done
ok "Release upgrader / motd timers curbed."

# 5. Compressed zram swap (2G zstd)
info "[5/6] Configuring 2G zstd zram swap..."
$SUDO tee /usr/local/sbin/amr-zram-setup.sh >/dev/null <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
if swapon --show=NAME --noheadings | grep -q "/dev/zram0"; then
    exit 0
fi
modprobe zram num_devices=1 || true
if [ -e /sys/block/zram0/comp_algorithm ]; then
    echo zstd > /sys/block/zram0/comp_algorithm 2>/dev/null || echo lz4 > /sys/block/zram0/comp_algorithm 2>/dev/null || true
fi
if [ ! -e /dev/zram0 ]; then
    exit 0
fi
zramctl --find --size 2G --algorithm zstd >/dev/null 2>&1 || echo 2147483648 > /sys/block/zram0/disksize
mkswap /dev/zram0 >/dev/null 2>&1 || true
swapon -p 100 /dev/zram0 >/dev/null 2>&1 || true
EOF
$SUDO chmod 0755 /usr/local/sbin/amr-zram-setup.sh
$SUDO tee /etc/systemd/system/amr-zram.service >/dev/null <<'EOF'
[Unit]
Description=Configure 2G zstd zram swap for AMR Pi 5
After=local-fs.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/sbin/amr-zram-setup.sh

[Install]
WantedBy=multi-user.target
EOF

# 6. Systemd drop-in resource & log hygiene for amr-bridge.service
info "[6/6] Applying systemd resource protection & log hygiene..."
if [ -f /etc/systemd/system/amr-bridge.service ]; then
    $SUDO mkdir -p /etc/systemd/system/amr-bridge.service.d
    $SUDO tee /etc/systemd/system/amr-bridge.service.d/99-amr-hardening.conf >/dev/null <<EOF
[Service]
Environment=NO_COLOR=1
Environment=RCUTILS_COLORIZED_OUTPUT=0
Environment=PYTHONUNBUFFERED=1
MemoryHigh=1536M
MemoryMax=2560M
TasksMax=512
LimitNOFILE=8192
ExecStartPre=+/bin/bash -c 'mkdir -p "$WS_DIR/logs" && touch "$WS_DIR/logs/bridge_service.log" && chown $PI_USER:$PI_USER "$WS_DIR/logs/bridge_service.log"'
EOF
fi

$SUDO systemctl daemon-reload
$SUDO systemctl enable --now amr-wifi-powersave-off.service >/dev/null 2>&1 || true
$SUDO systemctl enable --now amr-zram.service >/dev/null 2>&1 || true
ok "Pi OS hardening complete! (PRIVILEGED_APPLIED=1)"
