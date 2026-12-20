#!/usr/bin/env bash
# The arm's network and firmware.
#
#   tools/arm.sh wifi              join the arm's own Wi-Fi (the PC's other Wi-Fi drops meanwhile)
#   tools/arm.sh wifi off          leave it; the PC goes back to its usual network
#   tools/arm.sh flash usb [port]  build and flash over the cable (default /dev/ttyUSB0)
#   tools/arm.sh flash wifi [ip]   build and flash over Wi-Fi (needs firmware 2.1.0+ on the arm)
#
# Names and passwords come from firmware/RRR_Warehouse/Secrets.hpp.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SKETCH="$ROOT/firmware/RRR_Warehouse"
SECRETS="$SKETCH/Secrets.hpp"
FQBN=esp32:esp32:esp32
CON=rrr-arm                  # name of the saved network connection on the PC
PC_IP=192.168.4.100          # = cfg::OWN_PC_IP, where the arm looks for the micro-ROS agent
ARM_IP=192.168.4.1           # = cfg::OWN_IP

die() { echo "error: $*" >&2; exit 1; }
secret() { sed -nE "s/^#define[[:space:]]+$1[[:space:]]+\"?([^\"]*)\"?[[:space:]]*$/\1/p" "$SECRETS" | head -1; }
[ -f "$SECRETS" ] || die "no $SECRETS: copy Secrets.hpp.example and fill it in"

# Joined networks: by name, else the only device that has talked to this PC (the arm does, when
# it looks for the agent), leaving out the router or phone.
find_arm() {
    local ip dev gw
    ip="$(getent ahostsv4 rrr-arm.local | awk 'NR==1{print $1}' || true)"
    if [ -z "$ip" ]; then
        dev="$(nmcli -t -f DEVICE,TYPE,STATE device | awk -F: '$2=="wifi" && $3=="connected"{print $1; exit}')"
        gw="$(ip -4 route show default dev "$dev" | awk '{print $3; exit}')"
        ip="$(ip -4 neigh show dev "$dev" | awk -v gw="$gw" '$1!=gw && !/FAILED|INCOMPLETE/{print $1}')"
        [ "$(wc -w <<<"$ip")" = 1 ] || ip=""
    fi
    echo "$ip"
}

build() {
    OUT="$(mktemp -d)"; trap 'rm -rf "$OUT"' EXIT
    arduino-cli compile --fqbn $FQBN --output-dir "$OUT" "$SKETCH"
}

case "${1:-}" in
wifi)
    if [ "${2:-}" = off ]; then nmcli connection down $CON; exit; fi
    [ "$(secret OWN_WIFI)" = 1 ] || die "Secrets.hpp has OWN_WIFI 0: the arm joins $(secret WIFI_SSID) instead"
    ssid="$(secret OWN_WIFI_SSID)"; pw="$(secret OWN_WIFI_PASSWORD)"
    nmcli -g NAME connection show | grep -qx $CON || nmcli connection add type wifi con-name $CON ssid "$ssid" >/dev/null
    # fixed address; no default route, so a cable or USB tether keeps providing the internet
    nmcli connection modify $CON 802-11-wireless.ssid "$ssid" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$pw" \
        ipv4.method manual ipv4.addresses $PC_IP/24 ipv4.never-default yes ipv6.method disabled connection.autoconnect no
    nmcli device wifi rescan 2>/dev/null || true
    sleep 3
    nmcli connection up $CON || die "could not join $ssid: is the arm powered on and flashed with OWN_WIFI 1?"
    ping -c1 -W2 $ARM_IP >/dev/null && echo "connected to the arm at $ARM_IP" || echo "joined $ssid, but $ARM_IP does not answer"
    ;;
flash)
    case "${2:-}" in
    usb)
        port="${3:-/dev/ttyUSB0}"
        [ -e "$port" ] || die "$port not found: use a USB cable that carries data"
        build
        arduino-cli upload -p "$port" --fqbn $FQBN --input-dir "$OUT" "$SKETCH"
        ;;
    wifi)
        pw="$(secret OTA_PASSWORD)"; [ ${#pw} -ge 8 ] || die "set OTA_PASSWORD (8+ characters) in Secrets.hpp"
        if [ "$(secret OWN_WIFI)" = 1 ]; then ip="${3:-$ARM_IP}"; else ip="${3:-$(find_arm)}"; fi
        [ -n "$ip" ] || die "arm not found on this network: give its address, tools/arm.sh flash wifi <ip>"
        ping -c1 -W2 "$ip" >/dev/null || die "$ip does not answer: is the PC on the arm's network? (tools/arm.sh wifi)"
        build
        echo "The arm goes to E-STOP during the update, then restarts and moves to HOME: keep clear."
        espota="$(ls -d "$HOME"/.arduino15/packages/esp32/hardware/esp32/*/tools/espota.py | sort -V | tail -1)"
        python3 "$espota" -r -i "$ip" -p 3232 -a "$pw" -f "$OUT/RRR_Warehouse.ino.bin"
        ;;
    *) die "flash usb or flash wifi?" ;;
    esac
    ;;
*) sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
