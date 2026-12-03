#!/usr/bin/env bash
# The Orin's own Wi-Fi network for the web remote (no internet needed):
#   satdog_hotspot.sh on      start it (and on every boot from then on)
#   satdog_hotspot.sh off     stop it, and don't start it on boot
#   satdog_hotspot.sh status
# Laptop/phone: join Wi-Fi "SatDog" (password satdog123), open http://10.42.0.1:8080
#
# If the Wi-Fi chip can run a hotspot next to its normal connection, the Orin keeps its internet
# (Gemini Live needs it). Otherwise the hotspot takes over the Wi-Fi: no internet, so use the local
# voice version (~/satdog_voice_local) or give the Orin internet over Ethernet.
set -e
SSID=${SATDOG_SSID:-SatDog}
PASS=${SATDOG_WIFI_PASS:-satdog123}      # WPA2 needs at least 8 characters
CON=satdog-hotspot
WIFI=$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi" && $1!~/^ap/{print $1; exit}')

case "${1:-status}" in
  on)
    sudo nmcli con delete "$CON" >/dev/null 2>&1 || true
    dev=$WIFI
    # Hotspot beside the normal connection: a second (virtual) interface on the same chip
    if iw list 2>/dev/null | grep -A4 "valid interface combinations" | grep -q "AP" \
       && nmcli -t -f DEVICE,STATE dev | grep -q "^$WIFI:connected"; then
      sudo iw dev "$WIFI" interface add satdog-ap type __ap 2>/dev/null && dev=satdog-ap
    fi
    sudo nmcli con add type wifi ifname "$dev" con-name "$CON" ssid "$SSID" autoconnect yes \
      802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared ipv4.addresses 10.42.0.1/24 \
      ipv6.method disabled wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" >/dev/null
    if sudo nmcli con up "$CON" >/dev/null; then
      [ "$dev" = "$WIFI" ] && echo "Hotspot on (it replaced the Orin's Wi-Fi connection: no internet now)" \
                            || echo "Hotspot on, alongside the normal Wi-Fi (internet kept)"
      echo "Join Wi-Fi \"$SSID\" (password $PASS), then open http://10.42.0.1:8080"
    else
      echo "Couldn't start the hotspot on $dev" >&2
      [ "$dev" = satdog-ap ] && sudo iw dev satdog-ap del 2>/dev/null
      exit 1
    fi
    ;;
  off)
    sudo nmcli con delete "$CON" >/dev/null 2>&1 || true
    sudo iw dev satdog-ap del 2>/dev/null || true
    echo "Hotspot off"
    ;;
  status)
    nmcli -t -f NAME,DEVICE,TYPE con show --active | grep -E "$CON|wireless" || echo "No Wi-Fi active"
    ;;
esac
