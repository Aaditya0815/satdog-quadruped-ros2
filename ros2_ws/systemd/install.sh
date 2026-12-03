#!/usr/bin/env bash
# Install the SatDog systemd units on the Orin. Does NOT enable them on boot (that's `enable`).
#   ./install.sh           copy units + Ollama settings, reload systemd
#   ./install.sh enable    also start SatDog on every boot
#   ./install.sh remove    rollback: stop, disable and delete everything this installed
set -e
cd "$(dirname "$0")"
U=/etc/systemd/system
case "${1:-install}" in
  install|enable)
    [ -f ~/satdog_ws/satdog.env ] || cp ../satdog.env.example ~/satdog_ws/satdog.env
    sudo cp satdog*.service satdog.target $U/
    sudo mkdir -p $U/ollama.service.d && sudo cp ollama-satdog.conf $U/ollama.service.d/satdog.conf
    sudo loginctl enable-linger orin          # PulseAudio for the voice unit without a desktop login
    sudo systemctl daemon-reload
    [ "$1" = enable ] && sudo systemctl enable satdog.target satdog-*.service
    echo "Installed. Start: sudo systemctl start satdog.target   Logs: journalctl -u 'satdog-*' -f" ;;
  remove)
    sudo systemctl disable --now satdog.target satdog-*.service 2>/dev/null || true
    sudo rm -f $U/satdog*.service $U/satdog.target $U/ollama.service.d/satdog.conf
    sudo systemctl daemon-reload
    echo "Removed. ollama keeps its defaults again after: sudo systemctl restart ollama" ;;
esac
