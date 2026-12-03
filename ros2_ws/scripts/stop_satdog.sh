#!/usr/bin/env bash
# Stop everything run_satdog.sh started (works even when it was started in the background).
pkill -TERM -f "whisper-server -m|satdog/lib/satdog/web|satdog/lib/satdog/safety|ros2 launch satdog|satdog.voice_node|satdog_voice/.venv/bin/python camera.py|robodog_teleop/lib|rplidar_composition|static_transform_publisher --x"
sleep 3
pkill -KILL -f "satdog.voice_node|satdog_voice/.venv/bin/python camera.py|rplidar_composition" 2>/dev/null
pactl list short modules | awk '/module-echo-cancel/ && /satdog_aec/{print $1}' | xargs -r -n1 pactl unload-module
echo "SatDog stopped"
