#!/usr/bin/env bash
# ReSpeaker as speaker + mic, with software echo cancellation on top so SatDog can be interrupted.
# Safe to run again: replaces SatDog's previous echo-cancel module. Used by run_satdog.sh and satdog-voice.service.
respeaker=$(pactl list short sinks | awk '/ReSpeaker/{print $2; exit}')
if [ -n "$respeaker" ]; then
  pactl set-default-sink "$respeaker"
  pactl set-default-source "$(pactl list short sources | awk '/ReSpeaker/ && !/monitor/{print $2; exit}')"
fi
for m in $(pactl list short modules | awk '/module-echo-cancel/ && /satdog_aec/{print $1}'); do pactl unload-module "$m"; done
if pactl load-module module-echo-cancel aec_method=webrtc aec_args='"analog_gain_control=0 digital_gain_control=1 noise_suppression=0"' \
     source_name=satdog_aec_source sink_name=satdog_aec_sink >/dev/null 2>&1; then
  pactl set-default-sink satdog_aec_sink
  pactl set-default-source satdog_aec_source
  echo "Echo cancellation on"
else
  exit 1   # no echo cancellation: callers keep the default barge-in levels
fi
