#!/usr/bin/env bash
# Start SatDog on the Orin (voice, face recognition, UI, servo bridge, Lidar): ./run_satdog.sh [launch args]
# Voice app: ~/satdog_voice. With GEMINI_API_KEY in its .env it is the Gemini Live (speech-to-speech)
# version; without, the local one (Whisper + Ollama + Piper).
# Works from the desktop or over SSH (it targets the Orin's own screen and audio session).
set -eo pipefail
cd "$(dirname "$0")"

export DISPLAY=${DISPLAY:-:0} XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
export SDL_VIDEO_FULLSCREEN_DISPLAY=0   # the Waveshare screen (DP-1, primary)

if ./satdog_audio.sh; then   # echo cancellation on: it needs the stricter barge-in levels
  export SATDOG_BARGE_IN_LEVEL=${SATDOG_BARGE_IN_LEVEL:-1500} SATDOG_BARGE_IN_CHUNKS=${SATDOG_BARGE_IN_CHUNKS:-5}
fi

if grep -qs '^GEMINI_API_KEY=.' ~/satdog_voice/.env; then
  echo "Voice: Gemini Live"
else
  # Local LLM: Jetsons don't hand page cache back to the GPU, so free it, then load the model once
  # (it stays loaded) so the first question isn't a 40 s wait. sudo asks for the password once.
  model=$(grep -s '^SATDOG_CHAT_MODEL=' ~/satdog_voice/.env | cut -d= -f2 || true); model=${model:-llama3.2:3b}
  sync; echo 3 | sudo tee /proc/sys/vm/drop_caches >/dev/null || echo "Couldn't free memory; the LLM may fail to load"
  echo "Loading $model ..."
  curl -s localhost:11434/api/generate -d "{\"model\": \"$model\", \"keep_alive\": -1}" >/dev/null
fi

# Speech-to-text on the GPU (whisper.cpp server): the Orin's CPU is too slow for barge-in checks.
# Both voice apps use it to check for interrupt words; the local one also for everything you say.
whisper=~/whisper.cpp/build/bin/whisper-server
if [ -x "$whisper" ]; then
  curl -s localhost:8178 >/dev/null || { "$whisper" -m ~/whisper.cpp/models/ggml-base.en.bin --host 127.0.0.1 --port 8178 \
      -l en -t 2 > /tmp/whisper-server.log 2>&1 & }
  for _ in $(seq 20); do curl -s localhost:8178 >/dev/null && break; sleep 0.5; done
  export SATDOG_WHISPER_URL=http://127.0.0.1:8178
fi

source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch satdog satdog.launch.py "$@"
