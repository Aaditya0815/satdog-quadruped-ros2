#!/usr/bin/env bash
# Board RAM for docs/memory-checklist.md, same method every phase:
#   1) `free -m` every 0.5 s for 60 s, idle
#   2) LLM stress, still sampling: short reply, 5,000-word prompt at 8k ctx, 4 parallel, 8 back to back
# Usage: mem_measure.sh [model]   (default llama3.2:1b). Prints avg/peak used MB per phase.
M=${1:-llama3.2:1b}
LOG=$(mktemp); PH=$(mktemp); echo idle > "$PH"
( while :; do echo "$(cat "$PH") $(free -m | awk 'NR==2{print $3}')"; sleep 0.5; done ) >> "$LOG" &
SAMPLER=$!
trap 'kill $SAMPLER 2>/dev/null; rm -f "$LOG" "$PH"' EXIT

gen() {  # prompt ctx max_tokens
  python3 - "$M" "$1" "$2" "$3" <<'EOF'
import json, sys, urllib.request
m, prompt, ctx, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
req = urllib.request.Request("http://localhost:11434/api/generate", json.dumps(
    {"model": m, "prompt": prompt, "stream": False, "options": {"num_ctx": ctx, "num_predict": n}}).encode())
d = json.load(urllib.request.urlopen(req, timeout=300))
e = d.get("eval_count", 0)
print(f"  {e} tok at {e / d['eval_duration'] * 1e9:.1f} tok/s, prompt {d.get('prompt_eval_count', 0)} tok, {d['total_duration'] / 1e9:.1f} s")
EOF
}
phase() { echo "$1" > "$PH"; echo "== $1"; }

sleep 60
phase load;      gen "Hi" 2048 1
phase short;     gen "You are SatDog, a robot dog. Say hello to visitors at a tech fair in two sentences." 2048 80
phase long8k;    gen "$(for i in $(seq 250); do echo "Line $i: The robot dog walked forward, checked the lidar, and greeted a visitor."; done) Summarise." 8192 300
phase parallel4; P=; for i in 1 2 3 4; do gen "Tell a story about robot dog number $i." 2048 300 & P="$P $!"; done; wait $P
phase seq8;      for i in $(seq 8); do gen "Explain how a lidar works, attempt $i." 2048 250; done | tail -1
curl -s localhost:11434/api/generate -d "{\"model\":\"$M\",\"keep_alive\":0}" >/dev/null
sleep 1
echo "== RAM used (MB), free -m every 0.5 s"
awk '{n[$1]++; s[$1]+=$2; if ($2 > m[$1]) m[$1] = $2; if (!($1 in o)) o[$1] = ++k; if ($2 > pk) pk = $2}
     END {for (p in o) r[o[p]] = p; for (i = 1; i <= k; i++) printf "%-10s avg %5d  peak %5d\n", r[i], s[r[i]]/n[r[i]], m[r[i]];
          printf "PEAK under LLM stress: %d MB\n", pk}' "$LOG"
