#!/bin/bash
# One checked design cycle, then sleep, then another.
# Focus comes from tools/agent/focus (the dashboard writes it) or AGENT_FOCUS.
# Set AGENT_PUSH=1 to push a green commit. The default is a local commit only.
cd "$(dirname "$0")"
export OLLAMA_API_BASE="${OLLAMA_API_BASE:-http://127.0.0.1:11434}"
PY=".venv/bin/python"
if [[ ! -x "$PY" ]]; then
  PY="python3"
fi
while true; do
  echo "=== CYCLE $(date) ==="
  "$PY" tools/agent/cycle.py --once
  sleep "${AGENT_SLEEP:-60}"
done
