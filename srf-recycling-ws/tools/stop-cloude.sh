#!/usr/bin/env bash
# AI API 게이트웨이 (:8769, tools/cloude/cloude_ai_server.py) 만 정지한다.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
run_dir="$ws/artifacts/run"
port="${SRF_RECYCLING_WS_CLOUDE_PORT:-8769}"
name=cloude
pid_file="$run_dir/$name.pid"
pid=""

if [ -f "$pid_file" ] && pid="$(cat "$pid_file")" && kill -0 "$pid" 2>/dev/null; then
  :
else
  pid="$(lsof -ti "tcp:$port" -sTCP:LISTEN 2>/dev/null | head -1 || true)"
  if [ -n "$pid" ] && ps -o command= -p "$pid" | grep -q "cloude_ai_server.py"; then
    :
  else
    echo "[cloude] 실행 중 아님"
    rm -f "$pid_file"
    exit 0
  fi
fi
kill -INT "$pid" 2>/dev/null || true
for _ in $(seq 1 30); do kill -0 "$pid" 2>/dev/null || break; sleep 0.2; done
kill -KILL "$pid" 2>/dev/null || true
rm -f "$pid_file"
echo "[cloude] 정지 (PID $pid)"
