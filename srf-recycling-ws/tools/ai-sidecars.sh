#!/usr/bin/env bash
# AI sidecar 제어 dispatcher. 시작/정지는 각 서버별 tools/run-*.sh · stop-*.sh 가 한다.
#
#   ./tools/ai-sidecars.sh start [llm] [vlm] [vla]
#   ./tools/ai-sidecars.sh stop  [llm] [vlm] [vla]
#   ./tools/ai-sidecars.sh status [llm] [vlm] [vla]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
command="${1:-start}"
shift || true
names=("$@")
[ ${#names[@]} -eq 0 ] && names=(llm vlm vla)
wants() { local n; for n in "${names[@]}"; do [ "$n" = "$1" ] && return 0; done; return 1; }
for n in "${names[@]}"; do
  case "$n" in llm|vlm|vla) ;; *) echo "모르는 서버: $n (llm|vlm|vla)" >&2; exit 2 ;; esac
done

case "$command" in
  start)
    wants llm && "$here/run-llm.sh"
    wants vlm && "$here/run-vlm.sh"
    wants vla && "$here/run-vla.sh"
    ;;
  status)
    for pair in llm:8767 vlm:8766 vla:8765; do
      name="${pair%%:*}"; port="${pair##*:}"
      wants "$name" || continue
      if curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; then
        echo "$name :$port ok  $(curl -fsS --max-time 2 "http://127.0.0.1:$port/health")"
      else
        echo "$name :$port 없음"
      fi
    done
    ;;
  stop)
    for n in vla vlm llm; do
      wants "$n" && "$here/stop-$n.sh"
    done
    ;;
  *)
    echo "usage: $0 start|stop|status [llm] [vlm] [vla]" >&2
    exit 2
    ;;
esac
