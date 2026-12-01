"""AI 서버 3개(llm·vlm·vla)가 같이 쓰는 로그 한 줄 형식.

한 줄 = "시각 [서버] 종류 {json}". 종류: REQUEST · RESPONSE · ERROR · EVENT.
요청·응답 내용을 그대로 남기되 이미지·깊이 같은 큰 바이트는 크기만 적는다 (base64 는 로그에 넣지 않는다).
로그 파일은 run-*.sh 가 stderr 를 artifacts/logs/<서버>_server.log 로 보낸다.
"""
import json
import sys
import threading
import time

_lock = threading.Lock()
BIG = ("b64", "image_b64", "images")  # 이 키의 값은 길이만


def _shrink(value):
    if isinstance(value, dict):
        out = {}
        for key, item in value.items():
            if key in BIG and isinstance(item, (str, list)):
                out[key] = f"<{len(item)} {'chars' if isinstance(item, str) else 'items'}>"
            else:
                out[key] = _shrink(item)
        return out
    if isinstance(value, list):
        return [_shrink(item) for item in value]
    return value


def log(server, kind, **fields):
    stamp = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d}"
    line = json.dumps(_shrink(fields), ensure_ascii=False, separators=(",", ":"))
    with _lock:
        sys.stderr.write(f"{stamp} [{server}] {kind} {line}\n")
        sys.stderr.flush()
