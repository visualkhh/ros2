# ml/llm — Ollama gateway (no training)

**Goal**: when the robot talks to the PC's language model (Ollama), it goes through a single gateway instead of connecting to Ollama directly.
That way ① the model is chosen once on the PC side, ② requests and responses land in one log, and ③ there is a place to plug in things like document retrieval (RAG) later.
No model is trained — this folder holds docs only; the code is `tools/llm_server.py`.

**The engine does not call the LLM today** (no `:8767` · `/api/chat` calls anywhere in engine · viz · tests). The server can be started on its own.
There is a separate path for asking large commercial models: `POST /<provider>/llm` in `tools/cloude` ([tools/cloude/README.md](../../tools/cloude/README.md)).

## Start · stop

```bash
ollama pull gemma3:4b                 # Ollama on the PC (default http://127.0.0.1:11434)
./run-llm-server.sh                   # :8767, tools/.venv — stop ./stop-llm-server.sh, status ./status-ai-servers.sh llm
```

| Environment variable | Default | Meaning |
|---|---|---|
| `SRF_RECYCLING_WS_LLM_MODEL` | `gemma3:4b` | Startup model |
| `SRF_RECYCLING_WS_OLLAMA_BACKEND` | `http://127.0.0.1:11434` | Ollama address |
| `SRF_RECYCLING_WS_LLM_NUM_CTX` | 8192 | Inserted if the request has no `options.num_ctx` |
| `SRF_RECYCLING_WS_LLM_NUM_GPU` | (none) | If set, sent as `options.num_gpu` — 0 disables the GPU (when sharing GPU memory with other servers) |

## Routes

| Route | What it does |
|---|---|
| `GET /health` | `{"ok", "service": "srf-llm-gateway", "model", "backend", "backend_ok", "backend_error", "rag"}` |
| `GET /models` · `POST /model {"name"}` · `GET /` | List of models pulled into Ollama · change the model used for all requests · selection page |
| `GET /api/tags` | Shows **only the one** model the gateway chose (so the robot cannot pick a model) |
| `POST /api/chat` | Forwards Ollama `/api/chat` as-is. The request's `model` is ignored and replaced with the gateway model |
| `POST /rag/query` | Not implemented yet (501). The hook is `rag_context()` |

Log: `artifacts/logs/llm_server.log` (one-line format from `tools/server_log.py`, full messages).
