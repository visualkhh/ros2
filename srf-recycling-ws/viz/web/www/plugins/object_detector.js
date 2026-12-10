import { button, buttonRow, row, select, setLevel } from './util.js';

// Object Detector 패널: object_detector 노드 (engine/nodes/detect/object_detector.hpp)
//   depth 체크 (기본 켬): 끄면 검출 요청에 depth 를 안 싣는다 → 검출기 서버가 depth 로 보정하지 않는다 (RGB 만으로 비교)
//   검출 · Detect 서버 · 모델 · 요청 · 통계 · 응답 (detectRows — 분리수거 탭도 같은 것을 쓴다)

// 마지막 응답 원문 — 늘 갱신하는 텍스트 상자 (끌어서 늘려 본다). JSON 이면 들여 쓴다
export function textArea(body, label) {
  const t = document.createElement('textarea');
  t.readOnly = true;
  t.rows = 3;
  t.spellcheck = false;
  Object.assign(t.style, { width: '100%', resize: 'vertical', fontFamily: 'monospace', fontSize: '11px', whiteSpace: 'pre', boxSizing: 'border-box' });
  row(body, label).replaceChildren(t);
  return t;
}
export const pretty = (text) => { try { return JSON.stringify(JSON.parse(text), null, 1); } catch { return text || ''; } };
export const stats = (s) => (s ? `요청 ${s.requests} · 응답 ${s.responses} · 평균 ${Math.round(s.mean_ms)} ms` : '-');
// 마지막 요청 시각 (로봇 벽시계 epoch ms) · 응답 (왕복 ms)
export const ago = (at, ms) => (at > 0 ? `${new Date(at).toLocaleTimeString('ko-KR', { hour12: false })} · 응답 ${Math.round(ms)} ms` : '-');
// 서버 상태 (노드가 3 s 마다 /health 로 잰 것 — 브라우저는 서버에 직접 붙지 않는다)
export function showServer(row, h, model) {
  if (!h || typeof h !== 'object') return setLevel(row, '-');
  const host = String(h.url || '').replace(/^https?:\/\//, '');
  const at = h.at > 0 ? ` · ${new Date(h.at).toLocaleTimeString('ko-KR', { hour12: false })} ${Math.round(h.ms)} ms` : '';
  setLevel(row, h.ok ? `연결됨 · ${model === undefined ? (h.name || h.model || '-') : (model || '모델 안 고름')} @ ${host}${at}` : `끊김 · ${host} (${h.error || '?'})${at}`, h.ok ? 'ok' : 'bad');
}

// 검출 보기 켜기/끄기 버튼 (object_detector/watch 토글) — reply(): 결과를 적을 줄
export function watchToggle(host, parent, reply) {
  const b = button(parent, '검출 보기 켜기', async () => {
    try {
      const result = await host.rpc('object_detector/watch', {});
      setLevel(reply(), result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply(), `RPC 실패: ${error.message}`, 'bad');
    }
  });
  b.title = '카메라 영상을 검출기에 보내 상자·기울기·lock on 을 카메라 탭에 그린다 (로봇은 움직이지 않는다)';
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    b.textContent = s.watching ? '검출 보기 끄기' : '검출 보기 켜기';
  });
  return b;
}

// 검출 · Detect 서버 · 모델 · 요청 · 통계 · 응답 — object_detector/status 로 채운다
export function detectRows(host, body) {
  const detectRow = row(body, '검출');
  const serverRow = row(body, 'Detect 서버');
  const detectModel = select(row(body, 'Detect 모델'));
  const detectReqRow = row(body, 'Detect 요청');
  const detectStatsRow = row(body, 'Detect 통계');
  const detectBody = textArea(body, 'Detect 응답');
  detectModel.addEventListener('change', async () => {
    try {
      const r = await host.rpc('object_detector/model', { name: detectModel.value });  // 노드가 그 뒤로 POST <서버>/detect/<모델>
      host.toast?.(r.ok ? `Detect 모델 → ${r.name}` : `Detect 모델 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`Detect 모델 실패: ${error.message}`);
    }
  });
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    showServer(serverRow, s.server, s.model || '');
    // 모델은 로봇 (노드) 이 고른다 — 서버에 기본 모델이 없다. 안 골랐으면 맨 위 "고르세요"
    const names = ['', ...(Array.isArray(s.server?.models) ? s.server.models : [])];
    const model = s.model || '';
    if (names.length > 1 && document.activeElement !== detectModel && (detectModel.options.length !== names.length || detectModel.value !== model)) {
      detectModel.replaceChildren(...names.map((name) => new Option(name || '— 모델을 고르세요 —', name)));
      detectModel.value = model;
    }
    if (s.stats) setLevel(detectStatsRow, `RealSense ${stats(s.stats.realsense)}`);
    if (s.last) detectBody.value = `// RealSense\n${pretty(s.last.realsense?.body)}`;
    if (s.last) setLevel(detectReqRow, `RealSense ${ago(s.last.realsense?.at, s.last.realsense?.ms)}`);
    const rate = s.rate && s.watching ? ` · RealSense ${s.rate.realsense} 장/s (${s.round_ms.realsense} ms)` : '';
    setLevel(detectRow, s.error ? s.error : s.watching ? `보는 중${rate}` : '꺼짐', s.error ? 'bad' : s.watching ? 'ok' : '');
  });
}

export function init(host) {
  const body = host.addPanel('Object Detector');
  const wrapper = document.createElement('div');
  wrapper.className = 'field';
  const label = document.createElement('label');
  label.textContent = 'depth';
  const depthBox = document.createElement('input');
  depthBox.type = 'checkbox';
  depthBox.checked = true;
  depthBox.title = '검출 요청에 depth 를 같이 보낸다 (끄면 RGB 만 — 서버가 depth 로 보정하지 않는다)';
  wrapper.append(label, depthBox);
  body.append(wrapper);
  watchToggle(host, buttonRow(body), () => reply);
  const reply = row(body, '응답');
  detectRows(host, body);

  depthBox.addEventListener('change', async () => {
    try {
      const result = await host.rpc('object_detector/set_depth', { on: depthBox.checked });
      setLevel(reply, result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  });
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    if (typeof s.depth === 'boolean') depthBox.checked = s.depth;  // 로봇이 지금 쓰는 값
  });
}
