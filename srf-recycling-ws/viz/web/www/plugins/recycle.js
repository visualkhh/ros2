import { button, buttonRow, row, select, setLevel } from './util.js';

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager.hpp, documents/strategy-2v.md)
//   명령 셋: 분리수거 · 중지 · 중지하고 처음 위치로 (+ 검출 보기, object_detector). 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };

export function init(host) {
  const body = host.addPanel('분리수거');
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  tidy(button(controls, '분리수거', () => start('분리수거해'), 'primary')).title = '분리수거해: 보이는 것을 다 집어 종류대로 회수통에 넣는다';
  tidy(button(controls, '중지', async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? '중지 요청' : `중지: ${result.message}`, result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }, 'danger')).title = '하던 미션 중지 (그 자리에 선다)';
  tidy(button(controls, '중지하고 처음 위치로', () => start('중지하고 처음위치로'))).title = '하던 미션을 멈추고 출발 자리 (robot_home) 로';
  const tools = buttonRow(body);
  tools.style.marginTop = '6px';
  const watchButton = tidy(button(tools, '검출 보기 켜기', async () => {
    try {
      const result = await host.rpc('object_detector/watch', {});
      setLevel(reply, result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }));
  watchButton.title = '카메라 영상을 검출기에 보내 상자·기울기·lock on 을 카메라 탭에 그린다 (로봇은 움직이지 않는다)';

  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const detailRow = row(body, '설명');
  const detectRow = row(body, '검출');
  const serverRow = row(body, 'Detect 서버');
  const detectModel = select(row(body, 'Detect 모델'));

  // 검출기 서버: object_detector 가 알려 준 주소의 /health 를 브라우저가 직접 읽는다 (서버가 CORS * 를 준다)
  let detectBase = '';
  const refreshDetect = async () => {
    if (!detectBase) { setLevel(serverRow, '-'); return; }
    try {
      const h = await (await fetch(`${detectBase}/health`, { signal: AbortSignal.timeout(2000) })).json();
      setLevel(serverRow, `연결됨 · ${h.model || '-'} @ ${detectBase.replace(/^https?:\/\//, '')}`, 'ok');
      const names = h.models || [];
      if (detectModel.options.length !== names.length || detectModel.value !== h.name) {
        detectModel.replaceChildren(...names.map((name) => new Option(name, name)));
        detectModel.value = h.name;
      }
    } catch (error) {
      setLevel(serverRow, `끊김 · ${detectBase.replace(/^https?:\/\//, '')} (${error.message})`, 'bad');
    }
  };
  detectModel.addEventListener('change', async () => {
    try {  // text/plain 이라 CORS preflight 없이 간다 (서버는 본문을 JSON 으로 읽는다)
      const r = await (await fetch(`${detectBase}/model`, { method: 'POST', headers: { 'Content-Type': 'text/plain' }, body: JSON.stringify({ name: detectModel.value }) })).json();
      host.toast?.(r.ok ? `Detect 모델 → ${r.name}` : `Detect 모델 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`Detect 모델 실패: ${error.message}`);
    }
    refreshDetect();
  });
  setInterval(refreshDetect, 3000);

  async function start(text) {
    setLevel(reply, `보내는 중: ${text}`, 'warn');
    try {
      const result = await host.rpc('recycle/start', { text });
      setLevel(reply, result.accepted ? `접수: ${text}` : `거부: ${result.error || '알 수 없음'}`, result.accepted ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }

  host.onTopic('recycle/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    const [text, level] = STATE[s.state] || [s.state, ''];
    const phase = s.phase ? ` · [${s.phase}${s.target ? ` ${s.target}` : ''}]` : '';  // 탐색 · 대상 · lockon · 집기 · 넣기 · 귀환
    setLevel(stateRow, `${text}${s.command ? ` · ${s.command}` : ''}${phase}`, level);
    setLevel(detailRow, s.detail || '-');
  });
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    watchButton.textContent = s.watching ? '검출 보기 끄기' : '검출 보기 켜기';
    if (typeof s.detect_url === 'string') {
      try { const base = new URL(s.detect_url).origin; if (base !== detectBase) { detectBase = base; refreshDetect(); } } catch { detectBase = ''; }
    }
    const rate = s.rate && s.watching ? ` · RealSense ${s.rate.realsense} 장/s (${s.round_ms.realsense} ms) · Pi ${s.rate.pi} 장/s (${s.round_ms.pi} ms)` : '';
    setLevel(detectRow, s.error ? s.error : s.watching ? `보는 중${rate}` : '꺼짐', s.error ? 'bad' : s.watching ? 'ok' : '');
  });
}
