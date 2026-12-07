import { button, buttonRow, element, row, select, setLevel } from './util.js';

// 분리수거 패널: recycler 노드 (documents/strategy-1v.md).
//   하는 것: 명령 5개 (모두 · 캔 · 종이 · 페트 분리수거해 · 처음 위치로) · 중지
//   보는 것: recycle/status (단계·설명·넣은 개수) · 단계 기록 · 시뮬레이터 진실 (recycling/truth: 맞게 넣었나)
// 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const COMMANDS = [
  { text: '분리수거해', label: '모두' },
  { text: '캔 분리수거해', label: '캔' },
  { text: '종이 분리수거해', label: '종이' },
  { text: '페트 분리수거해', label: '페트' },
  { text: '처음위치로', label: '처음 위치로' },  // 하던 미션을 멈추고 출발 자리로 (미션 중에도 받는다)
];
const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };
const PHASE = {
  search: '서치', found: '찾음', approach: 'lock on 접근', align: '정렬 (축 위로 돌아가 섬)', pick: '집기', verify: '집었나 확인',
  picked: '집음', retry: '다시', bin_search: '회수통 서치', bin_found: '회수통 찾음', bin_approach: '회수통 접근',
  tag: '태그 읽기', wrong_bin: '다른 회수통', place: '넣기', placed: '넣음', return: '출발 자리로',
};
const HISTORY = 40;

export function init(host) {
  const body = host.addPanel('분리수거');

  // 버튼이 좁은 패널에서 글자 단위로 꺾이지 않게: 줄바꿈 없이, 글자 폭만큼은 차지한다
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  for (const command of COMMANDS) {
    tidy(button(controls, command.label, () => start(command.text))).title = command.text;
  }
  const tools = buttonRow(body);
  tools.style.marginTop = '6px';
  const stopButton = button(tools, '중지', async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? '중지 요청' : `중지: ${result.message}`, result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }, 'danger');
  stopButton.title = '하던 미션 중지 (바퀴 정지·팔 취소)';
  tidy(stopButton);
  const watchButton = tidy(button(tools, '검출 보기 켜기', async () => {
    try {
      const result = await host.rpc('recycle/watch', {});
      setLevel(reply, result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }));
  watchButton.title = '미션 없이 카메라 영상을 검출기에 보내 박스만 그린다 (로봇은 움직이지 않는다)';

  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const phaseRow = row(body, '단계');
  const detailRow = row(body, '설명');
  const placedRow = row(body, '넣은 개수');
  const holdingRow = row(body, '쥔 것');
  const focusRow = row(body, '향하는 곳');
  const attemptRow = row(body, '시도');
  const gripRow = row(body, '그리퍼');
  const truthRow = row(body, '진실 (시뮬)');
  const detectRow = row(body, 'Detect 서버');
  const detectModel = select(row(body, 'Detect 모델'));
  const vlaRow = row(body, 'VLA');

  const historyTitle = element('div', 'muted', '단계 기록 (최신이 위)');
  historyTitle.style.margin = '8px 0 2px';
  body.append(historyTitle);
  const history = element('div');
  history.style.cssText = 'font-size:12px; max-height:320px; overflow:auto;';
  body.append(history);

  async function start(text) {
    setLevel(reply, `보내는 중: ${text}`, 'warn');
    try {
      const result = await host.rpc('recycle/start', { text });
      if (!result.accepted) {
        setLevel(reply, `거부: ${result.error || '알 수 없음'}`, 'bad');
        return;
      }
      setLevel(reply, `접수: ${text} (${result.goal_id})`, 'ok');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }

  // 검출기 서버: recycler 가 알려 준 주소의 /health 를 브라우저가 직접 읽는다 (서버가 CORS * 를 준다)
  let detectBase = '';
  const refreshDetect = async () => {
    if (!detectBase) { setLevel(detectRow, '-'); return; }
    try {
      const h = await (await fetch(`${detectBase}/health`, { signal: AbortSignal.timeout(2000) })).json();
      setLevel(detectRow, `연결됨 · ${h.model || '-'} @ ${detectBase.replace(/^https?:\/\//, '')}`, 'ok');
      const names = h.models || [];
      if (detectModel.options.length !== names.length || detectModel.value !== h.name) {
        detectModel.replaceChildren(...names.map((name) => new Option(name, name)));
        detectModel.value = h.name;
      }
    } catch (error) {
      setLevel(detectRow, `끊김 · ${detectBase.replace(/^https?:\/\//, '')} (${error.message})`, 'bad');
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

  let lastLine = '';
  host.onTopic('recycle/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    const [stateText, level] = STATE[s.state] || [s.state, ''];
    // all 미션: 명령은 모두, 지금 다루는 물체의 종류(kind)를 함께
    const what = s.category === 'all' ? `모두${s.kind ? ` (지금 ${s.kind})` : ''}` : s.category;
    setLevel(stateRow, `${stateText}${what ? ` · ${what}` : ''}`, level);
    setLevel(phaseRow, PHASE[s.phase] || s.phase || '-');
    setLevel(detailRow, s.detail || '-');
    setLevel(placedRow, `${s.placed ?? 0}${s.memory != null ? ` · 기억한 물체 ${s.memory}` : ''}`, s.placed > 0 ? 'ok' : '');
    setLevel(holdingRow, s.holding ? s.holding : '없음', s.holding ? 'ok' : '');
    const FOCUS = { item: '물품', bin: '회수통', spot: '둘러볼 자리', home: '출발 자리' };
    const f = s.focus || {};
    const where = typeof f.x === 'number' ? ` · 지도 (${f.x.toFixed(2)}, ${f.y.toFixed(2)})` : '';
    const far = typeof f.distance === 'number' ? ` · ${(f.distance * 100).toFixed(0)} cm 앞` : '';
    setLevel(focusRow, f.kind ? `${FOCUS[f.kind] || f.kind} — ${f.label || ''}${where}${far}` : '-');
    setLevel(attemptRow, `${s.attempt ?? 0}번째 · 넘긴 물품 ${s.skipped ?? 0} · 틀렸던 회수통 ${s.wrong_bins ?? 0}`,
             (s.attempt ?? 0) > 1 ? 'warn' : '');
    setLevel(gripRow, typeof s.gripper_mm === 'number' ? `${s.gripper_mm.toFixed(1)} mm (관절)` : '-');
    if (typeof s.detect_url === 'string') {
      try { const base = new URL(s.detect_url).origin; if (base !== detectBase) { detectBase = base; refreshDetect(); } } catch { detectBase = ''; }
    }
    if (typeof s.watch === 'boolean') watchButton.textContent = s.watch ? '검출 보기 끄기' : '검출 보기 켜기';
    if (typeof s.vla_url === 'string') {
      setLevel(vlaRow, s.vla_url ? `켬 · ${s.vla_url.replace(/^https?:\/\//, '')}${s.vla ? ` · 마지막 제안 ${s.vla}` : ''}` : '꺼짐 (--vla 로 켠다)', s.vla_url ? 'ok' : '');
    }
    const text = `${PHASE[s.phase] || s.phase || s.state} · ${s.detail || ''}`;
    if (s.phase && text !== lastLine) {
      lastLine = text;
      const node = element('div', '', `${new Date().toLocaleTimeString()}  ${text}`);
      node.style.padding = '1px 0';
      if (s.phase === 'retry' || s.phase === 'wrong_bin') node.style.color = 'var(--warn)';
      if (s.phase === 'placed') node.style.color = 'var(--accent)';
      history.prepend(node);
      while (history.children.length > HISTORY) history.lastChild.remove();
    }
  }, { kind: 2, qos: 'latched' });

  // 시뮬레이터에서만: 물품마다 어디 있나 (bin·correct)
  host.onTopic('recycling/truth', (message) => {
    let t;
    try { t = JSON.parse(message.data); } catch { return; }
    const s = t.summary || {};
    setLevel(truthRow, `맞게 ${s.correct ?? 0} · 틀리게 ${s.wrong ?? 0} · 남음 ${s.remaining ?? '-'} / ${s.total ?? '-'} · 벽 충돌 ${s.collisions ?? 0} (감점)`,
             (s.wrong ?? 0) > 0 || (s.collisions ?? 0) > 0 ? 'bad' : (s.correct ?? 0) > 0 ? 'ok' : '');
  }, { kind: 2 });
}
