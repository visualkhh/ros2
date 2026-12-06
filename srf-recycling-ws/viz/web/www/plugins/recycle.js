import { button, buttonRow, element, row, setLevel } from './util.js';

// 분리수거 패널: recycler 노드 (documents/strategy-1v.md).
//   하는 것: 명령 5개 (모두 · 캔 · 종이 · 페트 분리수거해 · 처음 위치로) · 중지
//   보는 것: recycle/status (단계·설명·넣은 개수) · 단계 기록 · 시뮬레이터 진실 (recycling/truth: 맞게 넣었나)
// 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const COMMANDS = [
  { text: '분리수거해', label: '모두 (캔·종이·페트)' },
  { text: '캔 분리수거해', label: '캔 (can)' },
  { text: '종이 분리수거해', label: '종이 (paper)' },
  { text: '페트 분리수거해', label: '페트 (pet)' },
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

  const controls = buttonRow(body);
  for (const command of COMMANDS) {
    button(controls, command.label, () => start(command.text));
  }
  const stopButton = button(controls, '중지', async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? '중지 요청' : `중지: ${result.message}`, result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }, 'danger');
  stopButton.title = '하던 미션 중지 (바퀴 정지·팔 취소)';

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
