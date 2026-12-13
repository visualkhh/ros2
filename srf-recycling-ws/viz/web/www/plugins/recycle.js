import { button, buttonRow, row, select, setLevel } from './util.js';
import { detectRows, textArea, watchToggle } from './object_detector.js';
import { vlaRows } from './vla.js';

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager.hpp, documents/strategy-2v.md)
//   명령 셋: 분리수거 · 중지 · 중지하고 처음 위치로 (+ 검출 보기, object_detector). 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };

export function init(host) {
  const body = host.addPanel('분리수거');
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  tidy(button(controls, '분리수거', () => start('분리수거해'), 'primary')).title = '분리수거해: 셀마다 형태 마커로 가까운 것부터 다가가 → 종류 확인 → 집기 → 종류별 회수통에 넣기 (캔 · 페트 · 종이 하나씩). 단계 버튼은 [분리수거 단계]';  tidy(button(controls, '중지', async () => {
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
  const watchButton = tidy(watchToggle(host, tools, () => reply));

  // 미션 정책 (artifacts/configs/policy/mission/*.yaml — 로봇이 recycle/policies 로 알려 준다) · VLA 실패 시 (pick.vla.fallback 덮어쓰기)
  //   명령 문장에 " policy=이름 fallback=on|off" 를 붙인다 (mission_manager run)
  const policySelect = select(row(body, '미션 정책'));
  const fallbackSelect = select(row(body, 'VLA 실패 시'), [{ value: 'policy', label: '정책대로' }, { value: 'on', label: '스크립트 집기로 (fallback)' }, { value: 'off', label: '넘긴다' }]);
  policySelect.title = '분리수거 명령에 쓸 미션 정책 파일 (artifacts/configs/policy/mission/<이름>.yaml)';
  fallbackSelect.title = 'VLA 로 못 집었을 때: 스크립트 집기 (lock on 부터) 로 다시 하거나 그 물체를 넘긴다';
  fallbackSelect.value = 'policy';  // 열 때마다 정책대로 (브라우저에 기억하지 않는다 — 사용자 2026-12-09)
  let policies = [];
  const chosen = () => policies.find((p) => p.name === policySelect.value);
  const loadPolicies = async () => {
    try {
      const r = await host.rpc('recycle/policies', {});
      if (!Array.isArray(r.policies)) return;
      policies = r.policies;
      const keep = policySelect.value || r.default;  // 처음엔 로봇 시작 정책 (default — VLA 끔)
      policySelect.replaceChildren(...policies.map((p) => new Option(`${p.name}${p.vla ? ' (VLA)' : ''}${p.name === r.default ? ' · 시작 정책' : ''}`, p.name)));
      policySelect.value = policies.some((p) => p.name === keep) ? keep : r.default;
      vla.refresh();
    } catch { /* 로봇이 아직 안 붙었다 — 다음에 다시 */ }
  };
  policySelect.addEventListener('change', () => vla.refresh());
  fallbackSelect.addEventListener('change', () => vla.refresh());
  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const detailRow = row(body, '설명');
  detectRows(host, body);  // 검출 · Detect 서버 · 모델 · 요청 · 통계 · 응답 (Object Detector 패널과 같은 것)

  // VLA (vla.js vlaRows — VLA 패널과 같은 것): 고른 정책이 VLA 를 쓰나 · 그 정책의 서버 · 모델 · 마지막 · 요청 · 통계 · 응답
  const vla = vlaRows(host, body, {
    url: () => chosen()?.url || null,
    off: () => !chosen()?.vla,  // 이 정책은 VLA 를 안 쓴다
    idle: () => {
      const p = chosen();
      if (!p) return ['-', ''];
      const fb = fallbackSelect.value === 'policy' ? p.fallback : fallbackSelect.value === 'on';
      return p.vla ? [`켜짐 · 정책 ${p.name} · 실패하면 ${fb ? '스크립트 집기' : '넘긴다'}`, 'ok'] : [`꺼짐 (정책 ${p.name} — 스크립트 집기)`, ''];
    },
  });
  setInterval(() => { if (!policies.length) loadPolicies(); }, 3000);
  loadPolicies();

  async function start(command) {
    const p = chosen();
    const text = `${command}${p ? ` policy=${p.name}` : ''}${p && p.vla && fallbackSelect.value !== 'policy' ? ` fallback=${fallbackSelect.value}` : ''}`;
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
    const phase = s.phase ? ` · [${s.phase}${s.target ? ` ${s.target}` : ''}]` : '';  // search 이동 · 탐색 · 대상 이동 · lockon 접근 · pick · picked · bin 이동 · bin 접근 · place · 귀환
    setLevel(stateRow, `${text}${s.command ? ` · ${s.command}` : ''}${phase}`, level);
    setLevel(detailRow, s.detail || '-');
  });
}
