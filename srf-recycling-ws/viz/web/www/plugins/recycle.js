import { button, buttonRow, row, select, setLevel } from './util.js';

// 분리수거 탭: mission_manager 노드 (engine/nodes/mission/mission_manager.hpp, documents/strategy-2v.md)
//   명령 셋: 분리수거 · 중지 · 중지하고 처음 위치로 (+ 검출 보기, object_detector). 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };

export function init(host) {
  const body = host.addPanel('분리수거');
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  tidy(button(controls, '분리수거', () => start('분리수거해'), 'primary')).title = '분리수거해: 보이는 것을 다 집어 종류대로 회수통에 넣는다 (지금은 플랜을 다시 짜는 중 — 단계 버튼을 쓴다)';  tidy(button(controls, '중지', async () => {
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
      showVla();
      showVlaServer();
    } catch { /* 로봇이 아직 안 붙었다 — 다음에 다시 */ }
  };
  policySelect.addEventListener('change', () => { showVla(); showVlaServer(); });
  fallbackSelect.addEventListener('change', () => showVla());
  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const detailRow = row(body, '설명');
  const detectRow = row(body, '검출');
  const serverRow = row(body, 'Detect 서버');
  const detectModel = select(row(body, 'Detect 모델'));
  const detectReqRow = row(body, 'Detect 요청');
  const detectStatsRow = row(body, 'Detect 통계');
  // 마지막 응답 원문 — 늘 갱신하는 텍스트 상자 (끌어서 늘려 본다). JSON 이면 들여 쓴다
  const area = (label) => {
    const t = document.createElement('textarea');
    t.readOnly = true;
    t.rows = 3;
    t.spellcheck = false;
    Object.assign(t.style, { width: '100%', resize: 'vertical', fontFamily: 'monospace', fontSize: '11px', whiteSpace: 'pre', boxSizing: 'border-box' });
    row(body, label).replaceChildren(t);
    return t;
  };
  const pretty = (text) => { try { return JSON.stringify(JSON.parse(text), null, 1); } catch { return text || ''; } };
  const detectBody = area('Detect 응답');
  const stats = (s) => (s ? `요청 ${s.requests} · 응답 ${s.responses} · 평균 ${Math.round(s.mean_ms)} ms` : '-');
  // 마지막 요청 시각 (로봇 벽시계 epoch ms) · 응답 (왕복 ms)
  const ago = (at, ms) => (at > 0 ? `${new Date(at).toLocaleTimeString('ko-KR', { hour12: false })} · 응답 ${Math.round(ms)} ms` : '-');

  // 검출기 서버 상태 · 모델 목록은 object_detector 노드가 3 s 마다 /health 로 잰 것 (object_detector/status "server"). 브라우저는 서버에 직접 붙지 않는다
  const showServer = (row, h, model) => {
    if (!h || typeof h !== 'object') return setLevel(row, '-');
    const host = String(h.url || '').replace(/^https?:\/\//, '');
    const at = h.at > 0 ? ` · ${new Date(h.at).toLocaleTimeString('ko-KR', { hour12: false })} ${Math.round(h.ms)} ms` : '';
    setLevel(row, h.ok ? `연결됨 · ${model === undefined ? (h.name || h.model || '-') : (model || '모델 안 고름')} @ ${host}${at}` : `끊김 · ${host} (${h.error || '?'})${at}`, h.ok ? 'ok' : 'bad');
  };
  detectModel.addEventListener('change', async () => {
    try {
      const r = await host.rpc('object_detector/model', { name: detectModel.value });  // 노드가 그 뒤로 POST <서버>/detect/<모델>
      host.toast?.(r.ok ? `Detect 모델 → ${r.name}` : `Detect 모델 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`Detect 모델 실패: ${error.message}`);
    }
  });

  // VLA (engine/nodes/vla/vla_pilot · 서버 ml/vla/serve_smolvla.py): 고른 정책이 VLA 를 쓰나 · 서버 /health (브라우저가 직접, CORS *) · 집는 중 · 마지막 결과
  const vlaRow = row(body, 'VLA');
  const vlaServerRow = row(body, 'VLA 서버');
  const vlaModel = select(row(body, 'VLA 모델'));
  vlaModel.title = '그 정책의 VLA 서버가 쓸 체크포인트 (artifacts/ml/vla/runs/<run>/checkpoints/<step>) — vla_pilot 노드가 서버에 바꾸라고 보낸다';
  vlaModel.addEventListener('change', async () => {
    const p = chosen();
    if (!p) return;
    try {
      const r = await host.rpc('vla_pilot/model', { url: p.url, name: vlaModel.value });
      host.toast?.(r.ok ? `VLA 모델 → ${r.loading} 불러오는 중` : `VLA 모델 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`VLA 모델 실패: ${error.message}`);
    }
  });
  const vlaLastRow = row(body, 'VLA 마지막');
  const vlaReqRow = row(body, 'VLA 요청');
  const vlaStatsRow = row(body, 'VLA 통계');
  const vlaBody = area('VLA 응답');
  let vlaRunning = null;
  const showVla = () => {
    if (vlaRunning) return setLevel(vlaRow, vlaRunning, 'warn');
    const p = chosen();
    if (!p) return setLevel(vlaRow, '-');
    const fb = fallbackSelect.value === 'policy' ? p.fallback : fallbackSelect.value === 'on';
    setLevel(vlaRow, p.vla ? `켜짐 · 정책 ${p.name} · 실패하면 ${fb ? '스크립트 집기' : '넘긴다'}` : `꺼짐 (정책 ${p.name} — 스크립트 집기)`, p.vla ? 'ok' : '');
  };
  // VLA 서버 상태는 vla_pilot 노드가 정책 파일의 서버마다 3 s 마다 /health 로 잰 것 (vla_pilot/status "servers") — 고른 정책의 서버를 보여 준다
  let vlaServers = {};
  const showVlaServer = () => {
    const p = chosen();
    if (!p || !p.url) return setLevel(vlaServerRow, '-');
    let base = '';
    try { base = new URL(p.url).origin; } catch { return setLevel(vlaServerRow, `주소가 이상하다: ${p.url}`, 'bad'); }
    const h = vlaServers[base];
    if (!h) return setLevel(vlaServerRow, `${base.replace(/^https?:\/\//, '')} · 아직 안 쟀다`);
    showServer(vlaServerRow, h);
    if (h.loading) setLevel(vlaServerRow, `${vlaServerRow.textContent} · ${h.loading} 불러오는 중`, 'warn');
    else if (h.ok && h.error) setLevel(vlaServerRow, `${vlaServerRow.textContent} · 바꾸기 실패: ${h.error}`, 'bad');
    if (!p.vla && !h.ok) vlaServerRow.classList.remove('bad');  // 이 정책은 VLA 를 안 쓴다
    const names = Array.isArray(h.models) ? h.models : [];
    if (document.activeElement !== vlaModel && (vlaModel.options.length !== names.length || vlaModel.value !== h.name)) {
      vlaModel.replaceChildren(...names.map((name) => new Option(name, name)));
      vlaModel.value = h.name;
    }
  };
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
  host.onTopic('vla_pilot/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    setLevel(vlaReqRow, ago(s.req_at, s.req_ms));
    if (s.res_body) {
      try {  // 행동 50 개를 한 줄씩: [v, w, j1~4, grip, done]
        const r = JSON.parse(s.res_body);
        vlaBody.value = Array.isArray(r.actions)
          ? `// ${r.actions.length} 개 [v, w, j1, j2, j3, j4, grip, done] · 추론 ${r.ms} ms\n${r.actions.map((a, i) => `${String(i).padStart(2)}: [${a.join(', ')}]`).join('\n')}`
          : pretty(s.res_body);
      } catch { vlaBody.value = s.res_body; }
    }
    setLevel(vlaStatsRow, stats(s.stats), s.stats && s.stats.requests > s.stats.responses ? 'warn' : '');
    vlaServers = s.servers && typeof s.servers === 'object' ? s.servers : {};
    showVlaServer();
    vlaRunning = s.state === 'running' ? `집는 중 · "${s.task}" · 행동 ${s.steps} 칸 · 요청 ${s.requests} 번 · ${Math.round(s.mean_ms)} ms` : null;
    showVla();
    const l = s.last;
    if (l && typeof l === 'object') {
      const why = { done: '끝 신호', timeout: '시간 초과', server: '서버 오류', camera: '카메라 없음', cancel: '취소' }[l.reason] || l.reason;
      setLevel(vlaLastRow, `${why} · "${l.task}" · 행동 ${l.steps} 칸 · 요청 ${l.requests} 번 · ${Math.round(l.mean_ms)} ms${l.detail ? ` · ${l.detail}` : ''}`, l.ok ? 'ok' : 'bad');
    }
  });
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    watchButton.textContent = s.watching ? '검출 보기 끄기' : '검출 보기 켜기';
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
