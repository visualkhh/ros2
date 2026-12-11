import { row, select, setLevel } from './util.js';
import { ago, pretty, showServer, stats, textArea } from './object_detector.js';

// VLA 패널: vla_pilot 노드 (engine/nodes/vla/vla_pilot.hpp · 서버 ml/vla/serve_smolvla.py)
//   집는 중 · VLA 서버 (노드가 정책 파일의 서버마다 3 s 마다 /health 로 잰 것) · 모델 · 마지막 · 요청 · 통계 · 응답 (vlaRows — 분리수거 탭도 같은 것을 쓴다)

// opts.url(): 보여 줄 서버 주소 (없으면 null) · opts.idle(): 집는 중이 아닐 때 VLA 줄 [글, 수준] · opts.off(): 그 서버를 안 쓴다 (끊겨도 빨갛게 하지 않는다)
export function vlaRows(host, body, opts) {
  const vlaRow = row(body, 'VLA');
  const serverRow = row(body, 'VLA 서버');
  const model = select(row(body, 'VLA 모델'));
  model.title = '그 VLA 서버가 쓸 체크포인트 (artifacts/ml/vla/runs/<run>/checkpoints/<step>) — vla_pilot 노드가 서버에 바꾸라고 보낸다 (로봇 model.json 에 남는다)';
  model.addEventListener('change', async () => {
    const url = opts.url();
    if (!url) return;
    try {
      const r = await host.rpc('vla_pilot/model', { url, name: model.value });
      host.toast?.(r.ok ? `VLA 모델 → ${r.loading} 불러오는 중` : `VLA 모델 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`VLA 모델 실패: ${error.message}`);
    }
  });
  const lastRow = row(body, 'VLA 마지막');
  const reqRow = row(body, 'VLA 요청');
  const statsRow = row(body, 'VLA 통계');
  const resBody = textArea(body, 'VLA 응답');
  let running = null;
  let servers = {};
  let saved = '';  // 로봇 model.json 의 모델 (vla_pilot/status model)
  const refresh = () => {
    if (running) setLevel(vlaRow, running, 'warn');
    else setLevel(vlaRow, ...opts.idle());
    const url = opts.url();
    if (!url) return setLevel(serverRow, '-');
    let base = '';
    try { base = new URL(url).origin; } catch { return setLevel(serverRow, `주소가 이상하다: ${url}`, 'bad'); }
    const h = servers[base];
    if (!h) return setLevel(serverRow, `${base.replace(/^https?:\/\//, '')} · 아직 안 쟀다`);
    showServer(serverRow, h);
    if (h.loading) setLevel(serverRow, `${serverRow.textContent} · ${h.loading} 불러오는 중`, 'warn');
    else if (h.ok && h.error) setLevel(serverRow, `${serverRow.textContent} · 바꾸기 실패: ${h.error}`, 'bad');
    if (opts.off?.() && !h.ok) serverRow.classList.remove('bad');
    const names = Array.isArray(h.models) ? h.models : [];
    const want = names.includes(saved) ? saved : h.name;  // 저장된 모델 — 서버가 마지막에 올린 것 (h.name) 이 아니라
    if (document.activeElement !== model && (model.options.length !== names.length || model.value !== want)) {
      model.replaceChildren(...names.map((name) => new Option(name, name)));
      model.value = want;
    }
  };
  host.onTopic('vla_pilot/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    saved = s.model || '';
    setLevel(reqRow, ago(s.req_at, s.req_ms));
    if (s.res_body) {
      try {  // 행동 50 개를 한 줄씩: [v, w, j1~4, grip, done]
        const r = JSON.parse(s.res_body);
        resBody.value = Array.isArray(r.actions)
          ? `// ${r.actions.length} 개 [v, w, j1, j2, j3, j4, grip, done] · 추론 ${r.ms} ms\n${r.actions.map((a, i) => `${String(i).padStart(2)}: [${a.join(', ')}]`).join('\n')}`
          : pretty(s.res_body);
      } catch { resBody.value = s.res_body; }
    }
    setLevel(statsRow, stats(s.stats), s.stats && s.stats.requests > s.stats.responses ? 'warn' : '');
    servers = s.servers && typeof s.servers === 'object' ? s.servers : {};
    running = s.state === 'running' ? `집는 중 · "${s.task}" · 행동 ${s.steps} 칸 · 요청 ${s.requests} 번 · ${Math.round(s.mean_ms)} ms` : null;
    refresh();
    const l = s.last;
    if (l && typeof l === 'object') {
      const why = { done: '끝 신호', timeout: '시간 초과', server: '서버 오류', camera: '카메라 없음', cancel: '취소' }[l.reason] || l.reason;
      setLevel(lastRow, `${why} · "${l.task}" · 행동 ${l.steps} 칸 · 요청 ${l.requests} 번 · ${Math.round(l.mean_ms)} ms${l.detail ? ` · ${l.detail}` : ''}`, l.ok ? 'ok' : 'bad');
    }
  });
  return { refresh, servers: () => servers };
}

export function init(host) {
  const body = host.addPanel('VLA');
  // 서버: 정책 파일 (artifacts/configs/policy/mission/*.yaml) 의 VLA 서버들 — 줍기 (VLA) 는 지금 정책의 pick.vla.url 로 보낸다
  const serverSelect = select(row(body, '서버'));
  serverSelect.title = '정책 파일의 VLA 서버 (vla_pilot 이 3 s 마다 /health 로 잰다)';
  const rows = vlaRows(host, body, { url: () => serverSelect.value || null, idle: () => ['대기', ''] });
  // 고른 서버는 로봇 model.json (vla.url) 에 남는다 — 다시 켜도 그 서버, 줍기 (VLA) 도 그 서버로
  serverSelect.addEventListener('change', async () => {
    rows.refresh();
    try {
      const r = await host.rpc('vla_pilot/model', { url: `${serverSelect.value}/act` });
      host.toast?.(r.ok ? `VLA 서버 → ${serverSelect.value.replace(/^https?:\/\//, '')}` : `VLA 서버 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`VLA 서버 실패: ${error.message}`);
    }
  });
  // Claude 로 쥘 곳 (줍기 (Claude)): PC 의 tools/cloude/cloude_ai_server.py 서버 · 모델 — 고르면 로봇 model.json (planner.url) 에 남는다
  const plannerServer = select(row(body, 'Claude 서버'));
  const plannerModel = select(row(body, 'Claude 모델'));
  plannerServer.title = 'Claude 쥘 곳 서버 (vla_pilot 이 3 s 마다 /health 로 잰다)';
  plannerModel.title = '줍기 (Claude) 가 손목 영상을 보낼 모델 (<provider>/<model>) — 키가 있는 제공자만';
  let planner = {};
  const plannerSave = async () => {
    if (!plannerServer.value || !plannerModel.value) return;
    try {
      const r = await host.rpc('vla_pilot/model', { planner_url: `${plannerServer.value}/${plannerModel.value}/vla` });
      host.toast?.(r.ok ? `Claude → ${plannerModel.value}` : `Claude 서버 실패: ${r.error || '?'}`);
    } catch (error) {
      host.toast?.(`Claude 서버 실패: ${error.message}`);
    }
  };
  const plannerFill = (want) => {  // 고른 서버의 모델 목록 (want: 고를 모델, 목록에 없어도 넣는다)
    const h = (planner.servers || {})[plannerServer.value] || {};
    const models = Array.isArray(h.models) ? [...h.models] : [];
    if (want && !models.includes(want)) models.unshift(want);
    if (plannerModel.options.length !== models.length || [...plannerModel.options].some((o, i) => o.value !== models[i]))
      plannerModel.replaceChildren(...models.map((m) => new Option(m, m)));
    plannerModel.value = want || models[0] || '';
    plannerServer.title = h.ok ? `${Math.round(h.ms)} ms` : `닿지 않음 · ${h.error || '?'}`;
    plannerServer.classList.toggle('bad', !h.ok);
  };
  plannerServer.addEventListener('change', () => { plannerFill(''); plannerSave(); });
  plannerModel.addEventListener('change', plannerSave);
  host.onTopic('vla_pilot/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    planner = s.planner && typeof s.planner === 'object' ? s.planner : {};
    if (document.activeElement !== plannerServer && document.activeElement !== plannerModel) {
      let origin = '', name = '';
      try { const u = new URL(planner.chosen); origin = u.origin; name = u.pathname.replace(/^\/|\/vla$/g, ''); } catch { /* 아직 없음 */ }
      const purls = Object.keys(planner.servers || {});
      if (plannerServer.options.length !== purls.length || [...plannerServer.options].some((o, i) => o.value !== purls[i]))
        plannerServer.replaceChildren(...purls.map((u) => new Option(u.replace(/^https?:\/\//, ''), u)));
      plannerServer.value = purls.includes(origin) ? origin : purls.includes(plannerServer.value) ? plannerServer.value : purls[0] || '';
      plannerFill(plannerServer.value === origin ? name : plannerModel.value);
    }
    const urls = Object.keys(rows.servers());
    let chosen = '';
    try { chosen = s.chosen ? new URL(s.chosen).origin : ''; } catch { chosen = ''; }
    const want = urls.includes(chosen) ? chosen : urls.includes(serverSelect.value) ? serverSelect.value : urls[0] || '';
    if (document.activeElement === serverSelect || (serverSelect.options.length === urls.length && serverSelect.value === want)) return;
    serverSelect.replaceChildren(...urls.map((u) => new Option(u.replace(/^https?:\/\//, ''), u)));
    serverSelect.value = want;
    rows.refresh();
  });
}
