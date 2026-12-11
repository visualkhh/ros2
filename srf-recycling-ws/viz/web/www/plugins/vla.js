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
  return { refresh, servers: () => servers, modelField: model.closest('.field'), lastRow, reqRow, statsRow, resBody };
}

export function init(host) {
  const body = host.addPanel('VLA');
  // 서버 = 집기 방식 (사용자 2026-12-11): 스크립트 · VLA 서버 (pa200, 정책 파일의 pick.vla.url) · <ip:port>-cloude-ai (PC tools/cloude/cloude_ai_server.py)
  //   VLA 서버면 아래에 VLA 모델, cloude-ai 면 모델 대신 제공자 (claude · opencode — 모델은 tools/cloude/.env 의 <PROVIDER>_VLA_MODEL, 글로만 보인다)
  //   고르면 로봇 model.json 에 남는다 (planner.mode · vla.url · planner.url) — 다시 켜도 그대로, 줍기 · 분리수거가 그것으로 (명령의 vla · planner 가 이긴다)
  const serverSelect = select(row(body, '서버'));
  serverSelect.title = '집기 방식 — VLA 서버 · cloude-ai 서버 (vla_pilot 이 3 s 마다 /health 로 잰다) · 스크립트';
  let planner = {};   // vla_pilot/status planner: servers · chosen · mode
  const vlaBase = () => (serverSelect.value.startsWith('vla|') ? serverSelect.value.slice(4) : null);
  const aiBase = () => (serverSelect.value.startsWith('ai|') ? serverSelect.value.slice(3) : null);
  const rows = vlaRows(host, body, { url: vlaBase, idle: () => ['대기', ''], off: () => !vlaBase() });
  // 제공자: select (claude · opencode) — 옆 글에 그 제공자의 모델 (tools/cloude/.env, 보기만)
  //   고른 값은 로봇 status 가 따라올 때까지 지킨다 (pending) · 목록 · 글 · 색은 바뀔 때만 건드린다 (펼친 목록이 닫히지 않게, 사용자 2026-12-11)
  const providerRow = row(body, '제공자');
  const providerField = providerRow.closest('.field');
  providerRow.textContent = '';
  const providerSelect = select(providerRow);
  const providerModel = document.createElement('span');
  providerModel.style.marginLeft = '8px';
  providerRow.append(providerModel);
  let pending = '';  // 막 고른 제공자 — 로봇 model.json 이 그것이 될 때까지
  const host_ = (u) => u.replace(/^https?:\/\//, '');
  const chosenAi = () => (typeof planner.chosen === 'string' ? planner.chosen.match(/^(.*)\/([^/]+)\/vla$/) : null);  // [, base, provider]
  const fillProviders = () => {  // 고른 cloude-ai 서버의 제공자들 (키 · VLA 모델이 있는 것)
    const base = aiBase();
    const show = (node, on) => { const d = on ? '' : 'none'; if (node.style.display !== d) node.style.display = d; };
    show(rows.modelField, !!vlaBase());
    show(providerField, !!base);
    if (!base) return;
    const h = (planner.servers || {})[base] || {};
    const models = h.models && typeof h.models === 'object' ? h.models : {};
    const names = Object.entries(models).filter(([, m]) => m && m.vla).map(([p]) => p);
    const c = chosenAi();
    if (pending && c && c[1] === base && c[2] === pending) pending = '';
    const want = pending || (c && c[1] === base ? c[2] : providerSelect.value) || names[0] || '';
    if (want && !names.includes(want)) names.unshift(want);
    if (document.activeElement !== providerSelect) {
      if (providerSelect.options.length !== names.length || [...providerSelect.options].some((o, i) => o.value !== names[i]))
        providerSelect.replaceChildren(...names.map((p) => new Option(p, p)));
      if (providerSelect.value !== want) providerSelect.value = want;
    }
    const m = (models[providerSelect.value] || {}).vla;
    const text = h.ok ? (m ? `${m} · ${Math.round(h.ms)} ms` : `${providerSelect.value.toUpperCase().replace(/-/g, '_')}_VLA_MODEL 없음 (tools/cloude/.env)`) : `닿지 않음 · ${h.error || '?'}`;
    if (providerModel.textContent !== text) providerModel.textContent = text;
    const bad = !h.ok || !m;
    if (providerModel.classList.contains('bad') !== bad) providerModel.classList.toggle('bad', bad);
    // cloude-ai 호출 (서버 /health 의 stats · last — 로봇이 아니라 서버가 센다, 서버를 켠 뒤부터): VLA 요청 · 통계 · 마지막 · 응답 자리에 (사용자 2026-12-11)
    const l = h.last && typeof h.last === 'object' && h.last.at ? h.last : null;
    setLevel(rows.statsRow, stats(h.stats), h.stats && h.stats.requests > h.stats.responses ? 'warn' : '');
    setLevel(rows.reqRow, l ? `${l.provider}/${l.use} ${ago(l.at, l.ms)}` : '-');
    if (l) setLevel(rows.lastRow, `${l.model} · ${l.status}${l.in_tokens != null ? ` · 토큰 ${l.in_tokens} → ${l.out_tokens}` : ''}${l.error ? ` · ${l.error}` : ''}`, l.status === 200 ? 'ok' : 'bad');
    const reply = l ? (l.text ? pretty(l.text) : l.error || '') : '';
    if (document.activeElement !== rows.resBody && rows.resBody.value !== reply) rows.resBody.value = reply;
  };
  const save = async (req) => {
    const r = await host.rpc('vla_pilot/model', req);
    if (!r.ok) throw new Error(r.error || '?');
  };
  const saveAi = async () => {
    if (!aiBase() || !providerSelect.value) return;
    await save({ planner_url: `${aiBase()}/${providerSelect.value}/vla` });
    await save({ pick_mode: 'claude' });
  };
  providerSelect.addEventListener('change', async () => {
    pending = providerSelect.value;
    fillProviders();
    try {
      await saveAi();
      host.toast?.(`제공자 → ${providerSelect.value}`);
    } catch (error) {
      pending = '';
      host.toast?.(`제공자 바꾸기 실패: ${error.message}`);
    }
  });
  serverSelect.addEventListener('change', async () => {
    const v = serverSelect.value;
    fillProviders();
    rows.refresh();
    try {
      if (vlaBase()) await save({ url: `${vlaBase()}/act` }), await save({ pick_mode: 'vla' });
      else if (aiBase()) await saveAi();
      else await save({ pick_mode: v });  // script · "" (정책대로)
      host.toast?.(`서버 → ${serverSelect.selectedOptions[0]?.text || v}`);
    } catch (error) {
      host.toast?.(`서버 바꾸기 실패: ${error.message}`);
    }
  });
  host.onTopic('vla_pilot/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    planner = s.planner && typeof s.planner === 'object' ? s.planner : {};
    const mode = ['script', 'vla', 'claude'].includes(planner.mode) ? planner.mode : '';
    const opts = [['', '정책대로'], ['script', '스크립트 (서버 안 씀)']];
    for (const u of Object.keys(rows.servers())) opts.push([`vla|${u}`, `${host_(u)} · VLA`]);
    const aiBases = new Set(Object.keys(planner.servers || {}));
    const c = chosenAi();
    if (c) aiBases.add(c[1]);  // 지금은 안 닿아도 고른 것은 보인다
    for (const b of aiBases) opts.push([`ai|${b}`, `${host_(b)}-cloude-ai`]);
    let vlaChosen = '';
    try { vlaChosen = s.chosen ? new URL(s.chosen).origin : ''; } catch { vlaChosen = ''; }
    const vlaOpt = opts.find((o) => o[0] === `vla|${vlaChosen}`) || opts.find((o) => o[0].startsWith('vla|'));
    const want = mode === 'vla' ? vlaOpt?.[0] || '' : mode === 'claude' && c ? `ai|${c[1]}` : mode;
    if (document.activeElement !== serverSelect) {
      if (serverSelect.options.length !== opts.length || [...serverSelect.options].some((o, i) => o.value !== opts[i][0]))
        serverSelect.replaceChildren(...opts.map(([v, t]) => new Option(t, v)));
      serverSelect.value = want;
    }
    fillProviders();
    rows.refresh();
  });
}
