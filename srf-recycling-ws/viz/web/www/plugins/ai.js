import { button, buttonRow, element, row, select, setLevel } from './util.js';

// AI 패널: 사람 명령 → prompt_input → coordinator (LLM 해석 → 계획 단계 → 실행).
//   보는 것: 지금 작업(문장·상태·진행) · 계획 단계(coordinator/plan) · 미리 보기 · 알림 · 기록 · AI 서버 · 스킬 · 로봇 상태
//   하는 것: 미리 보기(실행 없이 계획만) · 실행 · 작업 취소(지금 작업만) · 비상 정지(작업 취소 + 모든 동작 정지)
// 브라우저는 srf 서비스를 직접 못 부르므로 viz-web RPC(prompt/submit|preview|cancel|stop)를 거친다.

const STAGES = {
  queued: '대기', thinking: 'LLM 해석 중', plan: '해석 완료', executing: '실행 중', dancing: '춤',
  moveit: '팔 이동', navigating: '이동 중', selecting: 'VLM 고르는 중', picking: 'VLA 집기',
  placing: 'VLA 넣기', placed: '넣음', vla: 'VLA', mapping: 'SLAM 지도 시작', exploring: '탐사 주행',
  observing: 'VLM 관찰', notice: '알림', done: '완료', error: '실패', cancelled: '취소됨', hold: '보류',
  sequence: '여러 단계', step_done: '단계 완료', pressing: '호출 버튼 누르기',
};
const FINAL = new Set(['done', 'error', 'cancelled', 'hold']);
const LEVEL = { done: 'ok', error: 'bad', hold: 'bad', cancelled: 'warn' };
const STEP_ICON = { pending: '○', running: '▶', done: '✓', failed: '✗', skipped: '–', cancelled: '■', hold: '‖' };
const STEP_COLOR = {
  running: 'var(--warn)', done: 'var(--accent)', failed: 'var(--bad)', hold: 'var(--bad)',
  skipped: 'var(--muted)', cancelled: 'var(--muted)',
};
const EXAMPLES = [
  '주변을 둘러보며 환경을 조사해', '지금까지 한 거 저장해', '여기를 충전소로 기억해', '지금 위치를 초기 위치로 기억해',
  '충전소로 이동해', '처음 위치로 돌아가', '전부 분리수거해', '앞으로 50센티 가', '앞에 뭐가 보여?', '춤춰',
];

function title(parent, text) {
  const node = element('div', 'muted', text);
  node.style.margin = '8px 0 2px';
  parent.append(node);
  return node;
}

function detailText(detail) {
  if (detail === undefined || detail === null || detail === '') return '';
  if (typeof detail !== 'object') return String(detail);
  return Object.entries(detail).map(([k, v]) => `${k}=${typeof v === 'number' ? Number(v.toFixed(2)) : v}`).join(' ');
}

// 단계 목록: [{name, state, detail?}] (미리 보기는 이름만)
function renderSteps(list, steps) {
  list.replaceChildren();
  if (!steps || steps.length === 0) {
    list.append(element('div', 'muted', '-'));
    return;
  }
  steps.forEach((step, index) => {
    const item = typeof step === 'string' ? { name: step, state: 'pending' } : step;
    const line = element('div');
    line.style.display = 'flex';
    line.style.gap = '6px';
    line.style.padding = '1px 0';
    const icon = element('span', '', STEP_ICON[item.state] || '○');
    icon.style.color = STEP_COLOR[item.state] || 'var(--muted)';
    icon.style.width = '1em';
    const text = element('span', '', `${index + 1}. ${item.name}`);
    if (item.state === 'running') text.style.color = 'var(--warn)';
    line.append(icon, text);
    const detail = detailText(item.detail);
    if (detail) {
      const small = element('span', 'muted', detail);
      small.style.fontSize = '11px';
      line.append(small);
    }
    list.append(line);
  });
}

// 진행 중 한 줄: 단계별로 사람이 읽을 정보
function progressText(event) {
  const parts = [STAGES[event.stage] || event.stage];
  if (event.tool) parts.push(event.tool);
  if (event.marker) parts.push(event.marker);
  if (event.remaining !== undefined) parts.push(`남은 ${Number(event.remaining).toFixed(1)} m`);
  if (event.stage === 'sequence') parts.push(`${event.index}/${event.of} ${event.step?.intent || ''}`);
  if (event.button) parts.push(event.button);
  if (event.stage === 'observing') {
    parts.push(`#${event.round ?? '-'}`);
    if (event.added !== undefined) parts.push(`새 ${event.added} · 갱신 ${event.updated} · 마커 ${event.markers}`);
  }
  if (event.distance !== undefined) parts.push(`${Number(event.distance).toFixed(2)} m`);
  if (event.degrees !== undefined && event.stage === 'done') parts.push(`${Number(event.degrees).toFixed(0)}°`);
  if (event.name && event.tool !== event.name) parts.push(event.name);
  if (event.answer) parts.push(event.answer);
  if (event.message) parts.push(event.message);
  if (event.error) parts.push(event.error);
  return parts.filter(Boolean).join(' · ');
}

export function init(host) {
  const body = host.addPanel('AI');

  // ---- 명령 ----
  const input = element('textarea');
  input.rows = 2;
  input.placeholder = '예: 주변을 둘러보며 환경을 조사해';
  Object.assign(input.style, {
    display: 'block', width: '100%', minHeight: '2.8em', maxHeight: '10em', resize: 'vertical',
    boxSizing: 'border-box', padding: '6px 8px', font: 'inherit', lineHeight: '1.35', background: '#1a2230',
    color: 'var(--text)', border: '1px solid #2a3850', borderRadius: '5px', margin: '2px 0 4px',
  });
  body.append(input);
  const hint = element('div', 'muted', '⌘/Ctrl+Enter = 실행 · ⌥/Alt+Enter = 미리 보기');
  hint.style.fontSize = '11px';
  body.append(hint);

  const controls = buttonRow(body);
  const examples = element('div');
  examples.style.display = 'flex';
  examples.style.flexWrap = 'wrap';
  examples.style.gap = '4px';
  examples.style.margin = '4px 0';
  for (const text of EXAMPLES) {
    const chip = element('button', '', text);
    chip.type = 'button';
    chip.style.fontSize = '11px';
    chip.style.padding = '1px 6px';
    chip.addEventListener('click', () => { input.value = text; input.focus(); });
    examples.append(chip);
  }
  body.append(examples);
  const reply = row(body, '응답');

  // ---- 지금 작업 ----
  title(body, '지금 작업');
  // 상태·진행·해석이 어느 명령에 대한 것인지 한눈에 보이게 명령을 헤더로 둔다.
  const taskHead = element('div');
  taskHead.style.cssText =
    'font-weight:600; padding:2px 0 4px; border-bottom:1px solid var(--line); margin-bottom:4px; color:var(--text);';
  taskHead.textContent = '아직 작업 없음';
  body.append(taskHead);
  let activeTaskId = null;
  let activeTaskText = '';
  const setTask = (id, text) => {
    if (id !== undefined && id !== null) activeTaskId = id;
    if (text) activeTaskText = text;
    taskHead.textContent = activeTaskId === null ? '아직 작업 없음' : `#${activeTaskId} ${activeTaskText}`.trim();
  };
  const stateRow = row(body, '상태');
  const progressRow = row(body, '진행');
  progressRow.classList.add('nowrap');
  const planRow = row(body, '해석');
  planRow.classList.add('nowrap');
  title(body, '계획 단계');
  const stepList = element('div');
  stepList.style.fontSize = '12px';
  body.append(stepList);
  renderSteps(stepList, []);

  // ---- 미리 보기 ----
  const previewBox = element('div');
  previewBox.style.display = 'none';
  previewBox.style.border = '1px dashed #2a3850';
  previewBox.style.borderRadius = '5px';
  previewBox.style.padding = '4px 6px';
  previewBox.style.marginTop = '6px';
  const previewTitle = element('div', 'muted', '미리 보기 (실행 안 함)');
  const previewPlan = element('div', 'value');
  previewPlan.style.fontSize = '12px';
  const previewSteps = element('div');
  previewSteps.style.fontSize = '12px';
  const previewButtons = buttonRow(previewBox);
  previewBox.prepend(previewTitle, previewPlan, previewSteps);
  body.append(previewBox);
  let previewText = '';

  // ---- 알림·기록 ----
  title(body, '알림 · 기록');
  const log = element('div');
  Object.assign(log.style, { fontFamily: 'Menlo, monospace', fontSize: '11px', whiteSpace: 'pre-wrap', opacity: '0.9' });
  body.append(log);
  const history = [];
  const addLog = (line) => {
    history.unshift(`${new Date().toLocaleTimeString()} ${line}`);
    history.length = Math.min(history.length, 10);
    log.textContent = history.join('\n');
  };

  // ---- 하위 노드 · AI 서버 ----
  title(body, '하위 노드 · AI 서버');
  const subRow = row(body, 'nav/vla');
  subRow.classList.add('nowrap');
  const vlmRow = row(body, 'vlm');
  vlmRow.classList.add('nowrap');
  const servers = { llm: row(body, 'LLM'), vlm: row(body, 'VLM'), vla: row(body, 'VLA') };
  for (const node of Object.values(servers)) node.classList.add('nowrap');
  const vlmPick = element('a', 'muted', 'VLM 모델 선택');
  vlmPick.href = `http://${location.hostname}:8766/`;
  vlmPick.target = '_blank';
  vlmPick.rel = 'noopener';
  vlmPick.style.fontSize = '12px';
  body.append(vlmPick);
  const vlaPick = element('a', 'muted', 'VLA 모델 선택');
  vlaPick.href = `http://${location.hostname}:8765/`;
  vlaPick.target = '_blank';
  vlaPick.rel = 'noopener';
  vlaPick.style.fontSize = '12px';
  vlaPick.style.marginLeft = '12px';
  body.append(vlaPick);

  const bindModelPicker = async (picker, listRpc, setRpc, label) => {
    const refresh = async () => {
      try {
        const data = await host.rpc(listRpc, {});
        const names = data.models || [];
        picker.replaceChildren(...names.map((name) => {
          const option = document.createElement('option');
          option.value = name;
          option.textContent = name;
          return option;
        }));
        if (data.name) picker.value = data.name;
        picker.title = `${label} 모델: ${data.name || '-'}`;
      } catch (error) {
        picker.title = `${label} 모델 목록 실패: ${error.message}`;
      }
    };
    picker.addEventListener('focus', refresh);
    picker.addEventListener('change', async () => {
      try {
        const result = await host.rpc(setRpc, { name: picker.value });
        host.toast?.(result.ok ? `${label} 모델 → ${result.name || picker.value}` : `${label} 모델 실패: ${result.error || '?'}`);
        await refresh();
      } catch (error) {
        host.toast?.(`${label} 모델 실패: ${error.message}`);
      }
    });
    await refresh();
  };
  bindModelPicker(select(row(body, 'VLM model')), 'vlm/models', 'vlm/model', 'VLM');
  bindModelPicker(select(row(body, 'VLA model')), 'vla/models', 'vla/model', 'VLA');

  // ---- 스킬 (접기) ----
  const skillsBox = element('details');
  skillsBox.append(element('summary', 'muted', '스킬 (LLM 이 고를 수 있는 것)'));
  const skillList = element('div');
  skillList.style.fontSize = '11px';
  skillsBox.append(skillList);
  skillsBox.style.marginTop = '6px';
  body.append(skillsBox);

  // ---- 로봇 상태 (접기) ----
  const contextBox = element('details');
  contextBox.append(element('summary', 'muted', '로봇 상태 (LLM 시스템 프롬프트에 들어가는 값)'));
  contextBox.style.marginTop = '4px';
  body.append(contextBox);
  const poseRow = row(contextBox, 'pose');
  const lidarRow = row(contextBox, 'lidar');
  const armRow = row(contextBox, 'arm');
  const wheelsRow = row(contextBox, 'wheels');
  const cameraRow = row(contextBox, 'cam/depth');
  const batteryRow = row(contextBox, 'battery');

  // ---- 동작 ----
  const submit = async (text) => {
    if (!text) return;
    setLevel(reply, '보내는 중…', 'warn');
    try {
      const response = await host.rpc('prompt/submit', { text });
      const result = response && response.raw ? JSON.parse(response.raw) : response;
      if (!result || result.accepted !== true) {
        setLevel(reply, `거부: ${(result && result.error) || '알 수 없음'}`, 'bad');
        return;
      }
      setLevel(reply, `${result.tool === 'stop' ? '정지' : `접수: ${text}`}${result.goal_id ? ` (${result.goal_id})` : ''}`, 'ok');
      previewBox.style.display = 'none';
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  };
  const preview = async (text) => {
    if (!text) return;
    previewText = text;
    previewBox.style.display = '';
    setLevel(previewPlan, `"${text}" 해석 중…`, 'warn');
    renderSteps(previewSteps, []);
    try {
      await host.rpc('prompt/preview', { text });  // 결과는 이벤트 prompt/preview
    } catch (error) {
      setLevel(previewPlan, `RPC 실패: ${error.message}`, 'bad');
    }
  };
  const trigger = async (method, label) => {
    try {
      const result = await host.rpc(method, {});
      setLevel(reply, `${label}: ${result.message || (result.success ? 'ok' : '실패')}`, result.success ? 'ok' : 'warn');
    } catch (error) {
      setLevel(reply, `${label} RPC 실패: ${error.message}`, 'bad');
    }
  };
  button(controls, '미리 보기', () => preview(input.value.trim()));
  button(controls, '실행', () => submit(input.value.trim()), 'primary');
  button(controls, '작업 취소', () => trigger('prompt/cancel', '작업 취소'));
  button(controls, '비상 정지', () => trigger('prompt/stop', '비상 정지'), 'danger');
  button(previewButtons, '이대로 실행', () => submit(previewText), 'primary');
  button(previewButtons, '닫기', () => { previewBox.style.display = 'none'; });
  input.addEventListener('keydown', (event) => {
    if (event.key !== 'Enter') return;
    if (event.metaKey || event.ctrlKey) { event.preventDefault(); submit(input.value.trim()); }
    if (event.altKey) { event.preventDefault(); preview(input.value.trim()); }
  });

  host.onEvent('prompt/preview', (event) => {
    if (event.text !== previewText) return;  // 이전 요청의 늦은 답
    const result = event.raw ? JSON.parse(event.raw) : event;
    if (!result.ok) {
      setLevel(previewPlan, `해석 실패: ${result.error || '알 수 없음'}`, 'bad');
      return;
    }
    const unsupported = result.plan && result.plan.intent === 'unsupported';
    setLevel(previewPlan, JSON.stringify(result.plan), unsupported ? 'bad' : 'ok');
    renderSteps(previewSteps, result.steps);
  });

  // ---- 토픽 ----
  host.onTopic('coordinator/plan', (message) => {
    let plan;
    try { plan = JSON.parse(message.data); } catch { return; }
    if (plan.task_id !== undefined && plan.task_id !== null) {
      const same = activeTaskId !== null && String(plan.task_id) === String(activeTaskId);
      // 래치된 지난 작업의 계획(끝난 상태)은 현재 작업 화면에 섞지 않는다.
      if (!same && plan.state !== 'running') return;
      setTask(plan.task_id, plan.text);
    }
    setTask(plan.task_id, plan.text);
    renderSteps(stepList, plan.steps);
    setLevel(planRow, plan.args ? JSON.stringify(plan.args) : '-', plan.intent === 'unsupported' ? 'bad' : '');
  }, { kind: 2, qos: 'latched' });

  // 진행·결과는 coordinator/status (사람이 보낸 것·스케줄이 보낸 것 모두)
  host.onTopic('coordinator/status', (message) => {
    let event;
    try { event = JSON.parse(message.data); } catch { return; }
    if (event.stage === 'steps') return;  // 단계는 coordinator/plan 으로 그린다
    const sameTask = event.task_id === undefined || activeTaskId === null || String(event.task_id) === String(activeTaskId);
    if (!sameTask) {
      // 새 작업: 지난 작업의 해석·계획·진행이 새 명령 밑에 남지 않게 지운다.
      setLevel(planRow, '-');
      renderSteps(stepList, []);
      setLevel(stateRow, '-');
      setLevel(progressRow, '-');
    }
    setTask(event.task_id, event.text);
    const id = event.task_id ? `#${event.task_id} ` : '';
    if (event.stage === 'notice') {
      host.toast?.(event.message || '알림');
      addLog(`${id}알림 · ${event.message || ''}`);
      return;
    }
    if (event.stage === 'plan' && event.plan) {
      setLevel(planRow, JSON.stringify(event.plan), event.plan.intent === 'unsupported' ? 'bad' : '');
    }
    setLevel(stateRow, STAGES[event.stage] || event.stage || '-', LEVEL[event.stage] || (FINAL.has(event.stage) ? '' : 'warn'));
    setLevel(progressRow, progressText(event), event.error && !FINAL.has(event.stage) ? 'warn' : LEVEL[event.stage] || '');
    if (FINAL.has(event.stage)) {
      // 최종 답은 '응답' 줄에 남긴다. 어느 명령에 대한 답인지 같이 적는다.
      const head = [event.task_id ? `#${event.task_id}` : '', event.text || ''].filter(Boolean).join(' ');
      const prefix = head ? `${head} → ` : '';
      if (event.answer) setLevel(reply, `${prefix}답: ${event.answer}`, 'ok');
      else if (event.error) setLevel(reply, `${prefix}오류: ${event.error}`, 'bad');
      else setLevel(reply, `${prefix}${STAGES[event.stage] || event.stage}`, LEVEL[event.stage] || '');
      addLog(`${id}${event.text || ''} → ${progressText(event)}`);
    }
  });

  host.onTopic('coordinator/skills', (message) => {
    let skills;
    try { skills = JSON.parse(message.data); } catch { return; }
    skillList.replaceChildren(...skills.map((skill) => {
      const line = element('div');
      line.style.padding = '1px 0';
      const name = element('b', '', skill.name);
      const args = Object.keys(skill.args || {});
      line.append(name, document.createTextNode(`${args.length ? `(${args.join(', ')})` : ''} — ${skill.description}`));
      return line;
    }));
  }, { kind: 2, qos: 'latched' });

  // 하위 노드 진행 (coordinator 가 부르는 nav·vla·pick·vlm)
  const showSub = (message) => {
    let event;
    try { event = JSON.parse(message.data); } catch { return; }
    setLevel(subRow, [event.stage, event.error].filter(Boolean).join(' · ') || '-',
             event.stage === 'error' ? 'bad' : event.stage === 'done' ? 'ok' : 'warn');
  };
  host.onTopic('nav/status', showSub);
  host.onTopic('vla/status', showSub);
  host.onTopic('pick/status', showSub);
  host.onTopic('vlm/status', (message) => {
    let event;
    try { event = JSON.parse(message.data); } catch { return; }
    const detail = event.answer || event.error || '';
    setLevel(vlmRow, [event.stage, detail.slice(0, 90)].filter(Boolean).join(' · '),
             event.stage === 'error' ? 'bad' : event.stage === 'done' ? 'ok' : 'warn');
    vlmRow.title = detail;
  }, { kind: 2, qos: 'default' });

  // AI 서버: 무엇이 어디서 도는지(ai_info) + 지금 닿는지(robot_context.servers)
  let aiInfo = {};
  let aiHealth = {};
  const renderServers = () => {
    for (const [key, node] of Object.entries(servers)) {
      const info = aiInfo[key] || {};
      const health = aiHealth[key];
      if (key === 'vlm' && info.url) {
        try {
          const url = new URL(info.url);
          vlmPick.href = `${url.protocol}//${url.host}/`;
        } catch { /* 기본 8766 링크 유지 */ }
      }
      if (key === 'vla' && info.url) {
        try {
          const url = new URL(info.url);
          vlaPick.href = `${url.protocol}//${url.host}/`;
        } catch { /* 기본 8765 링크 유지 */ }
      }
      const where = `${info.model || '-'} @ ${String(info.url || '-').replace(/^https?:\/\//, '')}`;
      if (!health) { setLevel(node, where); continue; }
      if (health.enabled === false) { setLevel(node, `${where} · 꺼짐`); continue; }
      setLevel(node, `${health.ok ? '연결됨' : '끊김'} · ${where}`, health.ok ? 'ok' : 'bad');
      node.title = health.detail || '';
    }
  };
  host.onTopic('ai_info', (message) => {
    try { aiInfo = JSON.parse(message.data); } catch { return; }
    renderServers();
  }, { kind: 2, qos: 'latched' });

  const f = (value, digits = 2) => (Number.isFinite(Number(value)) ? Number(value).toFixed(digits) : '-');
  host.onTopic('robot_context', (message) => {
    let context;
    try { context = JSON.parse(message.data); } catch { return; }
    if (context.pose) setLevel(poseRow, `${context.pose.frame || '-'} x ${f(context.pose.x)} y ${f(context.pose.y)} yaw ${f(context.pose.yaw)} rad`);
    if (context.lidar) {
      setLevel(lidarRow, `앞 ${f(context.lidar.front)} · 왼 ${f(context.lidar.left)} · 오 ${f(context.lidar.right)} · 뒤 ${f(context.lidar.rear)} m`,
               context.lidar.front > 0 && context.lidar.front < 0.25 ? 'warn' : '');
    }
    if (context.arm) {
      setLevel(armRow, `j ${(context.arm.joints || []).map((v) => f(v, 2)).join('/')} · grip ${f((context.arm.gripper || 0) * 1000, 1)} mm · ${context.arm.max_temperature || 0}°C`,
               (context.arm.max_temperature || 0) >= 60 ? 'warn' : '');
    }
    if (context.wheels) setLevel(wheelsRow, `l ${f(context.wheels.left_vel)} · r ${f(context.wheels.right_vel)} m/s`);
    if (context.camera) {
      setLevel(cameraRow, `C ${context.camera.color || '-'} · D ${context.camera.depth || '-'} · z ${f(context.camera.depth_min)}~${f(context.camera.depth_median)} m`,
               context.camera.color_ok && context.camera.depth_ok ? '' : 'bad');
    }
    if (context.battery) setLevel(batteryRow, `${f(context.battery.percent, 0)}% · ${f(context.battery.voltage, 1)} V`);
    if (context.servers) {
      aiHealth = context.servers;
      renderServers();
    }
  }, { kind: 2, qos: 'default' });
}
