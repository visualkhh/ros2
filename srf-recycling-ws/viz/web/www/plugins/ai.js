import { button, buttonRow, element, row, select, setLevel } from './util.js';

// AI 패널: 사람 명령 → prompt_input → coordinator (LLM → task 목록, VLM → step, VLA → 행동).
//   보는 것: 지금 job(문장·상태·진행) · task/step 트리(coordinator/job) · 미리 보기 · 알림 · 기록 · AI 서버 · 어휘 · 로봇 상태
//   하는 것: 미리 보기(실행 없이 계획만) · 실행 · 작업 취소(지금 작업만) · 비상 정지(작업 취소 + 모든 동작 정지)
// 브라우저는 srf 서비스를 직접 못 부르므로 viz-web RPC(prompt/submit|preview|cancel|stop)를 거친다.

const STAGES = {
  queued: '대기', planning: 'LLM 계획 중', planned: '계획 완료', running: '실행 중', task: 'task 시작', step: 'step 실행',
  progress: '진행', event: '이벤트', notice: '알림', done: '완료', failed: '실패', cancelled: '취소됨',
};
const FINAL = new Set(['done', 'failed', 'cancelled']);
const LEVEL = { done: 'ok', failed: 'bad', cancelled: 'warn' };
const ICON = { pending: '○', running: '▶', done: '✓', failed: '✗', skipped: '–', cancelled: '■', replaced: '↻' };
const COLOR = { running: 'var(--warn)', done: 'var(--accent)', failed: 'var(--bad)', skipped: 'var(--muted)', cancelled: 'var(--muted)' };
const EXAMPLES = [
  '전부 분리수거해', '캔 분리수거하고 다 끝나면 리필 요청해', '분리수거하다가 통이 꽉 차면 치워 달라고 요청해', '앞에 뭐가 보여?',
  '주변을 둘러보며 환경을 조사해', '지금까지 한 거 저장해', '여기를 충전소로 기억해', '작업 매트로 가', '앞으로 50센티 가', '춤춰',
];

function title(parent, text) {
  const node = element('div', 'muted', text);
  node.style.margin = '8px 0 2px';
  parent.append(node);
  return node;
}

function describe(item) {
  if (!item || typeof item !== 'object') return String(item ?? '');
  const name = item.task || item.step || '?';
  const args = Object.entries(item).filter(([k, v]) => k !== 'task' && k !== 'step' && k !== 'target_xyz' && v !== null)
    .map(([k, v]) => `${k}=${typeof v === 'object' ? JSON.stringify(v) : v}`);
  return [name, ...args].join(' ');
}

function line(text, state, indent = 0) {
  const node = element('div');
  node.style.cssText = `display:flex; gap:6px; padding:1px 0 1px ${indent}px;`;
  const icon = element('span', '', ICON[state] || '○');
  icon.style.color = COLOR[state] || 'var(--muted)';
  icon.style.width = '1em';
  const label = element('span', '', text);
  if (state === 'running') label.style.color = 'var(--warn)';
  node.append(icon, label);
  return node;
}

const JOB_ICON = { queued: '⏳', planning: '…', running: '▶', done: '✓', failed: '✗', cancelled: '■' };
const EVENT_COLOR = { retry: 'var(--warn)', fallback: 'var(--warn)', guard: 'var(--bad)', error: 'var(--bad)',
                      replan: 'var(--accent)', notice: 'var(--text)', plan: 'var(--muted)' };
const EVENT_NAME = { retry: '재시도', fallback: '대체', guard: '중단', error: '오류', replan: '재계획', notice: '알림', plan: '계획' };

function seconds(from, to) {
  if (!from) return '';
  const s = ((to || Date.now() / 1000) - from);
  return s < 60 ? `${s.toFixed(1)}s` : `${Math.floor(s / 60)}m${Math.round(s % 60)}s`;
}

function tag(text, color) {
  const node = element('span', '', text);
  node.style.cssText = `font-size:10px; padding:0 4px; border-radius:3px; border:1px solid ${color || 'var(--line)'}; color:${color || 'var(--muted)'};`;
  return node;
}

// task · step 트리: [{text, state, origin, error?, detail?, steps:[{text, state, node, source, attempt, started, finished, progress?, result?}]}]
function renderJob(list, tasks) {
  list.replaceChildren();
  if (!tasks || tasks.length === 0) {
    list.append(element('div', 'muted', '-'));
    return;
  }
  tasks.forEach((task, index) => {
    const head = line(`${index + 1}. ${task.text || describe(task.task || task)}`, task.state || 'pending');
    if (task.origin && task.origin !== 'plan') head.append(tag(task.origin, 'var(--accent)'));
    if (task.state === 'replaced') head.append(tag('대체됨'));
    if (task.started) head.append(element('span', 'muted', seconds(task.started, task.finished)));
    if (task.error) head.append(element('span', 'muted', `· ${task.error}`));
    if (task.detail?.answer) head.append(element('span', 'muted', `· ${task.detail.answer}`));
    list.append(head);
    for (const step of task.steps || []) {
      const node = line(step.text || describe(step.step), step.state, 18);
      if (step.node) node.append(tag(step.node));
      if (step.attempt > 1) node.append(tag(`${step.attempt}번째`, 'var(--warn)'));
      if (step.source && step.source !== 'model' && step.source !== 'direct') {
        node.append(tag(step.source, step.source === 'rule_fallback' ? 'var(--warn)' : undefined));
      }
      if (step.started) node.append(element('span', 'muted', seconds(step.started, step.finished)));
      if (step.state === 'running' && step.progress) node.append(element('span', 'muted', progressText(step.progress)));
      if (step.result?.error) node.append(element('span', 'muted', `· ${step.result.error}`));
      list.append(node);
    }
  });
}

// ---- 실행 기록: coordinator/job.work = Work 사슬 (work 안에 다음 Work). 화면에서는 type 깊이(job > plan > task > step)로 묶는다 ----
const KIND_LABEL = { job: 'JOB', plan: '계획', task: 'task', step: '', event: '' };  // step 은 아이콘으로 (좁은 패널에서 글이 줄바꿈되지 않게)
const RANK = { job: 0, plan: 1, task: 2, step: 3 };

// 사슬이 길어도(step 이 수십 개여도) 계단처럼 들여쓰지 않는다.
// work 가 배열이면 병렬 가지다 — 가지마다 같은 자리에서 시작해 따로 그리고 '병렬' 태그를 단다.
function workTree(root) {
  if (!root || !root.type) return null;
  const toNode = (w, parallel) => ({
    ...w, kind: w.type, text: w.name, parallel,
    children: (w.events || []).map((e, i) => ({ id: `${w.id}.e${i}`, kind: 'event', text: e.message, state: e.kind, started: e.t, children: [] })),
  });
  const top = toNode(root, false);
  const walk = (first, stack, parallel) => {
    for (let w = first; w; w = w.work) {
      if (Array.isArray(w)) {  // 병렬: 각 가지는 지금 자리에서 따로 시작한다
        for (const branch of w) walk(branch, stack.slice(), true);
        return;
      }
      while (stack.length > 1 && RANK[stack[stack.length - 1].type] >= RANK[w.type]) stack.pop();
      const node = toNode(w, parallel && RANK[w.type] === RANK.task);
      parallel = false;  // 태그는 가지의 첫 task 에만 (그 뒤에 이어진 것은 병렬이 아니다)
      stack[stack.length - 1].children.push(node);
      stack.push(node);
    }
  };
  walk(root.work, [top], false);
  const byTime = (n) => { n.children.sort((a, b) => (a.started || 0) - (b.started || 0)); n.children.forEach(byTime); };
  byTime(top);
  return top;
}

const TREE_ICON = { ...ICON, planning: '…', queued: '⏳', retry: '↻', fallback: '⇄', guard: '⛔', error: '✗', replan: '↺', notice: '🔔' };
const TREE_COLOR = { ...COLOR, planning: 'var(--warn)', retry: 'var(--warn)', fallback: 'var(--warn)', guard: 'var(--bad)', error: 'var(--bad)',
                     replan: 'var(--accent)', notice: 'var(--text)', replaced: 'var(--muted)' };

function defaultOpen(node) {
  if (node.kind === 'job' || node.kind === 'plan') return true;
  return ['running', 'failed', 'pending', 'planning'].includes(node.state);
}

function treeLine(node) {
  const row = element('div');
  row.style.cssText = 'display:flex; gap:6px; align-items:baseline; flex-wrap:wrap; padding:1px 0;';
  const icon = element('span', '', TREE_ICON[node.state] || '○');
  icon.style.color = TREE_COLOR[node.state] || 'var(--muted)';
  icon.style.width = '1em';
  row.append(icon);
  if (KIND_LABEL[node.kind]) row.append(tag(KIND_LABEL[node.kind], node.kind === 'plan' ? 'var(--accent)' : undefined));
  const text = element('span', '', node.text || '');
  if (node.state === 'running' || node.state === 'planning') text.style.color = 'var(--warn)';
  if (node.kind === 'event') text.style.color = TREE_COLOR[node.state] || 'var(--muted)';
  row.append(text);
  if (node.kind === 'event') return row;
  if (node.node) row.append(tag(node.node));
  if (node.parallel) row.append(tag('병렬', 'var(--accent)'));
  if (node.attempt > 1 && node.kind === 'step') row.append(tag(`${node.attempt}번 시도`, 'var(--warn)'));
  if (node.source && !['model', 'direct'].includes(node.source)) {
    row.append(tag(node.source, node.source === 'rule_fallback' ? 'var(--warn)' : undefined));
  }
  if (node.started) row.append(element('span', 'muted', seconds(node.started, node.finished)));
  if (node.state === 'running' && node.progress) row.append(element('span', 'muted', progressText(node.progress)));
  const detail = typeof node.detail === 'string' ? node.detail : node.detail?.error || node.detail?.answer || '';
  if (detail) row.append(element('span', 'muted', `· ${String(detail).slice(0, 140)}`));
  return row;
}

// job 여럿(동시에 도는 것 포함)을 새 것부터. 하는 중인 job 에는 그 작업만 취소하는 버튼.
function renderJobTrees(container, jobs, openMap, onCancel) {
  container.replaceChildren();
  if (!jobs.length) {
    container.append(element('div', 'muted', '-'));
    return;
  }
  for (const job of jobs.slice().reverse()) {
    const box = element('div');
    box.style.cssText = 'border-bottom:1px solid var(--line); padding:2px 0 4px;';
    const tree = element('div');
    renderTree(tree, workTree(job.work), openMap);
    box.append(tree);
    if (!FINAL.has(job.state) && job.goal_id) {
      const cancel = element('button', '', '이 작업만 취소');
      cancel.type = 'button';
      cancel.style.cssText = 'font-size:11px; padding:1px 6px; margin:2px 0 0 14px;';
      cancel.addEventListener('click', () => onCancel(job.goal_id));
      box.append(cancel);
    }
    container.append(box);
  }
}

function renderTree(container, root, openMap) {
  container.replaceChildren();
  if (!root || !root.id) {
    container.append(element('div', 'muted', '-'));
    return;
  }
  const build = (node) => {
    const kids = node.children || [];
    if (kids.length === 0) {
      const leaf = treeLine(node);
      leaf.style.paddingLeft = '14px';
      return leaf;
    }
    const box = document.createElement('details');
    box.open = openMap.has(node.id) ? openMap.get(node.id) : defaultOpen(node);
    const summary = document.createElement('summary');
    summary.style.cssText = 'cursor:pointer; list-style:none; display:flex; gap:4px; align-items:baseline;';
    const glyph = element('span', 'muted', box.open ? '▾' : '▸');
    glyph.style.width = '10px';
    box.addEventListener('toggle', () => {
      openMap.set(node.id, box.open);
      glyph.textContent = box.open ? '▾' : '▸';
    });
    const line = treeLine(node);
    line.style.flex = '1';
    summary.append(glyph, line);
    box.append(summary);
    const inner = element('div');
    inner.style.cssText = 'margin-left:10px; padding-left:8px; border-left:1px solid var(--line);';
    for (const child of kids) inner.append(build(child));
    box.append(inner);
    return box;
  };
  container.append(build(root));
}

function renderEvents(list, events) {
  list.replaceChildren();
  const recent = (events || []).slice(-15).reverse();
  if (recent.length === 0) {
    list.append(element('div', 'muted', '-'));
    return;
  }
  for (const e of recent) {
    const node = element('div');
    node.style.cssText = 'display:flex; gap:6px; padding:1px 0;';
    const kind = element('span', '', EVENT_NAME[e.kind] || e.kind);
    kind.style.cssText = `color:${EVENT_COLOR[e.kind] || 'var(--muted)'}; min-width:3.5em;`;
    const time = element('span', 'muted', new Date(e.t * 1000).toLocaleTimeString());
    node.append(time, kind, element('span', '', e.message || ''));
    list.append(node);
  }
}

// 작업 목록 (prompt/jobs): 새 것부터
function renderJobs(list, data) {
  list.replaceChildren();
  const jobs = data?.jobs || [];
  if (jobs.length === 0) {
    list.append(element('div', 'muted', '-'));
    return;
  }
  for (const job of jobs.slice(0, 12)) {
    const node = element('div');
    node.style.cssText = 'display:flex; gap:6px; padding:1px 0; align-items:baseline;';
    const icon = element('span', '', JOB_ICON[job.state] || '○');
    icon.style.color = COLOR[job.state === 'planning' ? 'running' : job.state] || 'var(--muted)';
    node.append(icon, element('span', '', job.text));
    if (job.source !== 'prompt') node.append(tag('스케줄/기타'));
    const tasks = job.tasks || [];
    if (tasks.length) node.append(tag(`task ${tasks.filter((t) => t.state === 'done').length}/${tasks.length}`));
    if (job.replans) node.append(tag(`재계획 ${job.replans}`, 'var(--accent)'));
    node.append(element('span', 'muted', job.started ? seconds(job.started, job.finished) : '대기'));
    const said = job.error || job.answer;
    if (said) node.append(element('span', 'muted', `· ${String(said).slice(0, 60)}`));
    node.title = tasks.map((t) => `${t.state} ${t.text}`).join('\n');
    list.append(node);
  }
}

// 진행 한 줄: 사람이 읽을 정보
function progressText(event) {
  const parts = [STAGES[event.stage] || event.stage];
  if (event.stage === 'task' && event.task) parts.push(describe(event.task));
  if (event.stage === 'step' && event.step) parts.push(describe(event.step), event.source ? `(${event.source})` : '');
  if (event.navigate) parts.push(`이동 ${event.navigate}`);
  if (event.remaining !== undefined) parts.push(`남은 ${Number(event.remaining).toFixed(1)} m`);
  if (event.vla) parts.push(`VLA ${event.vla.kind || ''} #${event.vla.step ?? '-'}`);
  if (event.explore) parts.push(typeof event.explore === 'object' ? `탐사 ${JSON.stringify(event.explore)}` : `탐사 ${event.explore}`);
  if (event.moveit) parts.push(`팔 ${event.moveit}`);
  if (event.behavior) parts.push(event.behavior);
  if (event.stage === 'event') parts.push(EVENT_NAME[event.kind] || event.kind);
  if (event.rejected) parts.push(`거부됨: ${event.rejected}`);
  if (event.message) parts.push(event.message);
  if (event.answer) parts.push(event.answer);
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

  // ---- 작업 목록 (prompt_input) ----
  title(body, '작업 목록 (대기 · 진행 · 끝)');
  const jobsList = element('div');
  jobsList.style.fontSize = '12px';
  body.append(jobsList);
  renderJobs(jobsList, null);

  // ---- 지금 job (coordinator) ----
  title(body, '지금 작업');
  const jobHead = element('div');
  jobHead.style.cssText =
    'font-weight:600; padding:2px 0 4px; border-bottom:1px solid var(--line); margin-bottom:4px; color:var(--text);';
  jobHead.textContent = '아직 작업 없음';
  body.append(jobHead);
  let activeGoal = null;
  const stateRow = row(body, '상태');
  const progressRow = row(body, '진행');
  progressRow.classList.add('nowrap');
  const activeRow = row(body, '일하는 노드');
  activeRow.classList.add('nowrap');
  title(body, '실행 트리 (계획 → task → step · 시도 · 재시도 · 재계획)');
  const jobList = element('div');
  jobList.style.fontSize = '12px';
  body.append(jobList);
  const openMap = new Map();  // 노드 id → 펼침 (사용자가 누른 것을 갱신할 때도 유지)
  renderTree(jobList, null, openMap);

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
  const servers = { llm: row(body, 'LLM'), vlm: row(body, 'VLM'), vla: row(body, 'VLA'), detect: row(body, 'Detect') };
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
  const detectPick = element('a', 'muted', 'Detect 모델 선택');
  detectPick.href = `http://${location.hostname}:8768/`;
  detectPick.target = '_blank';
  detectPick.rel = 'noopener';
  detectPick.style.fontSize = '12px';
  detectPick.style.marginLeft = '12px';
  body.append(detectPick);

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
  bindModelPicker(select(row(body, 'LLM model')), 'llm/models', 'llm/model', 'LLM');
  bindModelPicker(select(row(body, 'VLM model')), 'vlm/models', 'vlm/model', 'VLM');
  bindModelPicker(select(row(body, 'VLA model')), 'vla/models', 'vla/model', 'VLA');
  bindModelPicker(select(row(body, 'Detect model')), 'detect/models', 'detect/model', 'Detect');

  // ---- 스킬 (접기) ----
  const skillsBox = element('details');
  skillsBox.append(element('summary', 'muted', '어휘 (LLM 이 고르는 task · VLM 이 고르는 step)'));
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
      setLevel(reply, `접수: ${text}${result.goal_id ? ` (${result.goal_id})` : ''}`, 'ok');
      previewBox.style.display = 'none';
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  };
  const preview = async (text) => {
    if (!text) return;
    previewText = text;
    previewBox.style.display = '';
    setLevel(previewPlan, `"${text}" 계획 중…`, 'warn');
    renderJob(previewSteps, []);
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
  const cancelGoal = async (goalId) => {
    try {
      const result = await host.rpc('prompt/cancel_goal', { goal_id: goalId });
      const ok = result.accepted === true;
      setLevel(reply, `작업 취소: ${ok ? goalId : (result.error || '실패')}`, ok ? 'ok' : 'warn');
    } catch (error) {
      setLevel(reply, `작업 취소 RPC 실패: ${error.message}`, 'bad');
    }
  };
  button(controls, '미리 보기', () => preview(input.value.trim()));
  button(controls, '실행', () => submit(input.value.trim()), 'primary');
  button(controls, '전부 취소', () => trigger('prompt/cancel', '전부 취소'));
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
      setLevel(previewPlan, `계획 실패: ${result.error || '알 수 없음'}`, 'bad');
      renderJob(previewSteps, []);
      return;
    }
    setLevel(previewPlan, `task ${result.tasks.length}개 · ${result.model || ''}`, 'ok');
    renderJob(previewSteps, result.tasks.map((task) => ({ task, state: 'pending' })));
  });

  // ---- 토픽 ----
  host.onTopic('coordinator/job', (message) => {
    let jobs;
    try { jobs = JSON.parse(message.data); } catch { return; }
    if (!Array.isArray(jobs)) jobs = jobs && jobs.goal_id ? [jobs] : [];  // 예전 모양(job 하나)도 받는다
    // 위쪽 요약은 하는 중인 것 중 가장 최근 것 (없으면 가장 최근 것)
    const running = jobs.filter((j) => !FINAL.has(j.state));
    const job = running.length ? running[running.length - 1] : jobs[jobs.length - 1];
    if (!job) return;
    activeGoal = job.goal_id;
    jobHead.textContent = (running.length > 1 ? `${running.length}개 동시에 · ` : '') + (job.text || '-');
    setLevel(stateRow, STAGES[job.state] || job.state || '-', LEVEL[job.state] || (FINAL.has(job.state) ? '' : 'warn'));
    renderJobTrees(jobList, jobs, openMap, cancelGoal);
    const active = job.active;
    setLevel(activeRow, active ? [active.node, active.step, seconds(active.since), active.progress ? progressText(active.progress) : '']
      .filter(Boolean).join(' · ') : '-', active ? 'warn' : '');
  }, { kind: 2, qos: 'latched' });

  host.onTopic('prompt/jobs', (message) => {
    let data;
    try { data = JSON.parse(message.data); } catch { return; }
    renderJobs(jobsList, data);
  }, { kind: 2, qos: 'latched' });

  // 진행·결과는 coordinator/status (사람이 보낸 것·스케줄이 보낸 것 모두)
  host.onTopic('coordinator/status', (message) => {
    let event;
    try { event = JSON.parse(message.data); } catch { return; }
    if (event.goal_id && activeGoal && event.goal_id !== activeGoal && event.stage === 'planning') {
      openMap.clear();  // 새 job: 지난 job 의 펼침 상태를 버린다
    }
    if (event.goal_id) activeGoal = event.goal_id;
    if (event.text) jobHead.textContent = event.text;
    if (event.stage === 'notice') {
      host.toast?.(event.message || '알림');
      addLog(`알림 · ${event.message || ''}`);
      return;
    }
    setLevel(progressRow, progressText(event), FINAL.has(event.stage) ? LEVEL[event.stage] || '' : event.rejected ? 'warn' : '');
    if (FINAL.has(event.stage)) {
      setLevel(stateRow, STAGES[event.stage], LEVEL[event.stage] || '');
      const prefix = event.text ? `${event.text} → ` : '';
      if (event.answer) setLevel(reply, `${prefix}답: ${event.answer}`, 'ok');
      else if (event.error) setLevel(reply, `${prefix}오류: ${event.error}`, 'bad');
      else setLevel(reply, `${prefix}${STAGES[event.stage]}`, LEVEL[event.stage] || '');
      addLog(`${event.text || ''} → ${STAGES[event.stage]}${event.error ? ` · ${event.error}` : ''}`);
    }
  });

  host.onTopic('coordinator/vocabulary', (message) => {
    let vocabulary;
    try { vocabulary = JSON.parse(message.data); } catch { return; }
    const lines = [];
    const add = (head, list) => {
      lines.push(element('div', 'muted', head));
      for (const item of list || []) {
        const node = element('div');
        node.style.padding = '1px 0';
        const args = Object.keys(item.args || {});
        node.append(element('b', '', item.name),
                    document.createTextNode(`${item.kind ? ` [${item.kind}]` : ''}${args.length ? `(${args.join(', ')})` : ''} — ${item.description}`));
        lines.push(node);
      }
    };
    add('task (LLM)', vocabulary.tasks);
    add('step (VLM)', vocabulary.steps);
    skillList.replaceChildren(...lines);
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
    const first = event.steps && event.steps[0];
    const detail = first ? `${event.source}: ${describe(first)}` : event.answer || event.error || '';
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
      if (key === 'detect' && info.url) {
        try {
          const url = new URL(info.url);
          detectPick.href = `${url.protocol}//${url.host}/`;
        } catch { /* 기본 8768 링크 유지 */ }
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
