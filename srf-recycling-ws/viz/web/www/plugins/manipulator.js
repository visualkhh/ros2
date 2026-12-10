import { button, buttonRow, row, setLevel, select } from './util.js';

const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;
const NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'];
const RANGES = [[-180, 180], [-180, 180], [-180, 180], [-180, 180]];  // engine.cpp 관절 한계와 같다 (사용자 2026-12-10 다 풀었다)

export function init(host) {
  const body = host.addPanel('Manipulator');
  const status = row(body, 'arm');
  status.classList.add('nowrap');

  const actions = buttonRow(body);
  let torqueOn = true;
  const torqueButton = button(actions, 'Torque ON', () => {
    torqueOn = !torqueOn;
    host.setArmTorque(torqueOn);
    renderTorque();
    if (!torqueOn) moving = false;
  }, 'primary');
  function renderTorque() {
    torqueButton.textContent = torqueOn ? 'Torque ON' : 'Torque OFF';
    torqueButton.className = torqueOn ? 'primary' : 'danger';
  }
  renderTorque();

  // 컨트롤러는 바꿔 끼우지 않는다: 손 조작은 arm_joint_command_teleop (joint_state_mux 우선순위 100) 으로 보내 MoveIt (10) 을 잠깐 이긴다
  const setManualMode = async () => true;
  const preset = async (mode) => {
    torqueOn = true;
    host.setArmTorque(true);
    renderTorque();
    if (!(await setManualMode(false))) return;
    try {
      const response = await host.rpc('moveit/send_goal', {
        preset: mode,
        plan_only: false,
        cartesian: false,
        grip: -1,
      });
      moving = false;
      setLevel(status, response.accepted
        ? `${mode} → MoveIt 실행`
        : `MoveIt 거부: ${response.error || 'busy'}`,
        response.accepted ? '' : 'warn');
    } catch (error) {
      setLevel(status, `MoveIt 실패: ${error.message}`, 'bad');
    }
  };
  const estop = button(actions, 'E-STOP', () => {
    moving = false;
    host.stopArm();
    setLevel(status, 'E-STOP: 현재 자세 유지', 'warn');
  }, 'danger');
  // 녹화 (사용자 2026-12-10): 토크를 풀고 손으로 움직인 팔을 0.1 s 마다 아래 글 상자에 한 줄씩 (도 단위) — 복사해서 자세 · 행동으로 쓴다
  let recording = null;  // {start, last, lines}
  const fmt = (v) => `${(v * DEG).toFixed(1)}`.padStart(6, ' ');
  const recordButton = button(actions, '● 녹화', () => {
    if (!recording) {
      recording = { start: Date.now(), last: 0, lines: [] };
      recordBox.value = `# 팔 녹화 ${new Date().toLocaleString()} — 시각(s) · joint1~4 (도) · 그리퍼 (mm)\n`;
      recordWrap.style.display = '';
      recordButton.textContent = '■ 녹화 멈춤 (0)';
      recordButton.className = 'danger';
      return;
    }
    recordBox.value += `# 끝 — ${recording.lines.length} 줄 (${((Date.now() - recording.start) / 1000).toFixed(1)} s)\n`;
    recording = null;
    recordButton.textContent = '● 녹화';
    recordButton.className = '';
  });
  recordButton.title = '누르면 녹화 시작, 다시 누르면 멈춘다 — 아래 글 상자에 쌓인다 (토크를 끄고 손으로 움직여도 된다)';
  // 자세 버튼: 엔진이 알려 준 자세 목록 (skills/status 의 poses — artifacts/configs/poses/manipulator.json) 마다 하나. 자세가 늘면 viz 수정 없이 생긴다
  const poseButtons = new Map();
  host.registerTopic({ name: 'skills/status', kind: 2, qos: 'latched', source: 'Manipulator' }).catch(() => {});
  host.onTopic('skills/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    for (const p of Array.isArray(s.poses) ? s.poses : []) {
      if (poseButtons.has(p.name)) continue;
      const b = button(actions, p.title || p.name, () => preset(p.name), poseButtons.size === 0 ? 'primary' : '');
      b.title = `${p.name} 자세 (MoveIt preset)`;
      actions.insertBefore(b, estop);
      poseButtons.set(p.name, b);
    }
  }, { kind: 2, qos: 'latched' });

  const recordWrap = document.createElement('div');
  recordWrap.style.display = 'none';
  const recordBox = document.createElement('textarea');
  recordBox.rows = 10;
  recordBox.spellcheck = false;
  recordBox.style.cssText = 'width:100%;box-sizing:border-box;font:11px monospace;white-space:pre';
  const recordCopy = buttonRow(recordWrap);
  button(recordCopy, '복사', () => { recordBox.select(); navigator.clipboard?.writeText(recordBox.value).catch(() => document.execCommand('copy')); });
  button(recordCopy, '지우기', () => { if (!recording) { recordBox.value = ''; recordWrap.style.display = 'none'; } });
  recordWrap.prepend(recordBox);
  body.append(recordWrap);

  const resetRow = document.createElement('div');
  resetRow.className = 'field';
  const resetLabel = document.createElement('label');
  resetLabel.textContent = 'reset';
  const resetTarget = select(resetRow, ['all', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper']);
  const resetButton = document.createElement('button');
  resetButton.type = 'button';
  resetButton.textContent = 'Reset (AR)';
  resetRow.append(resetTarget, resetButton);
  body.append(resetRow);
  resetButton.addEventListener('click', () => {
    moving = false;
    host.resetArm(resetTarget.value);
    setLevel(status, `reset(${resetTarget.value}) 요청`, 'warn');
    resetButton.disabled = true;
    setTimeout(() => {
      resetButton.disabled = false;
      torqueOn = true;
      host.setArmTorque(true);
      renderTorque();
    }, 2000);
  });

  const output = [0, 0, 0, 0, 0];
  const target = [0, 0, 0, 0, 0];
  const sliders = [];
  const labels = [];
  let moving = false;
  let updating = false;
  let speed = 0.35;
  // servo: 켜면 joint 슬라이더 목표를 arm_servo/joint_target 으로 바로 보낸다 — 부드럽게 따라가는 건 엔진 arm_servo (속도·가속 한계)
  let servo = false;
  let servoUntil = 0;  // 이때까지 목표를 계속 보낸다 (arm_servo 는 입력이 0.5 s 끊기면 선다)
  const measured = [0, 0, 0, 0];

  const servoWrapper = document.createElement('div');
  servoWrapper.className = 'field';
  const servoLabel = document.createElement('label');
  servoLabel.textContent = 'servo';
  const servoBox = document.createElement('input');
  servoBox.type = 'checkbox';
  servoBox.title = 'joint 슬라이더를 arm_servo 로 보낸다 (끄면 예전처럼 teleop)';
  servoWrapper.append(servoLabel, servoBox);
  body.append(servoWrapper);
  servoBox.addEventListener('change', () => { servo = servoBox.checked; servoUntil = 0; });

  for (let index = 0; index < 4; ++index) {
    const wrapper = document.createElement('div');
    wrapper.className = 'field';
    const label = document.createElement('label');
    label.textContent = `joint${index + 1}`;
    const range = document.createElement('input');
    range.type = 'range';
    range.min = String(RANGES[index][0]);
    range.max = String(RANGES[index][1]);
    range.value = '0';
    const value = document.createElement('div');
    value.className = 'value';
    value.textContent = '0.0°';
    wrapper.append(label, range, value);
    body.append(wrapper);
    sliders.push(range);
    labels.push(value);
    range.addEventListener('input', () => {
      const degrees = Number(range.value);
      value.textContent = `${degrees.toFixed(1)}°`;
      if (updating) return;
      if (!torqueOn) {
        torqueOn = true;
        host.setArmTorque(true);
        renderTorque();
      }
      setManualMode(true);
      target[index] = degrees * RAD;
      if (servo) servoUntil = Date.now() + 8000;
      else moving = true;
    });
  }

  const gripperWrapper = document.createElement('div');
  gripperWrapper.className = 'field';
  const gripperLabel = document.createElement('label');
  gripperLabel.textContent = 'gripper';
  const gripper = document.createElement('input');
  gripper.type = 'range';
  gripper.min = '0';
  gripper.max = '27';
  gripper.value = '0';
  const gripperValue = document.createElement('div');
  gripperValue.className = 'value';
  gripperValue.textContent = '0.0 mm';
  gripperWrapper.append(gripperLabel, gripper, gripperValue);
  body.append(gripperWrapper);
  gripper.addEventListener('input', () => {
    const mm = Number(gripper.value);
    gripperValue.textContent = `${mm.toFixed(1)} mm`;
    if (updating) return;
    if (!torqueOn) {
      torqueOn = true;
      host.setArmTorque(true);
      renderTorque();
    }
    setManualMode(true);
    target[4] = mm / 1000;
    moving = true;
  });

  const speedWrapper = document.createElement('div');
  speedWrapper.className = 'field';
  const speedLabel = document.createElement('label');
  speedLabel.textContent = 'speed';
  const speedRange = document.createElement('input');
  speedRange.type = 'range';
  speedRange.min = '10';
  speedRange.max = '80';
  speedRange.value = '35';
  const speedValue = document.createElement('div');
  speedValue.className = 'value';
  speedValue.textContent = '0.35 rad/s';
  speedWrapper.append(speedLabel, speedRange, speedValue);
  body.append(speedWrapper);
  speedRange.addEventListener('input', () => {
    speed = Number(speedRange.value) / 100;
    speedValue.textContent = `${speed.toFixed(2)} rad/s`;
  });

  function applyJointStates(message) {
    if (!message || !Array.isArray(message.names) || !Array.isArray(message.positions)) return;
    const values = new Map();
    const loads = new Map();  // 관절 부하: 모터 전류 (A, joint_states effort — opencr_control)
    for (let index = 0; index < message.names.length && index < message.positions.length; ++index) {
      values.set(message.names[index], message.positions[index]);
      if (Array.isArray(message.efforts) && Number.isFinite(message.efforts[index])) loads.set(message.names[index], message.efforts[index]);
    }
    const loadText = (name) => (loads.has(name) ? ` · ${Math.abs(loads.get(name)).toFixed(2)} A` : '');
    const loadColor = (name) => (Math.abs(loads.get(name) || 0) >= 1.0 ? '#ff6b6b' : Math.abs(loads.get(name) || 0) >= 0.5 ? '#ffb84d' : '');
    for (let index = 0; index < 4; ++index) if (Number.isFinite(values.get(NAMES[index]))) measured[index] = values.get(NAMES[index]);
    if (recording && Date.now() - recording.last >= 100) {
      recording.last = Date.now();
      const grip = values.get(NAMES[4]);
      const line = `${((recording.last - recording.start) / 1000).toFixed(1).padStart(5, ' ')}s  j1 ${fmt(measured[0])}  j2 ${fmt(measured[1])}  j3 ${fmt(measured[2])}  j4 ${fmt(measured[3])}  grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'}mm`;
      recording.lines.push(line);
      recordBox.value += line + '\n';
      recordBox.scrollTop = recordBox.scrollHeight;
      recordButton.textContent = `■ 녹화 멈춤 (${recording.lines.length})`;
    }
    if (moving || Date.now() < servoUntil) return;
    for (let index = 0; index < 4; ++index) {
      const value = values.get(NAMES[index]);
      if (Number.isFinite(value)) {
        output[index] = value;
        target[index] = value;
        updating = true;
        sliders[index].value = String(Math.round(value * DEG));
        labels[index].textContent = `${(value * DEG).toFixed(1)}°${loadText(NAMES[index])}`;
        labels[index].style.color = loadColor(NAMES[index]);
        updating = false;
      }
    }
    const grip = values.get(NAMES[4]);
    if (Number.isFinite(grip)) {
      output[4] = grip;
      target[4] = grip;
      updating = true;
      gripper.value = String(Math.round(grip * 1000));
      gripperValue.textContent = `${(grip * 1000).toFixed(1)} mm${loadText(NAMES[4])}`;
      gripperValue.style.color = loadColor(NAMES[4]);
      updating = false;
    }
    const angle = (value) => `${Math.round(value * DEG)}`.padStart(4, ' ');
    const gripText = `${(output[4] * 1000).toFixed(1)}`.padStart(5, ' ');
    setLevel(status, `j1 ${angle(output[0])}°  j2 ${angle(output[1])}°  ` +
                     `j3 ${angle(output[2])}°  j4 ${angle(output[3])}°  grip ${gripText} mm`);
  }

  host.onTopic('joint_states', applyJointStates);
  host.onTopic('arm_status', (message) => {
    const text = String(message?.data || '');
    const error = /err=([^;]+)/.exec(text);
    if (error && !/^0(,0)*$/.test(error[1])) {
      setLevel(status, `ARM ERR ${error[1]}  |  ${text}`, 'bad');
    }
  });

  setInterval(() => {
    if (Date.now() < servoUntil) {
      // 닿으면 그만 보낸다 — arm_servo 가 서고 MoveIt 에 넘긴다
      if (measured.every((value, index) => Math.abs(value - target[index]) < 0.01)) servoUntil = 0;
      else host.sendJointState('arm_servo/joint_target', NAMES.slice(0, 4), target.slice(0, 4));
    }
    if (!moving) return;
    let moved = false;
    for (let index = 0; index < 5; ++index) {
      const delta = target[index] - output[index];
      const step = (index === 4 ? 0.04 : speed) * 0.05;
      if (Math.abs(delta) > step) {
        output[index] += Math.sign(delta) * step;
        moved = true;
      } else if (Math.abs(delta) > 1e-6) {
        output[index] = target[index];
        moved = true;
      }
    }
    if (!moved) {
      moving = false;
      return;
    }
    host.sendJointState('arm_joint_command_teleop', NAMES, output);
  }, 50);
}
