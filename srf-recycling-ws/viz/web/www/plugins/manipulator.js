import { button, buttonRow, row, setLevel, select, numberDialog } from './util.js';

const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;
const NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint'];
const RANGES = [[-180, 180], [-180, 180], [-180, 180], [-102.6, 117]];  // mission_policy.hpp kArmLower/Upper 와 같다 — joint4 만 원래 한계 (그리퍼가 팔뚝에 닿는다, 사용자 2026-12-11)

export function init(host) {
  const body = host.addPanel('Manipulator');
  const openNumber = numberDialog(body);  // 값 숫자를 누르면 정확한 값을 넣는다 (사용자 2026-12-10)
  const status = row(body, 'arm');
  status.classList.add('nowrap');
  // 지금 값 (복사용, 사용자 2026-12-10): 도 · rad (manipulator.json joints 꼴) · 그리퍼 — 누르고 있는 동안은 안 바꾼다
  const nowRow = buttonRow(body);
  const nowText = document.createElement('input');
  nowText.type = 'text';
  nowText.readOnly = true;
  nowText.style.cssText = 'flex:1;min-width:0;font:11px monospace';
  nowText.addEventListener('focus', () => nowText.select());
  nowRow.append(nowText);
  button(nowRow, '복사', () => { nowText.select(); navigator.clipboard?.writeText(nowText.value).catch(() => document.execCommand('copy')); });

  const actions = buttonRow(body);
  let torqueOn = true;  // 하나라도 켜져 있다
  // 관절별 토크 (사용자 2026-12-10: 토크 먹힌 관절만 따로) — joint1~4 · 그리퍼. 줄마다 [T] 버튼
  const jointTorque = [true, true, true, true, true];
  const torqueToggles = [];
  function renderJointTorque() {
    torqueToggles.forEach((b, i) => {
      b.textContent = jointTorque[i] ? 'T' : 'off';
      b.className = jointTorque[i] ? '' : 'danger';
      b.title = `${NAMES[i]} 토크 ${jointTorque[i] ? '켜짐' : '꺼짐 — 손으로 움직일 수 있다'} (누르면 바꾼다)`;
    });
  }
  function setAllTorque(on) {
    torqueOn = on;
    jointTorque.fill(on);
    host.setArmTorque(on);
    renderTorque();
    renderJointTorque();
  }
  function setJointTorque(index, on) {
    jointTorque[index] = on;
    host.rpc('arm/set_torque_joints', { mask: jointTorque.map((_, k) => (k === index ? (on ? '1' : '0') : '')).join(',') })
      .catch((error) => setLevel(status, `관절 토크: ${error.message}`, 'bad'));
    torqueOn = jointTorque.some(Boolean);
    renderTorque();
    renderJointTorque();
  }
  const torqueButton = button(actions, 'Torque ON', () => {
    setAllTorque(!torqueOn);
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
    setAllTorque(true);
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
      setAllTorque(true);
    }, 2000);
  });

  // 관절 줄마다 [R]: 그 모터만 reset (에러 난 관절만 — 사용자 2026-12-14), 2 s 뒤 그 관절 토크를 다시 켠다
  const RESET_TARGETS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper'];
  function jointResetButton(index) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = 'R';
    b.title = `${RESET_TARGETS[index]} 만 reset (모터 에러 풀기)`;
    b.style.cssText = 'flex:none;min-width:26px;padding:2px 4px;font-size:11px';
    b.addEventListener('click', () => {
      moving = false;
      host.resetArm(RESET_TARGETS[index]);
      setLevel(status, `reset(${RESET_TARGETS[index]}) 요청`, 'warn');
      b.disabled = true;
      setTimeout(() => { b.disabled = false; setJointTorque(index, true); }, 2000);
    });
    return b;
  }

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

  const JOINT_ROW = 'padding:6px 0;border-bottom:1px solid #2c3440';  // 관절 줄마다 간격 · 구분선 (사용자 2026-12-10: 헷갈린다)
  for (let index = 0; index < 4; ++index) {
    const wrapper = document.createElement('div');
    wrapper.className = 'field';
    wrapper.style.cssText = JOINT_ROW;
    const label = document.createElement('label');
    label.textContent = `joint${index + 1}`;
    const range = document.createElement('input');
    range.type = 'range';
    range.min = String(RANGES[index][0]);
    range.max = String(RANGES[index][1]);
    range.step = '0.1';
    range.value = '0';
    const value = document.createElement('div');
    value.className = 'value';
    value.textContent = '0.0°';
    value.style.cursor = 'pointer';
    value.title = '눌러서 각도 (도) 를 숫자로 넣는다';
    value.addEventListener('click', async () => {
      const v = await openNumber(`joint${index + 1} 각도 (도, ${RANGES[index][0]} ~ ${RANGES[index][1]})`, Number(range.value));
      if (v === null) return;
      range.value = String(v);  // 범위 밖이면 슬라이더 끝으로
      range.dispatchEvent(new Event('input'));
    });
    const toggle = document.createElement('button');
    toggle.type = 'button';
    toggle.style.cssText = 'flex:none;min-width:34px;padding:2px 4px;font-size:11px';
    toggle.addEventListener('click', () => setJointTorque(index, !jointTorque[index]));
    torqueToggles[index] = toggle;
    wrapper.append(label, range, value, toggle, jointResetButton(index));
    body.append(wrapper);
    sliders.push(range);
    labels.push(value);
    range.addEventListener('input', () => {
      const degrees = Number(range.value);
      value.textContent = `${degrees.toFixed(1)}°`;
      if (updating) return;
      if (!jointTorque[index]) setJointTorque(index, true);  // 이 관절만 켠다
      setManualMode(true);
      target[index] = degrees * RAD;
      if (servo) servoUntil = Date.now() + 8000;
      else moving = true;
    });
  }

  const gripperWrapper = document.createElement('div');
  gripperWrapper.className = 'field';
  gripperWrapper.style.cssText = JOINT_ROW;
  const gripperLabel = document.createElement('label');
  gripperLabel.textContent = 'gripper';
  const gripper = document.createElement('input');
  gripper.type = 'range';
  gripper.min = '0';
  gripper.max = '27';
  gripper.value = '0';
  gripper.step = '0.1';
  const gripperValue = document.createElement('div');
  gripperValue.className = 'value';
  gripperValue.textContent = '0.0 mm';
  gripperValue.style.cursor = 'pointer';
  gripperValue.title = '눌러서 벌림 (mm) 을 숫자로 넣는다';
  gripperValue.addEventListener('click', async () => {
    const v = await openNumber('그리퍼 벌림 (mm, 0 ~ 27)', Number(gripper.value));
    if (v === null) return;
    gripper.value = String(v);
    gripper.dispatchEvent(new Event('input'));
  });
  const gripperToggle = document.createElement('button');
  gripperToggle.type = 'button';
  gripperToggle.style.cssText = 'flex:none;min-width:34px;padding:2px 4px;font-size:11px';
  gripperToggle.addEventListener('click', () => setJointTorque(4, !jointTorque[4]));
  torqueToggles[4] = gripperToggle;
  gripperWrapper.append(gripperLabel, gripper, gripperValue, gripperToggle, jointResetButton(4));
  renderJointTorque();
  body.append(gripperWrapper);
  gripper.addEventListener('input', () => {
    const mm = Number(gripper.value);
    gripperValue.textContent = `${mm.toFixed(1)} mm`;
    if (updating) return;
    if (!jointTorque[4]) setJointTorque(4, true);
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

  // 녹화 구역 (사용자 2026-12-10): 토크를 풀고 손으로 움직인 팔을 0.1 s 마다 글 상자에 한 줄씩 (도 단위) — 복사해서 자세 · 행동으로 쓴다
  //   바로 · 5 초 뒤 · 10 초 뒤 (손을 팔에 가져갈 시간). 녹화 중 · 카운트다운 중 다시 누르면 멈춘다
  const recordSection = document.createElement('div');
  recordSection.style.cssText = 'margin-top:8px;padding-top:6px;border-top:1px solid #3a4250';
  const recordTitle = document.createElement('div');
  recordTitle.className = 'muted';
  recordTitle.style.cssText = 'font-size:11px;margin-bottom:4px';
  recordTitle.textContent = '녹화';
  const recordRow = buttonRow(recordSection);
  recordSection.prepend(recordTitle);
  const recordBox = document.createElement('textarea');
  recordBox.rows = 10;
  recordBox.spellcheck = false;
  recordBox.style.cssText = 'width:100%;box-sizing:border-box;font:11px monospace;white-space:pre;display:none';
  recordSection.append(recordBox);
  body.append(recordSection);
  let recording = null;  // {start, last, lines}
  let countdown = null;  // {timer, left}
  const fmt = (v) => `${(v * DEG).toFixed(1)}`.padStart(6, ' ');
  const recordState = document.createElement('span');
  recordState.className = 'muted';
  recordState.style.cssText = 'font-size:11px;align-self:center';
  const startRecording = () => {
    countdown = null;
    recording = { start: Date.now(), last: 0, lines: [] };
    recordBox.value = `# 팔 녹화 ${new Date().toLocaleString()} — 시각(s) · joint1~4 (도) · 그리퍼 (mm)\n`;
    recordBox.style.display = '';
    recordState.textContent = '● 녹화 중 0 줄';
    host.beep(2000, 150);  // 로봇이 삑 — 손으로 움직이기 시작하라는 신호 (사용자 2026-12-10)
  };
  const stopRecording = () => {
    if (countdown) clearInterval(countdown.timer);
    if (recording) recordBox.value += `# 끝 — ${recording.lines.length} 줄 (${((Date.now() - recording.start) / 1000).toFixed(1)} s)\n`;
    recordState.textContent = recording ? `멈춤 — ${recording.lines.length} 줄` : '취소';
    if (recording) { host.beep(1500, 100); setTimeout(() => host.beep(1500, 100), 250); }  // 멈춤은 삑삑 (두 번)
    countdown = null;
    recording = null;
  };
  const arm = (seconds) => {
    if (recording || countdown) return stopRecording();
    if (!seconds) return startRecording();
    countdown = { left: seconds, timer: setInterval(() => {
      if (--countdown.left > 0) { recordState.textContent = `${countdown.left} 초 뒤 녹화`; host.beep(1000, 80); return; }  // 1 초마다 띵 (낮고 짧게)
      clearInterval(countdown.timer);
      startRecording();
    }, 1000) };
    recordState.textContent = `${seconds} 초 뒤 녹화`;
    host.beep(1000, 80);
  };
  button(recordRow, '● 바로 녹화', () => arm(0), 'primary');
  button(recordRow, '5 초 뒤', () => arm(5));
  button(recordRow, '10 초 뒤', () => arm(10));
  button(recordRow, '■ 멈춤', () => stopRecording(), 'danger');
  button(recordRow, '복사', () => { recordBox.select(); navigator.clipboard?.writeText(recordBox.value).catch(() => document.execCommand('copy')); });
  button(recordRow, '지우기', () => { if (!recording) { recordBox.value = ''; recordBox.style.display = 'none'; recordState.textContent = ''; } });
  recordRow.append(recordState);

  // 모터 상태 (arm_status err= · temp=, joint1~4 · gripper 순서): Dynamixel 하드웨어 에러 비트 → 이름. 관절 줄에 빨갛게 (사용자 2026-12-14)
  const faults = ['', '', '', '', ''];
  const FAULT_BITS = [[1, '전압'], [4, '과열'], [8, '엔코더'], [16, '전기 충격'], [32, '과부하']];
  const temps = [NaN, NaN, NaN, NaN, NaN];  // 모터 온도 (°C, arm_status temp=) — 관절 줄에 늘 보인다 (사용자 2026-12-14)
  const faultText = (index) => (Number.isFinite(temps[index]) ? ` · ${temps[index]}°C` : '') + (faults[index] ? ` · ⚠ ${faults[index]}` : '');
  function applyJointStates(message) {
    if (!message || !Array.isArray(message.names) || !Array.isArray(message.positions)) return;
    const values = new Map();
    const loads = new Map();  // 관절 부하: 모터 전류 (A, joint_states effort — opencr_control)
    for (let index = 0; index < message.names.length && index < message.positions.length; ++index) {
      values.set(message.names[index], message.positions[index]);
      if (Array.isArray(message.efforts) && Number.isFinite(message.efforts[index])) loads.set(message.names[index], message.efforts[index]);
    }
    const loadText = (name) => (loads.has(name) ? ` · ${Math.abs(loads.get(name)).toFixed(2)} A` : '') + faultText(NAMES.indexOf(name));
    const loadColor = (name) => (faults[NAMES.indexOf(name)] || Math.abs(loads.get(name) || 0) >= 1.0 ? '#ff6b6b' : Math.abs(loads.get(name) || 0) >= 0.5 ? '#ffb84d' : '');
    for (let index = 0; index < 4; ++index) if (Number.isFinite(values.get(NAMES[index]))) measured[index] = values.get(NAMES[index]);
    if (recording && Date.now() - recording.last >= 100) {
      recording.last = Date.now();
      const grip = values.get(NAMES[4]);
      const line = `${((recording.last - recording.start) / 1000).toFixed(1).padStart(5, ' ')}s  j1 ${fmt(measured[0])}  j2 ${fmt(measured[1])}  j3 ${fmt(measured[2])}  j4 ${fmt(measured[3])}  grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'}mm`;
      recording.lines.push(line);
      recordBox.value += line + '\n';
      recordBox.scrollTop = recordBox.scrollHeight;
      recordState.textContent = `● 녹화 중 ${recording.lines.length} 줄`;
    }
    if (moving || Date.now() < servoUntil) return;
    for (let index = 0; index < 4; ++index) {
      const value = values.get(NAMES[index]);
      if (Number.isFinite(value)) {
        output[index] = value;
        target[index] = value;
        updating = true;
        sliders[index].value = (value * DEG).toFixed(1);  // 0.1° 단위 (숫자 입력 다이얼로그가 이 값을 보여 준다)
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
    if (document.activeElement !== nowText) {
      nowText.value = `deg ${measured.map((v) => (v * DEG).toFixed(1)).join(', ')} | rad [${measured.map((v) => v.toFixed(4)).join(', ')}] | grip ${Number.isFinite(grip) ? (grip * 1000).toFixed(1) : '-'} mm`;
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
    const temp = /temp=([^;]+)/.exec(text);
    const errs = error ? error[1].split(',') : [], now = temp ? temp[1].split(',').map(Number) : [];
    for (let index = 0; index < 5; ++index) {
      temps[index] = now[index];
      const bits = Number(errs[index]);  // x = 모른다 (막 켰다)
      const names = Number.isFinite(bits) ? FAULT_BITS.filter(([bit]) => bits & bit).map(([, name]) => name) : [];
      if (temps[index] >= 70) names.push(`${temps[index]}°C`);  // XM430 한계 80°C
      faults[index] = names.join(' · ');
    }
    if (error && !/^[0x](,[0x])*$/.test(error[1])) {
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
