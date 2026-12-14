import { element } from './util.js';

const COLOR_TOPIC = 'camera/color/image_raw';
const DEPTH_TOPIC = 'camera/depth/image_rect_raw';  // 원본 424x240 30 Hz (사용자 2026-12-09)
// color 에 맞춘 depth: 화각 87° 원본은 69° color 와 어긋나 검출 상자 · 그리퍼 점이 틀어진다. 들어오면 이걸 그리고, 없으면 원본 (사용자 2026-12-14)
const ALIGNED_DEPTH_TOPIC = 'camera/aligned_depth_to_color/image_raw';

const STYLE = `
.camera-view {
  position: absolute;
  inset: 0;
  box-sizing: border-box;
  /* #view-tabs는 top:6px에 떠 있다. Camera 툴바가 탭과 겹치지 않게 띄운다. */
  padding-top: 44px;
  display: flex;
  flex-direction: column;
  background: #0b0f15;
  min-height: 0;
}
.camera-toolbar {
  display: flex;
  align-items: center;
  gap: 16px;
  padding: 8px 12px;
  border-bottom: 1px solid #263041;
  background: #121821;
  color: #cdd6e4;
  font-size: 12px;
  flex: none;
}
.camera-toolbar .title { font-weight: 600; color: #e8eef8; }
.camera-toolbar .stat { color: #8e9bb0; white-space: nowrap; }
.camera-toolbar .stat b { color: #cdd6e4; font-weight: 500; }
.camera-toolbar .ok { color: #54d18c; }
.camera-toolbar .warn { color: #f0c060; }
.camera-toolbar .bad { color: #ff6b6b; }
.camera-grid {
  flex: 1;
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
  gap: 8px;
  padding: 8px;
  min-height: 0;
}
.camera-pane {
  display: flex;
  flex-direction: column;
  min-width: 0;
  min-height: 0;
  background: #121821;
  border: 1px solid #263041;
  border-radius: 6px;
  overflow: hidden;
}
.camera-pane-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 6px 10px;
  border-bottom: 1px solid #263041;
  font-size: 12px;
}
.camera-pane-head .name { color: #e8eef8; font-weight: 600; }
.camera-pane-head .info { color: #8e9bb0; font-variant-numeric: tabular-nums; }
.camera-stage {
  flex: 1;
  min-height: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  position: relative;
  background: #000;
}
.camera-canvas {
  width: 100%;
  height: 100%;
  max-height: none;
  object-fit: contain;
  display: block;
}
.camera-empty {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  color: #667286;
  font-size: 13px;
  text-align: center;
  padding: 12px;
}
.camera-legend {
  padding: 4px 10px;
  border-top: 1px solid #263041;
  color: #7e8ca3;
  font-size: 11px;
  flex: none;
}
@media (max-width: 900px) {
  .camera-grid { grid-template-columns: 1fr; }
}
`;

function installStyle() {
  if (document.getElementById('camera-plugin-style')) return;
  const style = document.createElement('style');
  style.id = 'camera-plugin-style';
  style.textContent = STYLE;
  document.head.append(style);
}

function makePane(parent, name) {
  const pane = element('div', 'camera-pane');
  const head = element('div', 'camera-pane-head');
  const title = element('div', 'name', name);
  const info = element('div', 'info', '대기');
  head.append(title, info);
  const stage = element('div', 'camera-stage');
  const canvas = document.createElement('canvas');
  canvas.className = 'camera-canvas';
  const empty = element('div', 'camera-empty', '영상 없음');
  stage.append(canvas, empty);
  pane.append(head, stage);
  parent.append(pane);
  return { pane, info, canvas, context: canvas.getContext('2d'), empty };
}

// D435 depth는 16UC1(밀리미터) little-endian으로 온다.
// 0.2 m(파랑) ~ 3.0 m(빨강) 범위를 256색 LUT로 칠한다.
const DEPTH_LUT = new Uint8Array(256 * 3);
for (let index = 0; index < 256; ++index) {
  const t = index / 255;
  const clamp = (value) => Math.max(0, Math.min(1, value));
  DEPTH_LUT[index * 3] = Math.round(clamp(1.5 - Math.abs(4 * t - 3)) * 255);
  DEPTH_LUT[index * 3 + 1] = Math.round(clamp(1.5 - Math.abs(4 * t - 2)) * 255);
  DEPTH_LUT[index * 3 + 2] = Math.round(clamp(1.5 - Math.abs(4 * t - 1)) * 255);
}

export function init(host) {
  installStyle();
  // 플러그인이 토픽을 등록하는 경로. 이미 게이트웨이가 구독 중이면 재구독하지 않는다.
  host.registerTopic({ name: COLOR_TOPIC, kind: 17, qos: 'sensor', source: 'Camera' })
      .catch(() => {});
  host.registerTopic({ name: DEPTH_TOPIC, kind: 17, qos: 'sensor', source: 'Camera' })
      .catch(() => {});
  host.registerTopic({ name: ALIGNED_DEPTH_TOPIC, kind: 17, qos: 'sensor', source: 'Camera' })
      .catch(() => {});
  // object_detector 가 내는 검출 (영상마다): 로봇이 이미 알리고 있으면 onTopic 은 구독하지 않고 표시만 하므로 명시적으로 구독한다
  host.registerTopic({ name: 'camera/fov', kind: 2, qos: 'latched', source: 'Camera' }).catch(() => {});
  host.registerTopic({ name: 'object_detector/seen', kind: 2, qos: 'default', source: 'Camera' }).catch(() => {});
  host.registerTopic({ name: 'object_detector/shapes', kind: 2, qos: 'default', source: 'Camera' }).catch(() => {});  // 형태 감지 (깊이만): depth 위 박스
  const view = host.addView({ id: 'camera', title: 'Camera' });
  const root = element('div', 'camera-view');
  const toolbar = element('div', 'camera-toolbar');
  const title = element('div', 'title', 'RealSense D435');
  const colorStat = element('div', 'stat', 'color -');
  const depthStat = element('div', 'stat', 'depth -');
  const linkStat = element('div', 'stat', '대기');
  const particleLabel = document.createElement('label');
  particleLabel.className = 'stat';
  const particles = document.createElement('input');
  particles.type = 'checkbox';
  particles.checked = true;
  particleLabel.append(particles, document.createTextNode(' particles'));
  // 검출 박스 토글 (object_detector/seen: RealSense 영상)
  const boxToggle = (text, topicName) => {
    const label = document.createElement('label');
    label.className = 'stat';
    const input = document.createElement('input');
    input.type = 'checkbox';
    input.checked = true;
    label.title = `${topicName} 의 물체 상자를 그 카메라 영상 위에 둥근 박스로 표시`;
    const text_node = document.createTextNode(` ${text}`);
    label.append(input, text_node);
    return { label, input, text_node, text };
  };
  // 손목 RealSense 검출 박스, 글씨 옆에 검출 fps (object_detector/seen 이 오는 빈도)
  const rsBoxes = boxToggle('rs 검출 박스', 'object_detector/seen');
  const detectCount = { rs: 0 };
  setInterval(() => {
    rsBoxes.text_node.textContent = ` rs 검출 박스 (${detectCount.rs.toFixed(1)} fps)`;
    detectCount.rs = 0;
  }, 1000);
  const boxStat = element('div', 'stat', '');
  // 형태 감지 (깊이만으로 3D 마킹, 미션 스킬 shape_detect): depth 위에 덩어리 상자. 버튼은 스킬을 켜고 끈다 — 켜진 것은 shapes 가 오는지로 안다
  const shapeBoxes = boxToggle('형태 박스', 'object_detector/shapes');
  shapeBoxes.label.title = 'object_detector/shapes 의 덩어리 상자를 Depth 영상 위에 표시 (초록 = 마커 shape_N 이 된 것, 회색 = 거른 것과 까닭)';
  const shapeStat = element('div', 'stat', '');
  const shapeButton = document.createElement('button');
  shapeButton.textContent = '형태 감지 (깊이)';
  shapeButton.title = '오브젝트 형태 감지 (깊이만으로 3D 마킹, shape_* 마커) 를 켜고 끈다';
  const shapes = { found: null, received: 0 };  // 마지막 object_detector/shapes
  const shapeOn = () => performance.now() - shapes.received < 2500;
  shapeButton.addEventListener('click', async () => {
    shapeButton.disabled = true;
    const r = shapeOn()
      ? await host.rpc('skills/stop', { skill: 'shape_detect' }).catch((error) => ({ ok: false, message: error.message }))
      : await host.rpc('recycle/start', { skill: 'shape_detect' }).catch((error) => ({ accepted: false, error: error.message }));
    shapeStat.textContent = r.message || r.error || (r.accepted ? '형태 감지 시작' : '');
    setTimeout(() => { shapeButton.disabled = false; }, 600);
  });
  setInterval(() => {
    shapeButton.style.background = shapeOn() ? '#2f7d46' : '';
    shapeButton.textContent = shapeOn() ? '형태 감지 끄기' : '형태 감지 (깊이)';
  }, 500);
  toolbar.append(title, colorStat, depthStat, linkStat, particleLabel, rsBoxes.label, boxStat, shapeButton, shapeBoxes.label, shapeStat);
  const grid = element('div', 'camera-grid');
  root.append(toolbar, grid);
  view.panel.append(root);

  const color = makePane(grid, 'Color');
  const depth = makePane(grid, 'Depth');
  const legend = element('div', 'camera-legend', 'depth: 0.2 m(파랑) → 3.0 m(빨강) · 정렬되지 않은 depth 센서 시점');
  depth.pane.append(legend);

  // ---- 검출 박스: object_detector/seen 의 bbox(0~1000, 영상 가로세로를 1000 으로 본 값) 를 RealSense 화면에 그린다 ----
  //   물체·회수통·태그. 지금 노리는 것(target)은 굵게.
  const BOX_COLOR = { can: '#ff5a4e', pet: '#4ea8ff', paper: '#54d18c', obstacle: '#f0c060', bin: '#c58cff', tag: '#ffffff' };
  const BOX_TTL_MS = 4000;  // object_detector 가 볼 때마다 온다. 검출 보기가 꺼지면 박스를 오래 남기지 않는다
  const detections = {};  // 영상 토픽 → { objects, received }

  function roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }

  // 영상을 그린 직후에 부른다. topic = 이 화면의 영상 토픽.
  function drawBoxes(target, topic) {
    const found = detections[topic];
    if (!rsBoxes.input.checked || !found || performance.now() - found.received > BOX_TTL_MS) return;
    const ctx = target.context;
    const width = target.canvas.width;
    const height = target.canvas.height;
    const line = Math.max(2, Math.round(width / 160));
    ctx.save();
    ctx.lineWidth = line;
    ctx.font = `${Math.max(11, Math.round(width / 28))}px sans-serif`;
    ctx.textBaseline = 'bottom';
    if (found.ignoreMask.length) {  // 그리퍼가 비친 자리 (엔진 ignore_mask): 이 안의 검출은 버렸다 — 반투명 회색
      ctx.fillStyle = 'rgba(160, 160, 175, 0.35)';
      ctx.strokeStyle = 'rgba(200, 200, 215, 0.8)';
      ctx.lineWidth = 1;
      for (const poly of found.ignoreMask) {
        ctx.beginPath();
        poly.forEach(([u, v], i) => (i ? ctx.lineTo : ctx.moveTo).call(ctx, (u / 1000) * width, (v / 1000) * height));
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        const top = poly.reduce((a, b) => (b[1] < a[1] ? b : a));  // 위쪽 끝에 라벨: 무엇을 왜 무시하나
        const text = `무시 · 그리퍼 ${found.ignoreGripMm ?? '?'} mm`;
        const tw = ctx.measureText(text).width + 8, th = Math.max(14, Math.round(width / 24));
        const tx = Math.min(Math.max(0, (top[0] / 1000) * width - tw / 2), width - tw), ty = Math.max(0, (top[1] / 1000) * height - th);
        ctx.fillStyle = 'rgba(120, 120, 135, 0.85)';
        ctx.fillRect(tx, ty, tw, th);
        ctx.fillStyle = '#ffffff';
        ctx.fillText(text, tx + 4, ty + th - 2);
        ctx.fillStyle = 'rgba(160, 160, 175, 0.35)';
      }
      ctx.lineWidth = line;
    }
    if (found.gripper) {  // 그리퍼 사이 점: 그리퍼 끝 (end_effector_link — 두 손가락 끝 가운데) 을 TF 로 화면에 비춘 자리. 방향이 아니라 점 — 손목 카메라라 팔이 움직여도 화면에서 거의 그대로
      const gx = (found.gripper[0] / 1000) * width, gy = (found.gripper[1] / 1000) * height, r = Math.max(8, width / 40);
      ctx.strokeStyle = '#ffe14d';
      ctx.lineWidth = line;
      ctx.beginPath();
      ctx.moveTo(gx - r, gy); ctx.lineTo(gx + r, gy); ctx.moveTo(gx, gy - r); ctx.lineTo(gx, gy + r);
      ctx.moveTo(gx + r * 0.6, gy); ctx.arc(gx, gy, r * 0.6, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = '#ffe14d';
      ctx.font = `${Math.max(11, Math.round(width / 50))}px sans-serif`;
      ctx.fillText('그리퍼 사이', gx + r + 4, gy - 4);
    }
    for (const object of found.objects) {
      const b = object.bbox;
      if (!Array.isArray(b) || b.length !== 4) continue;
      const x = (b[0] / 1000) * width;
      const y = (b[1] / 1000) * height;
      const w = ((b[2] - b[0]) / 1000) * width;
      const h = ((b[3] - b[1]) / 1000) * height;
      const color = object.locked ? '#ff2bd6' : (BOX_COLOR[object.category] || '#f0c060');  // lock on = 분홍 굵게
      ctx.strokeStyle = color;
      ctx.lineWidth = object.locked ? line * 3 : line;
      roundRect(ctx, x, y, w, h, Math.min(10, w / 4, h / 4));
      ctx.stroke();
      if (Array.isArray(object.polygon) && object.polygon.length >= 3) {  // yolo-seg 윤곽 (0~1000): 반투명 채움 + 테두리
        ctx.save();
        ctx.beginPath();
        object.polygon.forEach(([px, py], i) => (i ? ctx.lineTo : ctx.moveTo).call(ctx, (px / 1000) * width, (py / 1000) * height));
        ctx.closePath();
        ctx.globalAlpha = 0.25;
        ctx.fillStyle = color;
        ctx.fill();
        ctx.globalAlpha = 1;
        ctx.lineWidth = line * 1.5;
        ctx.stroke();
        ctx.restore();
      }
      if (typeof object.angle === 'number') {  // 검출기가 낸 화면 속 긴 축: 상자 가운데를 지나는 선 (누운 물체가 얼마나 돌았나)
        const a = (object.angle * Math.PI) / 180, half = Math.max(w, h) * 0.5;
        const cx = x + w / 2, cy = y + h / 2;
        ctx.save();
        ctx.strokeStyle = '#00e5ff';
        ctx.lineWidth = line * 2;
        ctx.beginPath();
        ctx.moveTo(cx - Math.cos(a) * half, cy - Math.sin(a) * half);
        ctx.lineTo(cx + Math.cos(a) * half, cy + Math.sin(a) * half);
        ctx.stroke();
        ctx.restore();
      }
      const angleText = typeof object.angle === 'number' ? ` · ${Math.round(object.angle)}°` : '';
      const text = (object.label ? `${object.category} · ${object.label}` : object.category) + angleText;
      const tw = ctx.measureText(text).width + 8;
      const th = Math.max(14, Math.round(width / 24));
      const ty = y - th >= 0 ? y - th : y;  // 위에 자리가 없으면 박스 안쪽 위
      ctx.fillStyle = color;
      ctx.fillRect(x, ty, tw, th);
      ctx.fillStyle = '#0b0f15';
      ctx.fillText(text, x + 4, ty + th - 2);
    }
    ctx.restore();
  }


  // 형태 감지 상자를 Depth 영상 위에 (좌표는 depth 영상 0~1000). 초록 = shape_N 마커가 된 덩어리, 회색 = 거른 덩어리 (까닭 글씨). 보라 영역 = 깊이를 지운 그리퍼 마스크
  function drawShapeBoxes(target) {
    const found = shapes.found;
    if (!shapeBoxes.input.checked || !found || performance.now() - shapes.received > BOX_TTL_MS) return;
    const ctx = target.context, width = target.canvas.width, height = target.canvas.height;
    const line = Math.max(2, Math.round(width / 160));
    ctx.save();
    ctx.font = `${Math.max(11, Math.round(width / 28))}px sans-serif`;
    ctx.textBaseline = 'bottom';
    ctx.fillStyle = 'rgba(200, 120, 255, 0.28)';
    ctx.strokeStyle = 'rgba(200, 120, 255, 0.8)';
    ctx.lineWidth = 1;
    for (const poly of found.ignore_mask || []) {
      ctx.beginPath();
      poly.forEach(([u, v], i) => (i ? ctx.lineTo : ctx.moveTo).call(ctx, (u / 1000) * width, (v / 1000) * height));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    if (Array.isArray(found.gripper)) {  // 그리퍼 사이 (깊이 영상 기준): 손끝 (end_effector_link) 을 깊이 카메라로 비춘 자리 — 형태 박스를 여기에 맞춘다
      const gx = (found.gripper[0] / 1000) * width, gy = (found.gripper[1] / 1000) * height, r = Math.max(8, width / 40);
      ctx.strokeStyle = '#ffe14d';
      ctx.lineWidth = line;
      ctx.beginPath();
      ctx.moveTo(gx - r, gy); ctx.lineTo(gx + r, gy); ctx.moveTo(gx, gy - r); ctx.lineTo(gx, gy + r);
      ctx.moveTo(gx + r * 0.6, gy); ctx.arc(gx, gy, r * 0.6, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = '#ffe14d';
      ctx.textBaseline = 'top';
      ctx.fillText('그리퍼 사이', gx + r + 4, gy + 2);
      ctx.textBaseline = 'bottom';
    }
    // 한 마커에 조각이 여럿이면 검출기가 모아 다시 잰 것 (merged) 하나만 — 미션도 그것을 쓴다 (투명 페트 조각, 사용자 2026-12-14)
    const mergedIds = new Set((found.shapes || []).filter((s) => s.merged).map((s) => s.id));
    for (const shape of found.shapes || []) {
      const b = shape.box;
      if (!Array.isArray(b) || b.length !== 4) continue;
      if (!shape.merged && mergedIds.has(shape.id)) continue;
      const x = (b[0] / 1000) * width, y = (b[1] / 1000) * height, w = ((b[2] - b[0]) / 1000) * width, h = ((b[3] - b[1]) / 1000) * height;
      const rejected = typeof shape.rejected === 'string';
      const color = rejected ? '#9aa3b2' : '#7cff7c';
      ctx.strokeStyle = color;
      ctx.lineWidth = line;
      roundRect(ctx, x, y, w, h, Math.min(10, w / 4, h / 4));
      ctx.stroke();
      const size = Array.isArray(shape.size) ? ` ${shape.size.map((v) => (v * 100).toFixed(0)).join('×')} cm` : '';
      const text = (rejected ? `제외: ${shape.rejected}` : `shape_${shape.id}`) + size;
      const tw = ctx.measureText(text).width + 8, th = Math.max(14, Math.round(width / 24));
      const ty = y - th >= 0 ? y - th : y;
      ctx.fillStyle = color;
      ctx.fillRect(x, ty, tw, th);
      ctx.fillStyle = '#0b0f15';
      ctx.fillText(text, x + 4, ty + th - 2);
    }
    ctx.restore();
  }

  let colorFrames = 0;
  let depthFrames = 0;
  let colorFps = 0;
  let depthFps = 0;
  let lastColor = 0;
  let lastDepth = 0;
  const pending = {};  // 화면별로 디코드가 끝나기 전에 온 프레임은 버린다

  const fpsText = (value) => (value > 0 ? `${value} fps` : '-');
  const setLink = (text, level = '') => {
    linkStat.textContent = text;
    linkStat.className = `stat ${level}`;
  };

  // 시뮬레이터는 RGB8 raw, 실기는 JPEG를 보낸다. 둘 다 binary payload 그대로다.
  function drawRgb(message, target) {
    if (message.encoding !== 'rgb8' && message.encoding !== 'bgr8') {
      return false;
    }
    const width = message.width;
    const height = message.height;
    if (target.canvas.width !== width || target.canvas.height !== height) {
      target.canvas.width = width;
      target.canvas.height = height;
    }
    const image = target.context.createImageData(width, height);
    const pixels = image.data;
    const data = message.data;
    const step = message.step || width * 3;
    const bgr = message.encoding === 'bgr8';
    for (let y = 0; y < height; ++y) {
      const sourceRow = y * step;
      const targetRow = y * width * 4;
      for (let x = 0; x < width; ++x) {
        const source = sourceRow + x * 3;
        const targetIndex = targetRow + x * 4;
        pixels[targetIndex] = data[source + (bgr ? 2 : 0)];
        pixels[targetIndex + 1] = data[source + 1];
        pixels[targetIndex + 2] = data[source + (bgr ? 0 : 2)];
        pixels[targetIndex + 3] = 255;
      }
    }
    target.context.putImageData(image, 0, 0);
    target.empty.style.display = 'none';
    target.info.textContent =
        `${width}×${height} · ${(message.data.length / 1024).toFixed(0)} KB`;
    drawBoxes(target, COLOR_TOPIC);
    return true;
  }

  function drawColor(message) {
    if (!message || !message.data) {
      color.info.textContent = '대기';
      return;
    }
    if (message.encoding === 'jpeg') {
      drawJpeg(message, color, 'color');
    } else if (!drawRgb(message, color)) {
      color.info.textContent = `지원하지 않는 ${message.encoding}`;
    }
  }

  function drawJpeg(message, target, label) {
    if (!message || !message.data || message.encoding !== 'jpeg') {
      target.info.textContent = message ? `지원하지 않는 ${message.encoding}` : '대기';
      return;
    }
    if (pending[label]) return;
    pending[label] = true;
    const blob = new Blob([message.data], { type: 'image/jpeg' });
    createImageBitmap(blob).then((bitmap) => {
      if (target.canvas.width !== message.width || target.canvas.height !== message.height) {
        target.canvas.width = message.width;
        target.canvas.height = message.height;
      }
      target.context.drawImage(bitmap, 0, 0, message.width, message.height);
      bitmap.close();
      drawBoxes(target, COLOR_TOPIC);
      target.empty.style.display = 'none';
      target.info.textContent =
          `${message.width}×${message.height} · ${(message.data.length / 1024).toFixed(0)} KB`;
    }).catch(() => {
      target.info.textContent = 'JPEG 디코드 실패';
    }).finally(() => {
      pending[label] = false;
    });
  }

  function drawDepth(message) {
    if (message && message.data && message.encoding === '16UC1;zlib') {  // 선 위에서 zlib 으로 압축된 depth (srf topic_codec)
      new Response(new Blob([message.data]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer()
        .then((raw) => drawDepth({ ...message, encoding: '16UC1', data: new Uint8Array(raw) }))
        .catch(() => { depth.info.textContent = 'depth 압축 풀기 실패'; });
      return;
    }
    if (!message || !message.data || message.encoding !== '16UC1') {
      if (message && message.encoding === 'jpeg') {
        drawJpeg(message, depth, 'depth');
      } else {
        depth.info.textContent = message ? `지원하지 않는 ${message.encoding}` : '대기';
      }
      return;
    }
    const width = message.width;
    const height = message.height;
    if (depth.canvas.width !== width || depth.canvas.height !== height) {
      depth.canvas.width = width;
      depth.canvas.height = height;
    }
    const image = depth.context.createImageData(width, height);
    const pixels = image.data;
    const data = message.data;
    const count = width * height;
    for (let index = 0; index < count; ++index) {
      const out = index * 4;
      pixels[out + 3] = 255;
      if (particles.checked) {
        const x = index % width;
        const y = (index / width) | 0;
        if ((x & 1) !== 0 || (y & 1) !== 0) continue;  // 2x2 샘플 = particle
      }
      const offset = index * 2;
      const mm = data[offset] | (data[offset + 1] << 8);
      if (mm === 0) continue;  // no return = black
      const t = Math.max(0, Math.min(1, (mm / 1000 - 0.2) / 2.8));
      const colorIndex = Math.round(t * 255) * 3;
      pixels[out] = DEPTH_LUT[colorIndex];
      pixels[out + 1] = DEPTH_LUT[colorIndex + 1];
      pixels[out + 2] = DEPTH_LUT[colorIndex + 2];
    }
    depth.context.putImageData(image, 0, 0);
    drawShapeBoxes(depth);
    depth.empty.style.display = 'none';
    depth.info.textContent =
        `${width}×${height} · ${(message.data.length / 1024).toFixed(0)} KB`;
  }

  // ---- 카메라 방향·화각: 지도(2D)에 부채꼴, 3D 에 사각뿔로 그린다 (Displays 에서 카메라별로 켜고 끈다) ----
  // 카메라 목록(이름·프레임·화각·거리)은 object_detector 노드가 내는 latched 토픽 camera/fov 에서 받는다. 위치·방향은 로봇 pose 와 URDF 로 구한다.
  const BASE_LINK_Z = 0.010;  // base_link 는 base_footprint 보다 10 mm 위 (urdf)
  const FOV_RGB = { RealSense: '78,168,255' };
  const fovCameras = new Map();  // 이름 → { name, frame, hfov_deg, vfov_deg, range_m }

  // map 에서 본 카메라: 위치와 광학 축 (forward=z, right=x, down=y). 로봇 pose 나 URDF 를 모르면 null
  function framePose(frame) {
    const pose = host.robotPose();
    const link = host.urdfLinkTransform(frame);
    if (!pose || !link) return null;
    const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
    const base = [[c, -s, 0, pose.x], [s, c, 0, pose.y], [0, 0, 1, BASE_LINK_Z], [0, 0, 0, 1]];  // map ← base_link
    const m = [0, 1, 2].map((r) => [0, 1, 2, 3].map((q) => base[r].reduce((sum, v, k) => sum + v * link[k][q], 0)));
    const col = (i) => [m[0][i], m[1][i], m[2][i]];
    return { origin: col(3), right: col(0), down: col(1), forward: col(2) };
  }

  function frustum(camera, pose) {  // 먼 면의 네 모서리 (map)
    const th = Math.tan((camera.hfov_deg * Math.PI) / 360), tv = Math.tan((camera.vfov_deg * Math.PI) / 360);
    return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, y]) => [0, 1, 2].map((i) =>
      pose.origin[i] + camera.range_m * (pose.forward[i] + x * th * pose.right[i] + y * tv * pose.down[i])));
  }

  function addFovOverlay(name) {
    const rgb = FOV_RGB[name] || '180,190,205';
    host.addOverlay({
      key: `camera_fov_${name.toLowerCase()}`,
      label: `Camera FOV · ${name}`,
      color: `rgba(${rgb},0.85)`,
      tool: `${name} FOV`,
      draw2d(ctx, { worldToScreen }) {
        const camera = fovCameras.get(name);
        const pose = camera && framePose(camera.frame);
        if (!pose) return;
        const heading = Math.atan2(pose.forward[1], pose.forward[0]);
        const half = (camera.hfov_deg * Math.PI) / 360;
        const o = worldToScreen(pose.origin[0], pose.origin[1]);
        ctx.beginPath();
        ctx.moveTo(o.x, o.y);
        for (let i = 0; i <= 24; ++i) {
          const a = heading - half + (2 * half * i) / 24;
          const p = worldToScreen(pose.origin[0] + camera.range_m * Math.cos(a), pose.origin[1] + camera.range_m * Math.sin(a));
          ctx.lineTo(p.x, p.y);
        }
        ctx.closePath();
        ctx.fillStyle = `rgba(${rgb},0.14)`;
        ctx.fill();
        ctx.strokeStyle = `rgba(${rgb},0.85)`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
        const tip = worldToScreen(pose.origin[0] + camera.range_m * Math.cos(heading), pose.origin[1] + camera.range_m * Math.sin(heading));
        ctx.beginPath();  // 바라보는 방향
        ctx.moveTo(o.x, o.y);
        ctx.lineTo(tip.x, tip.y);
        ctx.stroke();
      },
      draw3d(ctx, { project3d }) {
        const camera = fovCameras.get(name);
        const pose = camera && framePose(camera.frame);
        if (!pose) return;
        const corners = frustum(camera, pose).map((p) => project3d(p[0], p[1], p[2]));
        const origin = project3d(pose.origin[0], pose.origin[1], pose.origin[2]);
        if (!origin || corners.some((p) => !p)) return;
        ctx.strokeStyle = `rgba(${rgb},0.9)`;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        for (const p of corners) { ctx.moveTo(origin.x, origin.y); ctx.lineTo(p.x, p.y); }  // 모서리 네 줄
        corners.forEach((p, i) => { const q = corners[(i + 1) % 4]; ctx.moveTo(p.x, p.y); ctx.lineTo(q.x, q.y); });  // 먼 면
        ctx.stroke();
      },
    });
  }

  host.onTopic('camera/fov', (message) => {
    let data;
    try { data = JSON.parse(message.data); } catch { return; }
    for (const camera of Array.isArray(data.cameras) ? data.cameras : []) {
      if (!camera.name || !camera.frame) continue;
      if (!fovCameras.has(camera.name)) addFovOverlay(camera.name);  // 처음 본 카메라만 Displays 칸이 생긴다
      fovCameras.set(camera.name, camera);
    }
  }, { kind: 2, qos: 'latched' });

  // Camera 화면이 안 보이면 영상을 풀지 않는다 (fps 만 센다). 탭을 누르면 마지막 프레임을 바로 그린다.
  const visible = () => view.panel.classList.contains('active');
  view.tab.addEventListener('click', () => {
    if (host.latest(COLOR_TOPIC)) drawColor(host.latest(COLOR_TOPIC));
    const depthTopic = alignedFresh() ? ALIGNED_DEPTH_TOPIC : DEPTH_TOPIC;
    if (host.latest(depthTopic)) drawDepth(host.latest(depthTopic));
  });
  host.onTopic(COLOR_TOPIC, (message) => {
    colorFrames += 1;
    lastColor = performance.now();
    setLink('연결', 'ok');
    if (visible()) drawColor(message);
  });
  // object_detector: 영상마다 검출 상자 (lock on 한 것은 분홍 굵게 LOCK), AprilTag, 그리퍼 끝이 화면에 비친 자리 (노란 십자)
  host.onTopic('object_detector/seen', (message) => {
    let data;
    try { data = JSON.parse(message.data); } catch { return; }
    // 회수통 lock on 은 집은 물체를 넣으러 가는 중 — 분리수거 대상(LOCK)과 헷갈리지 않게 '넣을 곳' 으로
    const lockText = (o) => (!o.locked ? '' : o.category === 'bin' ? '넣을 곳 ' : 'LOCK ');
    // rejected: 대상 종류인데 고르지 않은 까닭 (넘긴 물체 · 회수통 안 · 3D 자리 없음) — 상자는 있는데 lock on 이 안 되는 까닭이 보이게
    const objects = (Array.isArray(data.objects) ? data.objects : []).map((o) => ({
      ...o, label: `${lockText(o)}${o.label || ''}${o.rejected ? ` · 제외: ${o.rejected}` : ''}`,
    }));
    for (const t of Array.isArray(data.tags) ? data.tags : []) objects.push({ category: 'tag', label: String(t.id), bbox: t.bbox });
    detectCount.rs += 1;
    detections[COLOR_TOPIC] = { objects, received: performance.now(), gripper: Array.isArray(data.gripper) ? data.gripper : null,
      ignoreMask: Array.isArray(data.ignore_mask) ? data.ignore_mask : [], ignoreGripMm: data.ignore_grip_mm };
    boxStat.textContent = `검출 ${objects.length}`;
  });
  host.onTopic('object_detector/shapes', (message) => {
    try { shapes.found = JSON.parse(message.data); } catch { return; }
    shapes.received = performance.now();
    shapeStat.textContent = `형태 ${new Set((shapes.found.shapes || []).filter((s) => !s.rejected).map((s) => s.id)).size}`;
  });
  let lastAligned = 0;
  const alignedFresh = () => performance.now() - lastAligned < 1000;
  const onDepth = (aligned) => (message) => {
    if (aligned) lastAligned = performance.now();
    else if (alignedFresh()) return;  // 정렬 depth 가 들어오는 동안 원본은 그리지도 세지도 않는다
    depthFrames += 1;
    lastDepth = performance.now();
    if (!lastColor || performance.now() - lastColor > 2500) setLink('연결', 'ok');
    if (visible()) drawDepth(message);
  };
  host.onTopic(DEPTH_TOPIC, onDepth(false));
  host.onTopic(ALIGNED_DEPTH_TOPIC, onDepth(true));

  setInterval(() => {
    colorFps = colorFrames;
    depthFps = depthFrames;
    colorFrames = 0;
    depthFrames = 0;
    colorStat.innerHTML = `color <b>${fpsText(colorFps)}</b>`;
    depthStat.innerHTML = `depth <b>${fpsText(depthFps)}</b>`;
    const now = performance.now();
    if (!lastColor && !lastDepth) {
      setLink('카메라 메시지 없음', 'warn');
    } else if (now - Math.max(lastColor, lastDepth) > 2500) {
      setLink('끊김', 'bad');
    } else {
      setLink('연결', 'ok');
    }
  }, 1000);
}
