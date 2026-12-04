import { element } from './util.js';

const COLOR_TOPIC = 'camera/color/image_raw';
const DEPTH_TOPIC = 'camera/depth/image_rect_raw';
const PI_TOPIC = 'pi_camera/image_raw';  // Pi CSI 카메라 (engine --pi-camera)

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
  host.registerTopic({ name: PI_TOPIC, kind: 17, qos: 'sensor', source: 'Camera' })
      .catch(() => {});
  // VLM 노드가 내는 토픽: 로봇이 이미 알리고 있으면 onTopic 은 구독하지 않고 표시만 하므로 (시뮬레이터가 먼저 떠 있을 때 박스·화각이 안 나왔다) 명시적으로 구독한다
  for (const name of ['camera/fov', 'vlm/pi_objects', 'vlm/rs_objects']) {
    host.registerTopic({ name, kind: 2, qos: 'latched', source: 'Camera' }).catch(() => {});
  }
  const view = host.addView({ id: 'camera', title: 'Camera' });
  const root = element('div', 'camera-view');
  const toolbar = element('div', 'camera-toolbar');
  const title = element('div', 'title', 'RealSense D435 · Pi Camera');
  const colorStat = element('div', 'stat', 'color -');
  const depthStat = element('div', 'stat', 'depth -');
  const piStat = element('div', 'stat', 'pi -');
  const linkStat = element('div', 'stat', '대기');
  const particleLabel = document.createElement('label');
  particleLabel.className = 'stat';
  const particles = document.createElement('input');
  particles.type = 'checkbox';
  particles.checked = true;
  particleLabel.append(particles, document.createTextNode(' particles'));
  // 카메라별 VLM 박스 토글: RealSense 화면은 vlm/rs_objects, Pi 화면은 vlm/pi_objects
  const boxToggle = (text, topicName) => {
    const label = document.createElement('label');
    label.className = 'stat';
    const input = document.createElement('input');
    input.type = 'checkbox';
    input.checked = true;
    label.title = `${topicName} 의 물체 상자를 그 카메라 영상 위에 둥근 박스로 표시`;
    label.append(input, document.createTextNode(` ${text}`));
    return { label, input };
  };
  const rsBoxes = boxToggle('RS 박스', 'vlm/rs_objects');
  const piBoxes = boxToggle('Pi 박스', 'vlm/pi_objects');
  const boxStat = element('div', 'stat', '');
  toolbar.append(title, colorStat, depthStat, piStat, linkStat, particleLabel, rsBoxes.label, piBoxes.label, boxStat);
  const grid = element('div', 'camera-grid');
  root.append(toolbar, grid);
  view.panel.append(root);

  const color = makePane(grid, 'Color');
  const depth = makePane(grid, 'Depth');
  const pi = makePane(grid, 'Pi Camera');
  const legend = element('div', 'camera-legend', 'depth: 0.2 m(파랑) → 3.0 m(빨강) · 정렬되지 않은 depth 센서 시점');
  depth.pane.append(legend);

  // ---- VLM 검출 박스: 카메라별 토픽 vlm/pi_objects · vlm/rs_objects 의 bbox(0~1000, 영상 가로세로를 1000 으로 본 값) 를 그 카메라 화면에 직접 그린다 ----
  const BOX_COLOR = { can: '#ff5a4e', pet: '#4ea8ff', paper: '#54d18c', obstacle: '#f0c060' };
  const BOX_TTL_MS = 2500;  // 상자는 0.5 초마다 새로 온다 (vlm boxes_period). 검출기 서버가 멈추면 박스를 오래 남기지 않는다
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
    const toggle = topic === PI_TOPIC ? piBoxes : rsBoxes;
    if (!toggle.input.checked || !found || performance.now() - found.received > BOX_TTL_MS) return;
    const ctx = target.context;
    const width = target.canvas.width;
    const height = target.canvas.height;
    const line = Math.max(2, Math.round(width / 160));
    ctx.save();
    ctx.lineWidth = line;
    ctx.font = `${Math.max(11, Math.round(width / 28))}px sans-serif`;
    ctx.textBaseline = 'bottom';
    for (const object of found.objects) {
      const b = object.bbox;
      if (!Array.isArray(b) || b.length !== 4) continue;
      const x = (b[0] / 1000) * width;
      const y = (b[1] / 1000) * height;
      const w = ((b[2] - b[0]) / 1000) * width;
      const h = ((b[3] - b[1]) / 1000) * height;
      const color = BOX_COLOR[object.category] || '#f0c060';
      ctx.strokeStyle = color;
      roundRect(ctx, x, y, w, h, Math.min(10, w / 4, h / 4));
      ctx.stroke();
      const text = object.label ? `${object.category} · ${object.label}` : object.category;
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

  // ---- 카메라 방향·화각: 지도(2D)에 부채꼴, 3D 에 사각뿔로 그린다 (Displays 에서 카메라별로 켜고 끈다) ----
  // 카메라 목록(이름·프레임·화각·거리)은 vlm 노드가 내는 latched 토픽 camera/fov 에서 받는다. 위치·방향은 로봇 pose 와 URDF 로 구한다.
  const BASE_LINK_Z = 0.010;  // base_link 는 base_footprint 보다 10 mm 위 (urdf)
  const FOV_RGB = { RealSense: '78,168,255', Pi: '255,170,60' };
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

  let colorFrames = 0;
  let depthFrames = 0;
  let colorFps = 0;
  let depthFps = 0;
  let lastColor = 0;
  let lastDepth = 0;
  let piFrames = 0;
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
      drawBoxes(target, target === pi ? PI_TOPIC : COLOR_TOPIC);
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
    depth.empty.style.display = 'none';
    depth.info.textContent =
        `${width}×${height} · ${(message.data.length / 1024).toFixed(0)} KB`;
  }

  host.onTopic(COLOR_TOPIC, (message) => {
    colorFrames += 1;
    lastColor = performance.now();
    setLink('연결', 'ok');
    drawColor(message);
  });
  for (const topicName of ['vlm/pi_objects', 'vlm/rs_objects']) {
    host.onTopic(topicName, (message) => {
      let data;
      try { data = JSON.parse(message.data); } catch { return; }
      if (!data.image) return;
      detections[data.image] = { objects: Array.isArray(data.objects) ? data.objects : [], received: performance.now() };
      boxStat.textContent = `VLM pi ${(detections[PI_TOPIC] || { objects: [] }).objects.length} · rs ${(detections[COLOR_TOPIC] || { objects: [] }).objects.length}`;
    }, { kind: 2, qos: 'latched' });
  }
  host.onTopic(PI_TOPIC, (message) => {
    piFrames += 1;
    drawJpeg(message, pi, 'pi');
  });
  host.onTopic(DEPTH_TOPIC, (message) => {
    depthFrames += 1;
    lastDepth = performance.now();
    if (!lastColor || performance.now() - lastColor > 2500) setLink('연결', 'ok');
    drawDepth(message);
  });

  setInterval(() => {
    colorFps = colorFrames;
    depthFps = depthFrames;
    colorFrames = 0;
    depthFrames = 0;
    piStat.innerHTML = `pi <b>${fpsText(piFrames)}</b>`;
    piFrames = 0;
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
