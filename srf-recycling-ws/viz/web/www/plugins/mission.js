import { element, setLevel } from './util.js';

// 미션 (전략 2v, documents/strategy-2v.md)
//   오른쪽 '미션' 패널: 아직 비워 둔다.
//   가운데 '미션-마커' 탭: 지도 (map 토픽) 위에 회수통 3개 (태그 30·31·32) 자리를 두 모서리로 찍어 상자 구역으로 → 지도의 markers.yaml 에 저장.
//   구역은 map_marker 노드 것을 그대로 쓴다: name bin_<태그>, kind bin, properties tag·category (지도 마커·구역 탭에도 보인다).

const BINS = [
  { tag: 30, category: 'can', label: '캔' },
  { tag: 31, category: 'pet', label: '페트' },
  { tag: 32, category: 'paper', label: '종이팩' },
];
const BIN_HEIGHT = 0.25;  // 상자 높이 (m) — 표시·3D 용
const nameOf = (bin) => `bin_${bin.tag}`;
// 로봇 출발점: srf map_catalog 와 같은 마커 (properties role=start, 없으면 이름 robot_home·kind home) — 지도를 불러올 때 이 자리를 initialpose 로 보낸다
const START = { name: 'robot_home', kind: 'home', role: 'start' };
const startOf = (markers) => markers.find((m) => m.properties?.role === START.role);

const yawOf = (q) => Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

function btn(parent, label, onClick, className = '') {
  const node = element('button', className, label);
  node.type = 'button';
  node.style.whiteSpace = 'nowrap';
  node.addEventListener('click', onClick);
  parent.append(node);
  return node;
}

export function init(host) {
  host.addPanel('미션');  // 비워 둔다

  const view = host.addView({ id: 'mission_marker', title: '미션-마커' });
  // 탭 패널 자체에 display 를 주면 (인라인) 다른 탭에서도 보인다 → 안에 감싸는 상자를 둔다
  const root = element('div');
  root.style.cssText = 'position:relative;width:100%;height:100%;overflow:hidden;';
  view.panel.append(root);
  const canvas = document.createElement('canvas');
  canvas.style.cssText = 'position:absolute;inset:0;width:100%;height:100%;display:block;cursor:grab;touch-action:none;';
  root.append(canvas);

  // 지도 위 왼쪽 위에 뜨는 카드: 표 (저장되는 값 그대로) + 아래 버튼줄. 지도는 탭 전체를 쓴다
  const card = element('div');
  card.style.cssText = 'position:absolute;top:52px;left:10px;padding:10px 12px;background:rgba(16,21,29,0.94);border:1px solid #253042;border-radius:8px;font-size:12px;box-shadow:0 4px 16px rgba(0,0,0,0.4);';
  root.append(card);
  const table = element('div');
  table.style.cssText = 'display:grid;grid-template-columns:auto auto auto auto auto auto auto;column-gap:14px;row-gap:6px;align-items:center;';
  card.append(table);
  for (const head of ['', 'name', 'kind', 'tag / role', 'category', '자리 (x, y)', '']) {
    const h = element('div', 'muted', head);
    h.style.cssText = 'font-size:11px;letter-spacing:0.03em;border-bottom:1px solid #253042;padding-bottom:4px;';
    table.append(h);
  }
  const cellsOf = new Map();
  const addRow = (key, label, title, onPick, onRemove) => {
    const pick = btn(table, label, onPick);
    pick.title = title;
    pick.style.cssText += ';width:100%;text-align:left;';
    const cells = ['name', 'kind', 'key', 'category', 'where'].map(() => {
      const c = element('div', 'muted', '-');
      c.style.cssText = 'font-family:ui-monospace,monospace;white-space:nowrap;';
      table.append(c);
      return c;
    });
    const del = btn(table, '지우기', onRemove, 'danger');
    del.style.cssText += ';padding:2px 8px;';
    cellsOf.set(key, cells);
  };
  for (const bin of BINS) addRow(bin.tag, `회수통 · ${bin.label}`, '누르고 지도에서 두 모서리 클릭', () => startPick(bin), () => remove(bin));
  addRow('start', '로봇 출발점', '누르고 지도에서 자리 클릭 → 바라볼 쪽 클릭 (지도를 불러올 때 이 자리를 initialpose 로)', () => startPick(null), () => removeStart());

  const actionRow = element('div');
  actionRow.style.cssText = 'display:flex;gap:6px;align-items:center;margin-top:10px;padding-top:8px;border-top:1px solid #253042;';
  card.append(actionRow);
  btn(actionRow, '지도에 저장', async () => {
    const result = await host.rpc('markers/save', {}).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? '저장됨 (지금 지도의 markers.yaml)' : '저장 실패 — 지도를 먼저 불러오세요', result.ok ? 'ok' : 'bad');
  }, 'primary');
  btn(actionRow, '취소', () => stopPick('취소'));
  btn(actionRow, '지도 맞춤', () => { fit(); draw(); });
  const status = element('span', 'muted', '항목 버튼 → 지도 클릭 (회수통: 두 모서리 · 출발점: 자리 → 바라볼 쪽) → 지도에 저장');
  status.style.marginLeft = '6px';
  actionRow.append(status);
  const fill = (key, values, level) => cellsOf.get(key).forEach((c, i) => setLevel(c, values[i], level));

  // 지도: 끌기 = 이동 · 휠 = 확대
  const ctx = canvas.getContext('2d');
  const cam = { x: 0, y: 0, scale: 80, fitted: false };  // 화면 가운데의 지도 좌표 · px/m
  let zones = [];
  let markers = [];
  let picking = null;  // { bin (null = 출발점), first }
  let hover = null;
  let image = null;
  let imageOf = null;
  const toScreen = (x, y) => ({ x: canvas.width / 2 + (x - cam.x) * cam.scale, y: canvas.height / 2 - (y - cam.y) * cam.scale });
  const toWorld = (sx, sy) => ({ x: cam.x + (sx - canvas.width / 2) / cam.scale, y: cam.y - (sy - canvas.height / 2) / cam.scale });

  function gridImage(grid) {
    if (imageOf === grid) return image;
    const c = document.createElement('canvas');
    c.width = grid.width; c.height = grid.height;
    const g = c.getContext('2d');
    const data = g.createImageData(grid.width, grid.height);
    for (let i = 0; i < grid.width * grid.height; ++i) {
      const v = grid.data[i];
      data.data.set(v < 0 ? [0, 0, 0, 0] : v >= 65 ? [28, 34, 44, 255] : [150, 160, 172, 255], i * 4);
    }
    g.putImageData(data, 0, 0);
    imageOf = grid; image = c;
    return c;
  }
  function fit() {
    const grid = host.latest('map');
    if (!grid || !grid.width || !canvas.width) return;
    const w = grid.width * grid.resolution;
    const h = grid.height * grid.resolution;
    cam.x = grid.origin.position.x + w / 2;
    cam.y = grid.origin.position.y + h / 2;
    cam.scale = Math.max(10, 0.9 * Math.min(canvas.width / w, canvas.height / h));
    cam.fitted = true;
  }
  function draw() {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;  // 탭이 안 보일 때
    if (canvas.width !== Math.round(rect.width) || canvas.height !== Math.round(rect.height)) {
      canvas.width = Math.round(rect.width); canvas.height = Math.round(rect.height);
    }
    ctx.fillStyle = '#0b0e13';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    const grid = host.latest('map');
    if (grid && grid.width) {
      if (!cam.fitted) fit();
      const o = toScreen(grid.origin.position.x, grid.origin.position.y);
      ctx.save();
      ctx.translate(o.x, o.y);
      ctx.scale(cam.scale, -cam.scale);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(gridImage(grid), 0, 0, grid.width * grid.resolution, grid.height * grid.resolution);
      ctx.restore();
    } else {
      ctx.fillStyle = '#8a94a6';
      ctx.font = '14px sans-serif';
      ctx.fillText('지도가 없다 — SLAM / Map 탭에서 지도를 불러온다', 16, 24);
    }
    for (const zone of zones) {
      if (zone.kind !== 'bin') continue;
      const p = zone.pose.position;
      const a = toScreen(p.x - zone.size.x / 2, p.y + zone.size.y / 2);
      const w = zone.size.x * cam.scale;
      const h = zone.size.y * cam.scale;
      ctx.fillStyle = 'rgba(92, 200, 120, 0.25)';
      ctx.fillRect(a.x, a.y, w, h);
      ctx.strokeStyle = 'rgba(92, 200, 120, 0.95)';
      ctx.lineWidth = 2;
      ctx.strokeRect(a.x, a.y, w, h);
      ctx.fillStyle = '#e8edf5';
      ctx.font = '13px sans-serif';
      const bin = BINS.find((b) => nameOf(b) === zone.name);
      ctx.fillText(zone.name, a.x + 4, a.y + 16);
      ctx.fillText(`tag=${zone.properties?.tag} ${zone.properties?.category}${bin ? ` (${bin.label})` : ''}`, a.x + 4, a.y + 32);
    }
    const start = startOf(markers);
    if (start) arrow(start.pose.position, yawOf(start.pose.orientation), '#5cc8ff', `${start.name} (role=${start.properties?.role})`);
    if (picking && !picking.bin && picking.first && hover) {
      arrow(picking.first, Math.atan2(hover.y - picking.first.y, hover.x - picking.first.x), '#ffb02e', '');
    } else if (picking?.first) {
      const s = toScreen(picking.first.x, picking.first.y);
      ctx.fillStyle = '#ffb02e';
      ctx.beginPath(); ctx.arc(s.x, s.y, 5, 0, Math.PI * 2); ctx.fill();
      if (hover) {
        const e = toScreen(hover.x, hover.y);
        ctx.setLineDash([6, 4]);
        ctx.strokeStyle = '#ffb02e';
        ctx.strokeRect(Math.min(s.x, e.x), Math.min(s.y, e.y), Math.abs(e.x - s.x), Math.abs(e.y - s.y));
        ctx.setLineDash([]);
      }
    }
  }

  function arrow(p, yaw, color, label) {
    const s = toScreen(p.x, p.y);
    const len = Math.max(18, 0.3 * cam.scale);
    const e = { x: s.x + Math.cos(yaw) * len, y: s.y - Math.sin(yaw) * len };
    ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 3;
    ctx.beginPath(); ctx.arc(s.x, s.y, 6, 0, Math.PI * 2); ctx.fill();
    ctx.beginPath(); ctx.moveTo(s.x, s.y); ctx.lineTo(e.x, e.y); ctx.stroke();
    const head = 8;
    const a = Math.atan2(e.y - s.y, e.x - s.x);
    ctx.beginPath(); ctx.moveTo(e.x, e.y);
    ctx.lineTo(e.x - head * Math.cos(a - 0.5), e.y - head * Math.sin(a - 0.5));
    ctx.lineTo(e.x - head * Math.cos(a + 0.5), e.y - head * Math.sin(a + 0.5));
    ctx.closePath(); ctx.fill();
    if (label) { ctx.font = '13px sans-serif'; ctx.fillText(label, s.x + 8, s.y + 18); }
  }

  let drag = null;
  let moved = false;  // 사용자가 끌거나 확대했으면 크기가 바뀌어도 맞추지 않는다
  canvas.addEventListener('pointerdown', (event) => {
    canvas.setPointerCapture(event.pointerId);
    drag = { x: event.offsetX, y: event.offsetY, moved: false };
  });
  canvas.addEventListener('pointermove', (event) => {
    hover = toWorld(event.offsetX, event.offsetY);
    if (drag) {
      const dx = event.offsetX - drag.x;
      const dy = event.offsetY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
      if (drag.moved) {
        moved = true;
        cam.x -= dx / cam.scale; cam.y += dy / cam.scale;
        drag.x = event.offsetX; drag.y = event.offsetY;
      }
    }
    draw();
  });
  canvas.addEventListener('pointerup', (event) => {
    const click = drag && !drag.moved;
    drag = null;
    if (!click || !picking) return;
    const world = toWorld(event.offsetX, event.offsetY);
    if (!picking.first) {
      picking.first = world;
      setLevel(status, picking.bin ? `${picking.bin.label} 회수통: 반대쪽 모서리 클릭` : '출발점: 로봇이 바라볼 쪽을 클릭', 'warn');
    } else {
      if (picking.bin) void save(picking.bin, picking.first, world);
      else void saveStart(picking.first, Math.atan2(world.y - picking.first.y, world.x - picking.first.x));
      stopPick();
    }
    draw();
  });
  canvas.addEventListener('wheel', (event) => {
    event.preventDefault();
    moved = true;
    const before = toWorld(event.offsetX, event.offsetY);
    cam.scale = Math.min(2000, Math.max(5, cam.scale * Math.exp(-event.deltaY * 0.0015)));
    const after = toWorld(event.offsetX, event.offsetY);
    cam.x += before.x - after.x; cam.y += before.y - after.y;
    draw();
  }, { passive: false });
  new ResizeObserver(() => { if (!moved) cam.fitted = false; draw(); }).observe(canvas);  // 처음 보일 때 (크기가 정해질 때) 지도에 맞춘다
  host.onTopic('map', () => draw());

  function startPick(bin) {
    picking = { bin, first: null };
    canvas.style.cursor = 'crosshair';
    setLevel(status, bin ? `${bin.label} 회수통: 첫 모서리를 지도에서 클릭` : '출발점: 로봇 자리를 지도에서 클릭', 'warn');
    draw();
  }
  function stopPick(message) {
    picking = null;
    canvas.style.cursor = 'grab';
    if (message) setLevel(status, message);
    draw();
  }
  async function save(bin, a, b) {
    const zone = {
      name: nameOf(bin), kind: 'bin', shape: 'box',
      pose: { position: { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2, z: BIN_HEIGHT / 2 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      size: { x: Math.abs(b.x - a.x), y: Math.abs(b.y - a.y), z: BIN_HEIGHT },
      properties: { tag: String(bin.tag), category: bin.category },
    };
    const result = await host.rpc('markers/upsert', { zones: [zone] }).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? `${bin.label} 회수통 지정 — [지도에 저장]을 눌러야 남는다` : `실패: ${result.error?.message || ''}`, result.ok ? 'ok' : 'bad');
  }
  async function saveStart(p, yaw) {
    const old = startOf(markers);
    const marker = {
      name: old?.name || START.name, kind: old?.kind || START.kind,
      pose: { position: { x: p.x, y: p.y, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
      scale: { x: 0, y: 0, z: 0 }, properties: { ...(old?.properties || {}), role: START.role },
    };
    const result = await host.rpc('markers/upsert', { markers: [marker] }).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? '출발점 지정 — [지도에 저장] 하면 지도를 불러올 때 이 자리로 위치를 잡는다' : `실패: ${result.error?.message || ''}`, result.ok ? 'ok' : 'bad');
  }
  async function removeStart() {
    const start = startOf(markers);
    if (!start) { setLevel(status, '출발점이 없다', 'warn'); return; }
    const result = await host.rpc('markers/remove', { names: [start.name] }).catch(() => ({ ok: false }));
    setLevel(status, result.ok ? "출발점 지움 — [지도에 저장]을 눌러야 남는다" : '지우기 실패', result.ok ? 'ok' : 'bad');
  }
  async function remove(bin) {
    const result = await host.rpc('markers/remove', { names: [nameOf(bin)] }).catch(() => ({ ok: false }));
    setLevel(status, result.ok ? `${bin.label} 회수통 지움 — [지도에 저장]을 눌러야 남는다` : '지우기 실패', result.ok ? 'ok' : 'bad');
  }

  const refresh = (message) => {
    zones = message.zones || [];
    markers = message.markers || [];
    const start = startOf(markers);
    if (start) {
      const p = start.pose.position;
      fill('start', [start.name, start.kind, `role=${start.properties?.role}`, '-', `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) ${((yawOf(start.pose.orientation) * 180) / Math.PI).toFixed(0)}°`], 'ok');
    } else {
      fill('start', [START.name, START.kind, `role=${START.role}`, '-', '미지정'], 'warn');
    }
    for (const bin of BINS) {
      const zone = zones.find((z) => z.name === nameOf(bin));
      if (!zone) { fill(bin.tag, [nameOf(bin), 'bin', `tag=${bin.tag}`, bin.category, '미지정'], 'warn'); continue; }
      const p = zone.pose.position;
      fill(bin.tag, [zone.name, zone.kind, `tag=${zone.properties?.tag}`, zone.properties?.category, `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) ${zone.size.x.toFixed(2)}×${zone.size.y.toFixed(2)} m`], 'ok');
    }
    draw();
  };
  refresh({ zones: [], markers: [] });  // 토픽 전에 빈 칸 — 등록 뒤에 부르면 바로 받은 (latched) 값을 지운다
  host.onTopic('map_markers', (message) => { if (message) refresh(message); });
}
