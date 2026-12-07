import { button, buttonRow, element, row, setLevel } from './util.js';

// 미션 패널 (전략 2v, documents/strategy-2v.md): 경기장마다 미리 정해 두는 것.
//   지금: 회수통 3개 자리 — 지도에서 두 모서리를 찍어 상자 구역으로, 지도의 markers.yaml 에 저장한다.
//   구역은 map_marker 노드 것을 그대로 쓴다: name bin_<태그>, kind bin, properties tag·category (지도 마커·구역 탭에도 보인다).

const BINS = [
  { tag: 30, category: 'can', label: '캔' },
  { tag: 31, category: 'pet', label: '페트' },
  { tag: 32, category: 'paper', label: '종이팩' },
];
const BIN_HEIGHT = 0.25;  // 상자 높이 (m) — 표시·3D 용

export function init(host) {
  const body = host.addPanel('미션');
  const note = element('div', 'muted', '경기장 설정 — 회수통 자리를 지도에 찍고 저장한다 (두 모서리 클릭).');
  note.style.marginBottom = '6px';
  body.append(note);

  const status = row(body, '상태');
  let zones = [];
  let picking = null;  // { bin, first }

  const rows = new Map();
  for (const bin of BINS) {
    const value = row(body, `${bin.label} (태그 ${bin.tag})`);
    const actions = buttonRow(body);
    button(actions, '지도에서 지정', () => startPick(bin));
    button(actions, '지우기', () => remove(bin), 'danger');
    rows.set(bin.tag, value);
  }
  const bottom = buttonRow(body);
  bottom.style.marginTop = '8px';
  button(bottom, '취소', () => stopPick('취소'));
  button(bottom, '지도에 저장', async () => {
    const result = await host.rpc('markers/save', {}).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? '저장됨 (지금 지도의 markers.yaml)' : '저장 실패 — 지도를 먼저 불러오세요', result.ok ? 'ok' : 'bad');
  }, 'primary');

  const nameOf = (bin) => `bin_${bin.tag}`;

  function render() {
    for (const bin of BINS) {
      const zone = zones.find((z) => z.name === nameOf(bin));
      if (!zone) { setLevel(rows.get(bin.tag), '미지정', 'warn'); continue; }
      const p = zone.pose.position;
      setLevel(rows.get(bin.tag), `(${p.x.toFixed(2)}, ${p.y.toFixed(2)}) · ${zone.size.x.toFixed(2)}×${zone.size.y.toFixed(2)} m`, 'ok');
    }
  }

  function startPick(bin) {
    picking = { bin, first: null };
    host.addView({ id: 'map' }).activate();  // 가운데 Map 탭에서 찍는다
    host.captureMapClick(onClick);
    setLevel(status, `${bin.label} 회수통: 첫 모서리를 지도에서 클릭`, 'warn');
  }

  function stopPick(message) {
    picking = null;
    host.captureMapClick(null);
    if (message) setLevel(status, message);
  }

  async function onClick(world) {
    if (!picking) return;
    if (!picking.first) {
      picking.first = { x: world.x, y: world.y };
      setLevel(status, `${picking.bin.label} 회수통: 반대쪽 모서리 클릭`, 'warn');
      return;
    }
    const a = picking.first;
    const bin = picking.bin;
    stopPick();
    const zone = {
      name: nameOf(bin), kind: 'bin', shape: 'box',
      pose: { position: { x: (a.x + world.x) / 2, y: (a.y + world.y) / 2, z: BIN_HEIGHT / 2 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      size: { x: Math.abs(world.x - a.x), y: Math.abs(world.y - a.y), z: BIN_HEIGHT },
      properties: { tag: String(bin.tag), category: bin.category },
    };
    const result = await host.rpc('markers/upsert', { zones: [zone] }).catch((error) => ({ ok: false, error }));
    setLevel(status, result.ok ? `${bin.label} 회수통 지정 — '지도에 저장'을 눌러야 남는다` : `실패: ${result.error?.message || ''}`, result.ok ? 'ok' : 'bad');
  }

  async function remove(bin) {
    const result = await host.rpc('markers/remove', { names: [nameOf(bin)] }).catch(() => ({ ok: false }));
    setLevel(status, result.ok ? `${bin.label} 회수통 지움 — '지도에 저장'을 눌러야 남는다` : '지우기 실패', result.ok ? 'ok' : 'bad');
  }

  host.onTopic('map_markers', (message) => {
    if (!message) return;
    zones = message.zones || [];
    render();
  });
  render();
}
