import { button, buttonRow, row, setLevel } from './util.js';

// RealSense 패널 (사용자 2026-12-14): 손목 D435 깊이 처리를 한곳에서 — 지금은 바닥 노이즈 필터 (바닥 평면 맞춤, object_detector floor_fit)
//   켜기 / 끄기 토글로 전후를 비교한다. 상태는 object_detector/shapes 의 floor_fit {on, applied, angle_deg, dz_cm} (장마다)
export function init(host) {
  const body = host.addPanel('RealSense');
  host.registerTopic({ name: 'object_detector/shapes', kind: 2, qos: 'default', source: 'RealSense' }).catch(() => {});
  const stateRow = row(body, '바닥 노이즈 필터');
  const fitRow = row(body, '이 장 맞춤');
  const countRow = row(body, '이 장 덩어리');
  let on = null;
  let received = 0;
  const buttons = buttonRow(body);
  const toggle = button(buttons, '바닥 필터 끄기', async () => {
    const want = !on;
    toggle.disabled = true;
    const r = await host.rpc('object_detector/set_floor_fit', { on: want }).catch((error) => ({ success: false, message: error.message }));
    toggle.disabled = false;
    host.toast?.(r.success ? r.message : `바닥 필터: ${r.message}`);
  });
  toggle.title = '바닥 평면 맞춤 (장마다 깊이로 바닥 평면을 맞춰 카메라 자세 5° · 4 cm 까지 고친다) 켜기 / 끄기 — 끄면 모델 카메라 자세 그대로. 형태 감지가 켜져 있어야 상태가 온다';
  const show = () => {
    const fresh = performance.now() - received < 2500;
    if (!fresh) {
      setLevel(stateRow, '- (형태 감지가 꺼져 있다)');
      setLevel(fitRow, '-');
      return;
    }
    setLevel(stateRow, on ? '켜짐' : '꺼짐', on ? 'ok' : 'warn');
    toggle.textContent = on ? '바닥 필터 끄기' : '바닥 필터 켜기';
  };
  host.onTopic('object_detector/shapes', (message) => {
    let report;
    try { report = JSON.parse(message.data); } catch { return; }
    received = performance.now();
    const f = report.floor_fit || {};
    on = !!f.on;
    if (!f.on) setLevel(fitRow, '-');
    else if (f.applied) setLevel(fitRow, `${Number(f.angle_deg).toFixed(2)}° · ${Number(f.dz_cm) >= 0 ? '+' : ''}${Number(f.dz_cm).toFixed(1)} cm 고쳤다`, 'ok');
    else setLevel(fitRow, '안 맞췄다 (바닥 점 부족 · 5° · 4 cm 넘음 — 모델 자세 그대로)', 'warn');
    const shapes = report.shapes || [];
    const kept = shapes.filter((s) => !s.rejected).length;
    setLevel(countRow, `${kept} 개 (제외 ${shapes.length - kept})`);
    show();
  });
  setInterval(show, 1000);
}
