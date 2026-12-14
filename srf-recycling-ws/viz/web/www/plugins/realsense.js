import { button, buttonRow, row, setLevel } from './util.js';

// RealSense 패널 (사용자 2026-12-14): 손목 D435 깊이 가공 (depth_processor) 을 한곳에서 — 원본 camera/depth/image_rect_raw 를
//   거르기 (그리퍼 · 로봇 몸 · 범위 밖) → 바닥 평면 맞춤 → 컬러 정렬해 camera/depth/image_rect_raw/process 로 낸다.
//   바닥 노이즈 필터 (바닥 맞춤) 켜기 / 끄기 토글로 전후를 비교한다. 상태는 …/process/pose (장마다)
const POSE_TOPIC = 'camera/depth/image_rect_raw/process/pose';

export function init(host) {
  const body = host.addPanel('RealSense');
  host.registerTopic({ name: POSE_TOPIC, kind: 2, qos: 'default', source: 'RealSense' }).catch(() => {});
  const stateRow = row(body, '바닥 노이즈 필터');
  const fitRow = row(body, '이 장 맞춤');
  const poseRow = row(body, '고친 카메라');
  let on = null;
  let received = 0;
  const buttons = buttonRow(body);
  const toggle = button(buttons, '바닥 필터 끄기', async () => {
    toggle.disabled = true;
    const r = await host.rpc('depth_processor/set_floor_fit', { on: !on }).catch((error) => ({ success: false, message: error.message }));
    toggle.disabled = false;
    host.toast?.(r.success ? r.message : `바닥 필터: ${r.message}`);
  });
  toggle.title = '바닥 평면 맞춤 (장마다 걸러진 깊이로 바닥 평면을 맞춰 카메라 자세를 5° · 4 cm 까지 고친다) 켜기 / 끄기 — 끄면 모델 카메라 자세 그대로';
  const show = () => {
    if (performance.now() - received > 2500) {
      setLevel(stateRow, '- (가공 깊이가 안 온다)');
      setLevel(fitRow, '-');
      return;
    }
    setLevel(stateRow, on ? '켜짐' : '꺼짐', on ? 'ok' : 'warn');
    toggle.textContent = on ? '바닥 필터 끄기' : '바닥 필터 켜기';
  };
  host.onTopic(POSE_TOPIC, (message) => {
    let p;
    try { p = JSON.parse(message.data); } catch { return; }
    received = performance.now();
    on = !!p.floor_fit;
    if (!p.floor_fit) setLevel(fitRow, '-');
    else if (p.fitted) setLevel(fitRow, `${Number(p.angle_deg).toFixed(2)}° · ${Number(p.dz_cm) >= 0 ? '+' : ''}${Number(p.dz_cm).toFixed(1)} cm 고쳤다`, 'ok');
    else setLevel(fitRow, '안 맞췄다 (바닥 점 부족 · 5° · 4 cm 넘음 — 모델 자세 그대로)', 'warn');
    const t = (p.base_from_camera && p.base_from_camera.t) || [];
    setLevel(poseRow, t.length === 3 ? `${p.frame} · (${t.map((v) => Number(v).toFixed(3)).join(', ')}) m` : '-');
    show();
  });
  setInterval(show, 1000);
}
