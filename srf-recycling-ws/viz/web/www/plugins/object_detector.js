import { setLevel } from './util.js';

// Object Detector 패널: object_detector 노드 (engine/nodes/detect/object_detector.hpp)
//   depth 체크 (기본 켬): 끄면 검출 요청에 depth 를 안 싣는다 → 검출기 서버가 depth 로 보정하지 않는다 (RGB 만으로 비교)

export function init(host) {
  const body = host.addPanel('Object Detector');
  const wrapper = document.createElement('div');
  wrapper.className = 'field';
  const label = document.createElement('label');
  label.textContent = 'depth';
  const depthBox = document.createElement('input');
  depthBox.type = 'checkbox';
  depthBox.checked = true;
  depthBox.title = '검출 요청에 depth 를 같이 보낸다 (끄면 RGB 만 — 서버가 depth 로 보정하지 않는다)';
  wrapper.append(label, depthBox);
  const reply = document.createElement('div');
  body.append(wrapper, reply);

  depthBox.addEventListener('change', async () => {
    try {
      const result = await host.rpc('object_detector/set_depth', { on: depthBox.checked });
      setLevel(reply, result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  });
  host.onTopic('object_detector/status', (message) => {
    const s = JSON.parse(message.data || '{}');
    if (typeof s.depth === 'boolean') depthBox.checked = s.depth;  // 로봇이 지금 쓰는 값
  });
}
