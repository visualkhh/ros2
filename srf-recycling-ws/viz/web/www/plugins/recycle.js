import { button, buttonRow, row, setLevel } from './util.js';

// 분리수거 탭: mission 노드 (engine/nodes/recycler/mission.hpp, documents/strategy-2v.md)
//   명령 5개 (모두 · 캔 · 종이 · 페트 · 처음 위치로) + 중지 + 검출 보기 (object_detector). 브라우저는 srf action 을 직접 못 부르므로 viz-web RPC (recycle/start|stop) 를 거친다.

const COMMANDS = [
  { text: '분리수거해', label: '모두' },
  { text: '캔 분리수거해', label: '캔' },
  { text: '종이 분리수거해', label: '종이' },
  { text: '페트 분리수거해', label: '페트' },
  { text: '처음위치로', label: '처음 위치로' },  // 하던 미션을 멈추고 출발 자리로 (미션 중에도 받는다)
];
const STATE = { idle: ['대기', ''], running: ['진행 중', 'warn'], done: ['끝', 'ok'], failed: ['실패', 'bad'], stopped: ['중지됨', 'warn'] };

export function init(host) {
  const body = host.addPanel('분리수거');
  const tidy = (node) => { node.style.whiteSpace = 'nowrap'; node.style.flex = '1 0 auto'; return node; };
  const controls = buttonRow(body);
  for (const command of COMMANDS) tidy(button(controls, command.label, () => start(command.text))).title = command.text;
  const tools = buttonRow(body);
  tools.style.marginTop = '6px';
  tidy(button(tools, '중지', async () => {
    try {
      const result = await host.rpc('recycle/stop', {});
      setLevel(reply, result.success ? '중지 요청' : `중지: ${result.message}`, result.success ? 'warn' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }, 'danger')).title = '하던 미션 중지';
  const watchButton = tidy(button(tools, '검출 보기 켜기', async () => {
    try {
      const result = await host.rpc('object_detector/watch', {});
      setLevel(reply, result.message, result.success ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }));
  watchButton.title = '카메라 영상을 검출기에 보내 상자·기울기·lock on 을 카메라 탭에 그린다 (로봇은 움직이지 않는다)';

  const reply = row(body, '응답');
  const stateRow = row(body, '상태');
  const detailRow = row(body, '설명');
  const detectRow = row(body, '검출');

  async function start(text) {
    setLevel(reply, `보내는 중: ${text}`, 'warn');
    try {
      const result = await host.rpc('recycle/start', { text });
      setLevel(reply, result.accepted ? `접수: ${text}` : `거부: ${result.error || '알 수 없음'}`, result.accepted ? 'ok' : 'bad');
    } catch (error) {
      setLevel(reply, `RPC 실패: ${error.message}`, 'bad');
    }
  }

  host.onTopic('recycle/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    const [text, level] = STATE[s.state] || [s.state, ''];
    setLevel(stateRow, `${text}${s.command ? ` · ${s.command}` : ''}`, level);
    setLevel(detailRow, s.detail || '-');
  });
  host.onTopic('object_detector/status', (message) => {
    let s;
    try { s = JSON.parse(message.data); } catch { return; }
    watchButton.textContent = s.watching ? '검출 보기 끄기' : '검출 보기 켜기';
    setLevel(detectRow, s.error ? s.error : s.watching ? '보는 중' : '꺼짐', s.error ? 'bad' : s.watching ? 'ok' : '');
  });
}
