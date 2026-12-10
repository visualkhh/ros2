
const ws = new WebSocket('ws://127.0.0.1:' + (process.env.VIZ_PORT || 8080) + '/ws'); ws.binaryType = 'arraybuffer';
const NAMES = ['joint1','joint2','joint3','joint4','gripper_left_joint'];
let cur = null;
const te = new TextEncoder();
function frame(topic, kind, payload) {
  const t = te.encode(topic); const out = [2, t.length & 255, t.length >> 8, ...t, kind, ...payload]; return new Uint8Array(out);
}
function js(pos) {
  const b = []; const f64 = (v) => { const a = new ArrayBuffer(8); new DataView(a).setFloat64(0, v, true); b.push(...new Uint8Array(a)); };
  const u32 = (v) => b.push(v & 255, (v >> 8) & 255, (v >> 16) & 255, (v >> 24) & 255);
  const str = (s) => { const e = te.encode(s); b.push(e.length & 255, e.length >> 8, ...e); };
  f64(Date.now() / 1000); str(''); u32(NAMES.length); NAMES.forEach(str); u32(pos.length); pos.forEach(f64); u32(0); u32(0); return b;
}
ws.onmessage = (e) => {
  if (typeof e.data === 'string') return;
  const v = new DataView(e.data); let o = 1; const sl = v.getUint16(o, true); o += 2;
  const topic = new TextDecoder().decode(new Uint8Array(e.data, o, sl)); o += sl; const kind = v.getUint8(o); o += 1;
  if (topic !== 'joint_states' || kind !== 7) return;
  o += 8; o += 2 + v.getUint16(o, true); const n = v.getUint32(o, true); o += 4; const names = [];
  for (let i = 0; i < n; i++) { const l = v.getUint16(o, true); o += 2; names.push(new TextDecoder().decode(new Uint8Array(e.data, o, l))); o += l; }
  const m = v.getUint32(o, true); o += 4; const p = {}; for (let i = 0; i < m; i++) { p[names[i]] = v.getFloat64(o, true); o += 8; }
  cur = p;
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
ws.onopen = async () => {
  ws.send(JSON.stringify({ id: 1, method: 'topic/subscribe', params: { name: 'joint_states' } }));
  for (let i = 0; i < 40 && !cur; i++) await sleep(100);
  if (!cur) { console.log('no joint_states'); process.exit(2); }
  const arm = process.env.ARM ? JSON.parse(process.env.ARM) : NAMES.slice(0, 4).map((n) => cur[n]);  // ARM='[j1,j2,j3,j4]': 바닥이 보이게 팔을 앞으로
  console.log('arm', JSON.stringify(arm), 'grip', cur.gripper_left_joint);
  const steps = process.argv[2] ? JSON.parse(process.argv[2]) : [];
  const spin = +(process.env.SPIN || 0);  // SPIN=0.6: 단계마다 제자리에서 돌린다 (배경만 바뀌고 그리퍼는 그대로 — make_mask.py --still)
  const twist = (w) => { const a = new ArrayBuffer(48); new DataView(a).setFloat64(40, w, true); return [...new Uint8Array(a)]; };
  for (const g of steps) {
    const t0 = Date.now();
    const w = spin * (steps.indexOf(g) % 2 ? -1 : 1);
    while (Date.now() - t0 < 2500) {
      ws.send(frame('arm_joint_command_teleop', 7, js([...arm, g])));
      if (spin) ws.send(frame('cmd_vel_teleop', 1, twist(Date.now() - t0 > 400 ? w : 0)));  // 그리퍼가 다 움직인 뒤 돌린다
      await sleep(50);
    }
    if (spin) ws.send(frame('cmd_vel_teleop', 1, twist(0)));
    console.log(JSON.stringify({ cmd: g, meas: cur.gripper_left_joint, t: Date.now() / 1000 }));
  }
  process.exit(0);
};
setTimeout(() => process.exit(3), 120000);
