// @ts-nocheck
// Phase 2 frame trace (balance B): pelvis / chest lean, today's lumbar / thoracic bend (spine_lower vs pelvis, spine_upper vs
// spine_lower: same named bodies on both rigs; 21: per joint in []), COM height / velocity, foot loads, events.
// Usage: [RAGDOM_SPINE=4] BALANCE_IMPL=B npx tsx scripts/dev/s4-p2tr.ts <scenario> [seed] [t0] [t1] [every]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE2_SCENARIOS } from '../../src/harness/scenarios/phase2/index.js';
import { createWorld } from '../../src/world/index.js';
import { PHASE4_SCENARIOS } from '../../src/harness/scenarios/phase4/index.js';
const base = (process.env.SUITE === 'p4' ? PHASE4_SCENARIOS : PHASE2_SCENARIOS).find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t0 = Number(process.argv[4] ?? 0.9), t1 = Number(process.argv[5] ?? 3), every = Number(process.argv[6] ?? 3);
const D = 57.2958;
const rv = (st, pa, ch) => {
  const a = pa * 13 + 3, b = ch * 13 + 3;
  const px = -st[a], py = -st[a + 1], pz = -st[a + 2], pw = st[a + 3], cx = st[b], cy = st[b + 1], cz = st[b + 2], cw = st[b + 3];
  let x = pw * cx + px * cw + py * cz - pz * cy, y = pw * cy - px * cz + py * cw + pz * cx, z = pw * cz + px * cy - py * cx + pz * cw, w = pw * cw - px * cx - py * cy - pz * cz;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const s = Math.hypot(x, y, z), k = s > 1e-9 ? (2 * Math.atan2(s, w)) / s * D : 0; return [x * k, y * k, z * k];
};
const upx = (st, i) => { const o = i * 13 + 3, x = st[o], y = st[o + 1], z = st[o + 2], w = st[o + 3]; return [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)]; };
const lean = (st, i) => { const u = upx(st, i); return (Math.atan2(u[0], u[1]) * D).toFixed(1) + '/' + (Math.atan2(u[2], u[1]) * D).toFixed(1); };
let step = 0;
const f1 = (x) => x.toFixed(1).padStart(5);
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, t = step / 60, ev = c.behaviours.events;
  const evs = ev.filter((e) => !/foot|step/.test(e.type)).map((e) => e.type + (e.data?.reason ? ':' + e.data.reason : '')).join(',');
  if (t < t0 || t > t1) return;
  if (step % every !== 0 && !evs) return;
  const st = c.sensors.states, r = c.rig, P = (n) => r.partIndex(n), s = c.sensors;
  const four = P('spine_lumbar') >= 0;
  const L = rv(st, P('pelvis'), P('spine_lower')), T = rv(st, P('spine_lower'), P('spine_upper'));
  const per = four ? [rv(st, P('pelvis'), P('spine_lumbar')), rv(st, P('spine_lumbar'), P('spine_lower')), rv(st, P('spine_lower'), P('spine_thoracic')), rv(st, P('spine_thoracic'), P('spine_upper'))] : null;
  const p = r.pelvis * 13;
  const dr = c.muscles?.drives;
  const jl = r.jointIndex('lumbar'), jt = r.jointIndex('thoracic');
  console.log(t.toFixed(3), 'com', [...s.com].map((v) => v.toFixed(3)).join(','), 'v', [...s.comVel].map((v) => v.toFixed(2)).join(','),
    'py', st[p + 1].toFixed(3), 'pel', lean(st, r.pelvis), 'ch', lean(st, r.chest),
    '| L x/z', f1(L[0]), f1(L[2]), 'T x/z', f1(T[0]), f1(T[2]), per ? '[' + per.map((q) => f1(q[0]) + '/' + f1(q[2])).join(' ') + ']' : '',
    '| hands', [...st.subarray(P('hand_l') * 13, P('hand_l') * 13 + 3)].map((v) => v.toFixed(3)).join(','), [...st.subarray(P('hand_r') * 13, P('hand_r') * 13 + 3)].map((v) => v.toFixed(3)).join(','), 'Ly', f1(L[1]), 'Ty', f1(T[1]), 'awake', Array.from(c.bodies).filter((x) => ctx.world.backend.isActive(x)).length, '| tone', (c.control.tone[jl] * c.control.toneScale[jl]).toFixed(2), (c.control.tone[jt] * c.control.toneScale[jt]).toFixed(2),
    evs ? '| EV ' + evs : '');
} };
const rs = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
console.log('pass', rs[0].pass, rs[0].checks.filter((c) => !c.pass).map((c) => c.name + ':' + (c.detail ?? c.value ?? '')).join('; '));
process.exit(0);
