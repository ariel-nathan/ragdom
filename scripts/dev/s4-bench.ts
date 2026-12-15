// @ts-nocheck
// Spine pair bench: pelvis pinned, rest pose held at tone T (default 1); the same external loads on the trunk of both bodies
// (19 parts and the 21-part spine4 variant), compared as total bend of today's joints (spine_lower vs pelvis = lumbar,
// spine_upper vs spine_lower = thoracic: the same named bodies on both rigs) and, on 21, per joint.
//   npx tsx scripts/dev/s4-bench.ts [axis x|z] [tone]
// Loads: (T) pure torque on the chest body, held 2 s; (F) force at today's chest COM (21: shared by mass over both halves,
// each at its COM), held 2 s; (J) impulse at today's chest COM, then 2 s free: peak bend and settling time (|bend - end| < 1 deg).
import { createWorld } from '../../src/world/index.js';
import { createHoldPose, createPose } from '../../src/behaviours/index.js';
import { createHumanoid } from '../../src/rig/variants.js';
const axis = process.argv[2] ?? 'z', tone = Number(process.argv[3] ?? 1), ai = axis === 'x' ? 0 : 2;
const rv = (st, pa, ch) => {
  const a = pa * 13 + 3, b = ch * 13 + 3;
  const px = -st[a], py = -st[a + 1], pz = -st[a + 2], pw = st[a + 3], cx = st[b], cy = st[b + 1], cz = st[b + 2], cw = st[b + 3];
  let x = pw * cx + px * cw + py * cz - pz * cy, y = pw * cy - px * cz + py * cw + pz * cx, z = pw * cz + px * cy - py * cx + pz * cw, w = pw * cw - px * cx - py * cy - pz * cz;
  if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
  const s = Math.hypot(x, y, z), k = s > 1e-9 ? (2 * Math.atan2(s, w)) / s * 57.2958 : 0; return [x * k, y * k, z * k];
};
async function run(seg, load, mag) {
  const world = await createWorld({ seed: 1 });
  const ch = world.spawnCharacter({ definition: createHumanoid({ spineSegments: seg }), position: [0, 0.3, 0] });
  ch.setPinned('pelvis', true);
  const r = ch.rig, P = (n) => r.partIndex(n);
  ch.behaviours.start(createHoldPose({ id: 'o', pose: createPose(r) }), { tone });
  const st = new Float32Array(r.partCount * 13);
  const read = () => world.backend.readStates(ch.bodies, st);
  for (let k = 0; k < 60; k++) world.step();
  const chestParts = seg === 4 ? ['spine_thoracic', 'spine_upper'] : ['spine_upper'];
  const mTot = chestParts.reduce((a, n) => a + r.partMass[P(n)], 0);
  const meas = () => {
    read();
    const L = rv(st, P('pelvis'), P('spine_lower'))[ai], T = rv(st, P('spine_lower'), P('spine_upper'))[ai];
    const per = seg === 4 ? [rv(st, P('pelvis'), P('spine_lumbar'))[ai], rv(st, P('spine_lumbar'), P('spine_lower'))[ai], rv(st, P('spine_lower'), P('spine_thoracic'))[ai], rv(st, P('spine_thoracic'), P('spine_upper'))[ai]] : null;
    return { L, T, per };
  };
  read();
  const base = meas();
  const v = [0, 0, 0]; v[axis === 'x' ? 0 : 0] = 0;
  const dir = axis === 'z' ? [1, 0, 0] : [0, 0, 1]; // lateral force along +X bends about z; forward force along +Z bends about x
  const trace = [];
  if (load === 'J') for (const n of chestParts) ch.applyImpulse(n, dir.map((d) => d * mag * r.partMass[P(n)] / mTot));
  for (let k = 0; k < 120; k++) {
    if (load === 'T') { const t = [0, 0, 0]; t[ai] = mag; world.backend.addTorque(ch.bodies[P('spine_upper')], t); }
    if (load === 'F') for (const n of chestParts) world.backend.addForce(ch.bodies[P(n)], dir.map((d) => d * mag * r.partMass[P(n)] / mTot));
    world.step();
    trace.push(meas());
    if (process.env.TRACE && k < 16) { const m = trace[trace.length - 1]; console.log(seg, k + 1, (m.L + m.T).toFixed(2), m.per ? m.per.map((v) => v.toFixed(2)).join(' ') : m.L.toFixed(2) + ' ' + m.T.toFixed(2)); }
  }
  world.dispose?.();
  const end = trace[trace.length - 1];
  const peakIdx = trace.reduce((bi, m, i) => (Math.abs(m.L + m.T) > Math.abs(trace[bi].L + trace[bi].T) ? i : bi), 0);
  let settle = 0; for (let i = trace.length - 1; i >= 0; i--) if (Math.abs(trace[i].L - end.L) > 1 || Math.abs(trace[i].T - end.T) > 1) { settle = (i + 1) / 60; break; }
  return { base, end, peak: trace[peakIdx], peakT: (peakIdx + 1) / 60, settle };
}
const f = (x) => x.toFixed(1).padStart(6);
const loads = process.env.LOADS ? JSON.parse(process.env.LOADS) : [['T', [50, 100, 150, 200, 250, 300]], ['F', [200, 400, 800, 1200]], ['J', [50, 100, 150]]];
console.log(`axis ${axis} tone ${tone}: total bend lumbar / thoracic (deg); 21: per joint lumbar, lumbar_upper | thoracic, thoracic_upper`);
for (const [load, mags] of loads) for (const mag of mags) {
  const a = await run(2, load, mag), b = await run(4, load, mag);
  const pick = load === 'J' ? 'peak' : 'end';
  const A = a[pick], B = b[pick];
  console.log(`${load}${String(mag).padStart(5)} ${pick}  19: L${f(A.L)} T${f(A.T)}  sum${f(A.L + A.T)} | 21: L${f(B.L)} T${f(B.T)} sum${f(B.L + B.T)}  [${B.per.map(f).join('')}]  ratio ${((B.L + B.T) / (A.L + A.T)).toFixed(3)}  settle ${a.settle.toFixed(2)} / ${b.settle.toFixed(2)}${load === 'J' ? `  tPeak ${a.peakT.toFixed(2)} / ${b.peakT.toFixed(2)}  end19 ${f(a.end.L + a.end.T)} end21 ${f(b.end.L + b.end.T)}` : ''}`);
}
process.exit(0);
