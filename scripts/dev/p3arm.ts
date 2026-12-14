// @ts-nocheck
// Planted-arm trace of the side-sit descent: per n steps after the fall layer starts, pelvis / head / shoulder heights, head
// vertical speed, both elbows' measured flexion and commanded flexion, tone and damping, hand+forearm and upper-arm loads,
// stage progress (s2, forearm lean, s3) and the arm-yield level.
// Usage: DUR=12 T0=4 T1=9 P3_FALL='{...}' npx tsx scripts/dev/p3arm.ts <scenario> [seed] [every n steps]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { measureJoint } from '../../src/behaviours/library/falls/fall.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const every = Number(process.argv[4] ?? 6);
const T0 = Number(process.env.T0 ?? 0), T1 = Number(process.env.T1 ?? 99);
let s0 = -1, step = 0;
const q = new Float64Array(4);
const ang = (o) => (2 * Math.atan2(Math.hypot(o[0], o[1], o[2]), Math.abs(o[3])) * 180) / Math.PI;
const sc = { ...base, duration: Number(process.env.DUR ?? base.duration), onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, s = c.sensors, rig = c.rig, st = s.states, f = s.partForce;
  const fl = c.behaviours.layers.find((l) => l.behaviour === 'bodyFall');
  if (s0 < 0 && fl) s0 = step;
  if (s0 < 0) return;
  const t = (step - s0) / 60;
  if (t < T0 || t > T1 || (step - s0) % every) return;
  const b = fl.impl, y = (n) => st[rig.partIndex(n) * 13 + 1].toFixed(2);
  const elb = (side) => { const j = rig.jointIndex('elbow_' + side); measureJoint(rig, st, j, q, 0); const m = ang(q); const o = 4 * j, cp = c.control.pose; const tg = ang([cp[o], cp[o + 1], cp[o + 2], cp[o + 3]]); return `${m.toFixed(0)}/${tg.toFixed(0)} k${c.control.tone[j].toFixed(2)} z${c.control.dampingRatio[j].toFixed(1)}`; };
  const ld = (side) => (f[rig.partIndex('hand_' + side)] + f[rig.partIndex('forearm_' + side)]).toFixed(0) + '/' + f[rig.partIndex('upperarm_' + side)].toFixed(0);
  const ev = c.behaviours.events.filter((e) => /descent|impact|settl/.test(e.type)).map((e) => e.type + (e.data?.stage ? ':' + e.data.stage : '') + (e.data?.part ? ':' + e.data.part : '')).join(',');
  console.log(t.toFixed(2), 'dc', b.dc, 'pel', y('pelvis'), 'head', y('head'), 'hv', st[rig.partIndex('head') * 13 + 8].toFixed(2), 'shL', y('upperarm_l'), 'shR', y('upperarm_r'),
    'elbL', elb('l'), 'elbR', elb('r'), 'ldL', ld('l'), 'ldR', ld('r'), 's2', b.dcS2.toFixed(2), 'fa', b.dcFa.toFixed(2), 's3', b.dcS3.toFixed(2), 'yA', (b.armYield ?? 0).toFixed(2), 'ph', b.debug.phase, ev);
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [Number(process.argv[3] ?? 1)] });
