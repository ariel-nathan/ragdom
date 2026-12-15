// @ts-nocheck
// Measured joint angles (deg, anatomical dofs; split pairs as today's joint) for one phase 3 run at given times after the fall layer starts.
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-angles.ts <scenario> [seed] [t0,t1,...] [joints comma list]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
import { measurePose } from '../../src/behaviours/library/falls/fall.js';
import { getJointAngles } from '../../src/behaviours/anatomy.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const times = (process.argv[4] ?? '5,5.5,6,6.5,7').split(',').map(Number);
const joints = (process.argv[5] ?? 'lumbar,thoracic,neck,hip_r,hip_l,knee_r,knee_l,ankle_r,ankle_l,shoulder_l,elbow_l,shoulder_r,elbow_r').split(',');
let s0 = -1, step = 0, pose;
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character;
  if (s0 < 0 && (process.env.ABS || c.behaviours.layers.find((l) => l.behaviour === 'bodyFall'))) s0 = process.env.ABS ? 0 : step;
  if (s0 < 0) return;
  const t = (step - s0) / 60;
  const EV = Number(process.env.EVERY ?? 0);
  if (EV > 0 ? (step - s0) % EV !== 0 || t < times[0] || t > times[times.length - 1] : !times.some((x) => Math.abs(x - t) < 1e-6)) return;
  pose ??= new Float32Array(c.rig.jointCount * 4);
  measurePose(c.rig, c.sensors.states, pose);
  const st = c.sensors.states, h = c.rig.partIndex('head') * 13, f = c.sensors.partForce;
  const out = [t.toFixed(2), 'head y ' + st[h + 1].toFixed(2) + ' vy ' + st[h + 8].toFixed(2) + ' F ' + (f ? f[c.rig.partIndex('head')].toFixed(0) : '')];
  if (process.env.FORCES) { const fs = []; for (let i = 0; i < c.rig.partCount; i++) if (f[i] > 20) fs.push(c.rig.partNames[i] + ':' + f[i].toFixed(0) + '@' + st[i * 13 + 1].toFixed(2)); out.push(fs.join(' ')); }
  for (const j of joints) { const a = getJointAngles(c.rig, pose, j); out.push(j + ' ' + Object.values(a).map((v) => (v * 180 / Math.PI).toFixed(0)).join('/')); }
  console.log(out.join('  '));
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [Number(process.argv[3] ?? 1)] });
