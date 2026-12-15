// @ts-nocheck
// Frame trace of one phase 3 or free-fall run: events, layer list, heights, per-body up-axis lean (x = toward the left), spine tones.
// Usage: [RAGDOM_SPINE=4] npx tsx scripts/dev/body-trace.ts <scenario> [seed] [t0] [t1] [every]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS, analyseFall, phase3HeightAt } from '../../src/harness/scenarios/phase3/index.js';
import { FREEFALL_SCENARIOS } from '../../src/harness/scenarios/freefall/index.js';
import { createWorld } from '../../src/world/index.js';
const base = [...PHASE3_SCENARIOS, ...FREEFALL_SCENARIOS].find((s) => s.name === process.argv[2]);
const seed = Number(process.argv[3] ?? 1), t0 = Number(process.argv[4] ?? 0.95), t1 = Number(process.argv[5] ?? 3), every = Number(process.argv[6] ?? 3);
let step = 0;
const upx = (st, i) => { const o = i * 13 + 3, x = st[o], y = st[o + 1], z = st[o + 2], w = st[o + 3]; return [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)]; };
const sc = { ...base, onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, t = step / 60, ev = c.behaviours.events;
  const evs = ev.filter((e) => e.type !== 'footContact').map((e) => e.type + (e.data?.reason ? ':' + e.data.reason : '')).join(',');
  if (t < t0 || t > t1) return;
  if (step % every !== 0 && !evs) return;
  const st = c.sensors.states, r = c.rig, f = c.sensors.partForce;
  const names = ['pelvis', ...(r.partIndex('spine_lumbar') >= 0 ? ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'] : ['spine_lower', 'spine_upper']), 'neck', 'head'];
  const lean = names.map((n) => { const u = upx(st, r.partIndex(n)); return n.replace('spine_', 's').slice(0, 6) + ' ' + (Math.atan2(u[0], u[1]) * 57.3).toFixed(0) + '/' + (Math.atan2(u[2], u[1]) * 57.3).toFixed(0); }).join(' ');
  const h = r.partIndex('head') * 13, p = r.pelvis * 13;
  const lay = c.behaviours.layers.map((l) => l.behaviour).join('+');
  const tl = r.jointIndex('thoracic'), ll = r.jointIndex('lumbar');
  const fs = []; for (let i = 0; i < r.partCount; i++) if (f[i] > 30 && !/foot/.test(r.partNames[i])) fs.push(r.partNames[i] + ':' + f[i].toFixed(0));
  console.log(t.toFixed(3), 'hy', st[h + 1].toFixed(2), 'hvy', st[h + 8].toFixed(1), 'py', st[p + 1].toFixed(2), 'tilt', (c.sensors.tilt * 57.3).toFixed(0), '|', lean, '| tone l/t', (c.control.tone[ll] * c.control.toneScale[ll]).toFixed(2), (c.control.tone[tl] * c.control.toneScale[tl]).toFixed(2), '|', lay, evs ? '| EV ' + evs : '', fs.length ? '| F ' + fs.join(' ') : '');
} };
const rs = await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
const a = { headImpulse: 0 };
console.log('pass', rs[0].checks.every((c) => c.pass), 'headJ', a.headImpulse.toFixed(1), rs[0].checks.filter((c) => !c.pass).map((c) => c.name).join('; '));
