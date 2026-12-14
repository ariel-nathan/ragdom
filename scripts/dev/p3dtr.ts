// @ts-nocheck
// Per-step descent trace: pelvis/COM/capture point, foot/hand loads, stage progress, feedback, lean, hand and head positions.
// Usage: DUR=9 H=<steps after the fall layer starts> P3_FALL='{...}' npx tsx scripts/dev/p3dtr.ts <scenario> [seed] [every n steps]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
const every = Number(process.argv[4] ?? 3);
let s0 = -1, step = 0;
const f2 = (a, i) => a[i].toFixed(2);
const sc = { ...base, duration: Number(process.env.DUR ?? base.duration), onAfterStep(ctx) {
  base.onAfterStep?.(ctx); step++;
  const c = ctx.character, s = c.sensors;
  const fl = c.behaviours.layers.find((l) => l.behaviour === 'bodyFall');
  if (s0 < 0 && fl) s0 = step;
  if (s0 < 0 && step % 30) return;
  if (s0 >= 0 && ((step - s0) % every || step - s0 > Number(process.env.H ?? 600))) return;
  const st = s.states, P = c.rig.pelvis * 13;
  const fL = c.rig.partIndex('foot_l') * 13, fR = c.rig.partIndex('foot_r') * 13;
  const ff = s.partForce, pf = (n) => ff[c.rig.partIndex(n)].toFixed(0);
  const b = fl?.impl; const dbg = b ? ['dc', b.dc, 's1', b.dcS1.toFixed(2), 's2', b.dcS2.toFixed(2), 'fbA', b.fbAnk.toFixed(0), 'fbH', b.fbHip.toFixed(0), 'arm', b.armK.toFixed(2), 'lean', b.dcLean.toFixed(2), 'sup', b.dcSupported, 'side', b.sideSign(), 'handY', st[c.rig.partIndex('hand_l')*13+1].toFixed(2), 'fa', (b.dcFa??0).toFixed(2), 'headY', st[c.rig.partIndex('head')*13+1].toFixed(2), 'headXZ', (st[c.rig.partIndex('head')*13]-st[P]).toFixed(2), (st[c.rig.partIndex('head')*13+2]-st[P+2]).toFixed(2), 'pelXZ', st[P].toFixed(2), st[P+2].toFixed(2), 'hLxz', st[c.rig.partIndex('hand_l')*13].toFixed(2), st[c.rig.partIndex('hand_l')*13+2].toFixed(2), 'hRxyz', (st[c.rig.partIndex('hand_r')*13]-st[P]).toFixed(2), st[c.rig.partIndex('hand_r')*13+1].toFixed(2), (st[c.rig.partIndex('hand_r')*13+2]-st[P+2]).toFixed(2), 'mask', b.armMask[0], b.armMask[1], b.rOn[0], b.rOn[1], 's3', b.dcS3.toFixed(2), 'elb', ff[c.rig.partIndex('upperarm_l')].toFixed(0), 'fbAbd', b.fbAbd.toFixed(0), 'fA', ff[c.rig.partIndex('forearm_l')].toFixed(0), 'hAf', b.hAf.toFixed(0), 'stall', (b.sitStall ?? -1).toFixed(2), 'vy', st[P+8].toFixed(3)].join(' ') : '';
  console.log(((step - (s0 < 0 ? step : s0)) / 60).toFixed(2), 'pelY', st[P + 1].toFixed(3), 'com', f2(s.com, 0), f2(s.com, 2), 'cp', f2(s.capturePoint, 0), f2(s.capturePoint, 2), 'sup', s.supportCount, f2(s.supportCenter, 0), f2(s.supportCenter, 2), 'fL', st[fL].toFixed(2), st[fL + 2].toFixed(2), pf('foot_l'), 'fR', st[fR].toFixed(2), st[fR + 2].toFixed(2), pf('foot_r'), 'shin', pf('shin_l'), pf('shin_r'), 'hand', pf('hand_l'), pf('hand_r'), dbg,
    c.behaviours.events.filter((e) => /descent|fall|balance/.test(e.type)).map((e) => e.type + JSON.stringify(e.data ?? {}).slice(0, 60)).join(','));
} };
await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [Number(process.argv[3] ?? 1)] });
