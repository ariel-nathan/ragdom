// @ts-nocheck
// Knockout probe: run a phase 3 scenario and drop consciousness to 0 (startFall(c, { consciousness: 0 }), the director's
// live update) at a trigger, then measure the slump: time to rest, residual motion (jitter) at the end, the final posture
// and the largest commanded spring drive after the knockout.
// Triggers (KO env): 'start' (with the fall start), 't:<s>' (s after the fall start), 'dc:<n>' (descent stage >= n:
// 2 hands, 3 seated/knees), 'rest' (fall phase REST reached) - each + KD seconds (default 0).
// Usage: KO=dc:3 KD=0.5 DUR=20 P3_FALL='{...}' npx tsx scripts/dev/p3ko.ts <scenario> [seeds=1-10] [--trace n]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';
import { measureJoint } from '../../src/behaviours/library/falls/fall.js';
import { createWorld } from '../../src/world/index.js';
import { limp } from '../../src/behaviours/library/limp.js';
const KOMODE = process.env.KOMODE ?? 'fall'; // fall: startFall consciousness 0; limp: the limp library layer at priority 100 instead
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
if (!base) throw new Error('unknown scenario ' + process.argv[2]);
const sa = (process.argv[3] ?? '1-10').split('-').map(Number), seeds = [];
for (let s = sa[0]; s <= (sa[1] ?? sa[0]); s++) seeds.push(s);
const traceN = process.argv.includes('--trace') ? Number(process.argv[process.argv.indexOf('--trace') + 1]) : 0;
const KO = process.env.KO ?? 'start', KD = Number(process.env.KD ?? 0);
const VREST = Number(process.env.VREST ?? 0.05), WREST = Number(process.env.WREST ?? 0.5), HOLD = Number(process.env.HOLD ?? 1);
const q = new Float64Array(4);
const ang = (o) => (2 * Math.atan2(Math.hypot(o[0], o[1], o[2]), Math.abs(o[3])) * 180) / Math.PI;
const rows = [];
for (const seed of seeds) {
  let step = 0, s0 = -1, tTrig = -1, tKO = -1, restStart = -1, tRest = -1, maxDrive = 0, maxTone = 0, endV = 0, endW = 0, endN = 0, rmsW = 0, peakAfter = 0;
  let fin = null, lastB = null; const pw = new Float64Array(64);
  const dur = Number(process.env.DUR ?? base.duration);
  const sc = { ...base, duration: dur, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const c = ctx.character, s = c.sensors, rig = c.rig, st = s.states, P = rig.partCount;
    const fl = c.behaviours.layers.find((l) => l.behaviour === 'bodyFall' && l.status === 'running'); if (fl) lastB = fl.impl;
    const lp = KOMODE === 'limp' ? null : c.behaviours.layers.find((l) => l.behaviour === 'limp');
    if (s0 < 0 && (fl || lp)) s0 = step;
    if (s0 < 0) return;
    const t = (step - s0) / 60, b = fl?.impl ?? lastB;
    if (tTrig < 0) {
      const hit = KO === 'start' ? true : KO.startsWith('t:') ? t >= Number(KO.slice(2)) : KO.startsWith('dc:') ? (b && b.dc >= Number(KO.slice(3))) : KO === 'rest' ? (b && b.debug.phase === 4) : false;
      if (hit) tTrig = t;
    }
    if (tTrig >= 0 && tKO < 0 && t >= tTrig + KD) { tKO = t; if (!lp) { if (KOMODE === 'limp') { for (const l of c.behaviours.layers) if (l.priority >= 0 && l.status === 'running') l.stop(0); c.behaviours.start(limp, {}, { fadeIn: 0, priority: 100 }); } else startFall(c, { consciousness: 0 }); } }
    if (tKO < 0) return;
    // motion after the knockout (from 0.1 s on: the step that applies it)
    let mv = 0, mw = 0;
    for (let p = 0; p < P; p++) {
      const o = p * 13;
      mv = Math.max(mv, Math.hypot(st[o + 7], st[o + 8], st[o + 9]));
      mw = Math.max(mw, Math.hypot(st[o + 10], st[o + 11], st[o + 12]));
    }
    const cf = c.control;
    if (t > tKO + 0.1) {
      for (let j = 0; j < rig.jointCount; j++) {
        maxTone = Math.max(maxTone, cf.tone[j] * cf.toneScale[j] * (cf.poseWeight[j] > 0 ? 1 : 0));
        measureJoint(rig, st, j, q, 0);
        const o = 4 * j, d = Math.abs(q[0] * cf.pose[o] + q[1] * cf.pose[o + 1] + q[2] * cf.pose[o + 2] + q[3] * cf.pose[o + 3]);
        const err = 2 * Math.acos(Math.min(1, d));
        maxDrive = Math.max(maxDrive, rig.jointStiffness[j] * cf.tone[j] * cf.toneScale[j] * err);
      }
    }
    if (mv < VREST && mw < WREST) { if (restStart < 0) restStart = t; if (tRest < 0 && t - restStart >= HOLD) tRest = restStart - tKO; }
    else restStart = -1;
    if (t > tKO + 1) peakAfter = Math.max(peakAfter, mw);
    if (step > dur * 60 - 90) { endV = Math.max(endV, mv); endW = Math.max(endW, mw); rmsW += mw * mw; endN++; for (let p = 0; p < P; p++) { const o = p * 13; pw[p] = Math.max(pw[p], Math.hypot(st[o + 10], st[o + 11], st[o + 12])); } }
    if (traceN && (step - s0) % traceN === 0) {
      const y = (n) => st[rig.partIndex(n) * 13 + 1].toFixed(2);
      console.log(seed, t.toFixed(2), 'ph', b?.debug.phase, 'dc', b?.dc, 'pel', y('pelvis'), 'head', y('head'), 'mv', mv.toFixed(2), 'mw', mw.toFixed(2), 'top', (() => { let bi = 0, bv = 0, bw = 0, wi = 0; for (let p = 0; p < P; p++) { const o = p * 13, v = Math.hypot(st[o + 7], st[o + 8], st[o + 9]), w = Math.hypot(st[o + 10], st[o + 11], st[o + 12]); if (v > bv) { bv = v; bi = p; } if (w > bw) { bw = w; wi = p; } } return rig.partNames[bi] + '/' + rig.partNames[wi]; })(), 'hand', (s.partForce[rig.partIndex('hand_l')] | 0) + '/' + (s.partForce[rig.partIndex('hand_r')] | 0));
    }
    if (step === Math.round(dur * 60) - 1) {
      const y = (n) => st[rig.partIndex(n) * 13 + 1];
      const elb = (n) => { measureJoint(rig, st, rig.jointIndex(n), q, 0); return ang(q); };
      const f = s.partForce;
      fin = { pel: y('pelvis'), head: y('head'), chest: y('spine_upper'), elbL: elb('elbow_l'), elbR: elb('elbow_r'), kneeL: elb('knee_l'), kneeR: elb('knee_r'),
        wpart: [...pw.slice(0, P)].map((v, i) => [rig.partNames[i], v]).sort((a, b) => b[1] - a[1]).slice(0, 3).map(([n, v]) => n + ':' + v.toFixed(2)).join(' '), handF: f[rig.partIndex('hand_l')] + f[rig.partIndex('forearm_l')] + f[rig.partIndex('hand_r')] + f[rig.partIndex('forearm_r')] };
    }
  } };
  await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  rows.push({ seed, tKO, tRest, endV, endW, rmsW: Math.sqrt(rmsW / Math.max(1, endN)), peakAfter, maxDrive, maxTone, ...fin });
}
const f2 = (v, n = 2) => (v === undefined || v === null || v < -0.5 ? '  -  ' : v.toFixed(n));
console.log(`${base.name} KO=${KO}+${KD}s rest: |v|<${VREST} |w|<${WREST} for ${HOLD}s`);
console.log('seed  tKO   tRest  endV  endW  pkW>1s maxDrv maxTone pel   head  chest elbL elbR kneeL kneeR handF');
for (const r of rows) console.log(String(r.seed).padStart(4), f2(r.tKO).padStart(5), f2(r.tRest).padStart(6), f2(r.endV, 3), f2(r.endW, 3), f2(r.peakAfter).padStart(6), f2(r.maxDrive, 1).padStart(6), f2(r.maxTone, 3).padStart(6),
  f2(r.pel), f2(r.head), f2(r.chest), f2(r.elbL, 0).padStart(4), f2(r.elbR, 0).padStart(4), f2(r.kneeL, 0).padStart(5), f2(r.kneeR, 0).padStart(5), f2(r.handF, 0).padStart(5), r.wpart);
const ok = rows.filter((r) => r.tRest >= 0);
console.log(`at rest: ${ok.length}/${rows.length}; tRest max ${f2(Math.max(...ok.map((r) => r.tRest)))} s; endW max ${f2(Math.max(...rows.map((r) => r.endW)), 3)}`);
