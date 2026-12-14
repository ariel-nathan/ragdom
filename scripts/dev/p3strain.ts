// @ts-nocheck
// Strained-pose probe: run a phase 3 scenario and, at the end of the run, measure every joint's raw angles against its limits
// (hinge [min, max]; swing-twist s1 / s2 / twist boxes). Prints one JSON line per seed: the fall phase at the end, the time
// since REST was reached, and every joint axis within NEAR deg (default 10) of a limit, with its margin and which side
// (lo / hi). Also the injured knee trace from REST on when the scenario has one (WOUND drift context).
// phys: the joints within 1 / 3 / 10 deg of a physics limit (the ease.ts model: hinges flexion side only, no clavicles).
// Usage: NEAR=10 P3_FALL='{...}' npx tsx scripts/dev/p3strain.ts <scenario> [seeds=1-10]
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS } from '../../src/harness/scenarios/phase3/index.js';
import { measureJoint } from '../../src/behaviours/library/falls/fall.js';
import { rigCache } from '../../src/behaviours/rigCache.js';
import { readRawArr } from '../../src/behaviours/poseKernels.js';
import { createWorld } from '../../src/world/index.js';
import { easeModes, easePose } from '../../src/behaviours/library/falls/ease.js';
import { measurePose } from '../../src/behaviours/library/falls/fall.js';
const base = PHASE3_SCENARIOS.find((s) => s.name === process.argv[2]);
if (!base) throw new Error('unknown scenario ' + process.argv[2]);
const sa = (process.argv[3] ?? '1-10').split('-').map(Number), seeds = [];
for (let s = sa[0]; s <= (sa[1] ?? sa[0]); s++) seeds.push(s);
const NEAR = Number(process.env.NEAR ?? 10);
const D = 180 / Math.PI;
const q = new Float64Array(4), raw = new Float64Array(3);
for (const seed of seeds) {
  let step = 0, tRest = -1, lastB = null, out = null;
  const sc = { ...base, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const c = ctx.character, rig = c.rig, st = c.sensors.states;
    const fl = c.behaviours.layers.find((l) => l.behaviour === 'bodyFall' && l.status === 'running'); if (fl) lastB = fl.impl;
    if (lastB && tRest < 0 && lastB.debug.phase === 4) tRest = step / 60;
    if (step !== Math.round(base.duration * 60)) return;
    const cc = rigCache(rig), near = [];
    for (let j = 0; j < rig.jointCount; j++) {
      measureJoint(rig, st, j, q, 0);
      readRawArr(cc, j, q, 0, raw);
      const n = cc.kind[j] === 0 ? 1 : 3;
      for (let a = 0; a < n; a++) {
        const lo = cc.lim[6 * j + 2 * a], hi = cc.lim[6 * j + 2 * a + 1];
        if (!(hi > lo)) continue;
        const ml = (raw[a] - lo) * D, mh = (hi - raw[a]) * D;
        const m = Math.min(ml, mh);
        if (m < NEAR) near.push({ j: rig.jointNames[j] + (n > 1 ? ['.s1', '.s2', '.tw'][a] : ''), m: +m.toFixed(1), side: ml < mh ? 'lo' : 'hi', deg: +(raw[a] * D).toFixed(0), range: [+(lo * D).toFixed(0), +(hi * D).toFixed(0)] });
      }
    }
    // physics-limit model (ease.ts): joints a limit-margin ease of M deg would move, for M = 1, 3, 10
    const modes = easeModes(rig), P = new Float32Array(4 * rig.jointCount), E = new Float32Array(P.length), mv = new Uint8Array(rig.jointCount), phys = {};
    measurePose(rig, st, P);
    for (const M of [1, 3, 10]) { easePose(rig, modes, M * Math.PI / 180, P, E, mv); phys[M] = rig.jointNames.filter((_, j) => mv[j] === 1); }
    out = { scenario: base.name, seed, phys, phase: lastB?.debug.phase ?? -1, restFor: tRest < 0 ? -1 : +(base.duration - tRest).toFixed(2), near };
  } };
  await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  console.log(JSON.stringify(out));
}
