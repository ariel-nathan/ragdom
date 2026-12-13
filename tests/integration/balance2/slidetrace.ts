import './tune.js';
/**
 * Loaded-support slide analysis (dev tool, measurement only). For every loaded stance phase of a run (the judge's definition: touching and
 * load >= 0.5, from slideSettle after its start), at the frame of the largest supporting-corner travel: which foot, the controller mode and
 * swing side, all four corner travels (a pivot keeps one corner planted), the foot's yaw change since the stance start, the stance foot's
 * share of the load, the friction use estimated in single support (|m·a_com,h| / N, no external force after the push) and the stance hip
 * motor torque about the vertical.
 *   npx tsx tests/integration/balance2/slidetrace.ts --scen push-000-75 --seed 3 [--min 0.02]
 */
import { runOfficial } from './official.js';
import { soleCorners, SOLE_CONTACT_TOL, MOTION, LOAD } from '../../../src/harness/scenarios/phase2/index.js';
import { bodyIndex } from '../../../src/harness/metrics.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const scen = opt('scen', 'push-000-75'), seed = Number(opt('seed', '1')), minShow = Number(opt('min', '0.015'));
const sLd: number[][] = [[], []], sPx: number[][] = [[], []], modeA: number[] = [], swA: number[] = [], mu: number[] = [], hipY: number[][] = [[], []], yawA: number[][] = [[], []];
let jt: Float32Array | null = null, hipJ: number[] = [];
const r = await runOfficial(scen, seed, {
  keepRecording: true,
  onStep: (c, ctrl) => {
    const s = c.sensors;
    sLd[0]!.push(s.footL.load); sLd[1]!.push(s.footR.load); sPx[0]!.push(s.footL.position[0]!); sPx[1]!.push(s.footR.position[0]!);
    modeA.push(ctrl ? ctrl.debug.mode : -1); swA.push(ctrl ? ctrl.debug.swingSide : -1);
    const N = s.groundForce ?? 0, m = c.rig.totalMass;
    const single = (s.footL.contact ? 1 : 0) + (s.footR.contact ? 1 : 0) === 1;
    mu.push(single && N > 50 ? (m * Math.hypot(s.comAcc[0]!, s.comAcc[2]!)) / N : NaN);
    yawA[0]!.push(s.footL.yaw ?? NaN); yawA[1]!.push(s.footR.yaw ?? NaN);
    if (!jt) { jt = new Float32Array(c.rig.jointNames.length * 4); hipJ = ['hip_l', 'hip_r'].map((nm) => c.rig.jointNames.indexOf(nm)); }
    const ok = c.readJointTorques ? c.readJointTorques(jt) : false;
    for (let k = 0; k < 2; k++) hipY[k]!.push(ok && hipJ[k]! >= 0 ? jt[4 * hipJ[k]! + 1]! : NaN);
  },
});
const rec = r.recording!;
const tr = { ...(rec.tracks as unknown as Record<string, Float32Array>), ...rec.tracks.extra };
const dt = rec.dt;
for (const foot of ['l', 'r'] as const) {
  const fi = bodyIndex(rec, `foot_${foot}`), k = foot === 'l' ? 0 : 1;
  const touch = tr[foot === 'l' ? 'footTouchL' : 'footTouchR']!, ld = tr[foot === 'l' ? 'footLoadL' : 'footLoadR']!;
  const loaded = (i: number): boolean => i + 1 < rec.steps && touch[i + 1]! > 0.5 && ld[i + 1]! >= LOAD.loaded; // (judge 9107d7d: every sensor track lags the pose by 1 frame)
  let i = 1;
  while (i < rec.steps) {
    if (!(loaded(i) && !loaded(i - 1))) { i++; continue; }
    let j = i;
    while (j < rec.steps && loaded(j)) j++;
    const st = i + Math.round(MOTION.slideSettle / dt);
    if (st < j) {
      const c0 = soleCorners(rec, fi, st)!;
      let worst = 0, wk = st, wc: number[] = [], wrise = 0;
      for (let q = st; q < j; q++) {
        const c = soleCorners(rec, fi, q)!;
        let ymin = Infinity, y0 = Infinity;
        for (let a = 0; a < 4; a++) { ymin = Math.min(ymin, c[a * 3 + 1]!); y0 = Math.min(y0, c0[a * 3 + 1]!); }
        if (ymin > y0 + 0.01) continue; // (judge 33bcee0: sole within 1 cm of where it stood)
        const trav = [0, 1, 2, 3].map((a) => Math.hypot(c[a * 3]! - c0[a * 3]!, c[a * 3 + 2]! - c0[a * 3 + 2]!));
        let best = Infinity;
        for (let a = 0; a < 4; a++) if (c[a * 3 + 1]! <= ymin + SOLE_CONTACT_TOL) best = Math.min(best, trav[a]!);
        if (best > worst) { worst = best; wk = q; wrise = ymin - y0; wc = trav.map((x, a) => (c[a * 3 + 1]! <= ymin + SOLE_CONTACT_TOL ? x : -x)); }
      }
      if (worst >= minShow) {
        let muMax = 0, hipMax = 0;
        for (let q = st; q <= wk; q++) { const u = mu[q]!; if (u === u && u > muMax) muMax = u; const h = Math.abs(hipY[k]![q]!); if (h === h && h > hipMax) hipMax = h; }
        const dyaw = (yawA[k]![wk]! - yawA[k]![st]!) * 180 / Math.PI;
        const modes = new Set<string>();
        for (let q = st; q <= wk; q++) modes.add(`${modeA[q]}${modeA[q] === 2 ? (swA[q] === k ? 'sw' : 'st') : ''}`);
        console.log(`${foot} stance ${(i * dt).toFixed(2)}-${(j * dt).toFixed(2)}s worst ${worst.toFixed(3)} m at ${(wk * dt).toFixed(2)}s modes {${[...modes].join(',')}} `
          + `corners(TL,TR,HR,HL; -=lifted) ${wc.map((x) => x.toFixed(3)).join(',')} yaw ${dyaw.toFixed(1)}deg load ${ld[wk + 1]!.toFixed(2)} rise ${(wrise * 1000).toFixed(0)}mm stanceEnd ${((j - 1 - wk))}fr mu<=${muMax.toFixed(2)} hipY<=${hipMax.toFixed(0)}Nm`);
      }
    }
    i = j;
  }
}
if (process.env.SLDUMP) {
  const [a, b] = process.env.SLDUMP.split(',').map(Number);
  const fi = bodyIndex(rec, 'foot_l');
  for (let q = Math.round(a! / dt); q <= Math.round(b! / dt); q++) {
    const o = (q * rec.bodies.length + fi) * 7;
    const cs = soleCorners(rec, fi, q)!;
    console.log(`${(q * dt).toFixed(3)} rec ldL ${tr.footLoadL![q]!.toFixed(2)} p ${rec.poses[o]!.toFixed(3)},${rec.poses[o + 1]!.toFixed(3)},${rec.poses[o + 2]!.toFixed(3)} TR ${cs[3]!.toFixed(3)},${cs[4]!.toFixed(3)},${cs[5]!.toFixed(3)} | onStep[${q}] ldL ${sLd[0]![q]!.toFixed(2)} px ${sPx[0]![q]!.toFixed(3)} mode ${modeA[q]}`);
  }
}
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '', '| slide p95', r.analysis?.motion.supportSlideP95.toFixed(3));
