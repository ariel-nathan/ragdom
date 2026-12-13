import './tune.js';
/**
 * Stance-foot horizontal force budget (dev tool, measurement only). Every frame in [--from, --to] s: mode / swing side, the stance foot's
 * slip speed and travel since the window start, its measured normal force N and μ·N needed so far, the total horizontal ground force
 * (in single support = Σ m_i a_i over all parts, all of it through the stance foot after the push), split into the swing leg's share
 * (its parts' m·a) and the rest of the body's, and the controller's feed-forward horizontal force. Components along --axis (x or z).
 *   npx tsx tests/integration/balance2/lattrace.ts --scen push-090-75 --seed 1 [--from 1.0] [--to 1.5] [--axis x]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const from = Number(opt('from', '1.0')), to = Number(opt('to', '1.5')), ax = { x: 0, y: 1, z: 2 }[opt('axis', 'x')] ?? 0;
let k = 0, prevV: Float64Array | null = null, p0: number[] = [NaN, NaN];
let swingParts: number[][] = [[], []];
let sumSw = 0, sumRest = 0, sumFf = 0, n = 0;
const r = await runOfficial(opt('scen', 'push-090-75'), Number(opt('seed', '1')), {
  onStep: (c, ctrl) => {
    k++;
    const s = c.sensors, st = s.states, P = c.rig.partCount, m = c.rig.partMass;
    if (!prevV) {
      prevV = new Float64Array(3 * P);
      swingParts = [0, 1].map((side) => c.rig.partNames.map((nm, i) => (new RegExp(`(thigh|shin|foot|toe)_${side === 0 ? 'l' : 'r'}$`).test(nm) ? i : -1)).filter((i) => i >= 0));
    }
    const dt = s.dt, t = k / 60;
    let fSw = 0, fAll = 0;
    const sw = ctrl ? ctrl.debug.swingSide : -1;
    for (let i = 0; i < P; i++) {
      const v = st[i * 13 + 7 + ax]!;
      const f = m[i]! * (v - prevV[3 * i + ax]!) / dt;
      prevV[3 * i + ax] = v;
      fAll += f;
      if (sw >= 0 && swingParts[sw]!.includes(i)) fSw += f;
    }
    if (t < from || t > to || !ctrl) return;
    const stf = sw === 0 ? s.footR : sw === 1 ? s.footL : null;
    const L = s.footL, R = s.footR;
    const N = stf ? stf.force ?? 0 : (L.force ?? 0) + (R.force ?? 0);
    if (Number.isNaN(p0[0]!)) p0 = [L.position[ax]!, R.position[ax]!];
    const trav = stf ? stf.position[ax]! - p0[sw === 0 ? 1 : 0]! : NaN;
    const ff = ax === 1 ? NaN : ctrl.debug.ffHoriz[ax === 0 ? 0 : 1]!;
    if (sw >= 0) { sumSw += Math.abs(fSw); sumRest += Math.abs(fAll - fSw); sumFf += Math.abs(ff); n++; }
    console.log(`${t.toFixed(3)} m${ctrl.debug.mode} sw${sw} slip ${(stf ? stf.slipSpeed : NaN).toFixed(2)} trav ${trav.toFixed(3)} N ${N.toFixed(0)} | Fh total ${fAll.toFixed(0)} swingLeg ${fSw.toFixed(0)} rest ${(fAll - fSw).toFixed(0)} ff ${ff.toFixed(0)} |Fh|/N ${(N > 1 ? Math.abs(fAll) / N : NaN).toFixed(2)}`);
  },
});
console.log(`single-support means: |swing leg m·a| ${(sumSw / n).toFixed(0)} N, |rest m·a| ${(sumRest / n).toFixed(0)} N, |ff| ${(sumFf / n).toFixed(0)} N over ${n} frames`);
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '');
