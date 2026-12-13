import './tune.js';
/**
 * Hit response table (dev tool, measurement only): per struck part and impulse, over directions and seeds, the peak chest and pelvis
 * tilt change from before the hit (deg), the peak capture-point excursion from the support centre (m), the lowest stability margin (m),
 * steps (contact-counted) and the outcome.
 *   npx tsx tests/integration/balance2/hittable.ts [--seeds 1,2] [--dirs 000,090,180,270] [--parts chest,upperarm_l,head,pelvis,thigh_l]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const seeds = opt('seeds', '1,2').split(',').map(Number);
const dirs = opt('dirs', '000,090,180,270').split(',');
const parts = opt('parts', 'chest,upperarm_l,head,pelvis,thigh_l').split(',');
const tilt = (st: Float32Array | Float64Array, o: number): number => {
  const qx = st[o]!, qz = st[o + 2]!;
  // angle of the body's up axis from vertical: cos = 1 − 2(qx² + qz²)
  return Math.acos(Math.min(1, Math.max(-1, 1 - 2 * (qx * qx + qz * qz)))) * 180 / Math.PI;
};
console.log('part        J   chest°  pelvis°  CPexc(m)  minMargin  steps  rec/n');
for (const part of parts) {
  for (const J of [30, 60]) {
    let ch = 0, pe = 0, cp = 0, mm = 0, st = 0, rec = 0, n = 0;
    for (const d of dirs) {
      for (const seed of seeds) {
        const scen = part === 'chest' ? `push-${d}-${J}` : `hit-${part}-${d}-${J}`;
        let ch0 = NaN, pe0 = NaN, chMax = 0, peMax = 0, cpMax = 0, mMin = Infinity, k = 0;
        const r = await runOfficial(scen, seed, {
          onStep: (c) => {
            k++;
            const s = c.sensors, S = 13, sts = s.states;
            const tc = tilt(sts, c.rig.chest * S + 3), tp = tilt(sts, c.rig.pelvis * S + 3);
            if (k === 59) { ch0 = tc; pe0 = tp; }
            if (k < 60 || k > 60 + 240) return;
            chMax = Math.max(chMax, Math.abs(tc - ch0)); peMax = Math.max(peMax, Math.abs(tp - pe0));
            const sc = s.supportCenter, x = s.capturePoint;
            if (s.supportCount > 0) cpMax = Math.max(cpMax, Math.hypot(x[0]! - sc[0]!, x[2]! - sc[2]!));
            if (Number.isFinite(s.stabilityMargin)) mMin = Math.min(mMin, s.stabilityMargin);
          },
        });
        ch += chMax; pe += peMax; cp += cpMax; mm += mMin; st += r.analysis?.stepsContacts ?? 0; rec += r.analysis?.recovered ? 1 : 0; n++;
      }
    }
    console.log(`${part.padEnd(11)} ${String(J).padStart(2)}  ${(ch / n).toFixed(1).padStart(6)}  ${(pe / n).toFixed(1).padStart(7)}  ${(cp / n).toFixed(3).padStart(8)}  ${(mm / n).toFixed(3).padStart(9)}  ${(st / n).toFixed(1).padStart(5)}  ${rec}/${n}`);
  }
}
