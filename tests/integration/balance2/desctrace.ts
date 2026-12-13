import './tune.js';
/**
 * First-swing descent and reach (dev tool, measurement only). For the first swing of a run: the stance sole's normal force as a fraction
 * of the weight (min over the swing after its first 3 frames, and the fraction of frames under 0.5), pelvis height at lift-off and at
 * touchdown, and the reach fraction = |landed − lift-off| / |target − lift-off| against the target at lift-off and the last one.
 *   npx tsx tests/integration/balance2/desctrace.ts --scen push-180-45 --seeds 1,2,3 [--trace]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const scen = opt('scen', 'push-180-45'), seeds = opt('seeds', '1').split(',').map(Number), trace = args.includes('--trace');
const agg = { nMin: 0, low: 0, r0: 0, r1: 0, n: 0, pass: 0, tsw: 0 };
for (const seed of seeds) {
  let k = 0, phase = 0, frames = 0, low = 0, nMin = Infinity, y0 = NaN, yTd = NaN, sw = -1;
  const lift = [0, 0], tgt0 = [0, 0], tgt1 = [0, 0], land = [0, 0];
  const r = await runOfficial(scen, seed, {
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl || phase === 2) return;
      const d = ctrl.debug, s = c.sensors, P = s.states, o = c.rig.pelvis * 13, W = c.rig.totalMass * 9.81;
      if (phase === 0 && d.mode === 2) {
        phase = 1; sw = d.swingSide;
        const f = sw === 0 ? s.footL : s.footR;
        lift[0] = f.position[0]!; lift[1] = f.position[2]!; tgt0[0] = d.swingTarget[0]!; tgt0[1] = d.swingTarget[2]!; y0 = P[o + 1]!;
      } else if (phase === 1) {
        if (d.mode !== 2) {
          phase = 2;
          const f = sw === 0 ? s.footL : s.footR;
          land[0] = f.position[0]!; land[1] = f.position[2]!; yTd = P[o + 1]!;
          return;
        }
        tgt1[0] = d.swingTarget[0]!; tgt1[1] = d.swingTarget[2]!;
        const st = sw === 0 ? s.footR : s.footL, N = (st.force ?? 0) / W;
        frames++;
        if (frames > 3) { nMin = Math.min(nMin, N); if (N < 0.5) low++; }
        if (trace) console.log(`  ${(k / 60).toFixed(3)} N/mg ${N.toFixed(2)} pelvisY ${P[o + 1]!.toFixed(3)} cmd ${d.pelvisCmd[1]!.toFixed(3)} vy ${P[o + 8]!.toFixed(2)}`);
      }
    },
  });
  const dl = Math.hypot(land[0]! - lift[0]!, land[1]! - lift[1]!);
  const r0 = dl / Math.hypot(tgt0[0]! - lift[0]!, tgt0[1]! - lift[1]!), r1 = dl / Math.hypot(tgt1[0]! - lift[0]!, tgt1[1]! - lift[1]!);
  const lowF = low / Math.max(1, frames - 3);
  const fails = r.checks.filter((x) => !x.pass).map((x) => x.name.slice(0, 28)).join('; ');
  console.log(`${scen} s${seed} swing ${(frames / 60).toFixed(3)} s N/mg min ${nMin.toFixed(2)} <0.5 ${(lowF * 100).toFixed(0)}% | pelvis ${y0.toFixed(3)} -> ${yTd.toFixed(3)} | reach ${(r0 * 100).toFixed(0)}% of lift-off target, ${(r1 * 100).toFixed(0)}% of last | ${r.pass ? 'PASS' : 'FAIL'} ${r.analysis?.summary ?? ''} ${fails}`);
  agg.tsw += frames / 60; agg.nMin += nMin; agg.low += lowF; agg.r0 += r0; agg.r1 += r1; agg.n++; if (r.pass) agg.pass++;
}
const n = agg.n;
console.log(`MEAN ${scen} swing ${(agg.tsw / n).toFixed(3)} s N/mg min ${(agg.nMin / n).toFixed(2)} <0.5 ${(agg.low / n * 100).toFixed(0)}% reach ${(agg.r0 / n * 100).toFixed(0)}% / ${(agg.r1 / n * 100).toFixed(0)}% pass ${agg.pass}/${n}`);
