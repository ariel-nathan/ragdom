import './tune.js';
/**
 * Give-up evidence per run (dev tool, measurement only): over single-support frames, the largest planner residual reached while it had
 * grown for 3 frames in a row, with the stance foot tilt then, and the frame of the first such residual above --thr; plus the outcome.
 *   npx tsx tests/integration/balance2/restrace.ts --scen push-180-75 --seeds 1,2,3 [--thr 0.8]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const scen = opt('scen', 'push-180-75'), seeds = opt('seeds', '1').split(',').map(Number), thr = Number(opt('thr', '0.8'));
for (const seed of seeds) {
  let k = 0, prev = 0, run = 0, best = 0, bestTilt = 0, first = -1, lift = -1, wMax = 0;
  const r = await runOfficial(scen, seed, {
    onStep: (c, ctrl) => {
      k++;
      if (!ctrl || ctrl.debug.mode === 3) return;
      const d = ctrl.debug;
      if (d.mode === 2) {
        run = d.capResidual > prev + 1e-4 ? run + 1 : 0;
        prev = d.capResidual;
        const st = d.swingSide === 0 ? c.sensors.footR : c.sensors.footL;
        if (run >= 3 && d.capResidual > best) { best = d.capResidual; bestTilt = st.tilt ?? 0; }
        if (run >= 3 && d.capResidual > thr && first < 0) first = k;
        if (run >= 3 && d.capResidual > thr) { const P = c.sensors.states, o = c.rig.pelvis * 13; wMax = Math.max(wMax, Math.hypot(P[o + 10]!, P[o + 12]!)); }
        if (!st.touching && lift < 0 && k > 62) lift = k;
      } else { run = 0; prev = 0; }
    },
  });
  console.log(`${scen} s${seed} maxRes(rising) ${best.toFixed(2)} tilt ${bestTilt.toFixed(3)} first>${thr} @${first} |w|max ${wMax.toFixed(2)} stanceLift@${lift} | ${r.analysis?.outcome} ${r.analysis?.summary ?? ''}`);
}
