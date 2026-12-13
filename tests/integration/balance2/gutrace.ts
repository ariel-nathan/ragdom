import './tune.js';
/**
 * Give-up timing (dev tool, measurement only): per frame from --from, mode, capture-point margin now / predicted, each foot's touch,
 * tilt and tilt rate, pelvis pitch rate, and the frame each foot first leaves and balanceLost.
 *   npx tsx tests/integration/balance2/gutrace.ts --scen push-180-100 --seed 1 [--from 1.0] [--to 1.9]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const from = Number(opt('from', '1.0')), to = Number(opt('to', '1.9'));
let k = 0;
const pt = [0, 0];
const r = await runOfficial(opt('scen', 'push-180-100'), Number(opt('seed', '1')), {
  onStep: (c, ctrl) => {
    k++;
    const t = k / 60;
    if (!ctrl || t < from || t > to) return;
    const s = c.sensors, d = ctrl.debug, P = s.states, o = c.rig.pelvis * 13;
    const ft = [s.footL, s.footR].map((f, i) => {
      const tl = f.tilt ?? 0, rate = (tl - pt[i]!) * 60; pt[i] = tl;
      return `${i ? 'R' : 'L'} t${f.touching ? 1 : 0} ld${(f.load ?? 0).toFixed(2)} tilt ${tl.toFixed(3)} dtilt ${rate.toFixed(2)}`;
    });
    console.log(`${k} ${t.toFixed(3)} m${d.mode} sw${d.swingSide} mn ${d.marginNow.toFixed(3)} mp ${d.marginPred.toFixed(3)} | ${ft.join(' | ')} | w ${P[o + 10]!.toFixed(2)},${P[o + 11]!.toFixed(2)},${P[o + 12]!.toFixed(2)} xi-com ${(d.xi[0]! - P[o]!).toFixed(2)},${(d.xi[1]! - P[o + 2]!).toFixed(2)} nc ${d.notCapturable} res ${d.capResidual.toFixed(2)} ncC ${d.ncConfirmed} fail ${d.failReason}`);
  },
});
console.log(r.pass ? 'PASS' : 'FAIL', r.analysis?.summary ?? '', r.checks.filter((x) => !x.pass).map((x) => x.name).join('; '));
