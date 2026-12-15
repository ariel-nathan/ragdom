import './tune.js';
/**
 * Mode timeline of one official scenario (dev tool, measurement only): one line per mode / contact change with the capture point,
 * COM, feet and swing target. Compare solver settings with RAGDOM_BACKEND.
 *   npx tsx tests/integration/balance2/modetrace.ts --scen push-090-75 --seed 4
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const f3 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : 'nan');
let k = 0, last = '';
const r = await runOfficial(opt('scen', 'push-090-75'), Number(opt('seed', '1')), {
  onStep(c, ctrl) {
    k++;
    if (!ctrl) return;
    const d = ctrl.debug, s = c.sensors;
    const key = `m${d.mode} sw${d.swingSide} c${s.footL.contact ? 1 : 0}${s.footR.contact ? 1 : 0}`;
    if (key === last) return;
    last = key;
    console.log(`${(k / 60).toFixed(2)} ${key} xi ${f3(d.xi[0]!)},${f3(d.xi[1]!)} com ${f3(s.com[0]!)},${f3(s.com[2]!)} v ${f3(s.comVel[0]!)},${f3(s.comVel[2]!)} L ${f3(s.footL.position[0]!)},${f3(s.footL.position[2]!)} R ${f3(s.footR.position[0]!)},${f3(s.footR.position[2]!)} tgt ${f3(d.swingTarget[0]!)},${f3(d.swingTarget[2]!)} steps ${d.totalSteps} ${d.failReason}`);
  },
});
console.log(r.pass, r.analysis?.summary);
for (const ch of r.checks) if (!ch.pass) console.log('  FAIL', ch.name, ch.value);
