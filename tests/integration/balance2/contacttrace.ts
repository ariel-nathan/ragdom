import './tune.js';
/**
 * Early-run trace of one official scenario (dev tool, measurement only): mode, capture point vs reference, COP command, foot
 * contacts, sole tilt and corner clearances. Run with RAGDOM_BACKEND to compare solver settings:
 *   RAGDOM_BACKEND='{"penetrationSlop":0.0005}' npx tsx tests/integration/balance2/contacttrace.ts --scen rough-quiet --seed 1 --t1 2
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const t1 = Number(opt('t1', '2')), every = Number(opt('every', '3'));
let k = 0;
const f3 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : ' nan ');
const r = await runOfficial(opt('scen', 'rough-quiet'), Number(opt('seed', '1')), {
  onStep(c, ctrl) {
    const t = ++k / 60;
    if (t > t1 || k % every || !ctrl) return;
    const d = ctrl.debug, s = c.sensors;
    const cc = (f: typeof s.footL): string => (f.cornerClearance ? Array.from(f.cornerClearance).map((x) => (1000 * x).toFixed(1)).join('/') : '-');
    console.log(`${t.toFixed(2)} m${d.mode} xi ${f3(d.xi[0]!)},${f3(d.xi[1]!)} ref ${f3(d.xiRef[0]!)},${f3(d.xiRef[1]!)} cop ${f3(d.copDes[0]!)},${f3(d.copDes[1]!)} copI ${f3(d.copI[0]!)},${f3(d.copI[1]!)} ` +
      `c${s.footL.contact ? 1 : 0}${s.footR.contact ? 1 : 0} ld ${f3(s.footL.load)} tilt ${f3(s.footL.tilt)}/${f3(s.footR.tilt)} ccL ${cc(s.footL)} ccR ${cc(s.footR)} sp ${f3(Math.hypot(s.comVel[0]!, s.comVel[2]!))}`);
  },
});
console.log(r.pass, r.analysis?.summary);
for (const ch of r.checks) if (!ch.pass) console.log('  FAIL', ch.name, ch.value);
