import './tune.js';
/**
 * box-quiet trace (dev tool): every 0.1 s the COM / pelvis drift from spawn, per-foot load, force, CoP margin,
 * lowest corner clearance and controller mode, then the failing checks.
 *   npx tsx tests/integration/balance2/boxtrace.ts [--seed 1] [--scen box-quiet]
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const seed = Number(opt('seed', '1'));
let k = 0;
let c0x = NaN, c0z = NaN;
const f3 = (x: number): string => (Number.isFinite(x) ? x.toFixed(3) : 'nan');
const r = await runOfficial(opt('scen', 'box-quiet'), seed, {
  onStep: (c, ctrl) => {
    k++;
    const s = c.sensors;
    const com = s.com;
    if (k === 1) { c0x = com[0]!; c0z = com[2]!; }
    if (k % Number(opt("every", "6")) !== 0 || !ctrl || k / 60 > Number(opt("until", "99"))) return;
    const foot = (f: typeof s.footL): string => {
      let m = Infinity;
      const cc = f.cornerClearance;
      if (cc) for (let j = 0; j < 4; j++) m = Math.min(m, cc[j]!);
      return `t${f.touching ? 1 : 0} ld${f3(f.load)} F${(f.force ?? 0).toFixed(0)} cm${f3(f.copMargin ?? NaN)} mc${f3(m)} v${f3(Math.hypot(f.velocity[0]!, f.velocity[2]!))}`;
    };
    console.log(`${(k / 60).toFixed(2)} m${ctrl.debug.mode} mn${f3(ctrl.debug.marginNow)} mp${f3(ctrl.debug.marginPred)} dCOM ${f3(com[0]! - c0x)},${f3(com[2]! - c0z)} vCOM ${f3(s.comVel[0]!)},${f3(s.comVel[2]!)} | L ${foot(s.footL)} | R ${foot(s.footR)}`);
  },
});
console.log(r.pass ? 'PASS' : 'FAIL', r.checks.filter((x) => !x.pass).map((x) => `${x.name}=${x.value.toFixed(3)}`).join('; '));
