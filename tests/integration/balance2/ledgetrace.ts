import './tune.js';
/**
 * Step-down timing trace (dev tool): per frame in [from, to] the mode, swing phase / duration, the swing foot reference, target and
 * actual height with its lowest corner clearance and its horizontal distance to the target, the pelvis command vs actual height, the
 * descent goal and profile state, and both soles' load.
 *   npx tsx tests/integration/balance2/ledgetrace.ts [--scen ledge] [--seed 1] [--from 55] [--to 110] [--req foot,x,z,dur --reqAt 61]
 * --req issues a fixed recovery step (requestStep recovery) at frame reqAt, e.g. the planner's ledge foothold.
 */
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const from = Number(opt('from', '55')), to = Number(opt('to', '110'));
const f = (x: number, n = 3): string => (Number.isFinite(x) ? x.toFixed(n) : 'nan');
let k = 0;
const req = opt('req', '') ? opt('req', '').split(',').map(Number) : null;
const reqAt = Number(opt('reqAt', '61'));
console.log('frame mode ph dur | swRefY tgtY footY clr dTgt | pelY cmdY | goalSw goalSt descY descV | ldL ldR NL NR (force/mg) | tgt xz foot xz');
await runOfficial(opt('scen', 'ledge'), Number(opt('seed', '1')), {
  onStep: (c, ctrl) => {
    k++;
    if (req && ctrl && k === reqAt) console.log('request', ctrl.requestStep({ foot: req[0]!, x: req[1]!, z: req[2]!, duration: req[3]!, height: 0.05, hold: 0, noShift: true, recovery: true }));
    if (ctrl && ctrl.debug.mode === 3 && ctrl.debug.failReason && !(globalThis as { fr?: boolean }).fr) { (globalThis as { fr?: boolean }).fr = true; console.log("FAIL", k, ctrl.debug.failReason); }
    if (k < from || k > to || !ctrl) return;
    const s = c.sensors, d = ctrl.debug, sw = d.swingSide;
    const ft = sw === 0 ? s.footL : sw === 1 ? s.footR : null;
    let clr = NaN;
    if (ft?.cornerClearance) { clr = Infinity; for (let j = 0; j < 4; j++) clr = Math.min(clr, ft.cornerClearance[j]!); }
    const dT = ft ? Math.hypot(ft.position[0]! - d.swingTarget[0]!, ft.position[2]! - d.swingTarget[2]!) : NaN;
    const pel = s.states[c.rig.pelvis * 13 + 1]!;
    console.log(`${k} ${d.mode} ${f(d.swingPhase, 2)} ${f(d.swingDur, 2)} | ${f(d.swingRef[1]!)} ${f(d.swingTarget[1]!)} ${f(ft ? ft.position[1]! : NaN)} ${f(clr)} ${f(dT)} | ${f(pel)} ${f(d.pelvisCmd[1]!)} | ${f(d.descGoal[0]!)} ${f(d.descGoal[1]!)} ${f(d.descState[0]!)} ${f(d.descState[1]!)} | ${f(s.footL.load, 2)} ${f(s.footR.load, 2)} ${f((s.footL.force ?? 0) / (c.rig.totalMass * 9.81), 2)} ${f((s.footR.force ?? 0) / (c.rig.totalMass * 9.81), 2)} | ${f(d.swingTarget[0]!, 2)},${f(d.swingTarget[2]!, 2)} ${f(ft ? ft.position[0]! : NaN, 2)},${f(ft ? ft.position[2]! : NaN, 2)}`);
  },
});
