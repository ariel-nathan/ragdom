import './tune.js';
/**
 * Load-split loop response (dev tool): quiet standing, at --at s the commanded share of the right foot is stepped by --bias
 * (splitBias); prints per frame the commanded and measured right-foot share, the leg length offsets, and the rise time (10-90 %),
 * overshoot and final error of the measured share.
 *   npx tsx tests/integration/balance2/splitstep.ts [--scen stand-quiet-30s] [--at 2] [--bias 0.2] [--frames 60]
 */
import { BALANCE_B_TUNING } from '../../../src/behaviours/library/balance2/controller.js';
import { runOfficial } from './official.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const at = Number(opt('at', '2')), bias = Number(opt('bias', '0.2')), NF = Number(opt('frames', '60'));
let k = 0, k0 = -1;
const cmd: number[] = [], meas: number[] = [], rows: string[] = [];
const T = BALANCE_B_TUNING as unknown as Record<string, number>;
const keep = T.splitBias!;
await runOfficial(opt('scen', 'stand-quiet-30s'), 1, {
  onStep: (c, ctrl) => {
    if (!ctrl) return;
    k++;
    const t = k / 60;
    if (k0 < 0 && t >= at) { k0 = k; T.splitBias = bias; }
    if (k0 < 0 && k < at * 60 - 10) return;
    if (k0 > 0 && k - k0 > NF) return;
    const d = ctrl.debug as unknown as { split: Float64Array };
    const lr = c.sensors.footR.load ?? NaN;
    if (k0 > 0) { cmd.push(d.split[1]!); meas.push(lr); }
    rows.push(`${k0 > 0 ? k - k0 : k - at * 60} cmdR ${d.split[1]!.toFixed(3)} measR ${lr.toFixed(3)} offL ${(d.split[2]! * 1000).toFixed(1)}mm offR ${(d.split[3]! * 1000).toFixed(1)}mm`);
  },
});
T.splitBias = keep;
const m0 = meas[0]!, target = cmd[cmd.length - 1]!, span = target - m0;
const i10 = meas.findIndex((x) => (x - m0) / span >= 0.1), i90 = meas.findIndex((x) => (x - m0) / span >= 0.9);
const peak = span > 0 ? Math.max(...meas) : Math.min(...meas);
console.log(rows.join('\n'));
console.log(`step ${m0.toFixed(3)} -> cmd ${target.toFixed(3)}: rise10-90 ${i10 >= 0 && i90 >= 0 ? ((i90 - i10) / 60).toFixed(3) + ' s' : 'n/a'} overshoot ${(((peak - target) / span) * 100).toFixed(0)}% final err ${(meas[meas.length - 1]! - target).toFixed(3)}`);
