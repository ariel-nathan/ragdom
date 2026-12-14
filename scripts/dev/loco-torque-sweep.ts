/**
 * Dev, MEASUREMENT ONLY: survival (s, up to 30) per stair rung and torque-limit override, pure physics, recover off;
 * plus peak requested feed-forward and applied PD torque (N·m) per joint kind.
 *   tsx scripts/dev/loco-torque-sweep.ts [--joint ankle|hip] [--limits 120,150,180,220] [--seeds 1,2,3] [--rungs 0.8,1.0,1.2,1.4]
 */
import { LOCO_SCENARIOS, runLocomotion, COLS } from '../../src/harness/scenarios/locomotion/index.js';
const arg = (k: string, d: string): string => { const i = process.argv.indexOf('--' + k); return i >= 0 ? process.argv[i + 1]! : d; };
const joint = arg('joint', 'ankle') as 'ankle' | 'hip';
const limits = arg('limits', '120,150,180,220').split(',').map(Number);
const seeds = arg('seeds', '1,2,3').split(',').map(Number);
const rungs = arg('rungs', '0.8,1.0,1.2,1.4').split(',');
const extra = JSON.parse(arg('params', '{}'));
for (const r of rungs) {
  const spec = LOCO_SCENARIOS.find((s) => s.name === `loco-stair-${r}` || s.name === `loco-rung-${r}`)!;
  for (const L of limits) {
    const surv: string[] = [];
    const pk = { ffA: 0, ffH: 0, apA: 0, apH: 0 };
    for (const seed of seeds) {
      const run = await runLocomotion(spec, seed, { recoverHandOver: 0, ...extra }, { [joint]: L });
      let fell = Infinity;
      for (let i = 0; i < run.n; i++) if (run.data[i * COLS + 17]! > 0 || run.data[i * COLS + 7]! < 0.6) { fell = run.data[i * COLS]!; break; }
      surv.push(fell === Infinity ? '30+' : (fell - 1).toFixed(1));
      pk.ffA = Math.max(pk.ffA, run.peakTorque.ffReq.ankle); pk.ffH = Math.max(pk.ffH, run.peakTorque.ffReq.hip);
      pk.apA = Math.max(pk.apA, run.peakTorque.applied.ankle); pk.apH = Math.max(pk.apH, run.peakTorque.applied.hip);
    }
    console.log(`${r} m/s  ${joint} ${L} N·m: walked ${surv.join(' / ')} s | peak requested ff ankle ${pk.ffA.toFixed(0)} hip ${pk.ffH.toFixed(0)} | peak applied PD ankle ${pk.apA.toFixed(0)} hip ${pk.apH.toFixed(0)}`);
  }
}
