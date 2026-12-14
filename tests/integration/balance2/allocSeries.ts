// Dev tool: per-window allocation of bodyBalanceB.update on a static frame, to tell a real allocation from
// optimisation-state noise. Usage: npx tsx allocSeries.ts [windows] [warm] [base|bal|both]
import v8 from 'node:v8';
import { createBehaviourStack, createRng } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { buildRig, DT, neutralSensors, noWorld } from '../../behaviours/fixtures.js';

const W = Number(process.argv[2] ?? 12), WARM = Number(process.argv[3] ?? 10000), MODE = process.argv[4] ?? "both", N = Number(process.argv[5] ?? 20000);
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const rig = buildRig();
const sensors = neutralSensors(rig);
const series = (withBalance: boolean): number[] => {
  const stack = createBehaviourStack(rig, createRng(5));
  if (withBalance) stack.start(bodyBalanceB);
  let k = 0;
  const runN = (n: number): void => { for (let i = 0; i < n; i++, k++) stack.update(sensors, noWorld, k * DT, DT); };
  runN(WARM);
  const out: number[] = [];
  for (let w = 0; w < W; w++) { const a = heap(); runN(N); out.push((heap() - a) / N); }
  return out;
};
const f = (a: number[]): string => a.map((x) => x.toFixed(1)).join(' ');
if (MODE !== 'base') console.log('bal ', f(series(true)));
if (MODE !== 'bal') console.log('base', f(series(false)));
