/**
 * bodyBalanceB update() allocation, in its own file so the measured controller is the first one in the process
 * (V8 optimises the per-instance closures of the first controller; see tests/behaviours/balance/alloc.test.ts).
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { buildRig, DT, neutralSensors, noWorld } from '../fixtures.js';

describe('bodyBalanceB allocation', () => {
  it('update() allocates < 16 B per update in steady state (net of the empty stack)', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    const rig = buildRig();
    const sensors = neutralSensors(rig);
    const perUpdate = (withBalance: boolean): number => {
      const stack = createBehaviourStack(rig, createRng(5));
      if (withBalance) stack.start(bodyBalanceB);
      let k = 0;
      const runN = (n: number): void => {
        for (let i = 0; i < n; i++, k++) stack.update(sensors, noWorld, k * DT, DT);
      };
      runN(10000);
      let best = Infinity;
      for (let w = 0; w < 4; w++) {
        const a = heap()!;
        runN(20000);
        best = Math.min(best, (heap()! - a) / 20000);
      }
      return best;
    };
    const withBalance = perUpdate(true);
    const base = perUpdate(false);
    expect(withBalance - base).toBeLessThan(16);
  }, 90000);
});
