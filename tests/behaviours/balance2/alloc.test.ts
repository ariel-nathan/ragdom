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
      // total_allocated_bytes moves in allocation-buffer chunks, and V8 tiers the controller up during the first
      // ~90k updates (compiler allocations land in the same counter): short windows read 10-20 B/update of pure
      // measurement noise on either side. Warm up past the tier-up, then take the median of long windows.
      const WIN = 100000;
      runN(WIN);
      const w: number[] = [];
      for (let i = 0; i < 5; i++) {
        const a = heap()!;
        runN(WIN);
        w.push((heap()! - a) / WIN);
      }
      w.sort((x, y) => x - y);
      return w[2]!;
    };
    const withBalance = perUpdate(true);
    const base = perUpdate(false);
    expect(withBalance - base).toBeLessThan(16);
  }, 90000);
});
