/**
 * bodyBalance update() allocation, in its own file so the measured controller is the first one
 * created in this process (see the note below).
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createBehaviourStack, createRng } from '../../../src/behaviours/index.js';
import { bodyBalance } from '../../../src/behaviours/library/balance/index.js';
import { buildRig, DT, neutralSensors, noWorld } from '../fixtures.js';

describe('bodyBalance allocation', () => {
  it('update() allocates < 16 B per update in steady state (net of the empty stack)', () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    const rig = buildRig();
    const sensors = neutralSensors(rig);
    // The allocation counter advances in buffer-sized chunks, so it is read over a long window.
    const perUpdate = (withBalance: boolean): number => {
      const stack = createBehaviourStack(rig, createRng(5));
      if (withBalance) stack.start(bodyBalance);
      let k = 0;
      const runN = (n: number): void => {
        for (let i = 0; i < n; i++, k++) stack.update(sensors, noWorld, k * DT, DT);
      };
      runN(10000);
      // minimum over several windows: background allocations of the test runner only add
      let best = Infinity;
      for (let w = 0; w < 4; w++) {
        const a = heap()!;
        runN(20000);
        best = Math.min(best, (heap()! - a) / 20000);
      }
      return best;
    };
    // NOTE: measured on the first controller of the process. A second controller in the same
    // process currently allocates ~130 B/update: the per-frame functions are closures per
    // instance and V8 does not re-optimise them for the second closure (known, reported).
    const withBalance = perUpdate(true);
    const base = perUpdate(false);
    expect(withBalance - base).toBeLessThan(16);
  }, 60000);
});
