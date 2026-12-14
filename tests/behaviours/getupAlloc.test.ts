/**
 * Allocation of bodyGetUp's update while it acts (stages with COM feedback and planted-hand IK). Same method as
 * tests/core/stepAllocation.test.ts: V8's total_allocated_bytes over a long loop, best of several rounds. The update is
 * replayed on the context the stack last passed it (a whole world step is not used: with the body lying, the Jolt contact
 * callback glue alone allocates 18-38 kB/step, measured 2026-12-14, see stepAllocation.test.ts for why).
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';
import { getUpImpl, startGetUp, MODE_ACT } from '../../src/behaviours/library/getup/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import type { BehaviourContext } from '../../src/behaviours/types.js';

// B per call. Measured 2026-12-14: about 19 B (a boxed double returned by a non-inlined helper now and then); the library
// layers allocate about 130 B/step together (stepAllocation.test.ts). A per-step array or closure would be hundreds of B.
const UPDATE_BOUND = 64;
const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;

function bytesPerCall(n: number, f: () => void, stopAt: number, rounds = 5): number {
  let best = Infinity;
  for (let r = 0; r < rounds; r++) {
    const a = heap()!;
    for (let i = 0; i < n; i++) f();
    best = Math.min(best, (heap()! - a) / n);
    if (best <= stopAt) break;
  }
  return best;
}

describe('bodyGetUp allocation', () => {
  it('the update allocates (almost) nothing while acting (sit back: planted hands and tests)', async () => {
    if (heap() === undefined) return;
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    let fell = false;
    for (let i = 0; i < 360; i++) {
      if (i === 60) c.applyImpulse('spine_upper', [0, 0, 150]);
      w.step();
      if (!fell && c.behaviours.events.some((e) => e.type === 'balanceLost')) { fell = true; startFall(c); }
    }
    // timeScale 3: long stages, so the replay stays inside one stage
    const h = startGetUp(c, { settleTime: 0.1, delay: 0, timeScale: 3, retries: 0 });
    const g = getUpImpl(h)!;
    let captured: BehaviourContext | undefined;
    const orig = g.update.bind(g);
    g.update = (ctx: BehaviourContext) => { captured = ctx; return orig(ctx); };
    for (let i = 0; i < 240 && g.debug.mode !== MODE_ACT; i++) w.step();
    expect(g.debug.mode).toBe(MODE_ACT);
    for (let i = 0; i < 1500 && g.debug.stageName !== 'sitBack'; i++) w.step();
    expect(['sitBack', 'sitUp']).toContain(g.debug.stageName);
    const ctx = captured!;
    // replay inside the stage: the stage clock is held at 1 s (mid-blend), so no stage change happens during the loop
    const inner = g as unknown as { stageT: number; mode: number };
    const call = (): void => { inner.stageT = 1; orig(ctx); };
    for (let i = 0; i < 20000; i++) call(); // JIT warm-up
    const per = bytesPerCall(50000, call, UPDATE_BOUND, 3);
    expect(inner.mode).toBe(MODE_ACT);
    expect(per).toBeLessThan(UPDATE_BOUND);
    w.dispose();
  }, 120000);
});
