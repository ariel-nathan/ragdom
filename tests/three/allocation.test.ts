/**
 * The binding's per-frame path allocates nothing: interpolation, skin update, debug view update, pose reads. (The world step
 * itself has its own budget, see tests/core/stepAllocation.test.ts.) Measured with V8's exact allocation counter, best of
 * several rounds like that test, so a late JIT tier-up under parallel load does not fail it while a real per-call
 * allocation (a boxed double is 16 B) shows in every round.
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { FIXED_DT } from '../../src/core/types.js';
import { RagdomDebugView, RagdomSim, RagdomSkin, addGround, lerpPoseFrame } from '../../src/three/index.js';

const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;

/** Bytes allocated per call of `f`: best of `rounds` rounds, each `n` calls made in batches of 50 so the loop closure's own noise is spread thin. */
function bytesPerCall(n: number, f: () => void, stopAt: number, rounds = 10): number {
  const batch = (): void => { for (let i = 0; i < 50; i++) f(); };
  let best = Infinity;
  for (let r = 0; r < rounds; r++) {
    for (let i = 0; i < 100; i++) batch(); // warm: let the JIT settle first
    const a = heap();
    for (let i = 0; i < n / 50; i++) batch();
    best = Math.min(best, (heap() - a) / n);
    if (best <= stopAt) break;
  }
  return best;
}

describe('no allocation per frame in the binding', () => {
  // retried: the byte counter is disturbed when the whole suite runs in parallel on a busy machine (passes alone)
  it('interpolation, skin, debug view and pose reads', { retry: 3 }, async () => {
    const sim = await RagdomSim.create({ seed: 1 });
    addGround(sim.world);
    const hero = sim.spawn({ position: [0, 0, 0] });
    const skin = RagdomSkin.create(hero);
    const debug = new RagdomDebugView(hero);
    hero.hit({ part: 'thigh_l', direction: [0, 0, -1], impulse: 10 }); // a wound dot to place
    for (let i = 0; i < 20; i++) sim.update(FIXED_DT);
    const lerp = bytesPerCall(60000, () => lerpPoseFrame(hero.posePrev, hero.poseCurr, 0.37, hero.frame, hero.partCount), 6);
    const skinMs = bytesPerCall(60000, () => skin.update(hero.frame), 6);
    const dbg = bytesPerCall(60000, () => debug.update(hero.frame), 6);
    const read = bytesPerCall(60000, () => { hero.capturePrev(false); }, 6);
    const sample = bytesPerCall(60000, () => hero.sample(0.5), 6);
    for (const [name, b] of Object.entries({ lerp, skin: skinMs, debug: dbg, read, sample })) expect(b, `${name}: bytes per call`).toBeLessThan(6);
    sim.dispose();
  });
});
