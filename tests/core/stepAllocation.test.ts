/**
 * Per-step JS allocation of a world step with the standard stack (bodyBalanceB + armReach +
 * InjuryDirector, standing on flat ground). The project rule is no allocation per step.
 *
 * Measured with V8's exact allocation counter (v8.getHeapStatistics().total_allocated_bytes).
 * Robust under parallel load:
 * - The counter moves in allocation-buffer steps (a read can be off by a few hundred kB), so
 *   every number is (bytes over a long loop) / (calls in it).
 * - Background JIT tier-up that lands late under load allocates once, not per call, so each
 *   check takes the best of several rounds and stops at the first round within the bound. A
 *   real per-call allocation (one boxed double is 16 B) shows in every round.
 *
 * One world for the file, created once: the first world of a process is measured. (A later world
 * allocates more while the JIT re-optimizes for several closures of the same factories, and the
 * amount varies from run to run; see the report of 2026-12-14.)
 *
 * Two levels:
 * 1. The core phases of the step (contacts, states, ground load, sensors, muscles, the
 *    world's per-character bookkeeping) are replayed on the warmed-up state and must
 *    allocate nothing: < 6 B per call above the empty loop.
 * 2. The whole step with the director (Jolt and its contact listener included) must stay
 *    under a budget. It is not 0 yet, for reasons outside the core layer (measured on
 *    2026-12-14, about 3.0 kB/step in total):
 *    - The Emscripten callback glue of jolt-physics 1.1.2 allocates about 150 B per
 *      ContactListenerJS callback (12 per step here), about 1.8 kB/step. The binding
 *      offers no other way to read contacts.
 *    - InjuryDirector.update allocates about 0.75 kB/step.
 *    - The library layers allocate about 0.13 kB/step (bodyBalanceB, injuryCondition,
 *      armReach).
 *    Lower STEP_BUDGET when those are fixed.
 */
import v8 from 'node:v8';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';
import type { World } from '../../src/index.js';

const STEP_BUDGET = 4500; // B per world.step() + director.update(), see above
const PHASE_BOUND = 6; // B per call above the empty loop: below one boxed double

const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;

/**
 * Best (smallest) bytes per call over up to `rounds` rounds of n calls; it stops early once a
 * round is at or below `stopAt`.
 */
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

async function standardWorld(): Promise<{ w: World; d: InjuryDirector }> {
  const w = await createWorld({ seed: 1 });
  w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
  const c = w.spawnCharacter({ position: [0, 0, 0] });
  c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
  c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
  const d = new InjuryDirector(c);
  for (let k = 0; k < 900; k++) { w.step(); d.update(); } // 15 s: settled, JIT warm
  return { w, d };
}

describe('step allocation, standard stack, steady standing', () => {
  const ok = heap() !== undefined;
  let w: World, d: InjuryDirector;
  beforeAll(async () => {
    if (!ok) console.warn('v8 total_allocated_bytes unavailable: allocation tests skipped');
    else ({ w, d } = await standardWorld());
  }, 120000);
  afterAll(() => {
    if (ok) w.dispose();
  });

  it(`a whole step with the director stays under ${STEP_BUDGET} B`, () => {
    if (!ok) return;
    const b = bytesPerCall(3000, () => { w.step(); d.update(); }, STEP_BUDGET, 3);
    console.log(`[step allocation] world.step + director.update: ${b.toFixed(0)} B/step (budget ${STEP_BUDGET})`);
    expect(b).toBeLessThan(STEP_BUDGET);
  }, 180000);

  it('the core phases of a step allocate nothing (replayed on the warmed-up state)', () => {
    if (!ok) return;
    // Internals, as the world calls them in step(); see createWorld.ts step().
    // eslint-disable-next-line @typescript-eslint/no-explicit-any
    const W: any = w, ch: any = W.characters[0], be: any = w.backend;
    const DT = 1 / 60;
    const frame = ch.control;
    const phases: [string, () => void][] = [
      ['world.mapContacts', () => W.mapContacts()],
      ['backend.readStates', () => be.readStates(ch.bodies, ch.states)],
      ['footLoad.update (incl. readJointReactions)', () => ch.footLoad.update(be, ch.states, ch.contacts, DT)],
      ['sensorSystem.update', () => ch.sensorSystem.update(ch.input)],
      ['muscles.apply (with assists)', () => ch.muscles.apply(frame, ch.states, ch.contacts, DT)],
      ['character.applySleepPolicy', () => ch.applySleepPolicy(frame)],
      ['character.wakeOnCommandChange', () => ch.wakeOnCommandChange(frame)],
      ['character.updateAssistStats', () => ch.updateAssistStats(frame)],
    ];
    expect(frame.assists.count).toBeGreaterThan(0); // the assist path is exercised
    const N = 40000;
    const empty = (): void => {};
    for (let i = 0; i < 2000; i++) empty();
    const floor = bytesPerCall(N, empty, 0);
    const report: string[] = [];
    const over: string[] = [];
    for (const [name, f] of phases) {
      for (let i = 0; i < 2000; i++) f();
      const b = bytesPerCall(N, f, floor + PHASE_BOUND) - floor;
      report.push(`${name}: ${b.toFixed(1)} B/call`);
      if (b >= PHASE_BOUND) over.push(name);
    }
    console.log(`[step allocation] core phases above the empty loop (${floor.toFixed(1)} B):\n  ${report.join('\n  ')}`);
    expect(over).toEqual([]);
  }, 180000);
});
