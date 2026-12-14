/**
 * Live JS allocation per step during falls, with V8's exact counter, in ONE world and character
 * (a second world or character changes what the JIT can inline; see phase-alloc.ts --second).
 * Cycles of: character.reset, bodyBalanceB + armReach, 2 s standing, a push, startFall (direct),
 * 4 s. The counter is read once around all cycles (it moves in allocation-buffer steps, a few
 * hundred kB), and the same number of standing-only cycles gives the standing rate, so
 *   fall B/step = (bytes of fall cycles - standing rate * standing steps) / fall steps.
 * One-time costs of a fall (stack.start, the fall layer's construction) are included.
 * Also counts the contact-listener callbacks per fall step.
 * npx tsx scripts/dev/fall-alloc.ts [cycles=12]
 */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector, startFall } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';

const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const CYCLES = Number(process.argv[2] ?? 12), STAND = 120, FALL = 240;
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
const d = new InjuryDirector(c);
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const be: any = w.backend;
let cb = 0, counting = false;
{
  const l = be.listener, ca = l.OnContactAdded, cp = l.OnContactPersisted;
  l.OnContactAdded = (a: number, b: number, m: number): void => { if (counting) cb++; ca(a, b, m); };
  l.OnContactPersisted = (a: number, b: number, m: number): void => { if (counting) cb++; cp(a, b, m); };
}
function cycle(r: number, fall: boolean): void {
  c.reset([0, 0, 0], 0);
  c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
  c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
  for (let k = 0; k < STAND; k++) { w.step(); d.update(); }
  if (fall) c.applyImpulse('spine_upper', [((r % 3) - 1) * 60, 0, r % 2 ? 120 : -120]);
  counting = fall;
  for (let k = 0; k < FALL; k++) {
    if (fall && k === 20) startFall(c, { start: 'direct' });
    w.step(); d.update();
  }
  counting = false;
}
for (let r = 0; r < 6; r++) cycle(r, r % 2 === 0); // JIT warm-up
const run = (fall: boolean): number => { const a = heap(); for (let r = 0; r < CYCLES; r++) cycle(r, fall); return heap() - a; };
const stand = run(false);
const standRate = stand / (CYCLES * (STAND + FALL));
cb = 0;
const falls = run(true);
const fallRate = (falls - standRate * CYCLES * STAND) / (CYCLES * FALL);
console.log(`standing cycles: ${standRate.toFixed(0)} B/step over ${CYCLES * (STAND + FALL)} steps`);
console.log(`falls:           ${fallRate.toFixed(0)} B/step over ${CYCLES * FALL} fall steps (push at 0, startFall at 20)`);
console.log(`contact-listener callbacks per fall step (added + persisted): ${(cb / (CYCLES * FALL)).toFixed(1)}`);
w.dispose();
