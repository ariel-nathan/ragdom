/**
 * Allocation per phase of world.step() with V8's allocation counter (exact, unlike the sampling
 * profiler, which itself makes V8 box values it would otherwise keep unboxed): each phase of the
 * step is replayed alone in a long loop on the state of a running world, and the whole step is
 * measured the same way. --second: run and dispose a first world before. Stack: bodyBalanceB + armReach + InjuryDirector, standing.
 * Layers: the stack update is also measured with each layer alone (others stopped) on a copy.
 * npx tsx scripts/dev/phase-alloc.ts [--fall]
 */
import v8 from 'node:v8';
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector, startFall } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';
import { clearToNeutral } from '../../src/behaviours/controlFrame.js';

const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const fall = process.argv.includes('--fall');
if (process.argv.includes('--second')) { // a first world, run and disposed: is the second world's step as lean?
  const w0 = await createWorld({ seed: 1 });
  w0.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
  const c0 = w0.spawnCharacter({ position: [0, 0, 0] });
  c0.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
  c0.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
  const d0 = new InjuryDirector(c0);
  for (let k = 0; k < 900; k++) { w0.step(); d0.update(); }
  w0.dispose();
}
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
const d = new InjuryDirector(c);
for (let k = 0; k < 600; k++) { w.step(); d.update(); }
if (fall) {
  c.applyImpulse('spine_upper', [0, 0, -120]);
  for (let k = 0; k < 20; k++) { w.step(); d.update(); }
  startFall(c, { start: 'direct' });
  for (let k = 0; k < 30; k++) { w.step(); d.update(); }
}
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const W: any = w, ch: any = W.characters[0], be: any = w.backend;
const DT = 1 / 60, T = W.time as number;

const measure = (name: string, N: number, f: () => void): number => {
  for (let i = 0; i < Math.min(N, 500); i++) f();
  let best = Infinity;
  for (let r = 0; r < 3; r++) { const a = heap(); for (let i = 0; i < N; i++) f(); best = Math.min(best, (heap() - a) / N); }
  console.log(`  ${name.padEnd(40)} ${best.toFixed(0).padStart(7)} B/call`);
  return best;
};
const empty = measure('(empty loop: counter floor)', 20000, () => {});
console.log(fall ? '== during a fall (state frozen 50 steps after the push; phases replayed)' : '== steady standing (phases replayed on the current state)');
if (!fall) {
  measure('world.step + director.update (whole)', 3000, () => { w.step(); d.update(); });
  measure('world.step alone (no director)', 3000, () => { w.step(); });
  // contact-listener callbacks per real step (the Emscripten callback glue allocates per call)
  const l = be.listener; let calls = 0; const ca = l.OnContactAdded, cp = l.OnContactPersisted, cv = l.OnContactValidate;
  l.OnContactAdded = (a: number, b: number, m: number): void => { calls++; ca(a, b, m); };
  l.OnContactPersisted = (a: number, b: number, m: number): void => { calls++; cp(a, b, m); };
  l.OnContactValidate = (...x: number[]): number => { calls++; return cv(...x); };
  for (let k = 0; k < 600; k++) { w.step(); d.update(); }
  l.OnContactAdded = ca; l.OnContactPersisted = cp; l.OnContactValidate = cv;
  console.log(`  contact-listener callbacks per step: ${(calls / 600).toFixed(1)}`);
}
measure('mapContacts', 20000, () => W.mapContacts());
measure('backend.readStates', 20000, () => be.readStates(ch.bodies, ch.states));
if (!be.capabilities.contactImpulses) measure('footLoad.update', 20000, () => ch.footLoad.update(be, ch.states, ch.contacts, DT));
measure('sensorSystem.update', 20000, () => ch.sensorSystem.update(ch.input));
measure('behaviours.update (stack, all layers)', 3000, () => ch.behaviours.update(ch.sensorSystem.frame, ch.bworld, T, DT));
{ // each layer's update alone, replayed with its own context (events reset each call)
  const stk = ch.behaviours; const list = stk.list as { behaviour: string; id: string; impl: { update(c: unknown): unknown }; slot: { ctx: { sensors: unknown; world: unknown; time: number; dt: number }; frame: never } }[];
  for (const L of list) {
    const ctx = L.slot.ctx; ctx.sensors = ch.sensorSystem.frame; ctx.world = ch.bworld; ctx.time = T; ctx.dt = DT;
    measure(`  layer ${L.behaviour} (${L.id})`, 3000, () => { stk.beginEvents(); clearToNeutral(L.slot.frame); L.impl.update(ctx); });
  }
}
const frame = ch.control;
measure('muscles.apply', 20000, () => ch.muscles.apply(frame, ch.states, ch.contacts, DT));
{ const a = frame.assists; const n = a.count; console.log('  assists in frame:', n);
  a.count = 0; measure('muscles.apply without assists', 20000, () => ch.muscles.apply(frame, ch.states, ch.contacts, DT)); a.count = n;
  measure('muscles.apply without states', 20000, () => ch.muscles.apply(frame)); }
measure('applySleepPolicy', 20000, () => ch.applySleepPolicy(frame));
measure('wakeOnCommandChange', 20000, () => ch.wakeOnCommandChange(frame));
measure('updateAssistStats', 20000, () => ch.updateAssistStats(frame));
measure('backend.step (Jolt + contact listener)', 3000, () => be.step(DT));
measure('  of which jolt.Step', 3000, () => be.jolt.Step(DT, be.lastSubsteps));
measure('injury director.update', 3000, () => d.update());
if (!fall) measure('world.step + director.update (whole, again at the end)', 3000, () => { w.step(); d.update(); });
console.log(`  counter floor ${empty.toFixed(0)} B is included in every row`);
w.dispose();
