// node --allow-natives-syntax --import tsx scripts/dev/opt-status.ts : V8 optimisation tier of hot step functions
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB, InjuryDirector } from '../../src/behaviours/library/index.js';
import { armReach } from '../../src/behaviours/index.js';
const w = await createWorld({ seed: 1 });
w.addStatic({ shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0] });
const c = w.spawnCharacter({ position: [0, 0, 0] });
c.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
c.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
const d = new InjuryDirector(c);
for (let k = 0; k < 3000; k++) { w.step(); d.update(); }
// eslint-disable-next-line @typescript-eslint/no-explicit-any
const W: any = w, ch: any = W.characters[0], be: any = w.backend;
const st = (f: unknown): string => {
  // eslint-disable-next-line no-new-func
  const s = new Function('f', 'return %GetOptimizationStatus(f)')(f) as number;
  const bits: string[] = [];
  if (s & 16) bits.push('optimized'); if (s & 32) bits.push('turbofan'); if (s & 64) bits.push('interpreted'); if (s & 32768) bits.push('baseline'); if (s & 131072) bits.push('maglev');
  return `${s} ${bits.join(',')}`;
};
const list: [string, unknown][] = [
  ['muscles.apply', ch.muscles.apply], ['backend.addTorque', be.addTorque], ['backend.step', be.step], ['backend.onManifold', be.onManifold],
  ['footLoad.update', ch.footLoad.update], ['sensors.update', ch.sensorSystem.update], ['stack.update', ch.behaviours.update], ['world.step', W.step],
];
for (const [n, f] of list) console.log(n.padEnd(22), st(f));
w.dispose();
