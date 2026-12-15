// @ts-nocheck
/** Dev: world.test's sleep-onset foot load case over seeds / headings: ground force error vs M·g after the body sleeps. npx tsx scripts/dev/sleep-statics.ts [base] */
import { createWorld } from '../../src/world/index.js';
import { limp } from '../../src/behaviours/index.js';
import { HUMANOID_BASE } from '../../src/rig/humanoidBase.js';
const base = process.argv[2] === 'base';
for (const seed of [1, 2, 3]) for (const heading of [0.4, 1.2, 2.5]) {
  const w = await createWorld({ seed });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 1, 50] }, position: [0, -1, 0], friction: 1 });
  const c = w.spawnCharacter({ position: [0, 0, 0], heading, ...(base ? { definition: HUMANOID_BASE } : {}) });
  c.behaviours.start(limp, {});
  const awake = () => Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
  const Mg = c.rig.totalMass * 9.81; let onset = -1, err = 0;
  for (let i = 0; i < 900; i++) {
    const was = awake() > 0; w.step();
    if (onset < 0 && was && awake() === 0) onset = i;
    else if (onset >= 0 && i >= onset + 2 && i <= onset + 10) err = Math.max(err, Math.abs(c.sensors.groundForce - Mg) / Mg);
  }
  console.log(`seed ${seed} heading ${heading}: sleep ${onset < 0 ? 'never' : (onset / 60).toFixed(2) + ' s'} force err ${(100 * err).toFixed(2)} %`);
  w.dispose();
}
