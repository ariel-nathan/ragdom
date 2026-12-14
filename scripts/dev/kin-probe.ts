/** Dev probe: Jolt kinematic contacts (setKinematicContacts) and kinematic <-> dynamic switching of a character. */
import { createWorld } from '../../src/world/index.js';
import { flatGround } from '../../src/harness/scenarios/kit.js';
import { STATE_STRIDE } from '../../src/core/types.js';

const world = await createWorld({ seed: 1 });
flatGround(world);
const wall = world.addStatic({ name: 'wall', shape: { kind: 'box', halfExtents: [1, 1, 0.1] }, position: [0, 1, 0.5] });
const c = world.spawnCharacter({ position: [0, 0, 0] });
const be = world.backend;
for (let i = 0; i < c.bodies.length; i++) { be.setMotionType(c.bodies[i]!, 'kinematic'); be.setKinematicContacts!(c.bodies[i]!, true); }
const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
for (let k = 0; k < 40; k++) {
  be.readStates(c.bodies, st);
  // move every part toward +Z at 1 m/s
  for (let i = 0; i < c.bodies.length; i++) {
    const o = i * STATE_STRIDE;
    be.moveKinematic(c.bodies[i]!, [st[o]!, st[o + 1]!, st[o + 2]! + 1 / 60], [st[o + 3]!, st[o + 4]!, st[o + 5]!, st[o + 6]!], 1 / 60);
  }
  world.step();
  const cs = be.contacts;
  let feet = 0, wallN = 0, minSep = 9, imp = 0;
  for (let i = 0; i < cs.count; i++) {
    const a = cs.bodyA[i]!, b = cs.bodyB[i]!;
    if (a === wall || b === wall) { wallN++; minSep = Math.min(minSep, cs.separation![i]!); }
    else feet++;
    imp += cs.data[i * 9 + 8]!;
  }
  if (k % 5 === 0 || wallN) console.log(k, 'contacts', cs.count, 'ground', feet, 'wall', wallN, 'minSepWall', minSep.toFixed(3), 'imp', imp.toFixed(3), 'footL contact', c.sensors.footL.contact, c.sensors.footL.load, 'vz', st[7 * 0 + 9]);
}
// switch to dynamic with velocity and watch
be.readStates(c.bodies, st);
const y0 = st[1]!;
for (let i = 0; i < c.bodies.length; i++) { be.setMotionType(c.bodies[i]!, 'dynamic'); be.setBodyVelocity(c.bodies[i]!, [0, 0, 0], [0, 0, 0]); }
for (let k = 0; k < 60; k++) world.step();
be.readStates(c.bodies, st);
console.log('after 1 s dynamic (no behaviours): pelvis y', y0.toFixed(3), '->', st[1]!.toFixed(3), 'mass ok if it fell');
const d = c.diagnostics();
console.log('diag', d.maxJointSeparation.toFixed(4), d.maxLimitViolationDeg.toFixed(2));
world.dispose();
