import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/index.js';
const L = +(process.argv[2] ?? '0.1'), V = +(process.argv[3] ?? '1.0'), plan = +(process.argv[4] ?? '0');
const world = await createWorld({ seed: 1 });
const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
const cc = new CharacterController(c, { params: { recoverHandOver: 0, assistForward: L, assistLateral: L, assistUpright: L, assistMax: L, swingPlan: plan } as never });
const jt = new Float32Array(c.rig.jointCount * 4);
const kn = ['knee_l', 'knee_r', 'hip_l', 'hip_r', 'ankle_l', 'ankle_r'].map((n) => c.rig.jointIndex(n));
const every = +(process.argv[5] ?? '6');
for (let i = 0; i < 60 * 14; i++) {
  const t = i / 60; cc.setVelocity(0, t > 1 ? V : 0);
  world.step(); cc.update();
  const d = cc.loco?.debug;
  if (d && i % every === 0 && t > 3) console.log(`t ${t.toFixed(1)} ph ${d.phase} sw ${d.swingSide} s ${d.swingS.toFixed(2)} xiErr ${Math.hypot(d.xi[0]! - d.xiRef[0]!, d.xi[1]! - d.xiRef[1]!).toFixed(3)} gate ${d.assistGate.toFixed(2)} a ${d.assistFrac.toFixed(3)} tilt ${(c.sensors.tilt * 57.3).toFixed(1)} pelY ${c.sensors.states[c.rig.pelvis * 13 + 1]!.toFixed(2)} sh ${d.shortfall.toFixed(2)} ff ${d.ffClamp.toFixed(2)} sat ${c.readJointTorques && c.readJointTorques(jt) ? kn.map((j) => (jt[4 * j + 3]! > 0 ? 1 : 0)).join('') : '?'} tq kL/kR ${kn.slice(0, 2).map((j) => Math.round(Math.hypot(jt[4 * j]!, jt[4 * j + 1]!, jt[4 * j + 2]!))).join('/')} cL/cR ${+c.sensors.footL.contact}${+c.sensors.footR.contact} ld ${c.sensors.footL.load.toFixed(2)}/${c.sensors.footR.load.toFixed(2)}`);
  if (cc.state.mode === 'fallen' || c.sensors.com[1]! < 0.6) { console.log('fell', t.toFixed(2)); break; }
}
