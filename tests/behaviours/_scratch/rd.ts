import { createWorld } from '../../../src/world/index.js';
import { armReach, PRIORITY } from '../../../src/behaviours/index.js';
import { handPoint } from '../../../src/behaviours/ik/arm.js';
import { spawnPosture } from '../../integration/behaviours/reachTable.js';
const [site, hand, posture] = [process.argv[2]!, process.argv[3]!, (process.argv[4] ?? 'standing') as never];
const world = await createWorld({ seed: 21 });
const ch = spawnPosture(world, posture, 0);
const h = ch.behaviours.start(armReach, { target: 'part', site, hand } as never, { fadeIn: 0.1, priority: PRIORITY.upperBodyHigh });
const hp = new Float64Array(3);
for (let k = 0; k < 240; k++) {
  world.step();
  for (const e of ch.behaviours.events) if (e.behaviour === 'armReach') console.log('  ev', e.type, JSON.stringify(e.data));
  if (k % 15 === 14) {
    const st = ch.sensors.states;
    handPoint(ch.rig, hand === 'right' ? 'right' : 'left', st, hp);
    const dbg = (globalThis as Record<string, unknown>).__reachDbg as number[] | undefined;
    console.log(((k + 1) / 60).toFixed(2), 'hand', [...hp].map((v) => v.toFixed(3)).join(' '), dbg ? 'dbg ' + dbg.map((v) => v.toFixed(3)).join(' ') : '');
  }
}
void h;
import { forwardKinematics } from '../../../src/behaviours/index.js';
import { quatAngle } from '../../integration/behaviours/helpers.js';
{
  const rig = ch.rig, st = ch.sensors.states;
  const fk = new Float64Array(rig.partCount * 7);
  forwardKinematics(rig, ch.control.pose, [st[0]!, st[1]!, st[2]!], [st[3]!, st[4]!, st[5]!, st[6]!], fk);
  for (const n of ['spine_upper', 'clavicle_l', 'clavicle_r', 'upperarm_l', 'upperarm_r', 'forearm_l', 'forearm_r', 'hand_l', 'hand_r', 'head']) {
    const i = rig.partIndex(n); if (i < 0) continue;
    console.log(n.padEnd(12), 'cmd', [0, 1, 2].map((k) => fk[7 * i + k]!.toFixed(3)).join(' '), 'meas', [0, 1, 2].map((k) => st[13 * i + k]!.toFixed(3)).join(' '), 'angErr', (quatAngle(fk, 7 * i + 3, st, 13 * i + 3) * 180 / Math.PI).toFixed(1));
  }
  console.log('contacts', JSON.stringify((ch as unknown as { diagnostics(): unknown }).diagnostics()));
}
