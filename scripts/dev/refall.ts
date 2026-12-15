/** Repro: fall, get up (host animation), push again until it falls: does the second fall get a bodyFall layer? */
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/index.js';
import { AnimatedGetUp } from '../../src/behaviours/library/getup/index.js';
import { InjuryDirector } from '../../src/behaviours/library/injury/index.js';

const w = await createWorld({ seed: 3 });
const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
c.behaviours.start(bodyBalanceB);
const d = new InjuryDirector(c, { collapse: 'falls' });
const anim = new AnimatedLocomotion(w, c, { handleFalls: false });
d.setLocomotion(anim);
const gu = new AnimatedGetUp(w, c, { anim, handleFalls: false, condition: () => ({ consciousness: d.consciousness, strength: d.strength }) });
let fallenFor = 0, falls = 0, stoodAt = -1, pushes = 0;
const layers = (): string => c.behaviours.layers.filter((l) => l.status === 'running').map((l) => l.behaviour).join(',');
for (let i = 0; i < 60 * 40; i++) {
  const t = i / 60;
  if (i === 30) anim.enable();
  if (i === 120) c.applyImpulse(c.rig.pelvis, [0, 0, -140]);
  if (t > 8 && pushes < 4 && i % 24 === 0) { c.applyImpulse(c.rig.pelvis, [0, 0, -45]); pushes++; }
  w.step();
  d.update();
  if (anim.mode === 'fallen') {
    const standing = c.behaviours.layers.some((l) => l.status === 'running' && l.behaviour === bodyBalanceB.id) && c.sensors.footL.contact && c.sensors.footR.contact;
    fallenFor = standing ? fallenFor + 1 / 60 : 0;
    if (fallenFor > 1.5) { anim.resumeAnimation(); fallenFor = 0; }
  }
  anim.update();
  gu.update();
  for (const e of anim.events) if (e.type !== 'flinch') console.log(t.toFixed(2), 'anim', e.type, 'reason' in e ? e.reason : '', '| layers', layers(), '| dirFall', d.fall?.status ?? 'none');
  for (const e of gu.events) if (e.type !== 'getUp') { console.log(t.toFixed(2), 'getup', e.type, '| layers', layers(), '| dirFall', d.fall?.status ?? 'none'); if (e.type === 'getUpHandover' && stoodAt < 0) stoodAt = t; }
  for (const e of c.behaviours.events) if (e.type === 'fallStart' || e.type === 'atRest' || e.type === 'balanceLost') { console.log(t.toFixed(2), 'beh', e.type, '| dirFall', d.fall?.status ?? 'none'); if (e.type === 'fallStart') falls++; }
}
console.log('END mode', anim.mode, 'gu', gu.state, 'falls', falls, 'comY', c.sensors.com[1]!.toFixed(2), 'layers', layers(), 'dirFall', d.fall?.status ?? 'none');
