/** Step cost against the number of bullet wounds (headless: world.step + director + walker + get-up, as the playground). */
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion, createClipGait } from '../../src/behaviours/library/locomotion/animated/index.js';
import { AnimatedGetUp } from '../../src/behaviours/library/getup/index.js';
import { InjuryDirector } from '../../src/behaviours/library/injury/index.js';

const N = Number(process.argv[2] ?? 10);
const w = await createWorld({ seed: 1 });
const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
c.behaviours.start(bodyBalanceB);
const d = new InjuryDirector(c, { collapse: 'falls' });
const anim = new AnimatedLocomotion(w, c, { handleFalls: false, source: createClipGait(c.rig) });
d.setLocomotion(anim);
const gu = new AnimatedGetUp(w, c, { anim, handleFalls: false, condition: () => ({ consciousness: d.consciousness, strength: d.strength, dying: d.stage === 'dead', bleeding: d.stage === 'downed' }) });
const chest = c.rig.partNames.indexOf('spine_upper');
const T = { step: 0, dir: 0, anim: 0, gu: 0 }, buckets: { t: number; step: number; dir: number; anim: number; gu: number; max: number }[] = [];
let shots = 0, worst = 0;
for (let i = 0; i < 60 * 12; i++) {
  if (i === 30) anim.enable();
  if (i >= 71 && shots < N && (i - 71) % 6 === 0) { const k = c.sensors.com; d.applyHit({ part: chest, point: [k[0]!, k[1]! + 0.35, k[2]! + 0.1], direction: [0, 0, -1], impulse: 15, kind: 'bullet' }); shots++; }
  let t0 = performance.now(); w.step(); let t1 = performance.now(); T.step += t1 - t0; const a = t1 - t0;
  t0 = performance.now(); d.update(); t1 = performance.now(); T.dir += t1 - t0; const b = t1 - t0;
  t0 = performance.now(); anim.update(); t1 = performance.now(); T.anim += t1 - t0; const e = t1 - t0;
  t0 = performance.now(); gu.update(); t1 = performance.now(); T.gu += t1 - t0; const g = t1 - t0;
  worst = Math.max(worst, a + b + e + g);
  if (i % 60 === 59) { buckets.push({ t: (i + 1) / 60, step: T.step / 60, dir: T.dir / 60, anim: T.anim / 60, gu: T.gu / 60, max: worst }); T.step = T.dir = T.anim = T.gu = 0; worst = 0; }
}
console.log(`shots ${shots}  stage ${d.stage}  layers ${c.behaviours.layers.filter((l) => l.status === 'running').map((l) => l.behaviour).join(',')}`);
for (const b of buckets) console.log(`t ${b.t.toFixed(0).padStart(2)} s  world.step ${b.step.toFixed(3)}  director ${b.dir.toFixed(3)}  walker ${b.anim.toFixed(3)}  getup ${b.gu.toFixed(3)}  worst step ${b.max.toFixed(2)} ms`);
