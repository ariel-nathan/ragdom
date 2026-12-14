/**
 * Dev: one real fall then the animated get-up, events and player stats printed.
 *   npx tsx scripts/dev/gu-try.ts [pushDeg|direct] [seed] [slopeDeg]
 */
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';
import { AnimatedGetUp } from '../../src/behaviours/library/getup/animatedGetUp.js';
import { createWorld } from '../../src/world/index.js';
import { flatTerrain, slopeGround } from '../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { STATE_STRIDE } from '../../src/core/types.js';

const arg = process.argv[2] ?? '0';
const seed = Number(process.argv[3] ?? 1);
const slope = Number(process.argv[4] ?? 0);
const world = await createWorld({ seed });
const terrain = slope ? slopeGround(world, slope) : flatTerrain(world);
const heading = slope ? Math.PI : 0;
const c = spawnOnTerrain(world, terrain, { heading });
c.behaviours.start(bodyBalanceB);
holdSpawnPose(c);
const gu = new AnimatedGetUp(world, c);
let fell = false, handT = NaN;
const P = c.rig.partCount;
for (let i = 0; i < 60 * 40; i++) {
  const t = i / 60;
  if (i === 60) {
    if (arg === 'direct') { fell = true; startFall(c, { start: 'direct' }); }
    else { const a = Number(arg) * Math.PI / 180 + heading; c.applyImpulse('spine_upper', [150 * Math.sin(a), 0, 150 * Math.cos(a)]); }
  }
  world.step();
  for (const e of c.behaviours.events) {
    if (e.type === 'balanceLost' && !fell) { fell = true; startFall(c); }
    if (e.type === 'atRest' || e.type === 'balanceLost') console.log(t.toFixed(2), e.type, e.behaviour);
  }
  gu.update();
  for (const e of gu.events) {
    console.log(t.toFixed(2), JSON.stringify(e));
    if (e.type === 'getUpHandover') handT = t;
  }
  const a = gu.locomotion;
  if (a) for (const e of a.events) if (e.type !== 'clipStart') console.log(t.toFixed(2), 'anim', JSON.stringify(e));
  if (gu.state === 'playing' && i % 30 === 0) {
    const st = c.sensors.states, ps = STATE_STRIDE * c.rig.pelvis;
    let low = Infinity;
    for (let p = 0; p < P; p++) low = Math.min(low, st[STATE_STRIDE * p + 1]! - terrain.heightAt(st[STATE_STRIDE * p]!, st[STATE_STRIDE * p + 2]!));
    console.log(t.toFixed(2), 'play', gu.player.t.toFixed(2), 'pelvis', st[ps]!.toFixed(2), st[ps + 1]!.toFixed(2), st[ps + 2]!.toFixed(2), 'lowOrigin', low.toFixed(3));
  }
  if (Number.isFinite(handT) && t > handT + 4) break;
}
console.log('stats', JSON.stringify(gu.player.stats), 'counts', JSON.stringify(gu.counts), 'state', gu.state);
world.dispose();
