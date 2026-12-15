/**
 * A get-up interrupted under a host that starts falls itself (handleFalls false: the injury director owns them, as in the
 * playground) must still hand the body to a fall. Seen in a playground recording: a shot during the clip left the body
 * with no fall and no balance layer, lying stiff in the rest pose.
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion } from '../../../src/behaviours/library/locomotion/animated/index.js';
import { AnimatedGetUp } from '../../../src/behaviours/library/getup/index.js';
import { InjuryDirector } from '../../../src/behaviours/library/injury/index.js';

describe('get-up interrupted with host-owned falls', () => {
  it('starts a fall the director adopts, and the character gets up again', async () => {
    const w = await createWorld({ seed: 3 });
    const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
    c.behaviours.start(bodyBalanceB);
    const d = new InjuryDirector(c, { collapse: 'falls' });
    const anim = new AnimatedLocomotion(w, c, { handleFalls: false });
    d.setLocomotion(anim);
    const gu = new AnimatedGetUp(w, c, { anim, handleFalls: false });
    let starts = 0, interrupted = -1, fallAfter = false, adopted = false, pushes = 0, stoodAfter = false;
    for (let i = 0; i < 60 * 30 && !stoodAfter; i++) {
      if (i === 30) anim.enable();
      if (i === 120) c.applyImpulse(c.rig.pelvis, [0, 0, -140]);
      if (gu.state === 'playing' && interrupted < 0 && pushes < 6 && i % 24 === 0) { c.applyImpulse(c.rig.pelvis, [0, 0, -45]); pushes++; }
      w.step();
      d.update();
      anim.update();
      gu.update();
      for (const e of gu.events) {
        if (e.type === 'getUpStart') starts++;
        if (e.type === 'getUpInterrupted') interrupted = i;
        if (e.type === 'getUpHandover' && interrupted >= 0) stoodAfter = true;
      }
      if (interrupted >= 0 && i <= interrupted + 2) {
        if (c.behaviours.layers.some((l) => l.status === 'running' && l.behaviour === 'bodyFall')) fallAfter = true;
        if (d.fall?.status === 'running') adopted = true;
      }
    }
    expect(interrupted).toBeGreaterThan(0);
    expect(fallAfter).toBe(true);
    expect(adopted).toBe(true);
    expect(starts).toBeGreaterThanOrEqual(2);
    expect(stoodAfter).toBe(true);
  }, 60_000);
});
