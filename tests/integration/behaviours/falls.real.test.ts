/**
 * bodyFall on the real world: the hand-over entry points (startFall idempotent, startDescent from a running balance
 * with consciousness below 1 does not stand up first).
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { startDescent, startFall } from '../../../src/behaviours/library/falls/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';

describe('bodyFall entry points (real world)', () => {
  it('a second startFall on a falling character returns the running layer and only updates live params', async () => {
    const w = await createWorld({ seed: 2 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 30; i++) w.step();
    const a = startFall(c, { start: 'direct' });
    for (let i = 0; i < 3; i++) w.step();
    const b = startFall(c, { strength: 0.5 });
    expect(b).toBe(a);
    expect(c.behaviours.layers.filter((l) => l.behaviour === 'bodyFall' && l.status === 'running').length).toBe(1);
    w.dispose();
  });

  it('startDescent from a sinking balance at consciousness 0.6: the pelvis never rises above its height at the call', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    const bal = c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    const P = c.rig.pelvis * 13 + 1;
    let y0 = 0, maxY = -Infinity;
    for (let i = 0; i < 360; i++) {
      if (i === 30) bal.setParams?.({ sink: 1 } as never);
      if (i === 180) { y0 = c.sensors.states[P]!; startDescent(c, { strength: 0.6, consciousness: 0.6 }); }
      w.step();
      if (i >= 180) maxY = Math.max(maxY, c.sensors.states[P]!);
    }
    // measured before the fix: 0.826 m at the call, 0.891 m 0.25 s later (blended against the standing rest pose)
    expect(maxY - y0).toBeLessThan(0.01);
    w.dispose();
  });
});
