import { describe, expect, it } from 'vitest';
import { createGaitSample, createProceduralGait } from '../../src/behaviours/library/locomotion/index.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/characterController.js';
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { buildRig } from './fixtures.js';

describe('procedural gait reference (GaitPoseSource)', () => {
  for (const v of [1.0, 1.4, 3.0]) {
    it(`at ${v} m/s the stance foot is planted (moves back at the walking speed) and the duty factor is a walk / jog one`, () => {
      const rig = buildRig();
      const g = createProceduralGait(rig);
      const smp = createGaitSample(rig);
      g.reset(0, v); g.setCommand(v, 0);
      const dt = 1 / 120;
      let down = 0, n = 0, maxErr = 0, prevZ = Number.NaN, prevPhase = 0;
      for (let i = 0; i < 480; i++) {
        g.sample(i * dt, smp);
        const T = g.info[0]!, d = g.info[1]!;
        const psi = smp.phase; // left foot stance while psi < d
        if (smp.contact[0]! > 0.5) down++;
        n++;
        // mid-stance (no heel strike, no heel rise): planted in the world = moving back at v relative to the pelvis
        const u = psi / d;
        if (u > 0.2 && u < 0.55 && prevZ === prevZ && psi > prevPhase) maxErr = Math.max(maxErr, Math.abs((g.feet[2]! - prevZ) / dt + v));
        prevZ = g.feet[2]!; prevPhase = psi;
        expect(T).toBeGreaterThan(0.5);
        for (let k = 0; k < smp.pose.length; k++) expect(Number.isFinite(smp.pose[k]!)).toBe(true);
      }
      const duty = down / n;
      if (v < 2) expect(duty).toBeGreaterThan(0.5); else expect(duty).toBeLessThan(0.5);
      expect(maxErr).toBeLessThan(0.05 * v + 0.02);
      expect(smp.rootVelocity[2]).toBeCloseTo(v, 6);
    });
  }
});

describe('tracked gait in the CharacterController', () => {
  it('is never constructed when the host does not turn it on', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
    const cc = new CharacterController(c, {});
    for (let i = 0; i < 240; i++) { cc.setVelocity(0, i > 60 ? 1.4 : 0); w.step(); cc.update(); expect(cc.tracker).toBeNull(); expect(cc.state.tracked).toBe(false); }
    w.dispose();
  });

  it('takes over from the walker once walking at the up speed, deterministic', async () => {
    const run = async (): Promise<string> => {
      const w = await createWorld({ seed: 1 });
      const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
      const cc = new CharacterController(c, { tracked: { enabled: true } });
      let on = -1, h = '';
      for (let i = 0; i < 4 * 60; i++) {
        cc.setVelocity(0, i >= 60 ? 1.0 : 0); w.step(); cc.update();
        if (on < 0 && cc.state.tracked) on = i / 60;
      }
      const p = c.sensors.states;
      h = `${on.toFixed(3)} ${p[0]!.toFixed(5)} ${p[1]!.toFixed(5)} ${p[2]!.toFixed(5)}`;
      expect(on).toBeGreaterThan(1);
      expect(on).toBeLessThan(3.5);
      w.dispose();
      return h;
    };
    expect(await run()).toBe(await run());
  });
});
