/**
 * The external pose source driving a real shadow (Jolt): a synthetic host animation (tests/behaviours/externalHost.ts)
 * pushed at its own frame rate; the shadow follows it standing and walking, a hit hands the body to physics and the
 * shadow resumes the host's animation afterwards; teleport and floating-origin rebase.
 */
import { describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion, createExternalPoseSource } from '../../../src/behaviours/library/locomotion/animated/index.js';
import { recordHost } from '../../behaviours/externalHost.js';
import { runHost } from './externalHostRun.js';

const walk = (t: number): readonly [number, number] => [t < 2.5 ? 0 : 1.4, t < 7 ? 0 : 0.4];

describe('external pose source driving a shadow', () => {
  for (const spine of [2, 4] as const) {
    it(`follows the host's pose standing and walking (60 Hz host, ${spine === 4 ? 21 : 19} parts)`, async () => {
      const r = await runHost({ hz: 60, spine, duration: 10, command: walk, windows: [[1, 2.4], [4.5, 7], [7.5, 10]] });
      expect(r.finalMode).toBe('animated');
      expect(r.events.some((e) => e.e.type === 'takeover')).toBe(false);
      const [stand, straight, turning] = r.windows;
      // measured (both bodies): standing max 0.10 cm; walking p95 4.7 / max 5.8 cm; turning p95 4.8 / max 5.9 cm. The
      // error while walking is the prediction over 1/60 + 1/60 s of a host that steps before it animates
      expect(stand!.n).toBeGreaterThan(60);
      expect(stand!.max).toBeLessThan(0.005);
      expect(straight!.p95).toBeLessThan(0.07);
      expect(straight!.max).toBeLessThan(0.09);
      expect(turning!.p95).toBeLessThan(0.07);
      expect(turning!.max).toBeLessThan(0.09);
    }, 60000);
  }

  it('host rates 30 and 144 Hz; pushing before stepping removes most of the lag', async () => {
    const res: Record<string, number> = {};
    for (const [hz, commitFirst] of [[30, false], [144, false], [60, true]] as const) {
      const r = await runHost({ hz, commitFirst, duration: 7, command: walk, windows: [[4.5, 7]] });
      expect(r.finalMode).toBe('animated');
      res[`${hz}${commitFirst ? 'first' : ''}`] = r.windows[0]!.p95;
    }
    // measured p95: 30 Hz 9.1 cm, 144 Hz 2.3 cm, 60 Hz pushed first 1.9 cm
    expect(res['30']).toBeLessThan(0.13);
    expect(res['144']).toBeLessThan(0.035);
    expect(res['60first']).toBeLessThan(0.03);
  }, 60000);

  it('a hit while walking hands the body to physics; it recovers and resumes the host animation', async () => {
    let hit = false;
    const r = await runHost({
      hz: 60, duration: 14, command: walk, windows: [[12, 14]],
      beforeStep: (t, c) => { if (!hit && t >= 4) { hit = true; c.applyImpulse('pelvis', [30, 0, 0]); } },
    });
    const types = r.events.map((e) => e.e.type);
    expect(types).toContain('takeover');
    expect(types).not.toContain('fallen');
    expect(types.lastIndexOf('animated')).toBeGreaterThan(types.indexOf('takeover'));
    expect(r.finalMode).toBe('animated');
    // back on the host's pose once the blend is over
    expect(r.windows[0]!.n).toBeGreaterThan(60);
    expect(r.windows[0]!.p95).toBeLessThan(0.09);
  }, 60000);

  it('teleport and rebase: the body is placed at the jump, a rebase changes nothing in physics', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
    c.behaviours.start(bodyBalanceB);
    const rig = c.rig, P = rig.partCount, pel = rig.pelvis;
    const track = recordHost(rig, 6, (t) => [t < 1 ? 0 : 1.0, 0]);
    const src = createExternalPoseSource(rig, { clock: w, boneRest: 'rig', pelvisAnchor: 'com' });
    const anim = new AnimatedLocomotion(w, c, { source: src });
    const st = new Float32Array(STATE_STRIDE * P);
    // host coordinates: from 3 s the host's world origin moves by (−50, 0, −50) (it re-centres on the player);
    // at 4.5 s the character is teleported 6 m along +X
    const offset = [0, 0, 0];
    let rebased = false, jumped = false, maxPelvisSpeed = 0, placed = Number.NaN;
    for (let i = 0; i <= 6 * 60; i++) {
      const t = i / 60;
      if (!rebased && t >= 3) { rebased = true; src.rebase(50, 0, 50); offset[0] = -50; offset[2] = -50; }
      if (!jumped && t >= 4.5) { jumped = true; offset[0]! += 6; src.teleport(); }
      const s = track.at(t);
      for (let p = 0; p < P; p++) src.setRotation(p, s, 7 * p + 3);
      src.setPelvisPosition(s[7 * pel]! + offset[0]!, s[7 * pel + 1]!, s[7 * pel + 2]! + offset[2]!);
      src.commit(t);
      if (i === 18) anim.enable();
      w.step();
      anim.update();
      w.backend.readStates(c.bodies, st);
      if (t > 1 && anim.mode === 'animated') maxPelvisSpeed = Math.max(maxPelvisSpeed, Math.hypot(st[STATE_STRIDE * pel + 7]!, st[STATE_STRIDE * pel + 9]!));
      if (jumped && Number.isNaN(placed)) {
        // first step after the jump: the pelvis is at the host's point + 6 m in physics coordinates
        const truth = track.at(w.time);
        placed = Math.hypot(st[STATE_STRIDE * pel]! - (truth[7 * pel]! + 6), st[STATE_STRIDE * pel + 2]! - truth[7 * pel + 2]!);
      }
    }
    expect(anim.mode).toBe('animated');
    expect(placed).toBeLessThan(0.1);
    // no teleport velocity: the rebase and the jump add no speed to the shadow (walking 1.0 m/s)
    expect(maxPelvisSpeed).toBeLessThan(1.6);
    anim.dispose();
    w.dispose();
  }, 60000);
});
