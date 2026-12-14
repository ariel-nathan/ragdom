/**
 * Animated locomotion (src/behaviours/library/locomotion/animated): off by default, exact kinematic posing, take-over
 * with continuous velocities, return to animation, additive flinch, no per-step allocation; both body variants.
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createHumanoid } from '../../../src/rig/index.js';
import { flatGround } from '../../../src/harness/scenarios/kit.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion, type AnimEvent } from '../../../src/behaviours/library/locomotion/animated/index.js';
import type { Character, World } from '../../../src/world/types.js';

const VARIANTS = [{ name: '19 parts', spine: 2 }, { name: '21 parts (spineSegments 4)', spine: 4 }] as const;

async function setup(seed: number, spine: number): Promise<{ w: World; c: Character }> {
  const w = await createWorld({ seed });
  const definition = spine === 4 ? createHumanoid({ spineSegments: 4 }) : undefined;
  const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0, ...(definition ? { definition } : {}) });
  c.behaviours.start(bodyBalanceB);
  return { w, c };
}

function hashStates(w: World, c: Character): string {
  const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
  w.backend.readStates(c.bodies, st);
  let h = 2166136261 >>> 0;
  const u = new Uint32Array(st.buffer);
  for (let i = 0; i < u.length; i++) h = Math.imul(h ^ u[i]!, 16777619) >>> 0;
  return h.toString(16);
}

describe('backend setKinematicContacts', () => {
  it('reports (never solves) contacts of a kinematic body with static bodies only when enabled', async () => {
    const count = async (on: boolean): Promise<{ n: number; imp: number }> => {
      const w = await createWorld({ seed: 1 });
      const ground = flatGround(w);
      const b = w.backend.createBody({ name: 'probe', motion: 'kinematic', layer: 'prop', shape: { kind: 'box', halfExtents: [0.1, 0.1, 0.1] }, position: [2, 0.08, 0], rotation: [0, 0, 0, 1], mass: 1, reportContacts: true });
      w.backend.setKinematicContacts!(b, on);
      let n = 0, imp = 0;
      for (let i = 0; i < 5; i++) {
        w.step();
        const cs = w.backend.contacts;
        for (let k = 0; k < cs.count; k++) if (cs.bodyA[k] === b || cs.bodyB[k] === b) { if (cs.bodyA[k] === ground || cs.bodyB[k] === ground) { n++; imp += cs.data[9 * k + 8]!; } }
      }
      w.dispose();
      return { n, imp };
    };
    const off = await count(false), on = await count(true);
    expect(off.n).toBe(0);
    expect(on.n).toBeGreaterThan(0);
    expect(on.imp).toBe(0);
  });
});

describe('animated locomotion is off by default', () => {
  it('a constructed but never enabled AnimatedLocomotion leaves the simulation bit-identical', async () => {
    const run = async (withAnim: boolean): Promise<string> => {
      const { w, c } = await setup(3, 2);
      const anim = withAnim ? new AnimatedLocomotion(w, c) : null;
      for (let i = 0; i < 180; i++) {
        if (i === 60) c.applyImpulse('pelvis', [20, 0, 0]);
        w.step();
        anim?.update();
        expect(anim?.mode ?? 'off').toBe('off');
      }
      const h = hashStates(w, c);
      anim?.dispose();
      w.dispose();
      return h;
    };
    expect(await run(true)).toBe(await run(false));
  });
});

for (const v of VARIANTS) {
  describe(`animated walking (${v.name})`, () => {
    it('poses every part exactly (kinematic targets reached), feet on the ground, deterministic', async () => {
      const run = async (): Promise<string> => {
        const { w, c } = await setup(1, v.spine);
        const anim = new AnimatedLocomotion(w, c);
        const P = c.rig.partCount, st = new Float32Array(P * STATE_STRIDE), tgt = new Float64Array(P * 7);
        let maxErr = 0, minFoot = Infinity, n = 0;
        for (let i = 0; i < 6 * 60; i++) {
          if (i === 60) anim.enable();
          anim.setCommand(i > 90 ? 1.4 : 0, 0);
          w.step();
          if (anim.mode === 'animated' && i > 150) {
            w.backend.readStates(c.bodies, st);
            for (let p = 0; p < P; p++) {
              const o = STATE_STRIDE * p;
              maxErr = Math.max(maxErr, Math.hypot(st[o]! - tgt[7 * p]!, st[o + 1]! - tgt[7 * p + 1]!, st[o + 2]! - tgt[7 * p + 2]!));
            }
            for (const f of [c.rig.footL, c.rig.footR]) minFoot = Math.min(minFoot, st[STATE_STRIDE * f + 1]!);
            n++;
          }
          anim.update();
          tgt.set(anim.solver.targets.subarray(0, P * 7));
        }
        expect(anim.mode).toBe('animated');
        expect(n).toBeGreaterThan(100);
        expect(maxErr).toBeLessThan(1e-4); // float32 states
        expect(minFoot).toBeGreaterThan(0.02); // foot COM above the ground (half height 0.035)
        const d = c.diagnostics();
        expect(d.maxJointSeparation).toBeLessThan(1e-3);
        expect(d.maxLimitViolationDeg).toBeLessThan(0.5);
        const h = hashStates(w, c);
        anim.dispose();
        w.dispose();
        return h;
      };
      expect(await run()).toBe(await run());
    });
  });
}

describe('take-over and return', () => {
  it('a 30 N·s push at 1 m/s hands the body to physics with continuous velocities, it recovers and blends back', async () => {
    const { w, c } = await setup(1, 2);
    const anim = new AnimatedLocomotion(w, c);
    const P = c.rig.partCount, a = new Float32Array(P * STATE_STRIDE), b = new Float32Array(P * STATE_STRIDE);
    const seen: AnimEvent['type'][] = [];
    let jump = -1;
    for (let i = 0; i < 12 * 60; i++) {
      if (i === 60) anim.enable();
      anim.setCommand(i > 90 ? 1.0 : 0, 0);
      if (i === 240) {
        w.backend.readStates(c.bodies, a);
        anim.setParams({}); // no-op: params stay live
        c.applyImpulse('pelvis', [30, 0, 0]);
        expect(anim.mode).toBe('physical');
        w.backend.readStates(c.bodies, b);
        // velocity change made by the switch = the impulse only: COM velocity change = J / M
        let mvx = 0, mvz = 0;
        for (let p = 0; p < P; p++) {
          const m = c.rig.partMass[p]!, o = STATE_STRIDE * p;
          mvx += m * (b[o + 7]! - a[o + 7]!); mvz += m * (b[o + 9]! - a[o + 9]!);
        }
        jump = Math.hypot(mvx / c.rig.totalMass - 30 / c.rig.totalMass, mvz / c.rig.totalMass);
      }
      w.step();
      anim.update();
      for (const e of anim.events) seen.push(e.type);
    }
    expect(jump).toBeGreaterThanOrEqual(0);
    expect(jump).toBeLessThan(0.02);
    expect(seen).toContain('takeover');
    expect(seen).not.toContain('fallen');
    expect(seen.lastIndexOf('animated')).toBeGreaterThan(seen.indexOf('takeover'));
    expect(anim.mode).toBe('animated');
    anim.dispose();
    w.dispose();
  });

  it('a small impulse gives an additive flinch and stays animated', async () => {
    const { w, c } = await setup(1, 2);
    const anim = new AnimatedLocomotion(w, c);
    const seen: AnimEvent['type'][] = [];
    for (let i = 0; i < 4 * 60; i++) {
      if (i === 60) anim.enable();
      anim.setCommand(i > 90 ? 1.0 : 0, 0);
      if (i === 180) c.applyImpulse('spine_upper', [0, 0, -8]);
      w.step();
      anim.update();
      for (const e of anim.events) seen.push(e.type);
    }
    expect(seen).toContain('flinch');
    expect(seen).not.toContain('takeover');
    expect(anim.mode).toBe('animated');
    anim.dispose();
    w.dispose();
  });

  it('dispose restores applyImpulse and dynamic bodies', async () => {
    const { w, c } = await setup(1, 2);
    const orig = c.applyImpulse;
    const anim = new AnimatedLocomotion(w, c);
    expect(c.applyImpulse).not.toBe(orig);
    for (let i = 0; i < 60; i++) { if (i === 10) anim.enable(); w.step(); anim.update(); }
    anim.dispose();
    expect(c.applyImpulse).toBe(orig);
    expect(anim.mode).toBe('off');
    w.dispose();
  });
});

describe('allocation', () => {
  // NOT allocation-free yet (measured ~0.7-1.1 kB per update: ~0.3 kB in the procedural gait placeholder's sample, 20-40 B
  // per ground ray inside the Jolt backend's raycast, the rest V8 boxing in the pose solver's large step function). The
  // bound guards against regressions (an array or closure per step would show as several kB).
  it('update() in animated walking allocates less than 2 kB per step', async () => {
    const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;
    if (heap() === undefined) return;
    const { w, c } = await setup(1, 2);
    const anim = new AnimatedLocomotion(w, c);
    for (let i = 0; i < 240; i++) { if (i === 30) anim.enable(); anim.setCommand(i > 60 ? 1.4 : 0, 0.2); w.step(); anim.update(); }
    expect(anim.mode).toBe('animated');
    // update() alone (no world step: the same contacts, the gait and solver keep advancing)
    const runN = (n: number): void => { for (let k = 0; k < n; k++) anim.update(); };
    runN(5000);
    let per = Infinity;
    for (let r = 0; r < 3; r++) {
      const a = heap()!;
      runN(20000);
      per = Math.min(per, (heap()! - a) / 20000);
    }
    expect(per).toBeLessThan(2048);
    anim.dispose();
    w.dispose();
  });
});
