/**
 * Contact truth: Jolt reports manifolds up to its speculative contact distance (2 cm) before two
 * shapes touch. The backend records the signed end-of-step separation of every point
 * (ContactBuffer.separation) and the world lists only points with separation <=
 * CONTACT_TOUCH_TOLERANCE as contacts. These tests check both against the geometry.
 */
import { describe, expect, it } from 'vitest';
import { createJoltBackend } from '../../src/backend/jolt/index.js';
import type { PhysicsBackend } from '../../src/backend/types.js';
import { FIXED_DT, STATE_STRIDE } from '../../src/core/types.js';
import { CONTACT_TOUCH_TOLERANCE as TOL } from '../../src/world/createWorld.js';
import { createWorld } from '../../src/world/index.js';

const H = 0.03; // foot-like box: half extents 5 x 3 x 12 cm

async function footOnGround(gravity = -9.81, y = H): Promise<{ b: PhysicsBackend; f: number; sole: () => number; st: Float32Array }> {
  const b = await createJoltBackend({ gravity: [0, gravity, 0] });
  b.createBody({ name: 'ground', motion: 'static', layer: 'world', shape: { kind: 'box', halfExtents: [5, 0.5, 5] }, position: [0, -0.5, 0], rotation: [0, 0, 0, 1] });
  const f = b.createBody({
    name: 'foot', motion: 'dynamic', layer: 'character', shape: { kind: 'box', halfExtents: [0.05, H, 0.12] }, position: [0, y, 0], rotation: [0, 0, 0, 1],
    mass: 1, reportContacts: true, linearDamping: 0, allowSleep: false,
  });
  const st = new Float32Array(STATE_STRIDE), ids = new Int32Array([f]);
  return { b, f, st, sole: () => (b.readStates(ids, st), st[1]! - H) };
}
/** Points the world would report (separation within tolerance) and all points. */
function touching(b: PhysicsBackend): { n: number; all: number; maxSep: number } {
  const c = b.contacts;
  let n = 0, maxSep = -Infinity;
  for (let i = 0; i < c.count; i++) {
    const s = c.separation![i]!;
    maxSep = Math.max(maxSep, s);
    if (s <= TOL) n++;
  }
  return { n, all: c.count, maxSep };
}

describe('contact separation and speculative contacts (Jolt)', () => {
  it('separation = end-of-step gap of the surfaces; depth = max(0, −separation)', async () => {
    const { b, f, sole } = await footOnGround(0, 0.15);
    b.setBodyVelocity(f, [0, -1, 0], [0, 0, 0]);
    let seen = 0;
    for (let i = 0; i < 20; i++) {
      b.step(FIXED_DT);
      const c = b.contacts;
      for (let k = 0; k < c.count; k++) {
        expect(Math.abs(c.separation![k]! - sole()), `step ${i}`).toBeLessThan(2e-4);
        expect(c.data[9 * k + 6]!).toBeCloseTo(Math.max(0, -c.separation![k]!), 6);
        seen++;
      }
    }
    expect(seen).toBeGreaterThan(0);
    b.dispose();
  });

  for (const [v, vx] of [[1, 0], [2, 0], [4, 0], [1, 2], [4, 2]] as const) {
    it(`sweep down at ${v} m/s (sideways ${vx} m/s): speculative points are flagged, first touch within 1 step of the geometric touchdown`, async () => {
      const { b, f, sole } = await footOnGround(0, 0.15);
      b.setBodyVelocity(f, [vx, -v, 0], [0, 0, 0]);
      let geo = -1, rep = -1, specSeen = 0;
      for (let i = 0; i < 30 && (geo < 0 || rep < 0); i++) {
        b.step(FIXED_DT);
        const h = sole();
        const t = touching(b);
        if (geo < 0 && h <= TOL) geo = i;
        if (rep < 0 && t.n > 0) rep = i;
        if (t.all > t.n) {
          specSeen++;
          expect(h, 'a filtered (speculative) point really is above the ground').toBeGreaterThan(TOL - 1e-4);
        }
        if (t.n > 0) expect(h, 'a reported point really touches').toBeLessThanOrEqual(TOL + 1e-4);
      }
      expect(geo).toBeGreaterThanOrEqual(0);
      expect(rep).toBeGreaterThanOrEqual(0);
      expect(Math.abs(rep - geo)).toBeLessThanOrEqual(1);
      if (v === 1) expect(specSeen, 'Jolt does report a speculative manifold before touchdown').toBeGreaterThan(0);
      b.dispose();
    });
  }

  it('resting 10 s: every point touching every step (no flicker), separation <= 0', async () => {
    const { b } = await footOnGround();
    let changes = 0, prev = -1, maxSep = -Infinity, minN = Infinity;
    for (let i = 0; i < 600; i++) {
      b.step(FIXED_DT);
      const t = touching(b);
      if (i > 10) {
        maxSep = Math.max(maxSep, t.maxSep);
        minN = Math.min(minN, t.n);
        if (prev >= 0 && t.n !== prev) changes++;
      }
      prev = t.n;
    }
    expect(minN).toBe(4);
    expect(changes).toBe(0);
    expect(maxSep).toBeLessThanOrEqual(1e-4);
    b.dispose();
  });

  it('sliding at 1.5 m/s: stays in contact every step', async () => {
    const { b, f } = await footOnGround();
    for (let i = 0; i < 20; i++) b.step(FIXED_DT);
    b.setBodyVelocity(f, [1.5, 0, 0], [0, 0, 0]);
    for (let i = 0; i < 30; i++) {
      b.step(FIXED_DT);
      expect(touching(b).n, `step ${i}`).toBeGreaterThan(0);
    }
    b.dispose();
  });

  it('rolling onto the toe edge (2 rad/s): the toe points stay, the lifted heel points drop out', async () => {
    const { b, f, st } = await footOnGround();
    for (let i = 0; i < 20; i++) b.step(FIXED_DT);
    const w = 2, ids = new Int32Array([f]);
    let heelDropped = 0;
    for (let i = 0; i < 30; i++) {
      b.readStates(ids, st);
      // pivot about the toe edge (body z = +0.12, y = −H): v = −ω × r
      const ang = 2 * Math.atan2(st[3]!, st[6]!);
      const ry = -H * Math.cos(ang) - 0.12 * Math.sin(ang), rz = -H * Math.sin(ang) + 0.12 * Math.cos(ang);
      b.setBodyVelocity(f, [0, w * rz, -w * ry], [w, 0, 0]);
      b.step(FIXED_DT);
      const t = touching(b);
      expect(t.n, `step ${i}`).toBeGreaterThanOrEqual(2);
      if (t.n < t.all) heelDropped++;
      const c = b.contacts;
      for (let k = 0; k < c.count; k++) if (c.separation![k]! <= TOL) expect(c.data[9 * k + 2]!, 'touching points are toe points').toBeGreaterThan(0.1);
    }
    expect(heelDropped).toBeGreaterThan(0);
    b.dispose();
  });

  for (const v of [0.3, 1, 3]) {
    it(`leaving the ground at ${v} m/s: no touching point from the first step on`, async () => {
      const { b, f, sole } = await footOnGround();
      for (let i = 0; i < 20; i++) b.step(FIXED_DT);
      expect(touching(b).n).toBe(4);
      b.setBodyVelocity(f, [0, v, 0], [0, 0, 0]);
      b.step(FIXED_DT);
      expect(sole()).toBeGreaterThan(TOL);
      expect(touching(b).n).toBe(0);
      b.dispose();
    });
  }
});

describe('closing speed (impact detection)', () => {
  for (const v of [2, 4]) {
    it(`a body arriving at ${v} m/s: closingSpeed ≈ ${v} m/s on its first contact step`, async () => {
      const { b, f } = await footOnGround(0, 0.15);
      b.setBodyVelocity(f, [0, -v, 0], [0, 0, 0]);
      let first = -1;
      for (let i = 0; i < 30 && first < 0; i++) {
        b.step(FIXED_DT);
        const c = b.contacts;
        if (c.count) {
          first = i;
          for (let k = 0; k < c.count; k++) expect(c.closingSpeed![k]!).toBeCloseTo(v, 1);
        }
      }
      expect(first).toBeGreaterThanOrEqual(0);
      b.dispose();
    });
  }

  it('a resting body pressed into its support (drive load): data slot 7 reads a big approach, closingSpeed ≈ 0', async () => {
    const { b, f } = await footOnGround();
    for (let i = 0; i < 30; i++) b.step(FIXED_DT);
    let maxApproach = 0, maxClosing = 0;
    for (let i = 0; i < 60; i++) {
      // 300 N down on the 1 kg body: +2.5 m/s toward the ground per substep before the solver cancels
      // it (what a stance ankle feed-forward torque does to a planted 1 kg foot); nothing moves
      b.addForce(f, [0, -300, 0]);
      b.step(FIXED_DT);
      const c = b.contacts;
      for (let k = 0; k < c.count; k++) {
        maxApproach = Math.max(maxApproach, c.data[9 * k + 7]!);
        maxClosing = Math.max(maxClosing, c.closingSpeed![k]!);
      }
    }
    expect(maxApproach, 'post-force approach (old impact signal)').toBeGreaterThan(1);
    expect(maxClosing).toBeLessThan(0.2);
    b.dispose();
  });

  it('an API impulse into the ground counts: closingSpeed = the velocity it gave', async () => {
    const { b, f } = await footOnGround();
    for (let i = 0; i < 30; i++) b.step(FIXED_DT);
    b.applyImpulse(f, [0, -3, 0]); // 1 kg: 3 m/s down
    b.step(FIXED_DT);
    let mx = 0;
    for (let k = 0; k < b.contacts.count; k++) mx = Math.max(mx, b.contacts.closingSpeed![k]!);
    expect(mx).toBeGreaterThan(2.5);
    b.dispose();
  });
});

describe('world contacts (character)', () => {
  it('standing still 10 s: feet touching every step, support polygon constant, no speculative point in PartContacts', async () => {
    const w = await createWorld({ seed: 1 });
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [100, 1, 100] }, position: [0, -1, 0], friction: 1 });
    const c = w.spawnCharacter({ position: [0, 0, 0], heading: 0 });
    for (let i = 0; i < 60; i++) w.step();
    const area = (): number => {
      const s = c.sensors, p = s.supportPolygon;
      let a = 0;
      for (let k = 0; k < s.supportCount; k++) {
        const j = (k + 1) % s.supportCount;
        a += p[2 * k]! * p[2 * j + 1]! - p[2 * j]! * p[2 * k + 1]!;
      }
      return Math.abs(a) / 2;
    };
    const a0 = area();
    let flicker = 0, maxDev = 0, maxSep = -Infinity;
    for (let i = 0; i < 600; i++) {
      w.step();
      const s = c.sensors;
      if (!s.footL.touching || !s.footR.touching || !s.footL.contact || !s.footR.contact) flicker++;
      maxDev = Math.max(maxDev, Math.abs(area() - a0) / a0);
      const pc = (c as unknown as { contacts: { count: number; separation: Float32Array } }).contacts;
      for (let k = 0; k < pc.count; k++) maxSep = Math.max(maxSep, pc.separation[k]!);
    }
    w.dispose();
    expect(a0).toBeGreaterThan(0.01);
    expect(flicker).toBe(0);
    expect(maxDev).toBeLessThan(0.01);
    expect(maxSep).toBeLessThanOrEqual(TOL);
  }, 60_000);
});
