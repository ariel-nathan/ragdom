import { describe, expect, it } from 'vitest';
import { createSensorSystem } from '../../src/sensors/index.js';
import { GRAVITY, STATE_STRIDE } from '../../src/core/types.js';
import { HUMANOID } from '../../src/spike/humanoid.js';
import * as F from './fixtures.js';
import { angleDiff, close, expectNoNaN } from './helpers.js';

const g = GRAVITY;
const footL = F.I('foot_l'), footR = F.I('foot_r');
const footShape = HUMANOID[footL]!.shape;
if (footShape.kind !== 'box') throw new Error('fixture: foot must be a box');
const [FHX, FHY, FHZ] = footShape.halfExtents;
const FOOT_X = HUMANOID[footL]!.position[0];
const FOOT_Z = HUMANOID[footL]!.position[2];
/** Rest-pose two-feet support rectangle (hull of both soles), independent of the implementation. */
const RECT = { xMin: -FOOT_X - FHX, xMax: FOOT_X + FHX, zMin: FOOT_Z - FHZ, zMax: FOOT_Z + FHZ };

/** Signed distance to an axis-aligned rectangle (positive inside). */
function rectSignedDistance(x: number, z: number, r: typeof RECT): number {
  const dx = Math.max(r.xMin - x, 0, x - r.xMax);
  const dz = Math.max(r.zMin - z, 0, z - r.zMax);
  if (dx === 0 && dz === 0) return Math.min(x - r.xMin, r.xMax - x, z - r.zMin, r.zMax - z);
  return -Math.hypot(dx, dz);
}

/** Plain shoelace in (x, z) pairs: negative = counter-clockwise seen from above. */
function shoelaceXZ(p: Float64Array, n: number): number {
  let s = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    s += p[2 * i]! * p[2 * j + 1]! - p[2 * j]! * p[2 * i + 1]!;
  }
  return s / 2;
}

function run(sys: ReturnType<typeof createSensorSystem>, s: Float32Array, c: ReturnType<typeof F.makeContacts>, probe = F.flatProbe(0), n = 1, t0 = 0): void {
  for (let i = 0; i < n; i++) sys.update(F.input(s, c, probe, t0 + i * F.DT));
}

describe('standing rest pose on flat ground', () => {
  const s = F.restPose();
  const c = F.groundContacts(s);
  const sys = createSensorSystem(F.RIG);
  run(sys, s, c);
  const f = sys.frame;
  const com = F.comOf(s);

  it('COM and its height', () => {
    // Independent estimate: ~0.55 × stature for an adult standing.
    expect(com[1]).toBeGreaterThan(0.9);
    expect(com[1]).toBeLessThan(1.05);
    for (let k = 0; k < 3; k++) close(f.com[k]!, com[k]!, 1e-6, `com[${k}]`);
    expect(f.groundHeight).toBe(0);
    close(f.comHeight, com[1], 1e-6);
    close(f.omega0, Math.sqrt(g / com[1]), 1e-7); // float32 masses in RigInfo vs float64 table masses
    expect(f.kineticEnergy).toBe(0);
    expect(Array.from(f.angularMomentum)).toEqual([0, 0, 0]);
    expect(Array.from(f.comAcc)).toEqual([0, 0, 0]);
  });

  it('orientation', () => {
    expect(f.heading).toBe(0);
    expect(Array.from(f.facing)).toEqual([0, 0, 1]);
    close(f.uprightness, 1, 1e-6);
    close(f.tilt, 0, 1e-6);
    for (const [v, e] of [[f.pelvisForward, [0, 0, 1]], [f.pelvisUp, [0, 1, 0]], [f.pelvisLeft, [1, 0, 0]], [f.chestForward, [0, 0, 1]]] as const)
      for (let k = 0; k < 3; k++) close(v[k]!, e[k]!, 1e-6);
  });

  it('feet and support polygon', () => {
    for (const [foot, sx] of [[f.footL, 1], [f.footR, -1]] as const) {
      expect(foot.contact).toBe(true);
      expect(foot.contactCount).toBe(4);
      close(foot.position[0]!, sx * FOOT_X, 1e-6);
      close(foot.position[1]!, 0, 1e-6);
      close(foot.position[2]!, FOOT_Z, 1e-6);
      expect(foot.groundHeight).toBe(0);
      close(foot.clearance, 0, 1e-6);
      close(foot.tilt, 0, 1e-3);
      expect(foot.slipSpeed).toBe(0);
      expect(foot.load).toBe(0.5);
      expect(Array.from(foot.groundNormal)).toEqual([0, 1, 0]);
    }
    expect(f.supportCount).toBe(4); // aligned soles: inner corners are collinear with the hull edges
    const area = shoelaceXZ(f.supportPolygon, f.supportCount);
    close(area, -(RECT.xMax - RECT.xMin) * (RECT.zMax - RECT.zMin), 1e-6); // negative = CCW from above
    const verts = new Set<string>();
    for (let i = 0; i < f.supportCount; i++) verts.add(`${f.supportPolygon[2 * i]!.toFixed(4)},${f.supportPolygon[2 * i + 1]!.toFixed(4)}`);
    for (const x of [RECT.xMin, RECT.xMax]) for (const z of [RECT.zMin, RECT.zMax]) expect(verts.has(`${x.toFixed(4)},${z.toFixed(4)}`)).toBe(true);
    close(f.supportCenter[0]!, 0, 1e-6);
    close(f.supportCenter[1]!, 0, 1e-9);
    close(f.supportCenter[2]!, (RECT.zMin + RECT.zMax) / 2, 1e-6);
    for (let i = 2 * f.supportCount; i < f.supportPolygon.length; i++) expect(f.supportPolygon[i]).toBe(0);
  });

  it('balance: static capture point = COM projection, positive margins', () => {
    close(f.capturePoint[0]!, com[0], 1e-6);
    expect(f.capturePoint[1]).toBe(0);
    close(f.capturePoint[2]!, com[2], 1e-6);
    const expected = rectSignedDistance(com[0], com[2], RECT);
    expect(expected).toBeGreaterThan(0.03);
    close(f.comMargin, expected, 1e-6);
    close(f.stabilityMargin, expected, 1e-6);
    close(Math.hypot(f.fallDirection[0]!, f.fallDirection[2]!), 1, 1e-9);
  });

  it('contacts, prediction, classification', () => {
    expect(f.airborne).toBe(false);
    expect(f.nonFootContact).toBe(false);
    expect(f.airTime).toBe(0);
    expect(f.partContact[footL]).toBe(1);
    expect(f.partContact[F.I('head')]).toBe(0);
    expect(Array.from(f.timeToImpact)).toEqual([Infinity, Infinity, Infinity]);
    const chest = F.partPos(s, F.I('spine_upper'));
    close(f.impactPoint[0]!, chest[0], 1e-6);
    expect(f.impactPoint[1]).toBe(0);
    expect(f.posture).toBe('upright');
    expect(f.postureTime).toBe(0);
    expectNoNaN(f);
    // raw states copied
    expect(Array.from(f.states)).toEqual(Array.from(s));
  });

  it('load from contact impulses', () => {
    const c2 = F.groundContacts(s, 0, { impulse: (p) => (p === footL ? 30 : p === footR ? 10 : 0) });
    const sys2 = createSensorSystem(F.RIG);
    run(sys2, s, c2);
    close(sys2.frame.footL.load, 0.75, 1e-6);
    close(sys2.frame.footR.load, 0.25, 1e-6);
  });
});

describe('yawed and translated rest pose', () => {
  const ref = createSensorSystem(F.RIG);
  const s0 = F.restPose();
  run(ref, s0, F.groundContacts(s0));
  const com0 = F.comOf(s0);
  for (const psi of [0.3, 1, 2, -2.5, Math.PI - 0.01, -Math.PI / 2]) {
    it(`heading ${psi.toFixed(2)} rad`, () => {
      const off: F.V3 = [1.5, 0, -2];
      const s = F.restPose(F.rotY((psi * 180) / Math.PI), off);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.groundContacts(s));
      const f = sys.frame;
      expect(angleDiff(f.heading, psi)).toBeLessThan(1e-5);
      close(f.facing[0]!, Math.sin(psi), 1e-5);
      close(f.facing[2]!, Math.cos(psi), 1e-5);
      const ec = F.qRotate(F.rotY((psi * 180) / Math.PI), com0);
      for (let k = 0; k < 3; k++) close(f.com[k]!, ec[k]! + off[k]!, 1e-5);
      expect(f.supportCount).toBe(4);
      close(shoelaceXZ(f.supportPolygon, 4), shoelaceXZ(ref.frame.supportPolygon, 4), 1e-5);
      close(f.comMargin, ref.frame.comMargin, 1e-5);
      close(f.stabilityMargin, ref.frame.stabilityMargin, 1e-5);
      expect(f.posture).toBe('upright');
      expectNoNaN(f);
    });
  }
});

describe('uniform horizontal velocity', () => {
  for (const v of [[0.3, 0, 0.1], [1, 0, 0], [-0.4, 0, -0.5]] as F.V3[]) {
    it(`v = ${v.join(',')}`, () => {
      const s = F.setUniformVelocity(F.restPose(), v);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.groundContacts(s));
      const f = sys.frame;
      const com = F.comOf(s);
      const w0 = Math.sqrt(g / com[1]);
      close(f.omega0, w0, 1e-6);
      const cp = [com[0] + v[0] / w0, com[2] + v[2] / w0];
      close(f.capturePoint[0]!, cp[0]!, 1e-6);
      close(f.capturePoint[2]!, cp[1]!, 1e-6);
      close(f.stabilityMargin, rectSignedDistance(cp[0]!, cp[1]!, RECT), 1e-6);
      close(f.comMargin, rectSignedDistance(com[0], com[2], RECT), 1e-6);
      // fall direction: from the support centre (rectangle centre) to the capture point while it
      // is inside; once it is outside, away from the nearest polygon point (exit direction).
      const outside = rectSignedDistance(cp[0]!, cp[1]!, RECT) < -0.005;
      const nx = Math.min(Math.max(cp[0]!, RECT.xMin), RECT.xMax), nz = Math.min(Math.max(cp[1]!, RECT.zMin), RECT.zMax);
      const ox = outside ? cp[0]! - nx : cp[0]! - 0, oz = outside ? cp[1]! - nz : cp[1]! - (RECT.zMin + RECT.zMax) / 2;
      const ol = Math.hypot(ox, oz);
      close(f.fallDirection[0]!, ox / ol, 1e-6);
      expect(f.fallDirection[1]).toBe(0);
      close(f.fallDirection[2]!, oz / ol, 1e-6);
      for (let k = 0; k < 3; k++) close(f.comVel[k]!, v[k]!, 1e-6);
      close(f.footL.slipSpeed, Math.hypot(v[0], v[2]), 1e-6);
      close(f.kineticEnergy, 0.5 * F.RIG.totalMass * (v[0] ** 2 + v[2] ** 2), 1e-3);
      expectNoNaN(f);
    });
  }
});

describe('rigid rotation', () => {
  it('angular momentum = I_total·ω and kinetic energy, arbitrary orientation', () => {
    const r = F.rng(7);
    for (let trial = 0; trial < 5; trial++) {
      const s = F.restPose(F.randomUnitQuat(r), [r() * 4 - 2, 3, r() * 4 - 2]);
      const c = F.comOf(s);
      const w: F.V3 = [r() * 4 - 2, r() * 4 - 2, r() * 4 - 2];
      const vLin: F.V3 = [0.5, 1, -0.3];
      F.setRigidRotation(s, c, w, vLin);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.makeContacts());
      const f = sys.frame;
      const Ic = F.inertiaTensorAbout(s, c);
      const L = F.matVec(Ic, w);
      const Lmag = Math.hypot(...L);
      for (let k = 0; k < 3; k++) close(f.angularMomentum[k]!, L[k]!, 1e-4 * Lmag + 1e-6, `L[${k}]`);
      const M = F.RIG.totalMass;
      const ke = 0.5 * M * (vLin[0] ** 2 + vLin[1] ** 2 + vLin[2] ** 2) + 0.5 * (w[0] * L[0] + w[1] * L[1] + w[2] * L[2]);
      close(f.kineticEnergy, ke, 1e-4 * ke);
      for (let k = 0; k < 3; k++) close(f.comVel[k]!, vLin[k]!, 1e-5);
      for (let k = 0; k < 3; k++) close(f.trunkAngVel[k]!, w[k]!, 1e-6);
      let maxSp = 0;
      for (let p = 0; p < F.P; p++) {
        const o = p * STATE_STRIDE;
        maxSp = Math.max(maxSp, Math.hypot(s[o + 7]!, s[o + 8]!, s[o + 9]!));
      }
      close(f.maxPartSpeed, maxSp, 1e-6);
      expectNoNaN(f);
    }
  });

  it('trunkAngVel is mass-weighted over pelvis and spine parts', () => {
    const s = F.restPose();
    const parts = ['pelvis', 'spine_lower', 'spine_upper'].map(F.I);
    const ws: F.V3[] = [[1, 0, 0], [0, 2, 0], [0, 0, 3]];
    parts.forEach((p, i) => s.set(ws[i]!, p * STATE_STRIDE + 10));
    s.set([5, 5, 5], F.I('head') * STATE_STRIDE + 10); // not trunk
    const sys = createSensorSystem(F.RIG);
    run(sys, s, F.groundContacts(s));
    const m = parts.map((p) => HUMANOID[p]!.mass);
    const M = m.reduce((a, b) => a + b, 0);
    const e = [0, 1, 2].map((k) => parts.reduce((acc, _, i) => acc + m[i]! * ws[i]![k]!, 0) / M);
    for (let k = 0; k < 3; k++) close(sys.frame.trunkAngVel[k]!, e[k]!, 1e-5);
  });
});

describe('one foot lifted', () => {
  it('support polygon is the remaining sole, margins shrink, load 1/0', () => {
    const both = createSensorSystem(F.RIG);
    const s0 = F.restPose();
    run(both, s0, F.groundContacts(s0));

    const s = F.restPose();
    s[footR * STATE_STRIDE + 1]! += 0.1;
    const c = F.groundContacts(s);
    const sys = createSensorSystem(F.RIG);
    run(sys, s, c);
    const f = sys.frame;
    expect(f.footL.contact).toBe(true);
    expect(f.footR.contact).toBe(false);
    close(f.footR.clearance, 0.1, 1e-6);
    expect(f.supportCount).toBe(4);
    close(shoelaceXZ(f.supportPolygon, 4), -(2 * FHX) * (2 * FHZ), 1e-7);
    const sole = { xMin: FOOT_X - FHX, xMax: FOOT_X + FHX, zMin: FOOT_Z - FHZ, zMax: FOOT_Z + FHZ };
    const com = F.comOf(s);
    close(f.comMargin, rectSignedDistance(com[0], com[2], sole), 1e-6);
    expect(f.comMargin).toBeLessThan(both.frame.comMargin);
    expect(f.stabilityMargin).toBeLessThan(both.frame.stabilityMargin);
    close(f.supportCenter[0]!, FOOT_X, 1e-6);
    expect(f.footL.load).toBe(1);
    expect(f.footR.load).toBe(0);
    expect(f.footR.slipSpeed).toBe(0);
    expectNoNaN(f);
  });

  it('hysteresis: support holds briefly when evidence vanishes at small clearance', () => {
    const sys = createSensorSystem(F.RIG);
    const s = F.restPose();
    run(sys, s, F.groundContacts(s), F.flatProbe(0), 5);
    // Lift the right foot 3 cm: beyond the proximity clearance, within the release clearance.
    const s2 = F.restPose();
    s2[footR * STATE_STRIDE + 1]! += 0.03;
    const c2 = F.groundContacts(s2);
    const seq: boolean[] = [];
    for (let i = 0; i < 8; i++) {
      sys.update(F.input(s2, c2, F.flatProbe(0), (5 + i) * F.DT));
      seq.push(sys.frame.footR.contact);
    }
    expect(seq[0]).toBe(true);
    expect(seq[1]).toBe(true);
    expect(seq.slice(4).every((x) => !x)).toBe(true);
  });

  it('contact flicker does not drop support of a foot resting on the ground', () => {
    const sys = createSensorSystem(F.RIG);
    const s = F.restPose();
    const full = F.groundContacts(s);
    const none = F.makeContacts();
    for (let i = 0; i < 20; i++) {
      sys.update(F.input(s, i % 2 ? none : full, F.flatProbe(0), i * F.DT));
      expect(sys.frame.footL.contact && sys.frame.footR.contact).toBe(true);
      expect(sys.frame.supportCount).toBe(4);
    }
  });

  it('wall and self contacts on a foot do not support it', () => {
    const s = F.restPose();
    s[footR * STATE_STRIDE + 1]! += 0.03;
    const c = F.groundContacts(s);
    const fr = F.partPos(s, footR);
    F.addContact(c, footR, fr, [1, 0, 0], { approach: 0.4 }); // wall
    F.addContact(c, footR, fr, [0, 1, 0], { self: true, approach: 9 }); // own other foot
    const sys = createSensorSystem(F.RIG);
    run(sys, s, c);
    const f = sys.frame;
    expect(f.footR.contact).toBe(false);
    expect(f.footR.contactCount).toBe(1);
    expect(Array.from(f.footR.groundNormal)).toEqual([1, 0, 0]);
    expect(f.partContact[footR]).toBe(1);
    close(f.partImpactSpeed[footR]!, 0.4, 1e-6);
    close(f.impactSpeed, 0.4, 1e-6); // the self-contact's 9 m/s is ignored
  });
});

describe('contacts', () => {
  it('per-part flags, max approach speed, mean normal; self-contacts ignored', () => {
    const s = F.restPose();
    const c = F.groundContacts(s);
    const h = F.I('hand_l');
    F.addContact(c, h, F.partPos(s, h), [1, 0, 0], { approach: 2 });
    F.addContact(c, h, F.partPos(s, h), [0, 1, 0], { approach: 3 });
    const th = F.I('thigh_r');
    F.addContact(c, th, F.partPos(s, th), [0, 0, 1], { self: true, approach: 5 });
    const sys = createSensorSystem(F.RIG);
    run(sys, s, c);
    const f = sys.frame;
    expect(f.partContact[h]).toBe(1);
    expect(f.partContact[th]).toBe(0);
    close(f.partImpactSpeed[h]!, 3, 1e-6);
    expect(f.partImpactSpeed[th]).toBe(0);
    close(f.partContactNormal[3 * h]!, Math.SQRT1_2, 1e-6);
    close(f.partContactNormal[3 * h + 1]!, Math.SQRT1_2, 1e-6);
    expect(f.partContactNormal[3 * th + 2]).toBe(0);
    close(f.impactSpeed, 3, 1e-6);
    expect(f.nonFootContact).toBe(true);
  });

  it('only self-contacts in the air -> airborne', () => {
    const s = F.restPose(undefined, [0, 0.5, 0]);
    const c = F.makeContacts();
    F.addContact(c, F.I('hand_l'), F.partPos(s, F.I('hand_l')), [1, 0, 0], { self: true });
    const sys = createSensorSystem(F.RIG);
    run(sys, s, c);
    expect(sys.frame.airborne).toBe(true);
    expect(sys.frame.nonFootContact).toBe(false);
    expect(sys.frame.partContact.every((x) => x === 0)).toBe(true);
  });
});

describe('airborne', () => {
  it('no contacts, feet far above the ground', () => {
    const s = F.restPose(undefined, [0, 1, 0]);
    const sys = createSensorSystem(F.RIG);
    const n = 30;
    run(sys, s, F.makeContacts(), F.flatProbe(0), n);
    const f = sys.frame;
    expect(f.airborne).toBe(true);
    close(f.airTime, (n - 1) * F.DT, 1e-9);
    expect(f.supportCount).toBe(0);
    expect(f.stabilityMargin).toBe(-Infinity);
    expect(f.comMargin).toBe(-Infinity);
    expect(f.footL.contact || f.footR.contact).toBe(false);
    close(f.footL.clearance, 1, 1e-6);
    close(f.comHeight, F.comOf(s)[1], 1e-6);
    // No support: supportCenter falls back to the COM ground projection.
    close(f.supportCenter[0]!, f.com[0]!, 1e-12);
    expect(f.supportCenter[1]).toBe(0);
    expect(f.posture).toBe('other');
    expectNoNaN(f);
    // touching again resets airTime
    const s2 = F.restPose();
    sys.update(F.input(s2, F.groundContacts(s2), F.flatProbe(0), n * F.DT));
    expect(sys.frame.airTime).toBe(0);
    expect(sys.frame.airborne).toBe(false);
  });
});

describe('prediction', () => {
  const head = F.I('head'), chest = F.I('spine_upper'), pelvis = F.I('pelvis');
  const lowestDepths = [0.1, (1.47 - 1.25) / 2, (1.07 - 0.9) / 2]; // sphere r, box half-heights (table values)
  const ballistic = (d: number, vy: number): number => (vy + Math.sqrt(vy * vy + 2 * g * d)) / g;

  it('falling body: ballistic time to impact and impact point', () => {
    for (const vy of [-2, 0, 3]) {
      const v: F.V3 = [0.5, vy, -0.2];
      const s = F.setUniformVelocity(F.restPose(undefined, [0, 2, 0]), v);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.makeContacts());
      const f = sys.frame;
      [head, chest, pelvis].forEach((p, k) => {
        const d = F.partPos(s, p)[1] - lowestDepths[k]!;
        close(f.timeToImpact[k]!, ballistic(d, vy), 1e-6, `tti[${k}] vy=${vy}`);
      });
      const t = f.timeToImpact[1]!;
      const cpos = F.partPos(s, chest);
      close(f.impactPoint[0]!, cpos[0] + v[0] * t, 1e-6);
      close(f.impactPoint[1]!, cpos[1] + vy * t - 0.5 * g * t * t, 1e-6);
      close(f.impactPoint[1]!, lowestDepths[1]!, 1e-5); // the chest centre lands one half-height above the ground
      close(f.impactPoint[2]!, cpos[2] + v[2] * t, 1e-6);
      expectNoNaN(f);
    }
  });

  it('rising fast enough not to come down within the horizon -> Infinity', () => {
    const s = F.setUniformVelocity(F.restPose(undefined, [0, 2, 0]), [0, 20, 0]);
    const sys = createSensorSystem(F.RIG);
    run(sys, s, F.makeContacts());
    expect(Array.from(sys.frame.timeToImpact)).toEqual([Infinity, Infinity, Infinity]);
    const cpos = F.partPos(s, chest);
    close(sys.frame.impactPoint[0]!, cpos[0], 1e-9);
    expect(sys.frame.impactPoint[1]).toBe(0);
  });

  it('supported: Infinity unless the part moves down faster than the approach threshold', () => {
    const s = F.restPose();
    s[head * STATE_STRIDE + 8] = -1; // head dropping at 1 m/s while the feet stand
    s[chest * STATE_STRIDE + 8] = -0.1; // slower than the threshold: not approaching
    const sys = createSensorSystem(F.RIG);
    run(sys, s, F.groundContacts(s));
    const f = sys.frame;
    close(f.timeToImpact[0]!, ballistic(F.partPos(s, head)[1] - 0.1, -1), 1e-6);
    expect(f.timeToImpact[1]).toBe(Infinity);
    expect(f.timeToImpact[2]).toBe(Infinity);
  });
});

describe('ground probe failure', () => {
  const y0 = 0.3;
  it('keeps the last valid ground for comHeight; NaN only where allowed', () => {
    const s = F.restPose(undefined, [0, y0, 0]);
    const c = F.groundContacts(s, y0);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c, F.flatProbe(y0), 0));
    const com = F.comOf(s);
    close(sys.frame.comHeight, com[1] - y0, 1e-6);
    sys.update(F.input(s, c, F.failingProbe, F.DT));
    const f = sys.frame;
    expect(f.groundHeight).toBeNaN();
    expect(f.footL.groundHeight).toBeNaN();
    expect(f.footR.clearance).toBe(Infinity);
    close(f.comHeight, com[1] - y0, 1e-6);
    expect(Array.from(f.groundNormal)).toEqual([0, 1, 0]);
    expect(f.footL.contact && f.footR.contact).toBe(true); // contacts still support
    close(f.capturePoint[1]!, y0, 1e-6); // supported: the support's level (sole height without probes)
    expect(f.posture).toBe('upright');
    expectNoNaN(f);
  });

  it('without history falls back to the world plane y = 0', () => {
    const s = F.restPose(undefined, [0, y0, 0]);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s, y0), F.failingProbe, 0));
    close(sys.frame.comHeight, F.comOf(s)[1], 1e-6);
    expectNoNaN(sys.frame);
  });

  it('COM probe failing but foot probes valid: uses the ground under the feet', () => {
    const s = F.restPose(undefined, [0, y0, 0]);
    // Fails for probes starting higher than 0.5 m (COM / head / chest / pelvis); foot probes start at 0.4 m.
    const probe: typeof F.failingProbe = (x, z, fromY, out) => (fromY > 0.5 ? false : F.flatProbe(y0)(x, z, fromY, out));
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s, y0), probe, 0));
    expect(sys.frame.groundHeight).toBeNaN();
    expect(sys.frame.footL.groundHeight).toBe(y0);
    close(sys.frame.comHeight, F.comOf(s)[1] - y0, 1e-6);
    expect(sys.frame.posture).toBe('upright');
  });
});

describe('history: acceleration, timers, reset', () => {
  it('comAcc: 0 on the first frame, then the finite difference, converging under constant acceleration', () => {
    const a: F.V3 = [1, -2, 0.5];
    const sys = createSensorSystem(F.RIG);
    const c = F.makeContacts();
    for (let i = 0; i < 20; i++) {
      const t = i * F.DT;
      const s = F.setUniformVelocity(F.restPose(undefined, [0, 3, 0]), [a[0] * t, a[1] * t, a[2] * t]);
      sys.update(F.input(s, c, F.flatProbe(0), t));
      if (i === 0) expect(Array.from(sys.frame.comAcc)).toEqual([0, 0, 0]);
      else for (let k = 0; k < 3; k++) close(sys.frame.comAcc[k]!, a[k]!, 1e-3);
    }
  });

  it('restTime accumulates at rest and resets on motion', () => {
    const sys = createSensorSystem(F.RIG);
    const s = F.restPose();
    const c = F.groundContacts(s);
    run(sys, s, c, F.flatProbe(0), 31);
    close(sys.frame.restTime, 30 * F.DT, 1e-9);
    close(sys.frame.postureTime, 30 * F.DT, 1e-9);
    const moving = F.restPose();
    moving[F.I('hand_l') * STATE_STRIDE + 7] = 0.5;
    sys.update(F.input(moving, c, F.flatProbe(0), 31 * F.DT));
    expect(sys.frame.restTime).toBe(0);
    const spinning = F.restPose();
    spinning[F.I('hand_l') * STATE_STRIDE + 12] = 1;
    sys.update(F.input(spinning, c, F.flatProbe(0), 32 * F.DT));
    expect(sys.frame.restTime).toBe(0);
  });

  it('reset() clears acceleration, air time, rest and posture timers', () => {
    const sys = createSensorSystem(F.RIG);
    const c0 = F.makeContacts();
    for (let i = 0; i < 10; i++) {
      const s = F.setUniformVelocity(F.restPose(undefined, [0, 3, 0]), [0, -i, 0]);
      sys.update(F.input(s, c0, F.flatProbe(0), i * F.DT));
    }
    expect(sys.frame.airTime).toBeGreaterThan(0);
    expect(Math.abs(sys.frame.comAcc[1]!)).toBeGreaterThan(1);
    sys.reset();
    expect(sys.frame.airTime).toBe(0);
    expect(Array.from(sys.frame.comAcc)).toEqual([0, 0, 0]);
    // first update after reset: no history
    const s = F.setUniformVelocity(F.restPose(undefined, [0, 3, 0]), [0, -20, 0]);
    sys.update(F.input(s, c0, F.flatProbe(0), 1));
    expect(Array.from(sys.frame.comAcc)).toEqual([0, 0, 0]);
    expect(sys.frame.airTime).toBe(0);

    // rest / posture timers
    const st = F.restPose();
    const c = F.groundContacts(st);
    run(sys, st, c, F.flatProbe(0), 20, 2);
    expect(sys.frame.restTime).toBeGreaterThan(0);
    expect(sys.frame.postureTime).toBeGreaterThan(0);
    sys.reset();
    sys.update(F.input(st, c, F.flatProbe(0), 3));
    expect(sys.frame.restTime).toBe(0);
    expect(sys.frame.postureTime).toBe(0);
    expect(sys.frame.posture).toBe('upright');
  });
});

describe('orientation robustness', () => {
  for (const psiDeg of [0, 40, 135, -100]) {
    it(`heading stays continuous while pitching the whole body 0..180°, yaw ${psiDeg}°`, () => {
      const sys = createSensorSystem(F.RIG);
      const psi = (psiDeg * Math.PI) / 180;
      for (let th = 0; th <= 180; th += 5) {
        const base = F.qMul(F.rotY(psiDeg), F.rotX(th));
        const s = F.restPose(base, [0, 2, 0]);
        sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), th * F.DT));
        const f = sys.frame;
        expect(angleDiff(f.heading, psi), `pitch ${th}`).toBeLessThan(1e-4);
        close(f.uprightness, Math.cos((th * Math.PI) / 180), 1e-5);
        close(f.tilt, (th * Math.PI) / 180, 1e-3);
        if (th > 0 && th < 180) {
          close(f.tiltDirection[0]!, Math.sin(psi), 1e-4);
          close(f.tiltDirection[2]!, Math.cos(psi), 1e-4);
        }
        expectNoNaN(f);
      }
    });
  }

  it('lying on either side and rolled: heading follows the yaw', () => {
    for (const psiDeg of [0, 70, -150]) {
      for (const roll of [90, -90, 60]) {
        const sys = createSensorSystem(F.RIG);
        const s = F.restPose(F.qMul(F.rotY(psiDeg), F.rotZ(roll)), [0, 1, 0]);
        sys.update(F.input(s, F.makeContacts()));
        expect(angleDiff(sys.frame.heading, (psiDeg * Math.PI) / 180)).toBeLessThan(1e-4);
      }
    }
  });
});

describe('property: random rigid transforms', () => {
  it('standing rest pose under random yaw / translation / ground height', () => {
    const r = F.rng(42);
    const ref = createSensorSystem(F.RIG);
    const s0 = F.restPose();
    run(ref, s0, F.groundContacts(s0));
    const com0 = F.comOf(s0);
    for (let i = 0; i < 60; i++) {
      const psiDeg = r() * 360 - 180;
      const y0 = r() * 10 - 5;
      const off: F.V3 = [r() * 100 - 50, y0, r() * 100 - 50];
      const s = F.restPose(F.rotY(psiDeg), off);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.groundContacts(s, y0, { tol: 2e-3 }), F.flatProbe(y0), 15);
      const f = sys.frame;
      const ec = F.qRotate(F.rotY(psiDeg), com0);
      for (let k = 0; k < 3; k++) close(f.com[k]!, ec[k]! + off[k]!, 1e-4);
      close(f.comHeight, com0[1], 1e-4);
      close(f.comMargin, ref.frame.comMargin, 1e-4);
      close(f.stabilityMargin, ref.frame.stabilityMargin, 1e-4);
      expect(angleDiff(f.heading, (psiDeg * Math.PI) / 180)).toBeLessThan(1e-4);
      expect(f.posture).toBe('upright');
      expect(f.supportCount).toBe(4);
      expectNoNaN(f);
    }
  });

  it('free-floating body under random 3D rotations: COM, |L| and energy are frame invariant', () => {
    const r = F.rng(99);
    const w: F.V3 = [0.4, -1.1, 0.8];
    const s0 = F.setRigidRotation(F.restPose(), F.comOf(F.restPose()), w);
    const ref = createSensorSystem(F.RIG);
    run(ref, s0, F.makeContacts());
    const L0 = Math.hypot(...ref.frame.angularMomentum);
    const com0 = F.comOf(s0);
    for (let i = 0; i < 30; i++) {
      const q = F.randomUnitQuat(r);
      const off: F.V3 = [r() * 20 - 10, 5 + r() * 5, r() * 20 - 10];
      const s = F.restPose(q, off);
      const c = F.comOf(s);
      const wq = F.qRotate(q, w);
      F.setRigidRotation(s, c, wq);
      const sys = createSensorSystem(F.RIG);
      run(sys, s, F.makeContacts());
      const f = sys.frame;
      const ec = F.qRotate(q, com0);
      for (let k = 0; k < 3; k++) close(f.com[k]!, ec[k]! + off[k]!, 1e-4);
      close(Math.hypot(...f.angularMomentum), L0, 1e-4 * L0);
      // L rotates with the body
      const Lr = F.qRotate(q, Array.from(ref.frame.angularMomentum));
      for (let k = 0; k < 3; k++) close(f.angularMomentum[k]!, Lr[k]!, 1e-4 * L0);
      close(f.kineticEnergy, ref.frame.kineticEnergy, 1e-4 * ref.frame.kineticEnergy);
      expect(f.airborne).toBe(true);
      expectNoNaN(f);
    }
  });
});
