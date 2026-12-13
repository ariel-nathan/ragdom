/**
 * Synthetic regression tests for the phase-2 terrain / balance signals: contact-point support
 * polygon (ledges), pendulum height on steps, capture point relative to a moving support,
 * ground body / velocity inputs (optional world fields), touching vs contact, sole corners,
 * foot yaw, phase time, optional rig fields.
 */
import { describe, expect, it } from 'vitest';
import { createSensorSystem } from '../../src/sensors/index.js';
import type { GroundProbe, PartContacts } from '../../src/sensors/types.js';
import type { RigInfo } from '../../src/rig/types.js';
import { CONTACT_STRIDE } from '../../src/backend/types.js';
import * as F from './fixtures.js';

const close = (a: number, b: number, tol: number, msg = ''): void => {
  expect(Math.abs(a - b), `${msg} |${a} - ${b}| <= ${tol}`).toBeLessThanOrEqual(tol);
};
const FL = F.RIG.footL, FR = F.RIG.footR;

/** Contacts restricted to points with z <= zMax (feet), plus `other` / `otherVelocity` when given. */
function filterContacts(c: PartContacts & { count: number }, keep: (part: number, x: number, y: number, z: number) => boolean): PartContacts & { count: number } {
  const out = F.makeContacts();
  for (let i = 0; i < c.count; i++) {
    const o = i * CONTACT_STRIDE;
    const d = c.data;
    if (!keep(c.part[i]!, d[o]!, d[o + 1]!, d[o + 2]!)) continue;
    F.addContact(out, c.part[i]!, [d[o]!, d[o + 1]!, d[o + 2]!], [d[o + 3]!, d[o + 4]!, d[o + 5]!]);
  }
  return out;
}

/** Ground at y0 for z <= edge, y1 beyond. */
const ledgeProbe = (edge: number, y0: number, y1: number): GroundProbe => (_x, z, fromY, out) => {
  const h = z <= edge ? y0 : y1;
  if (fromY < h) return false;
  out.height = h;
  out.normal[0] = 0;
  out.normal[1] = 1;
  out.normal[2] = 0;
  return true;
};

describe('support polygon from contact points (ledge)', () => {
  it('soles half over an edge: the polygon stops at the edge, supportCenter.y = the ledge top', () => {
    const y0 = 1;
    const s = F.restPose(undefined, [0, y0, 0]);
    const fz = F.partPos(s, FL)[2];
    const edge = fz; // edge under the sole centres
    const c = filterContacts(F.groundContacts(s, y0), (_p, _x, _y, z) => z <= edge + 1e-6);
    // The manifold of a sole clipped by the edge also has points on the edge line.
    for (const f of [FL, FR]) {
      const x = F.partPos(s, f)[0];
      F.addContact(c, f, [x - 0.04, y0, edge]);
      F.addContact(c, f, [x + 0.04, y0, edge]);
    }
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c, ledgeProbe(edge, y0, 0)));
    const f = sys.frame;
    expect(f.footL.contact && f.footR.contact).toBe(true);
    expect(f.supportCount).toBeGreaterThanOrEqual(3);
    for (let i = 0; i < f.supportCount; i++) expect(f.supportPolygon[2 * i + 1]!).toBeLessThanOrEqual(edge + 1e-6);
    close(f.supportCenter[1]!, y0, 1e-6, 'supportCenter.y');
    close(f.pendulumHeight, F.comOf(s)[1] - y0, 1e-6, 'pendulumHeight');
    expect(f.footL.supportPointCount).toBeGreaterThanOrEqual(2);
  });

  it('proximity support without contacts: corners over air are excluded (own corner probes)', () => {
    const y0 = 1;
    const s = F.restPose(undefined, [0, y0 + 0.004, 0]); // 4 mm above the ledge, no contacts
    const edge = F.partPos(s, FL)[2];
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.makeContacts(), ledgeProbe(edge, y0, 0)));
    const f = sys.frame;
    expect(f.footL.contact).toBe(true);
    expect(f.footL.supportPointCount).toBe(2); // heel corners only
    for (let i = 0; i < f.supportCount; i++) expect(f.supportPolygon[2 * i + 1]!).toBeLessThan(edge);
    // Corner clearances: 4 mm above the plane under the sole centre.
    for (let k = 0; k < 4; k++) close(f.footL.cornerClearance[k]!, 0.004, 1e-5, `corner ${k}`);
  });

  it('the polygon may have 1-2 vertices (standing on an edge) and margins stay finite', () => {
    const s = F.restPose();
    const c = F.makeContacts();
    const pl = F.partPos(s, FL), pr = F.partPos(s, FR);
    F.addContact(c, FL, [pl[0], 0, pl[2]]);
    F.addContact(c, FR, [pr[0], 0, pr[2]]);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    expect(sys.frame.supportCount).toBe(2);
    expect(Number.isFinite(sys.frame.stabilityMargin)).toBe(true);
    expect(sys.frame.stabilityMargin).toBeLessThanOrEqual(0);
  });
});

describe('pendulum height and the capture point on steps', () => {
  it('feet on a step, COM over the lower floor: omega0 uses the height above the support, not comHeight', () => {
    const yStep = 0.15;
    const s = F.restPose(undefined, [0, yStep, 0]);
    const com = F.comOf(s);
    // Step under the feet only (z <= feet front), floor at 0 under the COM? The COM is above the
    // feet here, so use a probe whose ground under the COM column (|x| < 0.05) is 0.
    const probe: GroundProbe = (x, _z, fromY, out) => {
      const h = Math.abs(x) < 0.05 ? 0 : yStep;
      if (fromY < h) return false;
      out.height = h;
      out.normal[0] = 0;
      out.normal[1] = 1;
      out.normal[2] = 0;
      return true;
    };
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s, yStep), probe));
    const f = sys.frame;
    close(f.comHeight, com[1], 1e-6, 'comHeight above the floor under the COM');
    close(f.pendulumHeight, com[1] - yStep, 1e-6, 'pendulumHeight above the support');
    close(f.omega0, Math.sqrt(9.81 / (com[1] - yStep)), 1e-6, 'omega0');
    close(f.capturePoint[1]!, yStep, 1e-6, 'capturePoint.y = support level');
  });

  it('no support: pendulumHeight = comHeight and the capture point y is the ground under the COM', () => {
    const s = F.restPose(undefined, [0, 2, 0]);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.makeContacts(), F.flatProbe(0.3)));
    close(sys.frame.pendulumHeight, sys.frame.comHeight, 1e-12);
    close(sys.frame.capturePoint[1]!, 0.3, 1e-9);
  });
});

describe('moving support (optional world inputs)', () => {
  const v = 1.2;
  function movingInputs(withOther: boolean, probeVel: boolean) {
    const s = F.setUniformVelocity(F.restPose(), [v, 0, 0]);
    const c = F.groundContacts(s);
    const cc: PartContacts & { count: number } = withOther
      ? Object.assign(c, { other: new Int32Array(256).fill(42), otherVelocity: new Float32Array(256 * 3).map((_, i) => (i % 3 === 0 ? v : 0)) })
      : c;
    const flat = F.flatProbe(0);
    const probe: GroundProbe = (x, z, fromY, out) => {
      if (!flat(x, z, fromY, out)) return false;
      if (probeVel) {
        out.body = 43;
        if (out.velocity) {
          out.velocity[0] = v;
          out.velocity[1] = 0;
          out.velocity[2] = 0;
        }
      }
      return true;
    };
    return { s, c: cc, probe };
  }

  it('contacts with otherVelocity: the capture point uses the velocity relative to the support (stable)', () => {
    const still = createSensorSystem(F.RIG);
    const r = F.restPose();
    still.update(F.input(r, F.groundContacts(r)));
    const { s, c, probe } = movingInputs(true, false);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c, probe));
    const f = sys.frame;
    close(f.groundVelocity[0]!, v, 1e-6, 'frame.groundVelocity');
    close(f.footL.groundVelocity[0]!, v, 1e-6, 'foot groundVelocity');
    expect(f.footL.groundBody).toBe(42);
    close(f.capturePoint[0]!, still.frame.capturePoint[0]!, 1e-6, 'CP x as if at rest');
    close(f.stabilityMargin, still.frame.stabilityMargin, 1e-6, 'margin as if at rest');
    close(f.footL.slipSpeed, 0, 1e-6, 'no slip relative to the support');
  });

  it('without the optional inputs the support is assumed static (moving reads as unstable)', () => {
    const { s, c } = movingInputs(false, false);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    const f = sys.frame;
    expect(Array.from(f.groundVelocity)).toEqual([0, 0, 0]);
    expect(f.footL.groundBody).toBe(-1);
    expect(f.stabilityMargin).toBeLessThan(0);
  });

  it('probe body / velocity are used when contacts do not carry them', () => {
    const { s, c, probe } = movingInputs(false, true);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c, probe));
    const f = sys.frame;
    expect(f.footL.groundBody).toBe(43);
    close(f.groundVelocity[0]!, v, 1e-6);
    expect(f.stabilityMargin).toBeGreaterThan(0);
  });

  it('a probe that does not write velocity (NaN sentinel) gives zero ground velocity, not NaN', () => {
    const s = F.restPose();
    const probe: GroundProbe = (x, z, fromY, out) => {
      const ok = F.flatProbe(0)(x, z, fromY, out);
      out.body = 5;
      return ok;
    };
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s), probe));
    expect(Array.from(sys.frame.footL.groundVelocity)).toEqual([0, 0, 0]);
    expect(sys.frame.footL.groundBody).toBe(5);
  });

  it('a sudden support acceleration shows as a margin drop (relative velocity changes)', () => {
    const { s } = movingInputs(true, false);
    const sys = createSensorSystem(F.RIG);
    // Support jumps to 1.2 + 0.5 m/s under a body still moving at 1.2 m/s.
    const c = Object.assign(F.groundContacts(s), { other: new Int32Array(256).fill(1), otherVelocity: new Float32Array(256 * 3).map((_, i) => (i % 3 === 0 ? v + 0.5 : 0)) });
    sys.update(F.input(s, c));
    expect(sys.frame.stabilityMargin).toBeLessThan(0);
    expect(sys.frame.fallDirection[0]!).toBeLessThan(0); // falls backward relative to the support motion
  });
});

describe('foot signals: touching, corners, yaw, phase time', () => {
  it('touching = any contact; contact = supporting (a wall contact only touches)', () => {
    const s = F.restPose(undefined, [0, 0.3, 0]);
    const c = F.makeContacts();
    const p = F.partPos(s, FL);
    F.addContact(c, FL, [p[0], p[1], p[2] + 0.1], [0, 0, -1]); // wall in front of the toe
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    expect(sys.frame.footL.touching).toBe(true);
    expect(sys.frame.footL.contact).toBe(false);
    expect(sys.frame.footR.touching).toBe(false);
  });

  it('corners and yaw follow a yawed foot; corner clearance on flat ground is ~0', () => {
    const s = F.restPose(F.rotY(30));
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s)));
    const f = sys.frame;
    close(f.footL.yaw, (30 * Math.PI) / 180, 1e-6, 'yaw');
    const q = F.partQuat(s, FL), x = F.partPos(s, FL);
    const sh = (F.RIG.def.parts[FL]!.shape as unknown as { halfExtents: [number, number, number] }).halfExtents;
    const toeLeft = F.qRotate(q, [sh[0], -sh[1], sh[2]]);
    for (let k = 0; k < 3; k++) close(f.footL.corners[k]!, x[k]! + toeLeft[k]!, 1e-6, `toe-left ${k}`);
    for (let k = 0; k < 4; k++) close(f.footL.cornerClearance[k]!, 0, 1e-5, `clearance ${k}`);
    // Heel-right is corner 2.
    const heelRight = F.qRotate(q, [-sh[0], -sh[1], -sh[2]]);
    close(f.footL.corners[6]!, x[0] + heelRight[0], 1e-6);
  });

  it('phaseTime counts time since the last support change and resets on change', () => {
    const s = F.restPose();
    const sys = createSensorSystem(F.RIG);
    const stance = F.groundContacts(s);
    for (let i = 0; i < 10; i++) sys.update(F.input(s, stance, F.flatProbe(0), i * F.DT));
    close(sys.frame.footL.phaseTime, 9 * F.DT, 1e-9, 'stance time');
    const lifted = F.translate(F.restPose(), [0, 0.2, 0]);
    sys.update(F.input(lifted, F.makeContacts(), F.flatProbe(0), 10 * F.DT));
    expect(sys.frame.footL.contact).toBe(false);
    expect(sys.frame.footL.phaseTime).toBe(0);
    sys.update(F.input(lifted, F.makeContacts(), F.flatProbe(0), 11 * F.DT));
    close(sys.frame.footL.phaseTime, F.DT, 1e-9, 'swing time');
    sys.reset();
    expect(sys.frame.footL.phaseTime).toBe(0);
  });

  it('heel corner clearance on a raised toe (foot pitched up 20°)', () => {
    const s = F.articulatedPose({ foot_l: F.rotX(-20) });
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s, F.bodyLowest(s), { tol: 0.002 }), F.flatProbe(F.bodyLowest(s))));
    const cc = sys.frame.footL.cornerClearance;
    // Toe corners (0,1) higher than heel corners (2,3).
    expect(Math.min(cc[0]!, cc[1]!)).toBeGreaterThan(Math.max(cc[2]!, cc[3]!) + 0.05);
  });
});

describe('optional rig fields', () => {
  it('partInertiaDiag replaces the shape inertia in angular momentum / kinetic energy', () => {
    const s = F.setRigidRotation(F.restPose(undefined, [0, 2, 0]), F.comOf(F.restPose(undefined, [0, 2, 0])), [0, 2, 0]);
    const base = createSensorSystem(F.RIG);
    base.update(F.input(s, F.makeContacts()));
    // Same rig with a per-part inertia of 0 (point masses): only the orbital terms remain.
    const rig0 = { ...F.RIG, partInertiaDiag: new Float64Array(3 * F.P) } as RigInfo;
    const zero = createSensorSystem(rig0);
    zero.update(F.input(s, F.makeContacts()));
    expect(zero.frame.angularMomentum[1]!).toBeLessThan(base.frame.angularMomentum[1]! - 1e-3);
    expect(zero.frame.kineticEnergy).toBeLessThan(base.frame.kineticEnergy);
    // Wrong length: ignored (fallback to shapes).
    const rigBad = { ...F.RIG, partInertiaDiag: new Float64Array(3) } as RigInfo;
    const bad = createSensorSystem(rigBad);
    bad.update(F.input(s, F.makeContacts()));
    close(bad.frame.angularMomentum[1]!, base.frame.angularMomentum[1]!, 1e-9);
  });

  it('stature from the rig (when present) scales the posture thresholds', () => {
    // Crouch rule uses pelvis height vs CROUCH_MAX_PELVIS_HEIGHT·stature: a much taller declared
    // stature makes a rest stance read as crouched only through the pelvis test.
    const s = F.restPose();
    const tall = createSensorSystem({ ...F.RIG, stature: 10 } as RigInfo);
    const normal = createSensorSystem(F.RIG);
    for (let i = 0; i < 30; i++) {
      tall.update(F.input(s, F.groundContacts(s), F.flatProbe(0), i * F.DT));
      normal.update(F.input(s, F.groundContacts(s), F.flatProbe(0), i * F.DT));
    }
    expect(normal.frame.posture).toBe('upright');
    expect(tall.frame.posture).toBe('crouched');
  });
});
