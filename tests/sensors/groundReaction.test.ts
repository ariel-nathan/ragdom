/** Synthetic tests for the ground reaction / centre of pressure fields (contact impulse slots). */
import { describe, expect, it } from 'vitest';
import { createSensorSystem } from '../../src/sensors/index.js';
import { GRF_MIN_FORCE } from '../../src/sensors/config.js';
import * as F from './fixtures.js';

const close = (a: number, b: number, tol: number, msg = ''): void => {
  expect(Math.abs(a - b), `${msg} |${a} - ${b}| <= ${tol}`).toBeLessThanOrEqual(tol);
};
const FL = F.RIG.footL, FR = F.RIG.footR;
const Mg = F.RIG.totalMass * 9.81;

/** Rest stance with foot contacts at the sole corners; impulses per point from `w(part, x, z)`. */
function stance(w: (p: number, x: number, z: number) => number) {
  const s = F.restPose();
  const base = F.groundContacts(s);
  const c = F.makeContacts();
  for (let i = 0; i < base.count; i++) {
    const o = i * 9, d = base.data;
    const p = base.part[i]!;
    F.addContact(c, p, [d[o]!, d[o + 1]!, d[o + 2]!], [0, 1, 0], { impulse: w(p, d[o]!, d[o + 2]!) });
  }
  return { s, c };
}

describe('ground reaction', () => {
  it('force = impulse / dt per foot and in total; weightFraction; CoP = impulse-weighted contact points', () => {
    // Left foot: all impulse on its toe corners (z > foot centre); right foot uniform.
    const s0 = F.restPose();
    const zL = F.partPos(s0, FL)[2];
    const per = (Mg * F.DT) / 8; // 4 points per foot, total = M·g·dt
    const { s, c } = stance((p, _x, z) => (p === FL ? (z > zL ? 2 * per : 0) : per));
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    const f = sys.frame;
    close(f.footL.force, Mg / 2, 1e-6 * Mg, 'left');
    close(f.footR.force, Mg / 2, 1e-6 * Mg, 'right');
    close(f.groundForce, Mg, 1e-6 * Mg, 'total');
    close(f.weightFraction, 1, 1e-6);
    expect(f.footL.cop[2]!).toBeGreaterThan(zL + 0.1); // at the toe edge
    close(f.footL.copMargin, 0, 1e-6, 'CoP on the toe edge of the left support points');
    close(f.footR.cop[2]!, F.partPos(s0, FR)[2], 1e-6, 'uniform: centre');
    close(f.cop[0]!, (f.footL.cop[0]! + f.footR.cop[0]!) / 2, 1e-9, 'net = force-weighted mean');
    expect(f.footR.copMargin).toBeGreaterThan(0.04);
    expect(f.copMargin).toBeGreaterThan(0);
  });

  it('no impulses (backend without estimates) or below GRF_MIN_FORCE: force 0 / small, CoP NaN', () => {
    const { s, c } = stance(() => 0);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    expect(sys.frame.groundForce).toBe(0);
    expect(sys.frame.footL.force).toBe(0);
    expect(sys.frame.cop[0]).toBeNaN();
    expect(sys.frame.copMargin).toBeNaN();
    expect(sys.frame.footL.copMargin).toBeNaN();
    const small = stance(() => (0.5 * GRF_MIN_FORCE * F.DT) / 8);
    sys.update(F.input(small.s, small.c));
    expect(sys.frame.groundForce).toBeGreaterThan(0);
    expect(sys.frame.cop[1]).toBeNaN();
  });

  it('self contacts, negative and NaN impulses are ignored; non-foot contacts count in the total only', () => {
    const s = F.restPose();
    const c = F.makeContacts();
    const pl = F.partPos(s, FL);
    F.addContact(c, FL, [pl[0], 0, pl[2]], [0, 1, 0], { impulse: 1 });
    F.addContact(c, FL, [pl[0], 0, pl[2] + 0.05], [0, 1, 0], { impulse: -3 });
    F.addContact(c, FL, [pl[0], 0, pl[2] - 0.05], [0, 1, 0], { impulse: Number.NaN });
    F.addContact(c, FR, [0, 0.5, 0], [0, 1, 0], { impulse: 5, self: true });
    const h = F.partPos(s, F.I('hand_l'));
    F.addContact(c, F.I('hand_l'), [h[0], h[1], h[2]], [0, 1, 0], { impulse: 2 });
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    const f = sys.frame;
    close(f.footL.force, 1 / F.DT, 1e-6);
    expect(f.footR.force).toBe(0);
    close(f.groundForce, 3 / F.DT, 1e-6);
    close(f.cop[1]!, (2 * h[1]) / 3, 1e-6, 'net CoP includes the hand');
  });

  it('a loaded foot that is not supporting (no support points) has copMargin −Infinity', () => {
    const s = F.restPose(undefined, [0, 0.3, 0]);
    const c = F.makeContacts();
    const p = F.partPos(s, FL);
    F.addContact(c, FL, [p[0], p[1], p[2] + 0.13], [0, 0, -1], { impulse: 1 }); // wall
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    expect(sys.frame.footL.contact).toBe(false);
    expect(sys.frame.footL.copMargin).toBe(-Infinity);
  });
  it('copRaw: the unclamped world CoP (SensorInput.partCopRaw) with its margin; falls back to cop; NaN without force', () => {
    const s0 = F.restPose();
    const pL = F.partPos(s0, FL);
    const per = (Mg * F.DT) / 8;
    const { s, c } = stance(() => per);
    const sys = createSensorSystem(F.RIG);
    // no raw input: copRaw = cop, copRawMargin = copMargin
    sys.update(F.input(s, c));
    let f = sys.frame;
    for (let k = 0; k < 3; k++) close(f.footL.copRaw[k]!, f.footL.cop[k]!, 1e-12, `fallback ${k}`);
    close(f.footL.copRawMargin, f.footL.copMargin, 1e-12, 'fallback margin');
    // raw CoP 3 cm beyond the left sole's toe edge: cop stays inside, copRaw outside, margin ≈ −3 cm
    const raw = new Float64Array(3 * F.RIG.partCount).fill(Number.NaN);
    const zToe = Math.max(...Array.from({ length: f.footL.supportPointCount }, (_, i) => f.footL.supportPoints[2 * i + 1]!));
    raw.set([pL[0], 0, zToe + 0.03], 3 * FL);
    sys.update({ ...F.input(s, c), partCopRaw: raw });
    f = sys.frame;
    close(f.footL.copRaw[2]!, zToe + 0.03, 1e-12, 'raw z');
    close(f.footL.copRawMargin, -0.03, 1e-6, 'raw margin');
    expect(f.footL.copMargin).toBeGreaterThan(0);
    // a NaN raw entry (right foot) falls back to cop
    for (let k = 0; k < 3; k++) close(f.footR.copRaw[k]!, f.footR.cop[k]!, 1e-12, `right fallback ${k}`);
    // below GRF_MIN_FORCE: NaN
    const none = stance(() => 0);
    sys.update({ ...F.input(none.s, none.c), partCopRaw: raw });
    expect(sys.frame.footL.copRaw[0]).toBeNaN();
    expect(sys.frame.footL.copRawMargin).toBeNaN();
  });

  it('partForce: per-part normal force from the non-self slots (hands, pelvis, ... included)', () => {
    const s = F.restPose();
    const c = F.makeContacts();
    const pl = F.partPos(s, FL), h = F.partPos(s, F.I('hand_l')), pv = F.partPos(s, F.I('pelvis'));
    F.addContact(c, FL, [pl[0], 0, pl[2]], [0, 1, 0], { impulse: 1 });
    F.addContact(c, FL, [pl[0], 0, pl[2] + 0.05], [0, 1, 0], { impulse: 0.5 });
    F.addContact(c, F.I('hand_l'), [h[0], h[1], h[2]], [0, 1, 0], { impulse: 2 });
    F.addContact(c, F.I('pelvis'), [pv[0], pv[1], pv[2]], [0, 1, 0], { impulse: 3, self: true });
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, c));
    const pf = sys.frame.partForce;
    close(pf[FL]!, 1.5 / F.DT, 1e-3);
    close(pf[F.I('hand_l')]!, 2 / F.DT, 1e-3);
    expect(pf[F.I('pelvis')]).toBe(0);
    expect(pf[FR]).toBe(0);
    let tot = 0;
    for (let p = 0; p < F.RIG.partCount; p++) tot += pf[p]!;
    close(tot, sys.frame.groundForce, 1e-3, 'Σ partForce = groundForce');
  });
});
