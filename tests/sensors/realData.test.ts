/**
 * Synthetic regressions for sensor mis-tunes found against the real Jolt simulation
 * (tests/integration/sensors). Each case reproduces the real-data situation with fixtures.
 */
import { describe, expect, it } from 'vitest';
import { createSensorSystem } from '../../src/sensors/index.js';
import { TTI_FREEFALL_MIN_DOWN_ACC } from '../../src/sensors/config.js';
import { GRAVITY, STATE_STRIDE } from '../../src/core/types.js';
import * as F from './fixtures.js';
import { close, expectNoNaN } from './helpers.js';

const g = GRAVITY;

describe('time to impact while airborne needs measured free fall', () => {
  it('held motionless in the air (pinned pelvis, real data): Infinity after the first update', () => {
    const s = F.restPose(undefined, [0, 1.3 - 0.95, 0]);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), 0));
    // First update: no acceleration known yet -> assumed ballistic.
    expect(sys.frame.airborne).toBe(true);
    expect(Number.isFinite(sys.frame.timeToImpact[1]!)).toBe(true);
    for (let i = 1; i < 5; i++) {
      sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), i * F.DT));
      expect(sys.frame.airborne).toBe(true);
      expect(Array.from(sys.frame.timeToImpact)).toEqual([Infinity, Infinity, Infinity]);
      expect(sys.frame.stabilityMargin).toBe(-Infinity);
    }
    expectNoNaN(sys.frame);
  });

  it('released from the hold: the first free-fall step already predicts the impact', () => {
    const s = F.restPose(undefined, [0, 0.5, 0]);
    const sys = createSensorSystem(F.RIG);
    for (let i = 0; i < 3; i++) sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), i * F.DT));
    expect(sys.frame.timeToImpact[2]).toBe(Infinity);
    // One step of free fall: every part gains −g·dt of vertical velocity.
    const vy = -g * F.DT;
    F.setUniformVelocity(s, [0, vy, 0]);
    sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), 3 * F.DT));
    const f = sys.frame;
    // Smoothed acceleration after one raw −g sample: about −g/2, past the −0.3 g gate.
    expect(f.comAcc[1]!).toBeLessThan(-TTI_FREEFALL_MIN_DOWN_ACC * g);
    const p = F.I('pelvis');
    const d = F.partPos(s, p)[1] - (1.07 - 0.9) / 2;
    close(f.timeToImpact[2]!, (vy + Math.sqrt(vy * vy + 2 * g * d)) / g, 1e-6);
  });

  it('moving down fast while airborne still predicts even without measured acceleration (thrown down)', () => {
    const s = F.setUniformVelocity(F.restPose(undefined, [0, 1, 0]), [0, -2, 0]);
    const sys = createSensorSystem(F.RIG);
    for (let i = 0; i < 3; i++) sys.update(F.input(s, F.makeContacts(), F.flatProbe(0), i * F.DT));
    expect(Number.isFinite(sys.frame.timeToImpact[1]!)).toBe(true);
  });
});

describe('fallDirection once the capture point is outside the support polygon', () => {
  it('pushed sideways: the exit direction (edge normal), not the centroid direction (real side pushes: 17–32° off)', () => {
    // Real data: the standing COM sits ~3–4 cm from the sole centroid fore-aft, so after a sideways
    // push centroid→CP pointed 17–32° off the push; the COM went within 5–21° of the push.
    const s = F.restPose();
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s), F.flatProbe(0), 0));
    const centre = [sys.frame.supportCenter[0]!, sys.frame.supportCenter[2]!];
    const com = F.comOf(s);
    expect(Math.abs(com[2] - centre[1]!)).toBeGreaterThan(0.01); // the fore-aft offset that biased the old definition
    F.setUniformVelocity(s, [0.5, 0, 0]); // to the left (+X)
    sys.update(F.input(s, F.groundContacts(s), F.flatProbe(0), F.DT));
    const f = sys.frame;
    expect(f.stabilityMargin).toBeLessThan(-0.005);
    // Left edge of the two-sole hull is parallel to Z: exit direction = +X.
    close(f.fallDirection[0]!, 1, 1e-6);
    close(f.fallDirection[2]!, 0, 1e-6);
    const oldDir = Math.atan2(f.capturePoint[0]! - centre[0]!, f.capturePoint[2]! - centre[1]!);
    expect(Math.abs(oldDir - Math.PI / 2)).toBeGreaterThan(Math.PI / 180); // the centroid definition was off
  });

  it('inside the polygon it still points from the support centre to the capture point', () => {
    const s = F.setUniformVelocity(F.restPose(), [0.02, 0, 0]);
    const sys = createSensorSystem(F.RIG);
    sys.update(F.input(s, F.groundContacts(s), F.flatProbe(0), 0));
    const f = sys.frame;
    expect(f.stabilityMargin).toBeGreaterThan(0);
    const ox = f.capturePoint[0]! - f.supportCenter[0]!, oz = f.capturePoint[2]! - f.supportCenter[2]!;
    close(f.fallDirection[0]!, ox / Math.hypot(ox, oz), 1e-9);
    close(f.fallDirection[2]!, oz / Math.hypot(ox, oz), 1e-9);
  });
});

describe('crouched by knee flexion (library crouch only lowers the pelvis ~6 cm)', () => {
  function classify(deltas: Record<string, F.Q4>, frames = 3): ReturnType<typeof createSensorSystem> {
    const s = F.articulatedPose(deltas);
    F.placeOnGround(s, 0);
    const c = F.groundContacts(s, 0);
    const sys = createSensorSystem(F.RIG);
    for (let i = 0; i < frames; i++) sys.update(F.input(s, c, F.flatProbe(0), i * F.DT));
    return sys;
  }
  it('ready crouch: hips 19°, knees 38°, feet flat -> crouched although the pelvis is high', () => {
    const sys = classify({ thigh_l: F.rotX(-19), thigh_r: F.rotX(-19), shin_l: F.rotX(19), shin_r: F.rotX(19), foot_l: F.rotX(0), foot_r: F.rotX(0) });
    const pelvisY = sys.frame.states[F.I('pelvis') * STATE_STRIDE + 1]!;
    expect(pelvisY).toBeGreaterThan(0.42 * F.RIG.def.stature); // the height rule alone says upright
    expect(sys.frame.footL.contact && sys.frame.footR.contact).toBe(true);
    expect(sys.frame.posture).toBe('crouched');
  });
  it('knees bent 20° only -> upright', () => {
    const sys = classify({ thigh_l: F.rotX(-10), thigh_r: F.rotX(-10), shin_l: F.rotX(10), shin_r: F.rotX(10), foot_l: F.rotX(0), foot_r: F.rotX(0) });
    expect(sys.frame.posture).toBe('upright');
  });
  it('one foot lifted (one knee bent 90°) -> upright, single-foot support', () => {
    const sys = classify({ thigh_l: F.rotX(-45), shin_l: F.rotX(45) });
    expect(sys.frame.footL.contact).toBe(false);
    expect(sys.frame.footR.contact).toBe(true);
    expect(sys.frame.supportCount).toBe(4);
    expect(sys.frame.posture).toBe('upright');
  });
});
