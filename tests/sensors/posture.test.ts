import { describe, expect, it } from 'vitest';
import { createSensorSystem } from '../../src/sensors/index.js';
import { POSTURE_DWELL_TIME } from '../../src/sensors/config.js';
import type { Posture } from '../../src/sensors/types.js';
import * as F from './fixtures.js';
import { expectNoNaN } from './helpers.js';

type Sys = ReturnType<typeof createSensorSystem>;
const DWELL_FRAMES = Math.ceil(POSTURE_DWELL_TIME / F.DT - 1e-6); // 12 at 60 Hz

/** Pose placed on flat ground with contacts generated from its geometry. */
function grounded(s: Float32Array, y0 = 0): { s: Float32Array; c: ReturnType<typeof F.makeContacts> } {
  F.placeOnGround(s, y0);
  return { s, c: F.groundContacts(s, y0) };
}

function classify(s: Float32Array, frames = 3, y0 = 0): Sys {
  const g = grounded(s, y0);
  const sys = createSensorSystem(F.RIG);
  for (let i = 0; i < frames; i++) sys.update(F.input(g.s, g.c, F.flatProbe(y0), i * F.DT));
  return sys;
}

// ---- configurations ----------------------------------------------------------

const lying: Record<'prone' | 'supine' | 'side_l' | 'side_r', { base: F.Q4; deltas: Record<string, F.Q4> }> = {
  // Face down, head toward +Z; feet plantarflexed so the toes do not dig in.
  prone: { base: F.rotX(90), deltas: { foot_l: F.rotX(90), foot_r: F.rotX(90) } },
  // Face up; heels down.
  supine: { base: F.rotX(-90), deltas: {} },
  // Left side toward the ground: +X (left) -> -Y.
  side_l: { base: F.rotZ(-90), deltas: {} },
  side_r: { base: F.rotZ(90), deltas: {} },
};

/**
 * Long sitting: legs straight forward (hips flexed 90°), trunk upright, arms
 * reaching forward horizontally (hanging arms would reach below the seat).
 */
const seatedDeltas = { thigh_l: F.rotX(-90), thigh_r: F.rotX(-90), upperarm_l: F.rotX(-90), upperarm_r: F.rotX(-90) };
/** Kneeling upright: thighs vertical, shins flat behind, feet with their tops down. */
const kneelingDeltas = { shin_l: F.rotX(90), shin_r: F.rotX(90), foot_l: F.rotX(180), foot_r: F.rotX(180) };
/** Half-kneeling: left knee down, right foot planted with the thigh horizontal. */
const halfKneelDeltas = { shin_l: F.rotX(90), foot_l: F.rotX(180), thigh_r: F.rotX(-90), shin_r: F.rotX(0), foot_r: F.rotX(0) };
/** Crouch: hips flexed 70°, knees flexed 120° (shin back 50°), feet flat, trunk upright. */
const crouchDeltas = { thigh_l: F.rotX(-70), thigh_r: F.rotX(-70), shin_l: F.rotX(50), shin_r: F.rotX(50), foot_l: F.rotX(0), foot_r: F.rotX(0) };

/** Hands and knees: trunk pitched forward by phi (solved so hands and knees touch together), arms hanging. */
function allFoursPose(base?: F.Q4, offset?: F.V3): Float32Array {
  const pose = (phi: number): Float32Array =>
    F.articulatedPose(
      { pelvis: F.rotX(phi), upperarm_l: F.rotX(0), upperarm_r: F.rotX(0), thigh_l: F.rotX(0), thigh_r: F.rotX(0), ...kneelingDeltas },
      base,
      offset,
    );
  const gap = (phi: number): number => {
    const s = pose(phi);
    return F.partLowest(s, F.I('hand_l')) - F.partLowest(s, F.I('shin_l'));
  };
  let lo = 20, hi = 90; // gap(lo) > 0 (hands above knees), gap(hi) < 0
  expect(gap(lo)).toBeGreaterThan(0);
  expect(gap(hi)).toBeLessThan(0);
  for (let i = 0; i < 60; i++) {
    const mid = (lo + hi) / 2;
    if (gap(mid) > 0) lo = mid;
    else hi = mid;
  }
  return pose((lo + hi) / 2);
}

describe('posture classification of static configurations', () => {
  it('upright standing', () => {
    expect(classify(F.restPose()).frame.posture).toBe('upright');
  });

  for (const [name, cfg] of Object.entries(lying)) {
    for (const yaw of [0, 125]) {
      it(`${name} (yaw ${yaw}°)`, () => {
        const sys = classify(F.articulatedPose(cfg.deltas, F.qMul(F.rotY(yaw), cfg.base), [3, 0, -1]));
        expect(sys.frame.posture).toBe(name);
        expect(sys.frame.airborne).toBe(false);
        expect(sys.frame.timeToImpact.every((t) => t === Infinity)).toBe(true);
        expectNoNaN(sys.frame);
      });
    }
  }

  it('seated (long sitting) and on a raised floor', () => {
    expect(classify(F.articulatedPose(seatedDeltas)).frame.posture).toBe('seated');
    expect(classify(F.articulatedPose(seatedDeltas, F.rotY(-60)), 3, 1.2).frame.posture).toBe('seated');
    const sys = classify(F.articulatedPose(seatedDeltas));
    // The feet touch with their heels only, soles vertical: they must not support.
    expect(sys.frame.footL.contact || sys.frame.footR.contact).toBe(false);
  });

  it('kneeling (both knees) and half-kneeling', () => {
    const k = classify(F.articulatedPose(kneelingDeltas));
    expect(k.frame.posture).toBe('kneeling');
    expect(k.frame.footL.contact).toBe(false); // foot tops, not soles
    const h = classify(F.articulatedPose(halfKneelDeltas, F.rotY(30)));
    expect(h.frame.posture).toBe('kneeling');
    expect(h.frame.footR.contact).toBe(true);
  });

  it('crouched', () => {
    const s = F.articulatedPose(crouchDeltas);
    const sys = classify(s);
    expect(sys.frame.footL.contact && sys.frame.footR.contact).toBe(true);
    expect(sys.frame.posture).toBe('crouched');
  });

  it('all fours', () => {
    expect(classify(allFoursPose()).frame.posture).toBe('allFours');
    expect(classify(allFoursPose(F.rotY(-145), [10, 0, 4])).frame.posture).toBe('allFours');
  });

  it('upside down on the head -> other', () => {
    expect(classify(F.restPose(F.rotX(180))).frame.posture).toBe('other');
  });
});

describe('posture hysteresis', () => {
  for (const [name, cfg] of Object.entries(lying)) {
    it(`standing -> ${name}: switches only after the dwell time, then no flicker under noise`, () => {
      const sys = createSensorSystem(F.RIG);
      const stand = grounded(F.restPose());
      let t = 0;
      for (let i = 0; i < 10; i++, t += F.DT) sys.update(F.input(stand.s, stand.c, F.flatProbe(0), t));
      expect(sys.frame.posture).toBe('upright');
      const lie = grounded(F.articulatedPose(cfg.deltas, F.qMul(F.rotY(40), cfg.base)));
      const seq: Posture[] = [];
      for (let i = 0; i < DWELL_FRAMES + 3; i++, t += F.DT) {
        sys.update(F.input(lie.s, lie.c, F.flatProbe(0), t));
        seq.push(sys.frame.posture);
      }
      for (let i = 0; i < DWELL_FRAMES - 1; i++) expect(seq[i], `frame ${i}`).toBe('upright');
      expect(seq[seq.length - 1]).toBe(name);
      const switchFrame = seq.indexOf(name as Posture);
      expect(switchFrame).toBe(DWELL_FRAMES - 1);
      expect(sys.frame.postureTime).toBeGreaterThanOrEqual(POSTURE_DWELL_TIME);

      // Noise: every part jitters by up to 1 cm and 3° (≈ 0.05 rad) each frame; contacts
      // regenerated from the noisy pose with a generous tolerance (they flicker).
      const r = F.rng(name.length * 17 + 3);
      for (let i = 0; i < 180; i++, t += F.DT) {
        const noisy = F.perturb(lie.s, r, 0.01, 0.05);
        const c = F.groundContacts(noisy, 0, { tol: 0.01 });
        sys.update(F.input(noisy, c, F.flatProbe(0), t));
        expect(sys.frame.posture, `noisy frame ${i}`).toBe(name);
        expectNoNaN(sys.frame);
      }
    });
  }

  it('a candidate that alternates every frame never replaces the current posture', () => {
    const sys = createSensorSystem(F.RIG);
    const stand = grounded(F.restPose());
    const prone = grounded(F.articulatedPose(lying.prone.deltas, lying.prone.base));
    for (let i = 0; i < 120; i++) {
      const g = i % 2 ? prone : stand;
      sys.update(F.input(g.s, g.c, F.flatProbe(0), i * F.DT));
      expect(sys.frame.posture).toBe('upright');
    }
  });

  it('noisy standing and kneeling stay put', () => {
    for (const [deltas, expected] of [[{}, 'upright'], [kneelingDeltas, 'kneeling'], [seatedDeltas, 'seated']] as const) {
      const sys = createSensorSystem(F.RIG);
      const base = grounded(F.articulatedPose(deltas));
      const r = F.rng(5);
      for (let i = 0; i < 120; i++) {
        const noisy = F.perturb(base.s, r, 0.005, 0.03);
        sys.update(F.input(noisy, F.groundContacts(noisy, 0, { tol: 0.01 }), F.flatProbe(0), i * F.DT));
        expect(sys.frame.posture).toBe(expected);
      }
    }
  });
});
