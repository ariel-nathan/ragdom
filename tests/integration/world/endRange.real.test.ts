/**
 * Passive end-range torque (src/muscles/endRange.ts): zero away from the limits (it holds no posture),
 * restoring inside the end-range band even against a drive pushing past the limit, and a limp body
 * still comes to rest and sleeps. Opt-in (DEFAULT_END_RANGE_STIFFNESS 0): off by default it never acts.
 */
import { describe, expect, it } from 'vitest';
import { STATE_STRIDE } from '../../../src/core/types.js';
import type { Quat } from '../../../src/core/types.js';
import { qConj, qMul, qTwistAngle } from '../../../src/core/math.js';
import { createWorld } from '../../../src/world/index.js';
import { createHoldPose, definePose, limp, type HumanoidPoseSpec } from '../../../src/behaviours/index.js';
import { createLimitFrames, jointDelta } from '../../../src/rig/limits.js';
import type { Character } from '../../../src/world/types.js';
import type { MuscleSystem } from '../../../src/muscles/types.js';

const DEG = Math.PI / 180;
/** Per joint, the end-range torque applied in the last step (the muscle system is internal to the character). */
const erTorque = (c: Character): Float64Array => (c as unknown as { muscles: MuscleSystem }).muscles.endRangeTorque!;

async function ground(endRangeStiffness?: number, seed = 1) {
  const w = await createWorld({ seed, muscles: endRangeStiffness === undefined ? {} : { endRangeStiffness } });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
  return w;
}

/** Hinge angle (deg) of `joint` after holding `spec` (pelvis pinned, tone 1.5) for 2 s, and the end-range torque there. */
async function holdHinge(joint: string, spec: HumanoidPoseSpec, endRangeStiffness: number): Promise<{ angle: number; max: number; torque: number }> {
  const w = await ground(endRangeStiffness);
  try {
    const c = w.spawnCharacter({ position: [0, 0, 0] });
    c.setPinned('pelvis', true);
    c.behaviours.start(createHoldPose({ id: 'p', pose: (rig) => definePose(rig, spec, { limits: 'ignore' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
    for (let k = 0; k < 120; k++) w.step();
    const j = c.rig.jointIndex(joint), f = createLimitFrames(c.rig)[j]!;
    if (f.type !== 'hinge') throw new Error(`${joint} is not a hinge`);
    const st = c.sensors.states, ch = c.rig.jointChild[j]!, p = c.rig.partParent[ch]!;
    const q = (i: number): Quat => [st[i * STATE_STRIDE + 3]!, st[i * STATE_STRIDE + 4]!, st[i * STATE_STRIDE + 5]!, st[i * STATE_STRIDE + 6]!];
    const angle = qTwistAngle(jointDelta(f, qMul(qConj(q(p)), q(ch))), f.axis) / DEG;
    return { angle, max: f.max / DEG, torque: erTorque(c)[j]! };
  } finally {
    w.dispose();
  }
}

describe('passive end-range torque', () => {
  it('is off by default: no torque ever, even with a joint driven past its limit', async () => {
    const w = await ground();
    try {
      const c = w.spawnCharacter({ position: [0, 0, 0] });
      c.setPinned('pelvis', true);
      c.behaviours.start(createHoldPose({ id: 'p', pose: (rig) => definePose(rig, { shoulder: { flexion: 200 }, elbow: { flexion: 170 } }, { limits: 'ignore' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
      let worst = 0;
      for (let k = 0; k < 120; k++) {
        w.step();
        for (const t of erTorque(c)) worst = Math.max(worst, t);
      }
      expect(worst).toBe(0);
    } finally {
      w.dispose();
    }
  });

  it('is zero away from the limits: rest tone standing applies none', async () => {
    const w = await ground(1);
    try {
      const c = w.spawnCharacter({ position: [0, 0, 0] });
      c.behaviours.start(createHoldPose({ id: 'rest', pose: (rig) => definePose(rig, {}) }), { tone: 1 }, { fadeIn: 0 });
      let worst = 0;
      for (let k = 0; k < 120; k++) {
        w.step();
        for (const t of erTorque(c)) worst = Math.max(worst, t);
      }
      expect(worst).toBe(0);
    } finally {
      w.dispose();
    }
  });

  it('pushes back against a drive holding a joint past its limit (adds to the drive, not clamped by maxTorque)', async () => {
    // The static spring is capped by the 60 Hz stability bound of an external torque on the two links'
    // own inertias (about I·x / 2dt²), so against a drive it holds the joint only slightly inside the stop
    // (elbow 0.05°, knee 0.1°); it must still push back, never past the limit.
    for (const [joint, spec] of [
      ['elbow_l', { elbow: { flexion: 170 } }],
      ['knee_l', { knee: { flexion: 170 }, hip: { flexion: 60 } }],
    ] as const) {
      const off = await holdHinge(joint, spec, 0);
      const on = await holdHinge(joint, spec, 1);
      expect(off.angle, joint).toBeGreaterThan(off.max - 0.5); // the drive holds it on the hard stop
      expect(on.torque, joint).toBeGreaterThan(0);
      expect(on.angle, joint).toBeLessThan(off.angle);
      expect(on.angle, joint).toBeLessThan(on.max);
    }
  });

  it('cushions an arrival at the limit: a fast swing into the stop overshoots it less', async () => {
    const peak = async (K: number): Promise<number> => {
      const w = await ground(K);
      try {
        const c = w.spawnCharacter({ position: [0, 0, 0] });
        c.setPinned('pelvis', true);
        c.behaviours.start(createHoldPose({ id: 'p', pose: (rig) => definePose(rig, { shoulder: { flexion: 200 } }, { limits: 'ignore' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
        let worst = 0;
        for (let k = 0; k < 120; k++) {
          w.step();
          worst = Math.max(worst, c.diagnostics().maxLimitViolationDeg);
        }
        return worst;
      } finally {
        w.dispose();
      }
    };
    const off = await peak(0), on = await peak(1);
    expect(off).toBeGreaterThan(1);
    expect(on).toBeLessThan(off);
  });

  it('a limp body still comes to rest and sleeps (arrival damping only, no static spring while limp)', async () => {
    const w = await ground(1, 5);
    try {
      const c = w.spawnCharacter({ position: [0, 0, 0] });
      for (let k = 0; k < 60; k++) w.step();
      c.behaviours.start(limp, { rampTime: 0.3 });
      const awake = (): number => Array.from(c.bodies).filter((b) => w.backend.isActive(b)).length;
      let k = 0;
      while (awake() > 0 && k < 900) { w.step(); k++; }
      expect(awake()).toBe(0);
      for (let i = 0; i < 30; i++) w.step();
      expect(awake()).toBe(0);
      expect(Math.max(...erTorque(c))).toBe(0);
    } finally {
      w.dispose();
    }
  });
});
