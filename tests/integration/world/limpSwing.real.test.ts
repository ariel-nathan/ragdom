/**
 * A limp limb is damped: released from a raised pose it swings once or twice and hangs. The dry
 * passive friction is too small to absorb swing energy (a limp body must fold; limpFold.real.test.ts),
 * so motor-off joints get velocity-proportional damping (DEFAULT_PASSIVE_DAMPING). Without it an arm
 * released forward over a pinned pelvis was still swinging after 10 s.
 */
import { describe, expect, it } from 'vitest';
import { POSE_STRIDE, STATE_STRIDE } from '../../../src/core/types.js';
import type { Quat, Vec3 } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createHoldPose, definePose, limp, type HumanoidPoseSpec } from '../../../src/behaviours/index.js';
import { passiveDampingCoefficients } from '../../../src/muscles/muscles.js';
import { createRigInfo } from '../../../src/rig/rigInfo.js';
import { HUMANOID } from '../../../src/rig/humanoid.js';

type Shoulder = NonNullable<HumanoidPoseSpec['shoulder']>;

/** Hand speed (m/s) below which the arm counts as at rest. */
const AT_REST = 0.05;

/** Seconds after going limp until the left hand stays below AT_REST, over `seconds` (that value = never). */
async function releaseArm(posture: 'standing' | 'supine', shoulder: Shoulder, passiveDamping?: number, seconds = 10): Promise<number> {
  const w = await createWorld({ seed: 5, muscles: passiveDamping === undefined ? {} : { passiveDamping } });
  try {
    w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
    const lift = posture === 'supine' ? 0.3 : 0;
    const c = w.spawnCharacter({ position: [0, lift, 0] });
    const P = c.rig.partCount;
    if (posture === 'supine') {
      // every body turned -90° about X around the feet point: lying on the back, head towards -Z
      const s = Math.SQRT1_2, rw = s, rx = -s;
      const pp = new Float32Array(POSE_STRIDE * P);
      w.backend.readPoses(c.bodies, pp);
      for (let i = 0; i < P; i++) {
        const o = POSE_STRIDE * i;
        const y = pp[o + 1]! - lift;
        const qx = pp[o + 3]!, qy = pp[o + 4]!, qz = pp[o + 5]!, qw = pp[o + 6]!;
        const q: Quat = [rw * qx + rx * qw, rw * qy - rx * qz, rw * qz + rx * qy, rw * qw - rx * qx];
        const p: Vec3 = [pp[o]!, pp[o + 2]! + 0.13, -y];
        w.backend.setBodyPose(c.bodies[i]!, p, q);
      }
    } else c.setPinned('pelvis', true);
    c.behaviours.start(createHoldPose({ id: 'swing.arm', pose: (rig) => definePose(rig, { shoulder }, { limits: 'clamp' }) }), { tone: 1.5 }, { fadeIn: 0.3 });
    for (let k = 0; k < 120; k++) w.step();
    c.behaviours.start(limp, {});
    const st = new Float32Array(STATE_STRIDE * P);
    const o = STATE_STRIDE * c.rig.handL;
    let last = 0;
    for (let k = 1; k <= 60 * seconds; k++) {
      w.step();
      w.backend.readStates(c.bodies, st);
      if (Math.hypot(st[o + 7]!, st[o + 8]!, st[o + 9]!) > AT_REST) last = k / 60;
    }
    return last;
  } finally {
    w.dispose();
  }
}

describe('passive damping of limp joints', () => {
  it('coefficients: from the hanging limb, 0 on the spine, proportional to the ratio', () => {
    const rig = createRigInfo(HUMANOID);
    const a = passiveDampingCoefficients(rig, 0.4), b = passiveDampingCoefficients(rig, 0.2);
    for (let j = 0; j < rig.jointCount; j++) {
      if (rig.jointRegion[j] === 'spine') expect(a[j]).toBe(0);
      else expect(a[j]).toBeGreaterThan(0);
      expect(b[j]).toBeCloseTo(a[j]! / 2, 9);
    }
    const sh = rig.jointNames.indexOf('shoulder_l'), el = rig.jointNames.indexOf('elbow_l');
    expect(a[sh]).toBeGreaterThan(1.5); // whole arm: ~2.1 N·m·s/rad
    expect(a[el]).toBeLessThan(a[sh]! / 3); // forearm and hand only
  });

  const STANDING: readonly Shoulder[] = [{ flexion: 90 }, { flexion: 60 }, { flexion: 45, abduction: 60 }, { abduction: 90 }];
  for (const sh of STANDING) {
    it(`arm released over limp, pelvis pinned standing (shoulder ${JSON.stringify(sh)}): at rest within 3 s`, async () => {
      expect(await releaseArm('standing', sh)).toBeLessThanOrEqual(3);
    }, 60_000);
  }

  const SUPINE: readonly Shoulder[] = [{ flexion: 90, abduction: 20 }, { flexion: 90, abduction: -10 }, { flexion: 150 }];
  for (const sh of SUPINE) {
    it(`arm released over limp, lying on the back (shoulder ${JSON.stringify(sh)}): at rest within 2 s`, async () => {
      expect(await releaseArm('supine', sh)).toBeLessThanOrEqual(2);
    }, 60_000);
  }

  // Watched past 10 s: the arm still swings at 10 s with a peak hand speed of ~0.4 m/s, so whether the very last step of a
  // 10 s window is above AT_REST depends on where in a swing it falls (a turning point read 9.97 s).
  it('without the damping the forward-raised arm is still swinging after 10 s (the test can fail)', async () => {
    expect(await releaseArm('standing', { flexion: 90 }, 0, 12)).toBeGreaterThan(10);
  }, 60_000);
});
