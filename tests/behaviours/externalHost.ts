/**
 * A synthetic "host animation" for the external pose source tests: one of ragdom's own gaits (the clip gait by default,
 * or the procedural createAnimatedGait) standing, starting, walking and turning, played by a host that integrates its
 * own root, sampled on a fine clock (HOST_HZ) so that the true pose is known at every time a 30 / 60 / 144 Hz renderer
 * or a 60 Hz physics step asks for.
 */
import type { RigInfo } from '../../src/rig/types.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
import { createAnimatedGait } from '../../src/behaviours/library/locomotion/animated/animatedGait.js';
import { createClipGait } from '../../src/behaviours/library/locomotion/animated/clipGait.js';
import type { GaitPoseSource } from '../../src/behaviours/library/locomotion/gaitSource.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';

/** Fine clock of the recorded host trajectory (a multiple of 30, 60 and 144). */
export const HOST_HZ = 1440;

export interface HostTrack {
  readonly rig: RigInfo;
  readonly frames: number;
  /** 7 floats per part per frame (position = part centre of mass, rotation xyzw: absolute world rotation). */
  readonly states: Float64Array;
  /** Part states at time t (s), nearest fine frame. */
  at(t: number): Float64Array;
}

/**
 * Record `duration` s of the host walking from (x0, z0) with heading h0; command(t) → [speed, turnRate].
 */
export function recordHost(rig: RigInfo, duration: number, command: (t: number) => readonly [number, number], anim: 'procedural' | 'clip' = 'clip', x0 = 0, z0 = 0, h0 = 0): HostTrack {
  const P = rig.partCount, N = Math.ceil(duration * HOST_HZ) + 1, dt = 1 / HOST_HZ;
  const g: GaitPoseSource = anim === 'clip' ? createClipGait(rig) : createAnimatedGait(rig), s = createGaitSample(rig);
  const states = new Float64Array(N * 7 * P), fk = new Float64Array(7 * P);
  const pos = new Float64Array(3), rot = new Float64Array(4);
  let x = x0, z = z0, h = h0;
  g.reset!(0, 0);
  for (let i = 0; i < N; i++) {
    const t = i * dt;
    const [v, w] = command(t);
    g.setCommand!(v, w);
    g.sample(t, s);
    // root motion of the step before this sample (the host's own integration)
    if (i > 0) {
      h += s.yawRate * dt;
      const c = Math.cos(h), sn = Math.sin(h), lx = s.rootVelocity[0]!, lz = s.rootVelocity[2]!;
      x += (c * lx + sn * lz) * dt; z += (-sn * lx + c * lz) * dt;
    }
    const c = Math.cos(h), sn = Math.sin(h), pp = s.pelvisPosition!;
    pos[0] = x + c * pp[0]! + sn * pp[2]!; pos[1] = pp[1]!; pos[2] = z - sn * pp[0]! + c * pp[2]!;
    const qy = Math.sin(0.5 * h), qw = Math.cos(0.5 * h), pr = s.pelvisRotation;
    rot[0] = qw * pr[0]! + qy * pr[2]!; rot[1] = qw * pr[1]! + qy * pr[3]!; rot[2] = qw * pr[2]! - qy * pr[0]!; rot[3] = qw * pr[3]! - qy * pr[1]!;
    forwardKinematics(rig, s.pose, pos, rot, fk, 7);
    states.set(fk, i * 7 * P);
  }
  const view = new Float64Array(7 * P);
  return {
    rig, frames: N, states,
    at(t: number): Float64Array {
      const i = Math.max(0, Math.min(N - 1, Math.round(t * HOST_HZ)));
      view.set(states.subarray(i * 7 * P, (i + 1) * 7 * P));
      return view;
    },
  };
}

/** Largest distance (m) between the part positions of two state arrays (stride 7 or STATE_STRIDE for `b`). */
export function maxPartError(P: number, a: ArrayLike<number>, b: ArrayLike<number>, strideB: number): number {
  let m = 0;
  for (let p = 0; p < P; p++) {
    const d = Math.hypot(a[7 * p]! - b[strideB * p]!, a[7 * p + 1]! - b[strideB * p + 1]!, a[7 * p + 2]! - b[strideB * p + 2]!);
    if (d > m) m = d;
  }
  return m;
}
