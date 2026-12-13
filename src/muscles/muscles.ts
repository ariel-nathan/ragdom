import type { PhysicsBackend } from '../backend/types.js';
import type { ControlFrame } from '../behaviours/types.js';
import { TONE_MAX } from '../behaviours/types.js';
import type { RigInfo } from '../rig/types.js';
import type { MuscleOptions, MuscleSystem } from './types.js';
import { DEFAULT_PASSIVE_FRICTION } from './types.js';

/**
 * Create the muscle system of one character.
 * `joints` are the backend joint ids per rig joint, `bodies` the backend body ids per part.
 */
export function createMuscleSystem(
  backend: PhysicsBackend,
  rig: RigInfo,
  bodies: Int32Array,
  joints: Int32Array,
  options: MuscleOptions = {},
): MuscleSystem {
  const J = rig.jointCount;
  const passive = options.passiveFriction ?? DEFAULT_PASSIVE_FRICTION;
  const minTone = options.minTone ?? 1e-3;
  // Per joint: Rp0⁻¹ (conjugate of the parent's rest rotation) and Rc0.
  const rp0inv = new Float64Array(J * 4);
  const rc0 = new Float64Array(J * 4);
  for (let j = 0; j < J; j++) {
    const c = rig.jointChild[j]!;
    const p = rig.partParent[c]!;
    const R = rig.partRestRotation;
    rp0inv[j * 4] = -R[p * 4]!;
    rp0inv[j * 4 + 1] = -R[p * 4 + 1]!;
    rp0inv[j * 4 + 2] = -R[p * 4 + 2]!;
    rp0inv[j * 4 + 3] = R[p * 4 + 3]!;
    rc0.set(R.subarray(c * 4, c * 4 + 4), j * 4);
  }
  const targets = new Float32Array(J * 4);
  const drives = new Float32Array(J * 3);
  const point: [number, number, number] = [0, 0, 0];
  const vec: [number, number, number] = [0, 0, 0];

  function setFriction(): void {
    for (let j = 0; j < J; j++) backend.setJointFriction(joints[j]!, passive * rig.jointMaxTorque[j]!);
  }
  setFriction();

  const sys: MuscleSystem & { assistForce: number; assistTorque: number } = {
    targets,
    drives,
    assistForce: 0,
    assistTorque: 0,

    apply(frame: ControlFrame): void {
      const pose = frame.pose;
      for (let j = 0; j < J; j++) {
        const k4 = j * 4;
        // D_j (normalised defensively)
        let dx = pose[k4]!, dy = pose[k4 + 1]!, dz = pose[k4 + 2]!, dw = pose[k4 + 3]!;
        const l = Math.hypot(dx, dy, dz, dw);
        if (l > 1e-9) {
          dx /= l; dy /= l; dz /= l; dw /= l;
        } else {
          dx = 0; dy = 0; dz = 0; dw = 1;
        }
        // a = Rp0⁻¹ · D
        const ax = rp0inv[k4]!, ay = rp0inv[k4 + 1]!, az = rp0inv[k4 + 2]!, aw = rp0inv[k4 + 3]!;
        const tx = aw * dx + ax * dw + ay * dz - az * dy;
        const ty = aw * dy - ax * dz + ay * dw + az * dx;
        const tz = aw * dz + ax * dy - ay * dx + az * dw;
        const tw = aw * dw - ax * dx - ay * dy - az * dz;
        // q = a · Rc0
        const bx = rc0[k4]!, by = rc0[k4 + 1]!, bz = rc0[k4 + 2]!, bw = rc0[k4 + 3]!;
        let qx = tw * bx + tx * bw + ty * bz - tz * by;
        let qy = tw * by - tx * bz + ty * bw + tz * bx;
        let qz = tw * bz + tx * by - ty * bx + tz * bw;
        let qw = tw * bw - tx * bx - ty * by - tz * bz;
        if (qw < 0) {
          qx = -qx; qy = -qy; qz = -qz; qw = -qw;
        }
        targets[k4] = qx;
        targets[k4 + 1] = qy;
        targets[k4 + 2] = qz;
        targets[k4 + 3] = qw;

        let tone = frame.tone[j]! * frame.toneScale[j]!;
        if (!(tone > 0)) tone = 0;
        if (tone > TONE_MAX) tone = TONE_MAX;
        const k3 = j * 3;
        if (tone < minTone) {
          drives[k3] = 0;
          drives[k3 + 1] = 0;
          drives[k3 + 2] = 0;
        } else {
          const kS = rig.jointStiffness[j]! * tone;
          const zeta = Math.max(0, frame.dampingRatio[j]!);
          drives[k3] = kS;
          drives[k3 + 1] = 2 * zeta * Math.sqrt(kS * rig.jointChainInertia[j]!);
          drives[k3 + 2] = rig.jointMaxTorque[j]! * Math.max(0, frame.torqueScale[j]!);
        }
      }
      backend.setJointTargets(joints, targets);
      backend.setJointDrives(joints, drives);

      // assists
      const a = frame.assists;
      let f = 0, t = 0;
      for (let i = 0; i < a.count; i++) {
        const part = a.part[i]!;
        if (part < 0 || part >= bodies.length) continue;
        vec[0] = a.vector[i * 3]!;
        vec[1] = a.vector[i * 3 + 1]!;
        vec[2] = a.vector[i * 3 + 2]!;
        const mag = Math.hypot(vec[0], vec[1], vec[2]);
        if (!(mag > 0)) continue;
        if (a.kind[i] === 1) {
          backend.addTorque(bodies[part]!, vec);
          t += mag;
        } else {
          const px = a.point[i * 3]!;
          if (Number.isNaN(px)) backend.addForce(bodies[part]!, vec);
          else {
            point[0] = px;
            point[1] = a.point[i * 3 + 1]!;
            point[2] = a.point[i * 3 + 2]!;
            backend.addForce(bodies[part]!, vec, point);
          }
          f += mag;
        }
      }
      sys.assistForce = f;
      sys.assistTorque = t;
    },

    reset(): void {
      // Re-sending identical values is skipped by the backend; nothing else is cached here.
      sys.assistForce = 0;
      sys.assistTorque = 0;
      setFriction();
    },
  };
  return sys;
}
