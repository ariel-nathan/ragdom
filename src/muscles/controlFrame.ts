/**
 * Plain ControlFrame / AssistBuffer construction helpers (rest pose, tone 1,
 * scales 1, damping ratio 1). Used by the world's stub behaviour stack and tests;
 * the real behaviour stack has its own.
 */
import type { Vec3 } from '../core/types.js';
import type { AssistBuffer, ControlFrame } from '../behaviours/types.js';

export function createAssistBuffer(capacity = 64): AssistBuffer {
  const part = new Int32Array(capacity);
  const kind = new Uint8Array(capacity);
  const vector = new Float32Array(capacity * 3);
  const point = new Float32Array(capacity * 3);
  const buf: AssistBuffer = {
    count: 0,
    part,
    kind,
    vector,
    point,
    addForce(p: number, force: Vec3, worldPoint?: Vec3): void {
      const i = buf.count;
      if (i >= capacity) return;
      part[i] = p;
      kind[i] = 0;
      vector[i * 3] = force[0];
      vector[i * 3 + 1] = force[1];
      vector[i * 3 + 2] = force[2];
      point[i * 3] = worldPoint ? worldPoint[0] : NaN;
      point[i * 3 + 1] = worldPoint ? worldPoint[1] : NaN;
      point[i * 3 + 2] = worldPoint ? worldPoint[2] : NaN;
      buf.count = i + 1;
    },
    addTorque(p: number, torque: Vec3): void {
      const i = buf.count;
      if (i >= capacity) return;
      part[i] = p;
      kind[i] = 1;
      vector[i * 3] = torque[0];
      vector[i * 3 + 1] = torque[1];
      vector[i * 3 + 2] = torque[2];
      point[i * 3] = NaN;
      buf.count = i + 1;
    },
    clear(): void {
      buf.count = 0;
    },
  };
  return buf;
}

/** A rest-pose frame for `jointCount` joints: identity deltas, tone 1, all scales 1, weights 1. */
export function createControlFrame(jointCount: number): ControlFrame {
  const frame: ControlFrame = {
    pose: new Float32Array(jointCount * 4),
    poseWeight: new Float32Array(jointCount),
    tone: new Float32Array(jointCount),
    toneWeight: new Float32Array(jointCount),
    toneScale: new Float32Array(jointCount),
    torqueScale: new Float32Array(jointCount),
    dampingRatio: new Float32Array(jointCount),
    assists: createAssistBuffer(),
    frictionScale: new Float32Array(jointCount + 1),
    gravityScale: new Float32Array(jointCount),
  };
  resetControlFrame(frame);
  return frame;
}

export function resetControlFrame(frame: ControlFrame): void {
  const J = frame.tone.length;
  for (let j = 0; j < J; j++) {
    frame.pose[j * 4] = 0;
    frame.pose[j * 4 + 1] = 0;
    frame.pose[j * 4 + 2] = 0;
    frame.pose[j * 4 + 3] = 1;
  }
  frame.poseWeight.fill(1);
  frame.tone.fill(1);
  frame.toneWeight.fill(1);
  frame.toneScale.fill(1);
  frame.torqueScale.fill(1);
  frame.dampingRatio.fill(1);
  frame.frictionScale?.fill(1);
  frame.gravityScale?.fill(1);
  frame.assists.clear();
}
