import { POSE_STRIDE } from '../../src/core/types.js';
import type { Posture } from '../../src/sensors/types.js';
import type { BodyView } from '../../src/world/types.js';
import type { RecordedEvent, Recording, RecordingTracks } from '../../src/harness/types.js';

export interface MakeRecordingOptions {
  steps: number;
  dt?: number;
  bodies?: BodyView[];
  /** position of body b at step i, default (0,0,0) */
  pos?: (body: number, step: number) => [number, number, number];
  posture?: (step: number) => Posture;
  tracks?: Partial<Record<keyof Omit<RecordingTracks, 'extra'>, (step: number) => number>>;
  extra?: Record<string, (step: number) => number>;
  events?: RecordedEvent[];
}

export const body = (name: string, character = 0, role: BodyView['role'] = 'character', part = 0, shape: BodyView['shape'] = { kind: 'sphere', radius: 0.1 }): BodyView => ({
  body: 0,
  name,
  role,
  character,
  part,
  shape,
  mass: 1,
});

/** Hand-built recording: tracks default to benign constants. */
export function makeRecording(o: MakeRecordingOptions): Recording {
  const { steps } = o;
  const bodies = o.bodies ?? [body('pelvis'), body('foot_l', 0, 'character', 1)];
  const arr = (f: ((i: number) => number) | undefined, d: number): Float32Array => Float32Array.from({ length: steps }, (_v, i) => (f ? f(i) : d));
  const poses = new Float32Array(steps * bodies.length * POSE_STRIDE);
  for (let i = 0; i < steps; i++) {
    for (let b = 0; b < bodies.length; b++) {
      const p: [number, number, number] = o.pos ? o.pos(b, i) : [0, 1, 0];
      const off = (i * bodies.length + b) * POSE_STRIDE;
      poses[off] = p[0];
      poses[off + 1] = p[1];
      poses[off + 2] = p[2];
      poses[off + 6] = 1;
    }
  }
  const t = o.tracks ?? {};
  const extra: Record<string, Float32Array> = {};
  for (const [k, f] of Object.entries(o.extra ?? {})) extra[k] = arr(f, 0);
  return {
    scenario: 'hand-built',
    seed: 7,
    dt: o.dt ?? 0.1,
    steps,
    bodies,
    poses,
    posture: Array.from({ length: steps }, (_v, i) => (o.posture ? o.posture(i) : 'upright')),
    tracks: {
      comHeight: arr(t.comHeight, 1),
      comSpeed: arr(t.comSpeed, 0),
      uprightness: arr(t.uprightness, 1),
      stabilityMargin: arr(t.stabilityMargin, 0.1),
      maxPartSpeed: arr(t.maxPartSpeed, 0),
      maxJointSeparation: arr(t.maxJointSeparation, 0.001),
      maxLimitViolationDeg: arr(t.maxLimitViolationDeg, 0),
      assistForce: arr(t.assistForce, 0),
      stepMs: arr(t.stepMs, 1),
      extra,
    },
    events: o.events ?? [],
  };
}
