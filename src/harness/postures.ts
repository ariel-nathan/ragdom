/** Shared constants about postures and the standard tracks. Pure data, no dependencies. */
import type { Posture } from '../sensors/types.js';

/** Every posture, in a stable order (the index is the code used in binary files and checks). */
export const POSTURES: readonly Posture[] = [
  'upright',
  'crouched',
  'kneeling',
  'seated',
  'allFours',
  'prone',
  'supine',
  'side_l',
  'side_r',
  'other',
];

export function postureIndex(p: Posture): number {
  const i = POSTURES.indexOf(p);
  return i < 0 ? POSTURES.length - 1 : i;
}

/** Postures that count as "on its feet" for `timeUpright`. */
export const STANDING_POSTURES: readonly Posture[] = ['upright', 'crouched'];
/** Postures that count as lying down. */
export const LYING_POSTURES: readonly Posture[] = ['prone', 'supine', 'side_l', 'side_r'];
/** Postures that count as having fallen (lying or seated). */
export const FALLEN_POSTURES: readonly Posture[] = ['prone', 'supine', 'side_l', 'side_r', 'seated'];

/** Names of the fixed tracks of `RecordingTracks`, in storage order. */
export const STANDARD_TRACKS = [
  'comHeight',
  'comSpeed',
  'uprightness',
  'stabilityMargin',
  'maxPartSpeed',
  'maxJointSeparation',
  'maxLimitViolationDeg',
  'assistForce',
  'stepMs',
] as const;
export type StandardTrackName = (typeof STANDARD_TRACKS)[number];

/** Extra tracks the recorder always fills from the diagnostics / sensors (in addition to scenario tracks). */
export const BUILTIN_EXTRA_TRACKS = ['maxPenetration', 'rmsPoseErrorDeg', 'assistTorque', 'footSlip', 'lowestBodyY', 'nonFinitePoses', 'maxPoseErrorDeg'] as const;
