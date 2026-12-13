/**
 * Project-wide conventions and primitive types. FROZEN CONTRACT — owned by the
 * coordinator. Do not edit; propose changes in your report instead.
 *
 *  - SI units: metres, kilograms, seconds, radians, newtons, N·m, N·s.
 *  - Right-handed, Y up (same as Three.js). Gravity is (0, -9.81, 0).
 *  - A character in its rest pose with heading 0 stands on y = 0 facing +Z with
 *    its LEFT side toward +X. These axes (X = left, Y = up, Z = forward) are the
 *    character's "anatomical axes".
 *  - Quaternions are (x, y, z, w), unit length, right-handed rotations.
 *  - Hot paths never allocate: per-step data lives in preallocated typed arrays.
 */

export type Vec3 = readonly [x: number, y: number, z: number];
export type Quat = readonly [x: number, y: number, z: number, w: number];

/** Collision shape in the body's local frame, centred on the body origin. */
export type ShapeDesc =
  /** Capsule whose axis is local Y. `halfHeight` excludes the hemispherical caps. */
  | { readonly kind: 'capsule'; readonly halfHeight: number; readonly radius: number }
  | { readonly kind: 'box'; readonly halfExtents: Vec3 }
  | { readonly kind: 'sphere'; readonly radius: number }
  /** Convex hull of a point cloud (xyz triples). */
  | { readonly kind: 'convexHull'; readonly points: Float32Array }
  /** Triangle mesh. Static bodies only. */
  | { readonly kind: 'mesh'; readonly vertices: Float32Array; readonly indices: Uint32Array }
  /**
   * Height field. Static bodies only. `heights` is row-major, `samples` x `samples`,
   * covering `size` x `size` metres in local XZ, centred on the body origin.
   */
  | { readonly kind: 'heightField'; readonly samples: number; readonly size: number; readonly heights: Float32Array };

/** Floats per body in a pose frame: px, py, pz, qx, qy, qz, qw. */
export const POSE_STRIDE = 7;
/** Floats per body in a full state: pose (7) + linear velocity (3) + angular velocity (3). */
export const STATE_STRIDE = 13;

export const GRAVITY = 9.81;
export const FIXED_DT = 1 / 60;

/** Seeded random source. Everything random in the library draws from one of these. */
export interface Rng {
  /** Uniform in [0, 1). */
  next(): number;
  /** Uniform in [min, max). */
  range(min: number, max: number): number;
  /** Standard normal. */
  gauss(): number;
  /** Independent child stream (deterministic given the parent state and `salt`). */
  fork(salt: number): Rng;
}
