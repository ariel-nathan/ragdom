/**
 * Phase 0 contract between the Jolt humanoid spike (src/spike) and the
 * sandbox viewer (sandbox/). Both sides code against this file only.
 *
 * Conventions (fixed for the whole project):
 *  - SI units: metres, kilograms, seconds, radians.
 *  - Right-handed, Y up (same as Three.js). Gravity is (0, -9.81, 0).
 *  - The character's rest pose stands on the ground plane y = 0, facing +Z,
 *    with its left side toward +X.
 *  - Quaternions are (x, y, z, w).
 */

export type Vec3 = readonly [x: number, y: number, z: number];
export type Quat = readonly [x: number, y: number, z: number, w: number];

/** Collision shape, expressed in the body's local frame. */
export type ShapeDesc =
  /** Capsule whose axis is the local Y axis. `halfHeight` excludes the caps. */
  | { readonly kind: 'capsule'; readonly halfHeight: number; readonly radius: number }
  | { readonly kind: 'box'; readonly halfExtents: Vec3 }
  | { readonly kind: 'sphere'; readonly radius: number };

export type BodyRole = 'character' | 'static' | 'prop';

export interface BodyDesc {
  /** Index into the frame buffer; equals the position in `SpikeSim.bodies`. */
  readonly id: number;
  /** Stable name, e.g. "pelvis", "thigh_l", "ground". */
  readonly name: string;
  readonly role: BodyRole;
  /** Which character this body belongs to (0-based); -1 for non-character bodies. */
  readonly character: number;
  readonly shape: ShapeDesc;
  /** Mass in kg; 0 for static bodies. */
  readonly mass: number;
}

/** Number of floats per body in a frame buffer: px, py, pz, qx, qy, qz, qw. */
export const FRAME_STRIDE = 7;

export interface SpikeSimOptions {
  /** Number of humanoids to spawn, spaced along X. Default 1. */
  readonly characters?: number;
  /** Collision/solver substeps per `step` call. Default chosen by the spike. */
  readonly substeps?: number;
  /** Initial muscle scale, 0 (limp) .. 1 (full strength). Default 1. */
  readonly muscleScale?: number;
  /** If true, each pelvis is held kinematically in the air (pose-tracking test). */
  readonly pinPelvis?: boolean;
}

export interface SpikeSim {
  /** All bodies, static ones included. Order never changes after creation. */
  readonly bodies: readonly BodyDesc[];
  /** Advance the simulation by a fixed `dt` seconds (callers use 1/60). */
  step(dt: number): void;
  /**
   * Write world transforms of every body into `out` (length
   * `bodies.length * FRAME_STRIDE`) and return it. Allocates when omitted.
   */
  readFrame(out?: Float32Array): Float32Array;
  /** Apply an impulse (N·s) to a body, at a world point or at its centre of mass. */
  applyImpulse(bodyId: number, impulse: Vec3, worldPoint?: Vec3): void;
  /** Scale all muscle drives: 0 = limp ragdoll, 1 = full strength. */
  setMuscleScale(scale: number): void;
  /** Put every character back in its rest pose with zero velocity. */
  reset(): void;
  /** Named scalar diagnostics (e.g. comHeight, maxJointErrorDeg, maxSpeed). */
  diagnostics(): Record<string, number>;
  /** Free all native memory. The sim is unusable afterwards. */
  dispose(): void;
}

export type CreateSpikeSim = (options?: SpikeSimOptions) => Promise<SpikeSim>;
