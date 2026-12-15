/**
 * Fixed-step accumulator and render interpolation. No engine dependency, no allocation.
 *
 * The physics runs at FIXED_DT (1/60 s). A render frame of any length advances the accumulator, runs as many whole
 * steps as fit, and draws the state `alpha` of the way between the last two step results (alpha = what is left in the
 * accumulator over the step length). The drawn pose therefore trails the simulation by up to one step, and a display
 * at 144 Hz or 30 Hz shows smooth motion either way.
 */
import { FIXED_DT, POSE_STRIDE } from '../core/types.js';

export interface FixedStepperOptions {
  /** Step length (s). Default FIXED_DT (1/60). Changing it changes the simulation: keep the default for reproducible runs. */
  readonly step?: number;
  /** Most steps one `advance` may return; the rest of the time is dropped (a stalled tab must not trigger a spiral). Default 5. */
  readonly maxSteps?: number;
  /** Longest frame time taken into account (s). Default 0.25. */
  readonly maxFrame?: number;
}

export class FixedStepper {
  readonly step: number;
  readonly maxSteps: number;
  readonly maxFrame: number;
  private acc = 0;
  /** Seconds of frame time dropped so far because of maxSteps / maxFrame. */
  dropped = 0;

  constructor(options: FixedStepperOptions = {}) {
    this.step = options.step ?? FIXED_DT;
    this.maxSteps = options.maxSteps ?? 5;
    this.maxFrame = options.maxFrame ?? 0.25;
  }

  /** Add a frame time (s) and return how many fixed steps to run now. */
  advance(frameDt: number): number {
    let dt = frameDt > 0 ? frameDt : 0;
    if (dt > this.maxFrame) { this.dropped += dt - this.maxFrame; dt = this.maxFrame; }
    this.acc += dt;
    // 1e-6 of a step of tolerance: 60 frames of exactly 1/60 s must give 60 steps, not 59.
    let n = Math.floor(this.acc / this.step + 1e-6);
    if (n > this.maxSteps) {
      this.dropped += (n - this.maxSteps) * this.step;
      n = this.maxSteps;
      this.acc = this.acc % this.step;
    } else {
      this.acc -= n * this.step;
      if (this.acc < 0) this.acc = 0;
    }
    return n;
  }

  /** Where the render time lies between the last two steps, 0..1. */
  get alpha(): number {
    const a = this.acc / this.step;
    return a < 0 ? 0 : a > 1 ? 1 : a;
  }

  /** Forget the leftover time. */
  reset(): void {
    this.acc = 0;
  }
}

/**
 * out = pose frame between `a` (alpha 0) and `b` (alpha 1): positions linearly, orientations by normalised linear
 * interpolation along the shorter arc (steps are small, so nlerp and slerp agree to well under a milliradian).
 * `count` bodies of POSE_STRIDE floats (px py pz qx qy qz qw). `out` may alias `a` or `b`.
 */
export function lerpPoseFrame(a: ArrayLike<number>, b: ArrayLike<number>, alpha: number, out: Float32Array, count: number): void {
  const t = alpha < 0 ? 0 : alpha > 1 ? 1 : alpha;
  for (let i = 0; i < count; i++) {
    const o = i * POSE_STRIDE;
    out[o] = a[o]! + (b[o]! - a[o]!) * t;
    out[o + 1] = a[o + 1]! + (b[o + 1]! - a[o + 1]!) * t;
    out[o + 2] = a[o + 2]! + (b[o + 2]! - a[o + 2]!) * t;
    const ax = a[o + 3]!, ay = a[o + 4]!, az = a[o + 5]!, aw = a[o + 6]!;
    let bx = b[o + 3]!, by = b[o + 4]!, bz = b[o + 5]!, bw = b[o + 6]!;
    if (ax * bx + ay * by + az * bz + aw * bw < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; }
    let x = ax + (bx - ax) * t, y = ay + (by - ay) * t, z = az + (bz - az) * t, w = aw + (bw - aw) * t;
    const l = Math.sqrt(x * x + y * y + z * z + w * w) || 1;
    x /= l; y /= l; z /= l; w /= l;
    out[o + 3] = x; out[o + 4] = y; out[o + 5] = z; out[o + 6] = w;
  }
}
