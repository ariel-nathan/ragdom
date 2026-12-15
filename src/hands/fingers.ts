/**
 * Finger pose layer: per hand, a small state machine whose output is a set of finger values a renderer applies to a
 * skinned hand. There are no finger rigid bodies (the physics hand is one body); this is presentation driven by the
 * hand's state, deterministic and seeded.
 *
 * Output per hand (all 0..1):
 *   curl[0..4]   thumb, index, middle, ring, little: 0 straight .. 1 fully curled (all phalanges together)
 *   spread       0 fingers together .. 1 fully splayed
 *   thumb        thumb opposition: 0 alongside the index .. 1 across the palm
 *
 * States and their targets (per-finger seeded offsets of up to ±FINGER_JITTER are added once per hand, so two hands
 * and two characters never look identical):
 *   relaxed   the natural cascade (index least, little most curled)
 *   splayed   open, spread wide: bracing, a protective fall, a reach about to grab
 *   fist      clenched (flinch); `intensity` 0..1 blends relaxed -> full fist
 *   grip      wrapped round a radius (`radius`, m): bars curl more than thick posts; radius 0 is a ledge hook grip
 *   pressing  flat, slightly spread: a palm pressed on a wound
 *   limp      dead hand: a little more curled than relaxed, slow, no noise
 *
 * Dynamics: every channel follows a critically damped second-order filter toward its target with the target state's
 * time constant (a clench is fast, letting go is slow); fingers are staggered (the little finger lags on a clench, the
 * index on an opening) by seeded factors. A low-frequency seeded noise (new random offsets every 0.3-0.8 s, smoothed)
 * of state-dependent amplitude keeps living hands from freezing. Allocation-free after construction.
 */
import { createRng } from '../core/rng.js';
import type { Rng } from '../core/types.js';

export type HandState = 'relaxed' | 'splayed' | 'fist' | 'grip' | 'pressing' | 'limp';
export const HAND_STATES: readonly HandState[] = ['relaxed', 'splayed', 'fist', 'grip', 'pressing', 'limp'];
export const FINGER_NAMES = ['thumb', 'index', 'middle', 'ring', 'little'] as const;
export const FINGER_COUNT = 5;
/** Channels: 5 curls, spread, thumb opposition. */
const CH = 7;
/** Largest per-finger personal offset added to every target (curl units). */
export const FINGER_JITTER = 0.04;

export interface FingerStateSpec {
  readonly curl: readonly [number, number, number, number, number];
  readonly spread: number;
  readonly thumb: number;
  /** Time constant (s) of the move INTO this state. */
  readonly tau: number;
  /** Amplitude of the slow living noise (curl units). */
  readonly noise: number;
}

/** Targets per state (grip's curl is computed from the radius; the listed one is the 4 cm bar). */
export const FINGER_STATES: Readonly<Record<HandState, FingerStateSpec>> = Object.freeze({
  relaxed: { curl: [0.25, 0.28, 0.34, 0.4, 0.46], spread: 0.2, thumb: 0.3, tau: 0.3, noise: 0.03 },
  splayed: { curl: [0.05, 0.06, 0.07, 0.09, 0.11], spread: 0.9, thumb: 0.08, tau: 0.09, noise: 0.025 },
  fist: { curl: [0.7, 0.95, 0.97, 0.97, 0.96], spread: 0.0, thumb: 0.85, tau: 0.06, noise: 0.01 },
  grip: { curl: [0.6, 0.9, 0.92, 0.92, 0.9], spread: 0.08, thumb: 0.9, tau: 0.08, noise: 0.008 },
  pressing: { curl: [0.12, 0.1, 0.1, 0.12, 0.14], spread: 0.35, thumb: 0.25, tau: 0.15, noise: 0.015 },
  limp: { curl: [0.35, 0.42, 0.48, 0.54, 0.6], spread: 0.15, thumb: 0.35, tau: 0.6, noise: 0 },
});

/**
 * Finger curl that wraps a cylinder of radius r (m) with a finger about 8 cm long: thin bars close the hand, thick posts
 * open it. r <= 0 means a ledge (hook grip: the fingers bent over the edge, the thumb not opposed).
 */
export function gripCurlForRadius(r: number): number {
  if (!(r > 0)) return 0.55;
  const c = 0.03 / (r + 0.012);
  return c < 0.35 ? 0.35 : c > 0.95 ? 0.95 : c;
}

function clamp01(x: number): number {
  return x < 0 ? 0 : x > 1 ? 1 : x;
}

export interface FingerPoseOptions {
  /** Seed of this hand's personal offsets and noise. */
  readonly seed?: number;
  /** Which hand (only salts the seed). */
  readonly side?: 'left' | 'right';
}

/** One hand's finger state machine. */
export class FingerPose {
  /** Current values (read by renderers). */
  readonly curl = new Float32Array(FINGER_COUNT);
  spread = 0;
  thumb = 0;
  /** Current state and seconds in it. */
  state: HandState = 'relaxed';
  stateTime = 0;
  /** Grip radius (m) / fist intensity (0..1) of the current state. */
  radius = 0.02;
  intensity = 1;

  private readonly rng: Rng;
  private readonly x = new Float64Array(CH);
  private readonly v = new Float64Array(CH);
  private readonly target = new Float64Array(CH);
  /** Personal offsets per channel, and per-finger stagger factors of the time constant. */
  private readonly offset = new Float64Array(CH);
  private readonly stagger = new Float64Array(CH);
  /** Noise: current and next random offsets, and the blend clock. */
  private readonly n0 = new Float64Array(CH);
  private readonly n1 = new Float64Array(CH);
  private nT = 0;
  private nPeriod = 0.5;
  private tau = FINGER_STATES.relaxed.tau;
  private opening = false;

  constructor(options: FingerPoseOptions = {}) {
    const salt = options.side === 'right' ? 0x5249 : 0x4c45;
    this.rng = createRng(options.seed ?? 1).fork(salt);
    for (let c = 0; c < CH; c++) {
      this.offset[c] = (this.rng.next() * 2 - 1) * FINGER_JITTER;
      this.stagger[c] = 0.85 + 0.3 * this.rng.next();
    }
    this.nPeriod = 0.3 + 0.5 * this.rng.next();
    this.computeTarget();
    for (let c = 0; c < CH; c++) this.x[c] = this.target[c]!;
    this.write();
  }

  /** Switch state (no-op when unchanged apart from the radius / intensity, which update live). */
  setState(state: HandState, radius = this.radius, intensity = 1): void {
    this.radius = radius;
    this.intensity = clamp01(intensity);
    if (state !== this.state) {
      // opening = the new state is less curled on average than the old one
      const before = this.meanCurlOf(this.state);
      this.state = state;
      this.stateTime = 0;
      this.opening = this.meanCurlOf(state) < before;
      this.tau = FINGER_STATES[state].tau;
    }
  }

  private meanCurlOf(s: HandState): number {
    const c = FINGER_STATES[s].curl;
    if (s === 'grip') return gripCurlForRadius(this.radius);
    return (c[0] + c[1] + c[2] + c[3] + c[4]) / 5;
  }

  private computeTarget(): void {
    const s = FINGER_STATES[this.state];
    const t = this.target;
    if (this.state === 'fist') {
      const r = FINGER_STATES.relaxed, k = this.intensity;
      for (let f = 0; f < FINGER_COUNT; f++) t[f] = r.curl[f]! + (s.curl[f]! - r.curl[f]!) * k;
      t[5] = r.spread + (s.spread - r.spread) * k;
      t[6] = r.thumb + (s.thumb - r.thumb) * k;
    } else if (this.state === 'grip') {
      const g = gripCurlForRadius(this.radius);
      const ledge = !(this.radius > 0);
      t[0] = ledge ? 0.3 : g * 0.7;
      for (let f = 1; f < FINGER_COUNT; f++) t[f] = g * (f === 1 ? 0.97 : 1);
      t[5] = s.spread;
      t[6] = ledge ? 0.2 : s.thumb;
    } else {
      for (let f = 0; f < FINGER_COUNT; f++) t[f] = s.curl[f]!;
      t[5] = s.spread;
      t[6] = s.thumb;
    }
    for (let c = 0; c < CH; c++) t[c] = t[c]! + this.offset[c]!;
  }

  /** Advance by dt seconds. */
  update(dt: number): void {
    this.stateTime += dt;
    this.computeTarget();
    const amp = FINGER_STATES[this.state].noise;
    // living noise: blend n0 -> n1 over nPeriod with a smoothstep, then draw a new n1
    this.nT += dt;
    if (this.nT >= this.nPeriod) {
      this.nT -= this.nPeriod;
      for (let c = 0; c < CH; c++) {
        this.n0[c] = this.n1[c]!;
        this.n1[c] = this.rng.next() * 2 - 1;
      }
      this.nPeriod = 0.3 + 0.5 * this.rng.next();
    }
    let a = this.nT / this.nPeriod;
    a = a * a * (3 - 2 * a);
    for (let c = 0; c < CH; c++) {
      const noise = amp * (this.n0[c]! + (this.n1[c]! - this.n0[c]!) * a);
      // stagger: on a clench the little finger (index 4) lags, on an opening the index (1) lags
      const order = c < FINGER_COUNT ? (this.opening ? 4 - c : c) / 4 : 0.5;
      const tau = this.tau * this.stagger[c]! * (0.85 + 0.3 * order);
      const w = 1 / tau;
      // critically damped spring, semi-implicit Euler (stable for dt < tau)
      const err = this.target[c]! + noise - this.x[c]!;
      const acc = w * w * err - 2 * w * this.v[c]!;
      this.v[c] = this.v[c]! + acc * dt;
      this.x[c] = this.x[c]! + this.v[c]! * dt;
    }
    this.write();
  }

  private write(): void {
    for (let f = 0; f < FINGER_COUNT; f++) this.curl[f] = clamp01(this.x[f]!);
    this.spread = clamp01(this.x[5]!);
    this.thumb = clamp01(this.x[6]!);
  }

  /** Mean curl of the four fingers (no thumb), handy for checks and simple renderers. */
  meanCurl(): number {
    return (this.curl[1]! + this.curl[2]! + this.curl[3]! + this.curl[4]!) / 4;
  }
}

/** Both hands' finger poses (what a renderer reads). */
export interface HandPoses {
  readonly left: FingerPose;
  readonly right: FingerPose;
}

export function createHandPoses(seed = 1): HandPoses {
  return { left: new FingerPose({ seed, side: 'left' }), right: new FingerPose({ seed, side: 'right' }) };
}
