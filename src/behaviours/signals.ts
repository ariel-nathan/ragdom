/**
 * Small signal-processing pieces for behaviours. All are deterministic,
 * allocation-free per update, and dt-correct: they integrate exactly (closed
 * form) or depend only on accumulated time, so results do not drift with the
 * step size. Create them in `create()`/`onStart()`, update them in `update()`.
 *
 * Allocation: `update(...)` returns the new value for convenience, but V8 boxes a
 * double returned from a call it does not inline (16 B each). In hot code call
 * `step(...)` (same arguments, returns nothing) and read `.value`, which is free.
 * A computed double passed as an ARGUMENT to a call V8 does not inline is boxed too:
 * where the input is computed every step, write it to the `target` field and call
 * `advance(dt)` (SpringSmoother), or keep inputs in typed arrays.
 */
import type { Rng } from '../core/types.js';

/** ω·t at which a critically damped step response is within 2% of the target: (1 + x)·e^−x = 0.02. */
const SETTLE_2PCT = 5.833_921_7;
/** Tolerance for phase/timer boundaries, so summed float dts (e.g. 30 × 1/60) land exactly on them. */
const TIME_EPS = 1e-9;

function checkPositive(x: number, name: string): void {
  if (!(x > 0) || !Number.isFinite(x)) throw new RangeError(`${name} must be finite and > 0, got ${x}`);
}

/**
 * Critically damped spring smoother (no overshoot from rest), integrated in
 * closed form. `responseTime` = time to get within 2% of a step from rest.
 */
export class SpringSmoother {
  value = 0.5; // a number initialiser: a declared-only field is defined as undefined (ES2022 class fields), then every double store allocates
  velocity = 0.5;
  /** Input for advance(dt). */
  target = 0.5;
  private omega = 0.5;

  constructor(responseTime: number, initial = 0) {
    checkPositive(responseTime, 'responseTime');
    this.omega = SETTLE_2PCT / responseTime;
    this.value = initial;
    this.velocity = 0;
    this.target = initial;
  }

  setResponseTime(responseTime: number): void {
    checkPositive(responseTime, 'responseTime');
    this.omega = SETTLE_2PCT / responseTime;
  }

  /** Jump to a value with zero velocity. */
  reset(value: number): void {
    this.value = value;
    this.velocity = 0;
  }

  update(target: number, dt: number): number {
    this.step(target, dt);
    return this.value;
  }

  /** step(this.target, dt): the allocation-free form when the target is computed every step. */
  advance(dt: number): void {
    this.step(this.target, dt);
  }

  /** As update() without the return value (read `value`). */
  step(target: number, dt: number): void {
    const w = this.omega;
    const y = this.value - target;
    const b = this.velocity + w * y;
    const e = Math.exp(-w * dt);
    this.value = target + (y + b * dt) * e;
    this.velocity = (this.velocity - w * b * dt) * e;
  }
}

/** Vector version of SpringSmoother (independent per axis). `value`/`velocity` are Float64Array(3). */
export class SpringSmoother3 {
  readonly value = new Float64Array(3);
  readonly velocity = new Float64Array(3);
  private omega = 0.5;

  constructor(responseTime: number, initial?: ArrayLike<number>) {
    checkPositive(responseTime, 'responseTime');
    this.omega = SETTLE_2PCT / responseTime;
    if (initial) this.reset(initial);
  }

  reset(value: ArrayLike<number>): void {
    for (let k = 0; k < 3; k++) {
      this.value[k] = value[k]!;
      this.velocity[k] = 0;
    }
  }

  /** Advance toward `target` (xyz); returns `value`. */
  update(target: ArrayLike<number>, dt: number): Float64Array {
    const w = this.omega;
    const e = Math.exp(-w * dt);
    for (let k = 0; k < 3; k++) {
      const y = this.value[k]! - target[k]!;
      const b = this.velocity[k]! + w * y;
      this.value[k] = target[k]! + (y + b * dt) * e;
      this.velocity[k] = (this.velocity[k]! - w * b * dt) * e;
    }
    return this.value;
  }
}

/**
 * First-order low-pass filter, exact discretisation: α = 1 − e^(−dt/τ).
 * τ = 0 passes the input straight through.
 */
export class LowPass {
  value = 0.5;
  private tau = 0.5;

  constructor(timeConstant: number, initial = 0) {
    if (!(timeConstant >= 0)) throw new RangeError(`timeConstant must be >= 0, got ${timeConstant}`);
    this.tau = timeConstant;
    this.value = initial;
  }

  update(input: number, dt: number): number {
    this.step(input, dt);
    return this.value;
  }

  /** As update() without the return value (read `value`). */
  step(input: number, dt: number): void {
    if (this.tau <= 0) this.value = input;
    else this.value += (input - this.value) * (1 - Math.exp(-dt / this.tau));
  }

  reset(value: number): void {
    this.value = value;
  }
}

export type EnvelopePhase = 'idle' | 'attack' | 'hold' | 'release';

/**
 * Attack–hold–release envelope (pain, flinch, startle magnitudes). Linear
 * segments: `trigger(peak)` ramps from the CURRENT value to `peak` over
 * `attack` s, holds for `hold` s, then ramps to 0 over `release` s. A retrigger
 * restarts the attack from wherever the value is (no jump); `release()` cuts
 * the hold short. Phase boundaries are crossed exactly within one update, so
 * timings do not depend on dt.
 */
export class Envelope {
  value = 0;
  phase: EnvelopePhase = 'idle';
  /** Time spent in the current phase (s). */
  phaseTime = 0;
  private peak = 0;
  private from = 0;

  constructor(public attack: number, public hold: number, public release: number) {
    for (const [n, v] of [['attack', attack], ['hold', hold], ['release', release]] as const) {
      if (!(v >= 0) || !Number.isFinite(v)) throw new RangeError(`${n} must be finite and >= 0, got ${v}`);
    }
  }

  trigger(peak = 1): void {
    this.peak = peak;
    this.from = this.value;
    this.phase = 'attack';
    this.phaseTime = 0;
    this.settle(0);
  }

  /** Start releasing now from the current value. */
  releaseNow(): void {
    if (this.phase === 'idle') return;
    this.from = this.value;
    this.phase = 'release';
    this.phaseTime = 0;
    this.settle(0);
  }

  reset(): void {
    this.value = 0;
    this.phase = 'idle';
    this.phaseTime = 0;
  }

  get active(): boolean {
    return this.phase !== 'idle';
  }

  update(dt: number): number {
    if (this.phase !== 'idle') this.settle(dt);
    return this.value;
  }

  /** As update() without the return value (read `value`). */
  step(dt: number): void {
    if (this.phase !== 'idle') this.settle(dt);
  }

  /** Advance by dt, carrying leftover time across phase boundaries. */
  private settle(dt: number): void {
    let t = this.phaseTime + dt;
    for (;;) {
      if (this.phase === 'attack') {
        if (t < this.attack - TIME_EPS) {
          this.value = this.from + (this.peak - this.from) * (t / this.attack);
          break;
        }
        t = Math.max(0, t - this.attack);
        this.phase = 'hold';
        this.value = this.peak;
      } else if (this.phase === 'hold') {
        if (t < this.hold - TIME_EPS) {
          this.value = this.peak;
          break;
        }
        t = Math.max(0, t - this.hold);
        this.phase = 'release';
        this.from = this.peak;
      } else if (this.phase === 'release') {
        if (t < this.release - TIME_EPS) {
          this.value = this.from * (1 - t / this.release);
          break;
        }
        t = 0;
        this.phase = 'idle';
        this.value = 0;
        break;
      } else {
        break;
      }
    }
    this.phaseTime = t;
  }
}

/** Countdown timer. `update` returns true exactly once, on the step the duration is reached. */
export class Timer {
  elapsed = 0;
  private fired = false;

  constructor(public duration: number) {
    if (!(duration >= 0)) throw new RangeError(`duration must be >= 0, got ${duration}`);
  }

  update(dt: number): boolean {
    if (this.fired) return false;
    this.elapsed += dt;
    if (this.elapsed >= this.duration - TIME_EPS) {
      this.fired = true;
      return true;
    }
    return false;
  }

  get done(): boolean {
    return this.fired;
  }

  /** 0..1 */
  get progress(): number {
    return this.fired || this.duration <= 0 ? 1 : Math.min(1, this.elapsed / this.duration);
  }

  get remaining(): number {
    return Math.max(0, this.duration - this.elapsed);
  }

  reset(duration = this.duration): void {
    this.duration = duration;
    this.elapsed = 0;
    this.fired = false;
  }
}

/** Two-threshold switch: turns on when the input rises above `high`, off when it falls below `low`. */
export class Hysteresis {
  state: boolean;

  constructor(public low: number, public high: number, initial = false) {
    if (!(low <= high)) throw new RangeError(`Hysteresis: low (${low}) must be <= high (${high})`);
    this.state = initial;
  }

  update(input: number): boolean {
    if (this.state) {
      if (input < this.low) this.state = false;
    } else if (input > this.high) {
      this.state = true;
    }
    return this.state;
  }
}

/**
 * Seeded smooth 1-D noise (sway, tremor): Catmull-Rom interpolation of random
 * knots in [−1, 1] spaced 1/frequency s apart, drawn from `rng` in order. The
 * output depends only on accumulated time, not on how it was stepped. Output is
 * roughly in [−amplitude, amplitude] (Catmull-Rom can overshoot slightly).
 * Give each noise its own rng (e.g. ctx.rng.fork(k) in onStart) to keep
 * streams independent.
 */
export class SmoothNoise {
  value = 0;
  private phase = 0;
  private p0 = 0.5;
  private p1 = 0.5;
  private p2 = 0.5;
  private p3 = 0.5;

  constructor(private readonly rng: Rng, public frequency: number, public amplitude = 1) {
    checkPositive(frequency, 'frequency');
    this.p0 = rng.range(-1, 1);
    this.p1 = rng.range(-1, 1);
    this.p2 = rng.range(-1, 1);
    this.p3 = rng.range(-1, 1);
    this.value = this.p1 * amplitude;
  }

  update(dt: number): number {
    this.step(dt);
    return this.value;
  }

  /** As update() without the return value (read `value`). */
  step(dt: number): void {
    this.phase += dt * this.frequency;
    while (this.phase >= 1) {
      this.phase -= 1;
      this.p0 = this.p1;
      this.p1 = this.p2;
      this.p2 = this.p3;
      this.p3 = this.rng.range(-1, 1);
    }
    const t = this.phase, t2 = t * t, t3 = t2 * t;
    const p0 = this.p0, p1 = this.p1, p2 = this.p2, p3 = this.p3;
    const v = 0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3);
    this.value = v * this.amplitude;
  }
}
