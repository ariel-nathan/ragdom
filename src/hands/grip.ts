/**
 * Grip strength budget of one hand.
 *
 *   load      the constraint force the physics applied last step (N), low-passed with time constant `filter` (the hand
 *             does not open on a single solver spike: fingers take tens of ms to be pulled open). This filtered value is
 *             THE load the budget is judged on; the raw value is kept for reports.
 *   capacity  strength · (1 − fatigue) · condition
 *   fatigue   0..1; while loaded it grows at u / endurance with u = load / strength (a load equal to the fresh strength
 *             would take `endurance` s to reach full fatigue), while unloaded it recovers with time constant `recovery`
 *   condition 0..1 from outside (wounds, bleeding, exhaustion): Hands.setGripCondition
 *
 * The grip breaks in the step where load > capacity. With a constant load L the release time is closed-form:
 *   u = L / strength, c = condition, F0 = fatigue at the start:  t* = endurance · (1 − F0 − u / c) / u   (0 when negative)
 * (fatigue F(t) = F0 + u·t / endurance; the grip fails when capacity = strength(1 − F)c drops to L.)
 * Pure, allocation-free; no randomness.
 */

export interface GripParams {
  /** Fresh holding force of the hand (N). Default 600 N (about 0.8 body weights of the 75 kg humanoid). */
  readonly strength: number;
  /** Seconds a hand loaded at u = load/strength = 1 would take to reach full fatigue (fatigue rate = u / endurance). Default 40 s. */
  readonly endurance: number;
  /** Fatigue recovery time constant while unloaded (s). Default 20 s. */
  readonly recovery: number;
  /** Low-pass time constant of the judged load (s). Default 0.05 s. */
  readonly filter: number;
}

export const GRIP_DEFAULTS: GripParams = Object.freeze({ strength: 600, endurance: 40, recovery: 20, filter: 0.05 });

/** Release time (s) of a grip under a constant load (N), fresh, at the given condition. Infinity when the load is 0. */
export function predictReleaseTime(p: GripParams, load: number, condition = 1, fatigue = 0): number {
  if (!(load > 0)) return Infinity;
  const u = load / p.strength;
  // capacity(t) = S (1 - F0 - u t / T) c = L  ->  t = T (1 - F0 - u/c) / u
  const t = (p.endurance * (1 - fatigue - u / Math.max(1e-9, condition))) / u;
  return t > 0 ? t : 0;
}

export class GripBudget {
  params: GripParams;
  fatigue = 0;
  condition = 1;
  /** Filtered (judged) and raw load of the last step (N). */
  load = 0;
  rawLoad = 0;
  /** Largest filtered / raw load and smallest capacity margin (capacity − load) while attached, since the last attach. */
  peakLoad = 0;
  peakRaw = 0;
  minMargin = Infinity;
  /** Seconds attached since the last attach, and the time-integral of the load (for the mean load). */
  heldTime = 0;
  loadIntegral = 0;

  constructor(params: Partial<GripParams> = {}) {
    this.params = { ...GRIP_DEFAULTS, ...params };
  }

  get capacity(): number {
    const f = this.fatigue >= 1 ? 1 : this.fatigue;
    return this.params.strength * (1 - f) * (this.condition < 0 ? 0 : this.condition > 1 ? 1 : this.condition);
  }

  /** Call when a constraint is created. */
  attach(): void {
    this.load = 0;
    this.rawLoad = 0;
    this.peakLoad = 0;
    this.peakRaw = 0;
    this.minMargin = Infinity;
    this.heldTime = 0;
    this.loadIntegral = 0;
  }

  /**
   * One step while attached: `force` = the constraint force of the step (N). Returns true when the grip fails now (the
   * caller removes the constraint).
   */
  stepAttached(force: number, dt: number): boolean {
    const p = this.params;
    this.rawLoad = force;
    const a = p.filter > 0 ? 1 - Math.exp(-dt / p.filter) : 1;
    this.load += (force - this.load) * a;
    const u = this.load / p.strength;
    this.fatigue += (u * dt) / p.endurance;
    if (this.fatigue > 1) this.fatigue = 1;
    this.heldTime += dt;
    this.loadIntegral += this.load * dt;
    if (this.load > this.peakLoad) this.peakLoad = this.load;
    if (force > this.peakRaw) this.peakRaw = force;
    const margin = this.capacity - this.load;
    if (margin < this.minMargin) this.minMargin = margin;
    return margin < 0;
  }

  /** One step while not holding: fatigue recovers. */
  stepFree(dt: number): void {
    this.load = 0;
    this.rawLoad = 0;
    const r = this.params.recovery;
    if (r > 0) this.fatigue *= Math.exp(-dt / r);
  }

  /** Mean judged load since the last attach (N). */
  meanLoad(): number {
    return this.heldTime > 0 ? this.loadIntegral / this.heldTime : 0;
  }

  reset(): void {
    this.fatigue = 0;
    this.attach();
  }
}
