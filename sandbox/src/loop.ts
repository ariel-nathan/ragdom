import { FIXED_DT } from '../../src/core/types';
import type { World } from '../../src/world/types';

export { FIXED_DT };
const MAX_STEPS_PER_FRAME = 4;
const TIMING_WINDOW = 60;

/** Fixed-timestep driver for a World with accumulator, pause, single-step and time scale. */
export class Loop {
  paused = false;
  timeScale = 1;
  onError: (err: unknown) => void = () => {};
  /** Called before every world.step() (sustained forces). */
  beforeStep: () => void = () => {};
  /** Called after every successful world.step() (recording, event log). */
  afterStep: () => void = () => {};

  private accumulator = 0;
  private lastNow = -1;
  private readonly stepTimes = new Float64Array(TIMING_WINDOW);
  private stepIndex = 0;
  private stepCount = 0;

  constructor(readonly world: World) {}

  get simTime(): number {
    return this.world.time;
  }

  /** Call once per rendered frame with a performance.now()-style timestamp (ms). */
  advance(nowMs: number): void {
    const wall = this.lastNow < 0 ? 0 : Math.min((nowMs - this.lastNow) / 1000, 0.1);
    this.lastNow = nowMs;
    if (this.paused) {
      this.accumulator = 0;
      return;
    }
    this.accumulator += wall * this.timeScale;
    let steps = 0;
    while (this.accumulator >= FIXED_DT && steps < MAX_STEPS_PER_FRAME) {
      if (!this.stepOnce()) return;
      this.accumulator -= FIXED_DT;
      steps++;
    }
    if (this.accumulator >= FIXED_DT) this.accumulator = 0; // too far behind: drop the debt
  }

  /** Advance exactly one fixed step (also used by the step button while paused). */
  stepOnce(): boolean {
    const t0 = performance.now();
    try {
      this.beforeStep();
      this.world.step();
      this.afterStep();
    } catch (err) {
      this.paused = true;
      this.onError(err);
      return false;
    }
    this.stepTimes[this.stepIndex] = performance.now() - t0;
    this.stepIndex = (this.stepIndex + 1) % TIMING_WINDOW;
    this.stepCount = Math.min(this.stepCount + 1, TIMING_WINDOW);
    return true;
  }

  clearTimings(): void {
    this.accumulator = 0;
    this.stepCount = 0;
    this.stepIndex = 0;
  }

  meanStepMs(): number {
    if (this.stepCount === 0) return 0;
    let sum = 0;
    for (let i = 0; i < this.stepCount; i++) sum += this.stepTimes[i]!;
    return sum / this.stepCount;
  }
}
