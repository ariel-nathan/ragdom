/**
 * Get-up (phase 5, in development; nothing starts it by default): `bodyGetUp` stands a resting body up after a fall with
 * muscle targets and tone only, and `startGetUp` / `GetUpHost` hand the body over between bodyFall, bodyGetUp and
 * bodyBalanceB.
 *
 *   // each step, after world.step():
 *   host.update();              // const host = new GetUpHost(character) once
 *
 * Arbitration: bodyGetUp runs at GETUP_PRIORITY (just above the fall layer). While it waits for the body to settle it
 * outputs nothing (the fall layer keeps the rest pose); when it starts acting it stops the fall layer (fade = its fadeIn)
 * and owns every joint. On getUpHandover the host starts bodyBalanceB (warmStart) and stops the get-up; on getUpInterrupted
 * (a hit or shove while getting up) or getUpFailed it starts bodyFall (start 'direct'), which settles to a new rest; with
 * `auto` the host starts the next get-up at that atRest.
 */
import { defineBehaviour } from '../../params.js';
import type { LayerHandle } from '../../types.js';
import type { Character } from '../../../world/types.js';
import { bodyBalanceB } from '../balance2/index.js';
import { startFall, FALL_PRIORITY } from '../falls/index.js';
import { createBodyGetUp, type BodyGetUp, type GetUpParams } from './getup.js';
import { GETUP_PARAMS } from './params.js';

/** Priority of the get-up layer: just above the fall layer (45), below overrides (100). */
export const GETUP_PRIORITY = FALL_PRIORITY + 1;

export const bodyGetUp = defineBehaviour({
  id: 'bodyGetUp',
  doc: 'Get-up after a fall (in development): waits for the body to settle, classifies the resting pose, then stands it up in measured stages (push up, kneel, half-kneel, rise) and reports getUpHandover.',
  params: GETUP_PARAMS,
  create(params, rig) {
    return createBodyGetUp(params as unknown as GetUpParams, rig);
  },
});

/** The get-up behaviour instance behind a layer handle (debug state), if any. */
export function getUpImpl(h: LayerHandle | undefined): BodyGetUp | undefined {
  return (h as unknown as { impl?: BodyGetUp } | undefined)?.impl;
}

/**
 * Start a get-up on a character (normally lying at rest under bodyFall). Idempotent: with a running bodyGetUp layer its
 * params are updated live and that handle is returned. The fall layer is stopped by the get-up itself when it starts
 * acting (not here: while the body is still moving or the character is unable to get up, the fall keeps the body).
 */
export function startGetUp(character: Character, params: Partial<GetUpParams> = {}): LayerHandle {
  for (const l of character.behaviours.layers) {
    if (l.behaviour !== 'bodyGetUp' || l.status !== 'running') continue;
    if (Object.keys(params).length > 0) l.setParams?.(params as never);
    return l;
  }
  const fade = params.fadeIn ?? (GETUP_PARAMS.fadeIn.default as number);
  const def = defineBehaviour({
    id: bodyGetUp.id, doc: bodyGetUp.doc, params: GETUP_PARAMS,
    create(p, rig) {
      const b = createBodyGetUp(p as unknown as GetUpParams, rig);
      b.hostRelease = () => {
        for (const l of character.behaviours.layers) if (l.behaviour === 'bodyFall' && l.status === 'running') l.stop(fade);
      };
      return b;
    },
  });
  return character.behaviours.start(def, params as never, { priority: GETUP_PRIORITY, fadeIn: 0 });
}

export interface GetUpHostOptions {
  /** Start a get-up whenever bodyFall reports atRest (default true). */
  readonly auto?: boolean;
  /** Params for every get-up started by the host. */
  readonly params?: Partial<GetUpParams>;
  /** Params of the bodyBalanceB started at the hand-over (warmStart is forced on). */
  readonly balanceParams?: Record<string, number | boolean | string>;
  /** Called each update: the character's condition (consciousness, strength, capabilities, dying), passed to the get-up live. */
  readonly condition?: () => Partial<GetUpParams>;
}

export type GetUpHostState = 'idle' | 'getUp' | 'standing' | 'falling';

/**
 * Per-character hand-over between bodyFall, bodyGetUp and bodyBalanceB (call update() once per step after world.step()).
 * Counts: getUps started, handovers, interruptions, failures (for harnesses).
 */
export class GetUpHost {
  state: GetUpHostState = 'idle';
  getUp: LayerHandle | undefined;
  balance: LayerHandle | undefined;
  readonly counts = { started: 0, handovers: 0, interrupted: 0, failed: 0, fallsAfterStanding: 0 };
  /** Simulation time of the last hand-over (NaN before). */
  handoverTime = Number.NaN;

  constructor(private readonly character: Character, private readonly options: GetUpHostOptions = {}) {}

  /** Start a get-up now (also used when auto is off). */
  start(): LayerHandle {
    const cond = this.options.condition?.() ?? {};
    this.getUp = startGetUp(this.character, { ...this.options.params, ...cond });
    this.state = 'getUp';
    this.counts.started++;
    return this.getUp;
  }

  update(): void {
    const c = this.character, ev = c.behaviours.events;
    if (this.getUp && this.getUp.status === 'running' && this.options.condition) {
      this.getUp.setParams?.(this.options.condition() as never);
    }
    for (let i = 0; i < ev.length; i++) {
      const e = ev[i]!;
      switch (e.type) {
        case 'atRest':
          if (e.behaviour === 'bodyFall' && (this.options.auto ?? true) && this.state !== 'getUp') this.start();
          break;
        case 'getUpHandover':
          this.counts.handovers++;
          this.handoverTime = e.time;
          this.balance = c.behaviours.start(bodyBalanceB, { ...this.options.balanceParams, warmStart: true } as never);
          this.getUp?.stop(0.2);
          this.getUp = undefined;
          this.state = 'standing';
          break;
        case 'getUpInterrupted':
        case 'getUpFailed':
          if (e.type === 'getUpInterrupted') this.counts.interrupted++; else this.counts.failed++;
          this.getUp?.stop(0.05);
          this.getUp = undefined;
          startFall(c, { start: 'direct' });
          this.state = 'falling';
          break;
        case 'balanceLost':
          if (this.state === 'standing') {
            this.counts.fallsAfterStanding++;
            startFall(c);
            this.state = 'falling';
          }
          break;
        default:
          break;
      }
    }
  }
}

export { GETUP_PARAMS } from './params.js';
export { BodyGetUp, createBodyGetUp, MODE_ACT, MODE_DONE, MODE_FAILED, MODE_WAIT, PLAN_NAMES, type GetUpDebug, type GetUpParams } from './getup.js';
export { classifyFeatures, classifyParts, measureFeatures, makeFeatures, GETUP_POSES, type GetUpPose, type PoseFeatures } from './classify.js';
