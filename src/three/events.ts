/**
 * Typed events of the binding. Passes through what the core reports (balance, falls, get-up, injuries) under one
 * vocabulary, plus a few the binding itself raises (walking take-over). Payload objects are created when something
 * happens, never per frame.
 *
 * Every payload carries `character` and the simulation `time` (s). Listeners run inside `SinewSim.update`, right after
 * the fixed step that produced the event; do not step the sim from a listener.
 */
import type { Wound, InjuryStage, HitKind } from '../behaviours/library/injury/index.js';
import type { SinewCharacter } from './character.js';

export interface SinewEventBase {
  readonly character: SinewCharacter;
  /** Simulation time (s) of the step that produced the event. */
  readonly time: number;
}

export interface SinewEventMap {
  /** The balance controller gave up on staying upright (a fall follows). */
  balanceLost: SinewEventBase;
  /** The balance controller got the body back under control. */
  balanceRecovered: SinewEventBase;
  /** A recovery step or foot placement of the balance controller (x, z: world position of the foot). */
  footstep: SinewEventBase & { foot: 'l' | 'r'; x: number; z: number; kind: 'step' | 'footDown' };
  /** A fall started: `owner` is who started it ('injury': the director, e.g. a collapse; 'binding': the character's own). */
  fallStart: SinewEventBase & { owner: 'injury' | 'binding' };
  /** The fall reached the ground and settled (lying). */
  fallSettled: SinewEventBase;
  /** A get-up clip lifecycle event (see GetUpEvent.type: getUpStart, getUp (done), getUpBlocked, getUpRefused, getUpInterrupted, getUpHandover, getUpFailed). */
  getUp: SinewEventBase & { phase: string; detail: Readonly<Record<string, string | number | boolean>> };
  /** A hit landed (before or with its wound). */
  hit: SinewEventBase & { woundId: number; part: string; zone: string; kind: HitKind; impulse: number; severity: number };
  /** A wound was made. */
  wound: SinewEventBase & { wound: Readonly<Wound> };
  bleedStart: SinewEventBase & { woundId: number; part: string; rate: number };
  bleedStop: SinewEventBase & { woundId: number; reason: 'clotted' | 'bandaged' | 'healed' };
  /** Health stage changed (healthy, wounded, weakening, sinking, downed, unconscious, dead; see InjuryStage). */
  stage: SinewEventBase & { from: InjuryStage; to: InjuryStage; bloodLoss: number };
  unconscious: SinewEventBase & { cause: 'knockout' | 'bloodLoss' };
  conscious: SinewEventBase;
  /** The character died (`cause`: an instant kill, blood loss, a host kill() or a mortal wound / scheduled death). */
  death: SinewEventBase & { cause: 'instant' | 'bloodLoss' | 'host' | 'mortal'; woundId: number };
  /** Animated walking handed the body to physics (reason: impulse, contact, wall, ledge, slope, host, fall, weak, handover, wound). */
  walkTakeover: SinewEventBase & { reason: string; part: string };
  /** Animated walking is back in control after physics had the body. */
  walkResumed: SinewEventBase;
}

export type SinewEventType = keyof SinewEventMap;
export type SinewListener<K extends SinewEventType> = (event: SinewEventMap[K]) => void;

/** Minimal typed emitter. Emitting with no listener costs one map lookup. */
export class SinewEmitter {
  private readonly map = new Map<SinewEventType, Set<SinewListener<never>>>();

  /** Add a listener; returns a function that removes it. */
  on<K extends SinewEventType>(type: K, listener: SinewListener<K>): () => void {
    let set = this.map.get(type);
    if (!set) { set = new Set(); this.map.set(type, set); }
    set.add(listener as SinewListener<never>);
    return () => this.off(type, listener);
  }

  /** Like `on`, removed after its first call. */
  once<K extends SinewEventType>(type: K, listener: SinewListener<K>): () => void {
    const off = this.on(type, (e) => { off(); listener(e); });
    return off;
  }

  off<K extends SinewEventType>(type: K, listener: SinewListener<K>): void {
    this.map.get(type)?.delete(listener as SinewListener<never>);
  }

  has(type: SinewEventType): boolean {
    const s = this.map.get(type);
    return s !== undefined && s.size > 0;
  }

  emit<K extends SinewEventType>(type: K, event: SinewEventMap[K]): void {
    const set = this.map.get(type);
    if (!set || set.size === 0) return;
    for (const l of set) (l as SinewListener<K>)(event);
  }

  clear(): void {
    this.map.clear();
  }
}
