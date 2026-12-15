/**
 * Typed events of the binding. Passes through what the core reports (balance, falls, get-up, injuries) under one
 * vocabulary, plus a few the binding itself raises (walking take-over). Payload objects are created when something
 * happens, never per frame.
 *
 * Every payload carries `character` and the simulation `time` (s). Listeners run inside `RagdomSim.update`, right after
 * the fixed step that produced the event; do not step the sim from a listener.
 */
import type { Wound, InjuryStage, HitKind } from '../behaviours/library/injury/index.js';
import type { RagdomCharacter } from './character.js';

export interface RagdomEventBase {
  readonly character: RagdomCharacter;
  /** Simulation time (s) of the step that produced the event. */
  readonly time: number;
}

export interface RagdomEventMap {
  /** The balance controller gave up on staying upright (a fall follows). */
  balanceLost: RagdomEventBase;
  /** The balance controller got the body back under control. */
  balanceRecovered: RagdomEventBase;
  /** A recovery step or foot placement of the balance controller (x, z: world position of the foot). */
  footstep: RagdomEventBase & { foot: 'l' | 'r'; x: number; z: number; kind: 'step' | 'footDown' };
  /** A fall started: `owner` is who started it ('injury': the director, e.g. a collapse; 'binding': the character's own). */
  fallStart: RagdomEventBase & { owner: 'injury' | 'binding' };
  /** The fall reached the ground and settled (lying). */
  fallSettled: RagdomEventBase;
  /** A get-up clip lifecycle event (see GetUpEvent.type: getUpStart, getUp (done), getUpBlocked, getUpRefused, getUpInterrupted, getUpHandover, getUpFailed). */
  getUp: RagdomEventBase & { phase: string; detail: Readonly<Record<string, string | number | boolean>> };
  /** A hit landed (before or with its wound). */
  hit: RagdomEventBase & { woundId: number; part: string; zone: string; kind: HitKind; impulse: number; severity: number };
  /** A wound was made. */
  wound: RagdomEventBase & { wound: Readonly<Wound> };
  bleedStart: RagdomEventBase & { woundId: number; part: string; rate: number };
  bleedStop: RagdomEventBase & { woundId: number; reason: 'clotted' | 'bandaged' | 'healed' };
  /** Health stage changed (healthy, wounded, weakening, sinking, downed, unconscious, dead; see InjuryStage). */
  stage: RagdomEventBase & { from: InjuryStage; to: InjuryStage; bloodLoss: number };
  unconscious: RagdomEventBase & { cause: 'knockout' | 'bloodLoss' };
  conscious: RagdomEventBase;
  /** The character died (`cause`: an instant kill, blood loss, a host kill() or a mortal wound / scheduled death). */
  death: RagdomEventBase & { cause: 'instant' | 'bloodLoss' | 'host' | 'mortal'; woundId: number };
  /** Animated walking handed the body to physics (reason: impulse, contact, wall, ledge, slope, host, fall, weak, handover, wound). */
  walkTakeover: RagdomEventBase & { reason: string; part: string };
  /** Animated walking is back in control after physics had the body. */
  walkResumed: RagdomEventBase;
}

export type RagdomEventType = keyof RagdomEventMap;
export type RagdomListener<K extends RagdomEventType> = (event: RagdomEventMap[K]) => void;

/** Minimal typed emitter. Emitting with no listener costs one map lookup. */
export class RagdomEmitter {
  private readonly map = new Map<RagdomEventType, Set<RagdomListener<never>>>();

  /** Add a listener; returns a function that removes it. */
  on<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void {
    let set = this.map.get(type);
    if (!set) { set = new Set(); this.map.set(type, set); }
    set.add(listener as RagdomListener<never>);
    return () => this.off(type, listener);
  }

  /** Like `on`, removed after its first call. */
  once<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): () => void {
    const off = this.on(type, (e) => { off(); listener(e); });
    return off;
  }

  off<K extends RagdomEventType>(type: K, listener: RagdomListener<K>): void {
    this.map.get(type)?.delete(listener as RagdomListener<never>);
  }

  has(type: RagdomEventType): boolean {
    const s = this.map.get(type);
    return s !== undefined && s.size > 0;
  }

  emit<K extends RagdomEventType>(type: K, event: RagdomEventMap[K]): void {
    const set = this.map.get(type);
    if (!set || set.size === 0) return;
    for (const l of set) (l as RagdomListener<K>)(event);
  }

  clear(): void {
    this.map.clear();
  }
}
