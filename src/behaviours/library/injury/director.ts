/**
 * InjuryDirector: the host-facing object, one per character. It owns the InjuryModel (physiology) and drives
 * the body through behaviour layers on the character's stack:
 *   injuryCondition (PRIORITY.condition)  capability / strength / hit transients as torque and tone scales
 *   hitReaction     (PRIORITY.reactionHigh) location-specific active responses per hit
 *   armReach        (PRIORITY.upperBody + 5) hand to the worst wound, pressing (pressure reduces the bleed)
 *   limp            (PRIORITY.override)   placeholder for unconscious / dead until the falls behaviour exists
 * and, through bodyBalanceB's public params, a slow tired crouch while weakening (kneeBend).
 *
 * Usage:
 *   const injury = new InjuryDirector(character, { config: { timeScale: 10 } });
 *   injury.applyHit({ part: 'thigh_l', point, direction, impulse: 12, kind: 'bullet' });
 *   // every fixed step, after world.step():
 *   world.step(); injury.update();
 *   for (const e of injury.events) ...   // events of this update (hits applied since the last one included)
 *
 * Determinism: no randomness; same inputs → same outputs. Steady state (no events) does not allocate.
 */
import type { Vec3 } from '../../../core/types.js';
import type { Character } from '../../../world/types.js';
import type { LayerHandle } from '../../types.js';
import { PRIORITY } from '../../types.js';
import { partPointToWorld, worldDirToPartRest, worldToPartRest } from '../../bodyFrame.js';
import { projectToSurface } from '../../bodySurface.js';
import { rigCache } from '../../rigCache.js';
import { armReach } from '../armReach.js';
import { limp } from '../limp.js';
import { createHitReactionDef, createInjuryConditionDef, InjuryBodyState, S_CONSC, S_NECK, S_STRENGTH, S_STUN, S_TRUNK, S_BUCKLE_L } from './layers.js';
import { InjuryModel, STAGE_DEAD, STAGE_SINKING, STAGE_UNCONSCIOUS, type InjuryConfig, type InjuryEvent, type InjuryStage, type Wound } from './model.js';
import { KIND_SPECS, LIMB_ARM_L, LIMB_ARM_R, zoneOf, ZONE_SPECS, type HitKind, type Zone } from './zones.js';

const FIXED = 1 / 60;

export interface HitInput {
  /** Part name or index. */
  readonly part: string | number;
  /** World point of entry; default: the surface point facing the incoming hit. */
  readonly point?: Vec3;
  /** World direction of travel (need not be unit). */
  readonly direction: Vec3;
  /** Physical impulse (N·s) delivered to the part. */
  readonly impulse: number;
  readonly kind?: HitKind;
  /** Severity 0..1 (default from impulse and kind). */
  readonly damage?: number;
  /** Force (true) or forbid (false) an instant kill. */
  readonly lethal?: boolean;
  /** Apply the impulse to the physics body (default true). Set false when the host's physics already did. */
  readonly applyImpulse?: boolean;
}

export interface InjuryDirectorOptions {
  readonly config?: Partial<InjuryConfig>;
  /** Hand to the wound (default true). */
  readonly reach?: boolean;
  /** Seconds after a hit before the hand goes to it (the reaction comes first). */
  readonly reachDelay?: number;
  /** Lowest severity that draws a hand. */
  readonly reachMinSeverity?: number;
  /** armReach params for the hold (defaults: press 0.6, speed 1.2). */
  readonly reachParams?: Readonly<Record<string, number | boolean | string>>;
  /** Placeholder until the falls behaviour exists: go limp when unconscious / dead (default true). */
  readonly limpWhenUnconscious?: boolean;
  /** Tired crouch while weakening: bodyBalanceB kneeBend from its value at start to sinkKneeBend (deg) at downed (default true). */
  readonly sinkCrouch?: boolean;
  readonly baseKneeBend?: number;
  readonly sinkKneeBend?: number;
  /** Behaviour id of the balance layer whose params the director drives. */
  readonly balanceId?: string;
  readonly reactionParams?: Readonly<Record<string, number>>;
  readonly conditionParams?: Readonly<Record<string, number>>;
  /** Called for every event, in order, as update() drains them. */
  readonly onEvent?: (e: InjuryEvent) => void;
}

const clamp01 = (x: number): number => (x < 0 ? 0 : x > 1 ? 1 : x);

export class InjuryDirector {
  readonly model: InjuryModel;
  readonly state = new InjuryBodyState();
  /** Events drained by the last update() (hits applied since the previous update included). */
  readonly events: InjuryEvent[] = [];
  readonly condition: LayerHandle;
  readonly reaction: LayerHandle;
  private reachLayer: LayerHandle | null = null;
  private reachWound = -1;
  private reachHand = '';
  private readonly unreachable = new Set<number>();
  private limpLayer: LayerHandle | null = null;
  private limpDead = false;
  private kneeCmd = Number.NaN;
  private readonly opts: Required<Omit<InjuryDirectorOptions, 'config' | 'onEvent' | 'reachParams' | 'reactionParams' | 'conditionParams'>>;
  private readonly V = new Float64Array(12);

  constructor(readonly character: Character, private readonly options: InjuryDirectorOptions = {}) {
    this.model = new InjuryModel(options.config);
    this.opts = {
      reach: options.reach ?? true, reachDelay: options.reachDelay ?? 0.3, reachMinSeverity: options.reachMinSeverity ?? 0.1,
      limpWhenUnconscious: options.limpWhenUnconscious ?? true, sinkCrouch: options.sinkCrouch ?? true,
      baseKneeBend: options.baseKneeBend ?? 8, sinkKneeBend: options.sinkKneeBend ?? 30, balanceId: options.balanceId ?? 'bodyBalanceB',
    };
    const st = character.behaviours;
    this.condition = st.start(createInjuryConditionDef(this.state), (options.conditionParams ?? {}) as never, { priority: PRIORITY.condition, fadeIn: 0 });
    this.reaction = st.start(createHitReactionDef(this.state), (options.reactionParams ?? {}) as never, { priority: PRIORITY.reactionHigh, fadeIn: 0 });
  }

  get stage(): InjuryStage { return this.model.stageName; }
  get consciousness(): number { return this.model.consciousness; }
  get strength(): number { return this.model.strength; }
  get bloodLoss(): number { return this.model.bloodLoss; }
  get wounds(): readonly Wound[] { return this.model.wounds; }
  /** Wound the hand is on (or going to), -1 for none. */
  get heldWound(): number { return this.reachLayer ? this.reachWound : -1; }
  get heldHand(): string { return this.reachLayer ? this.reachHand : ''; }

  /** World position of a wound's surface point now (out). */
  woundWorldPoint(w: Wound, out: Float64Array): Float64Array {
    partPointToWorld(this.character.rig, this.character.sensors.states, w.partIndex, w.local, out);
    return out;
  }

  /** Inflict a hit: wound record, physics impulse, reaction. Returns the wound. */
  applyHit(hit: HitInput): Wound {
    const c = this.character, rig = c.rig, st = c.sensors.states, V = this.V;
    const part = typeof hit.part === 'number' ? hit.part : rig.partIndex(hit.part);
    if (part < 0 || part >= rig.partCount) throw new Error(`InjuryDirector.applyHit: unknown part ${String(hit.part)}`);
    const kind = hit.kind ?? 'bullet';
    if (!(kind in KIND_SPECS)) throw new Error(`InjuryDirector.applyHit: unknown kind '${kind}'`);
    const dl = Math.hypot(hit.direction[0], hit.direction[1], hit.direction[2]);
    if (!(dl > 1e-9)) throw new Error('InjuryDirector.applyHit: direction must be non-zero');
    const d: [number, number, number] = [hit.direction[0] / dl, hit.direction[1] / dl, hit.direction[2] / dl];
    const imp = Math.max(0, hit.impulse);
    // surface point and normal in the part's rest axes
    const local = new Float64Array(3), normal = new Float64Array(3);
    if (hit.point) {
      worldToPartRest(rig, st, part, hit.point, V);
      const rp = rig.partRestPosition;
      V[0] = V[0]! - rp[3 * part]!; V[1] = V[1]! - rp[3 * part + 1]!; V[2] = V[2]! - rp[3 * part + 2]!;
    } else {
      worldDirToPartRest(rig, st, part, d, V);
      V[0] = -V[0]!; V[1] = -V[1]!; V[2] = -V[2]!;
    }
    projectToSurface(rig, part, V, local, normal);
    const world = new Float64Array(3);
    partPointToWorld(rig, st, part, local, world);
    const point: [number, number, number] = hit.point ? [hit.point[0], hit.point[1], hit.point[2]] : [world[0]!, world[1]!, world[2]!];
    const name = rig.partNames[part]!;
    const { zone, side } = zoneOf(name, local);
    const wasDead = this.model.dead;
    const w = this.model.applyHit({
      part: name, partIndex: part, local: [local[0]!, local[1]!, local[2]!], normal: [normal[0]!, normal[1]!, normal[2]!], point, direction: d,
      impulse: imp, kind, ...(hit.damage !== undefined ? { damage: hit.damage } : {}), ...(hit.lethal !== undefined ? { lethal: hit.lethal } : {}),
    }, zone, side);
    if (hit.applyImpulse !== false && imp > 0) c.applyImpulse(part, [d[0] * imp, d[1] * imp, d[2] * imp], point);
    if (!wasDead && !this.model.dead) this.react(zone, side, kind, imp, d, point, w.severity);
    this.writeState();
    return w;
  }

  /** Advance one fixed step (call after world.step()). */
  update(dt = FIXED): void {
    this.events.length = 0;
    this.handleStackEvents();
    this.model.advance(dt);
    this.model.drain(this.events);
    this.writeState();
    this.manageReach();
    this.manageCollapse();
    this.manageCrouch();
    const cb = this.options.onEvent;
    if (cb) for (const e of this.events) cb(e);
  }

  /** Host: bandage (all wounds, or one). */
  bandage(woundId?: number): void { this.model.bandage(woundId); }
  /** Host: heal (see InjuryModel.heal). */
  heal(options: Parameters<InjuryModel['heal']>[0] = {}): void { this.model.heal(options); this.writeState(); }
  /** Host: freeze / unfreeze the physiology (no bleeding, no recovery). */
  setFrozen(on: boolean): void { this.model.frozen = on; }
  snapshot(): ReturnType<InjuryModel['snapshot']> { return this.model.snapshot(); }

  /** Remove the director's layers (the model stays readable). */
  dispose(): void {
    for (const l of [this.condition, this.reaction, this.reachLayer, this.limpLayer]) l?.stop(0.2);
    this.reachLayer = null; this.limpLayer = null;
  }

  // ---- internals ----

  private react(zone: Zone, side: number, kind: HitKind, impulse: number, d: readonly number[], point: readonly number[], severity: number): void {
    const c = this.character, rig = c.rig, st = c.sensors.states, V = this.V;
    const I = clamp01(KIND_SPECS[kind].reaction * (0.25 + impulse / 40));
    const chest = rig.chest;
    worldDirToPartRest(rig, st, chest, d, V);
    const dx = V[0]!, dy = V[1]!, dz = V[2]!;
    worldToPartRest(rig, st, chest, point, V);
    const an = rigCache(rig).anchor, lj = rig.jointIndex('lumbar');
    const rx = V[0]! - (lj >= 0 ? an[3 * lj]! : 0), ry = V[1]! - (lj >= 0 ? an[3 * lj + 1]! : 1), rz = V[2]! - (lj >= 0 ? an[3 * lj + 2]! : 0);
    let mx = ry * dz - rz * dy, my = rz * dx - rx * dz, mz = rx * dy - ry * dx;
    const ml = Math.hypot(mx, my, mz);
    // normalise by a 0.3 m lever: a hit through the spine axis gives a small moment, an off-centre one up to 1
    const k = 1 / Math.max(0.3, ml);
    mx *= k; my *= k; mz *= k;
    V[3] = dx; V[4] = dy; V[5] = dz; V[6] = mx; V[7] = my; V[8] = mz;
    this.state.trigger(I, zone, side, V.subarray(3, 6), V.subarray(6, 9));
    const S = this.state.S;
    const z = ZONE_SPECS[zone];
    if (z.limb === 'leg' && zone !== 'lowerBack') {
      // pain inhibition: the leg gives under the load for a moment, more for a worse wound
      const buck = clamp01(0.5 + severity);
      if (side >= 0) S[S_BUCKLE_L] = Math.max(S[S_BUCKLE_L]!, side === 0 ? 0.5 * buck : buck);
      if (side <= 0) S[S_BUCKLE_L + 1] = Math.max(S[S_BUCKLE_L + 1]!, side === 0 ? 0.5 * buck : buck);
    }
    if (zone === 'head' || zone === 'neck') S[S_NECK] = 1;
    else if (z.limb !== 'arm') S[S_TRUNK] = Math.max(S[S_TRUNK]!, I);
  }

  private writeState(): void {
    const m = this.model, S = this.state.S;
    S[S_STRENGTH] = m.strength;
    S[S_CONSC] = m.consciousness;
    S[S_STUN] = m.stun;
    this.state.limb.set(m.limb);
  }

  private handleStackEvents(): void {
    const rl = this.reachLayer;
    if (!rl) return;
    const evs = this.character.behaviours.events;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.layer !== rl.id) continue;
      if (e.type === 'reached') this.model.setPressure(this.reachWound, true);
      else if (e.type === 'lost') this.model.setPressure(this.reachWound, false);
      else if (e.type === 'unreachable' || e.type === 'assistNeeded') {
        this.model.setPressure(this.reachWound, false);
        this.unreachable.add(this.reachWound);
        this.stopReach();
      }
    }
    if (rl.status === 'failed' || rl.status === 'stopped') { this.model.setPressure(this.reachWound, false); this.reachLayer = null; }
  }

  private stopReach(): void {
    if (this.reachLayer) this.reachLayer.stop(0.4);
    this.reachLayer = null;
    this.reachWound = -1;
  }

  /** Choose the wound to hold and the hand, start / retarget / stop the reach. */
  private manageReach(): void {
    const m = this.model;
    if (!this.opts.reach) return;
    if (m.stage >= STAGE_UNCONSCIOUS) { if (this.reachLayer) { this.model.setPressure(this.reachWound, false); this.stopReach(); } return; }
    let best: Wound | null = null, bestScore = 0;
    for (const w of m.wounds) {
      if (this.unreachable.has(w.id) || w.severity < this.opts.reachMinSeverity || m.time < w.time + this.opts.reachDelay) continue;
      const score = 1000 * w.bleedRate + w.severity;
      if (score > bestScore) { bestScore = score; best = w; }
    }
    if (!best) return;
    const L = m.limb;
    const okL = L[LIMB_ARM_L]! >= 0.3, okR = L[LIMB_ARM_R]! >= 0.3;
    let hand = 'auto';
    if (best.limb === LIMB_ARM_L) hand = okR ? 'right' : '';
    else if (best.limb === LIMB_ARM_R) hand = okL ? 'left' : '';
    else if (!okL && !okR) hand = '';
    else if (!okL) hand = 'right';
    else if (!okR) hand = 'left';
    if (hand === '') { if (this.reachLayer && this.reachWound === best.id) this.stopReach(); return; }
    if (this.reachLayer && this.reachWound === best.id && this.reachHand === hand) return;
    const p = { target: 'part', part: best.part, x: best.local[0], y: best.local[1], z: best.local[2], hand };
    if (this.reachLayer && this.reachLayer.status === 'running' && this.reachLayer.setParams) {
      this.model.setPressure(this.reachWound, false);
      this.reachLayer.setParams(p as never);
    } else {
      this.reachLayer = this.character.behaviours.start(armReach, { press: 0.6, speed: 1.6, ...(this.options.reachParams ?? {}), ...p } as never, { priority: PRIORITY.upperBody + 5 });
    }
    this.reachWound = best.id;
    this.reachHand = hand;
  }

  /** Unconscious / dead: limp (placeholder for the falls behaviour); knockout recovered: tone back. */
  private manageCollapse(): void {
    if (!this.opts.limpWhenUnconscious) return;
    const m = this.model;
    if (m.stage >= STAGE_UNCONSCIOUS) {
      const dead = m.stage === STAGE_DEAD;
      if (!this.limpLayer || (dead && !this.limpDead)) {
        this.limpLayer?.stop(0);
        this.limpLayer = this.character.behaviours.start(limp, { rampTime: dead ? 0.3 : 0.6, curve: 'smooth' }, { priority: PRIORITY.override, fadeIn: 0 });
        this.limpDead = dead;
      }
    } else if (this.limpLayer) {
      this.limpLayer.stop(1.0);
      this.limpLayer = null;
      this.limpDead = false;
    }
  }

  /** Weakening: a slow, tired crouch through the balance layer's kneeBend (rate-limited, changed in whole degrees). */
  private manageCrouch(): void {
    if (!this.opts.sinkCrouch) return;
    const m = this.model, c = m.config;
    if (m.stage < 2 && Number.isNaN(this.kneeCmd)) return;
    const u = clamp01((m.bloodLoss - c.weakLoss) / (c.downedLoss - c.weakLoss));
    const want = Math.round(this.opts.baseKneeBend + (this.opts.sinkKneeBend - this.opts.baseKneeBend) * (m.stage >= STAGE_SINKING ? u : 0.5 * u));
    if (want === this.kneeCmd) return;
    const bal = this.character.behaviours.layers.find((l) => l.behaviour === this.opts.balanceId && l.status === 'running');
    if (!bal?.setParams) return;
    bal.setParams({ kneeBend: want } as never);
    this.kneeCmd = want;
  }
}
