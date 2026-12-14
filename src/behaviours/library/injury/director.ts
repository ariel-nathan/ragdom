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
import { createHitReactionDef, createInjuryConditionDef, InjuryBodyState, S_ARM_IN_L, S_CONSC, S_GUARD_F, S_GUARD_L, S_NECK, S_STRENGTH, S_STUN, S_TRUNK, S_BUCKLE_L } from './layers.js';
import { InjuryModel, STAGE_DEAD, STAGE_SINKING, STAGE_UNCONSCIOUS, type InjuryConfig, type InjuryEvent, type InjuryStage, type Wound } from './model.js';
import { KIND_SPECS, LIMB_ARM_L, LIMB_ARM_R, zoneOf, ZONE_SPECS, type HitKind, type Zone } from './zones.js';

const FIXED = 1 / 60;
/** A held hand reported 'unreachable' within this residual (m) of the wound keeps holding. */
const HELD_OFF_MAX = 0.08;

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
  /** Seconds a reach may run without 'reached' or 'unreachable' before it is treated as lost (a 'hand' timeout event; the
   *  other hand tries if it can). Default 3. */
  readonly reachTimeout?: number;
  /** Spare an injured leg through the balance layer's favourLeft / favourRight: favour = min(favourMax, favourGain ×
   *  lost capability) per leg (default true, 0.6, 1.5: a 10 N·s thigh bullet (capability 0.67) → 0.5, a visible limp;
   *  ≥ 0.4 lost → 0.6, the balance owner's tested maximum). */
  readonly legFavour?: boolean;
  readonly favourMax?: number;
  readonly favourGain?: number;
  /** Sustained guarding (hunch over a torso wound, an unusable arm held in): default true. */
  readonly guard?: boolean;
  /** armReach params for the hold (defaults: press 0.6, speed 1.6). */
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
  /** Hands that failed per wound id: bit 1 left, bit 2 right. */
  private readonly failedHands = new Map<number, number>();
  private reachStart = 0;
  private reachReached = false;
  private limpLayer: LayerHandle | null = null;
  private limpDead = false;
  private kneeCmd = Number.NaN;
  private favourCmdL = 0;
  private favourCmdR = 0;
  private readonly opts: Required<Omit<InjuryDirectorOptions, 'config' | 'onEvent' | 'reachParams' | 'reactionParams' | 'conditionParams'>>;
  private readonly V = new Float64Array(12);

  constructor(readonly character: Character, private readonly options: InjuryDirectorOptions = {}) {
    this.model = new InjuryModel(options.config);
    this.opts = {
      reach: options.reach ?? true, reachDelay: options.reachDelay ?? 0.3, reachMinSeverity: options.reachMinSeverity ?? 0.1,
      reachTimeout: options.reachTimeout ?? 3, guard: options.guard ?? true,
      legFavour: options.legFavour ?? true, favourMax: options.favourMax ?? 0.6, favourGain: options.favourGain ?? 1.5,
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
    this.manageFavour();
    const cb = this.options.onEvent;
    if (cb) for (const e of this.events) cb(e);
  }

  /** Host: bandage (all wounds, or one). */
  bandage(woundId?: number): void { this.model.bandage(woundId); }
  /** Host: heal (see InjuryModel.heal). */
  heal(options: Parameters<InjuryModel['heal']>[0] = {}): void {
    this.model.heal(options);
    this.unreachable.clear(); this.failedHands.clear(); // the arms may be usable again
    this.writeState();
  }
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
    if (zone === 'thigh' || zone === 'knee' || zone === 'shin' || zone === 'foot') {
      // (not the buttock, pelvis or lower back: their reactions are active hip / trunk moves a buckle would cancel)
      // pain inhibition: the leg gives under the load for a moment, more for a worse wound
      const buck = clamp01(0.5 + severity);
      if (side >= 0) S[S_BUCKLE_L] = Math.max(S[S_BUCKLE_L]!, buck);
      if (side <= 0) S[S_BUCKLE_L + 1] = Math.max(S[S_BUCKLE_L + 1]!, buck);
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
    // sustained guarding targets from the open wounds (no allocation): hunch over the trunk wounds, lean toward their side,
    // an arm too weak to use held in against the body. Gone when unconscious (the collapse owns the body).
    let gf = 0, gl = 0;
    const on = this.opts.guard && m.stage < STAGE_UNCONSCIOUS;
    if (on) {
      const ws = m.wounds;
      for (let i = 0; i < ws.length; i++) {
        const w = ws[i]!, sv = w.severity, z = w.zone;
        const f = z === 'abdomen' || z === 'pelvis' ? 9 : z === 'chest' ? 5 : z === 'upperBack' || z === 'lowerBack' || z === 'buttock' ? 3 : 0;
        if (f === 0) continue;
        gf += f * sv;
        gl += 4 * sv * w.side;
      }
    }
    const DEGR = Math.PI / 180, cg = Math.min(1, m.strength + 0.3);
    S[S_GUARD_F] = Math.min(12, gf) * DEGR * cg;
    S[S_GUARD_L] = Math.max(-6, Math.min(6, gl)) * DEGR * cg;
    for (let k = 0; k < 2; k++) {
      const cap = m.limb[k]!;
      S[S_ARM_IN_L + k] = on && cap < 0.3 ? (1 - cap / 0.3) * cg : 0;
    }
  }

  private handEvent(woundId: number, hand: string, state: 'start' | 'reached' | 'lost' | 'unreachable' | 'timeout' | 'released'): void {
    this.events.push({ type: 'hand', time: this.model.time, woundId, hand, state });
  }

  private handleStackEvents(): void {
    const rl = this.reachLayer;
    if (!rl) return;
    const evs = this.character.behaviours.events;
    const wid = this.reachWound;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.layer !== rl.id) continue;
      const hand = String((e.data as { hand?: string } | undefined)?.hand ?? this.reachHand);
      if (e.type === 'reached') {
        this.model.setPressure(wid, true);
        this.reachReached = true;
        this.handEvent(wid, hand, 'reached');
      } else if (e.type === 'lost') {
        // knocked off (a step, a jolt): pressure off; the reach keeps going and reports 'reached' again
        this.model.setPressure(wid, false);
        this.handEvent(wid, hand, 'lost');
      } else if (e.type === 'unreachable' || e.type === 'assistNeeded') {
        // after it got there, 'unreachable' with a small residual means the held hand sits a little off the exact point
        // (armReach's held-off timer; measured residual 2.6 cm on a back-of-thigh hold): keep the hold, do not switch
        const res = Number((e.data as { residual?: number } | undefined)?.residual ?? 1);
        if (this.reachReached && res < HELD_OFF_MAX) continue;
        this.failHand(wid, hand, 'unreachable');
        return;
      }
    }
    if (rl.status === 'failed' || rl.status === 'stopped') { this.model.setPressure(wid, false); this.reachLayer = null; this.handEvent(wid, this.reachHand, 'released'); return; }
    // no terminal event in time: treated as lost (the reach may be stuck without saying so)
    if (!this.reachReached && this.model.time - this.reachStart >= this.opts.reachTimeout) this.failHand(wid, this.reachHand, 'timeout');
  }

  /** The hand on `woundId` failed: mark it; the other hand gets the wound next (manageReach), or the wound is given up. */
  private failHand(woundId: number, hand: string, why: 'unreachable' | 'timeout'): void {
    this.model.setPressure(woundId, false);
    this.handEvent(woundId, hand, why);
    const bits = hand === 'left' ? 1 : hand === 'right' ? 2 : 3;
    const f = (this.failedHands.get(woundId) ?? 0) | bits;
    this.failedHands.set(woundId, f);
    if (f === 3) this.unreachable.add(woundId);
    this.stopReach();
  }

  private stopReach(): void {
    if (this.reachLayer) { this.reachLayer.stop(0.4); this.model.setPressure(this.reachWound, false); }
    this.reachLayer = null;
    this.reachWound = -1;
  }

  /** Choose the wound to hold and the hand, start / retarget / stop the reach. */
  private manageReach(): void {
    const m = this.model;
    if (!this.opts.reach) return;
    if (m.stage >= STAGE_UNCONSCIOUS) { if (this.reachLayer) { const w = this.reachWound; this.stopReach(); this.handEvent(w, this.reachHand, 'released'); } return; }
    let best: Wound | null = null, bestScore = 0;
    for (const w of m.wounds) {
      if (this.unreachable.has(w.id) || w.severity < this.opts.reachMinSeverity || m.time < w.time + this.opts.reachDelay) continue;
      const score = 1000 * w.bleedRate + w.severity;
      if (score > bestScore) { bestScore = score; best = w; }
    }
    if (!best) return;
    // the hand: not the arm the wound is on, not an arm too weak to use (capability < 0.3), not a hand that already failed on
    // this wound; both free and untried: 'auto' (armReach picks the nearer one and switches itself if that one is blocked)
    const L = m.limb, failed = this.failedHands.get(best.id) ?? 0;
    const okL = L[LIMB_ARM_L]! >= 0.3 && best.limb !== LIMB_ARM_L && (failed & 1) === 0;
    const okR = L[LIMB_ARM_R]! >= 0.3 && best.limb !== LIMB_ARM_R && (failed & 2) === 0;
    const hand = okL && okR ? 'auto' : okL ? 'left' : okR ? 'right' : '';
    if (hand === '') {
      if (this.reachLayer && this.reachWound === best.id) { this.stopReach(); this.handEvent(best.id, this.reachHand, 'released'); }
      if (failed !== 0 || best.limb === LIMB_ARM_L || best.limb === LIMB_ARM_R || L[LIMB_ARM_L]! < 0.3 || L[LIMB_ARM_R]! < 0.3) this.unreachable.add(best.id);
      return;
    }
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
    this.reachStart = m.time;
    this.reachReached = false;
    this.handEvent(best.id, hand, 'start');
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

  /** Spare injured legs through the balance layer (favourLeft / favourRight; it glides to the value at 0.5 / s).
   *  Commanded in steps of 0.05, only on change; off (0) once unconscious (the collapse owns the legs). */
  private manageFavour(): void {
    if (!this.opts.legFavour) return;
    const m = this.model, on = m.stage < STAGE_UNCONSCIOUS;
    const f = (cap: number): number => (on ? Math.round(20 * Math.min(this.opts.favourMax, this.opts.favourGain * (1 - cap))) / 20 : 0);
    let fl = f(m.limb[2]!), fr = f(m.limb[3]!);
    // a wound below the knee that a hand will go to: no favour on that leg. The reach bends the body over it (armReach's
    // leg assist); with the weight shifted off it too the stance is lost (measured: 15 N·s shin hit, favour 0.6:
    // notCapturable 10/10; without favour 10/10 stand, see p4-zone-shin-front).
    if (this.opts.reach) {
      const ws = m.wounds;
      for (let i = 0; i < ws.length; i++) {
        const w = ws[i]!;
        if (!(w.zone === 'knee' || w.zone === 'shin' || w.zone === 'foot') || w.severity < this.opts.reachMinSeverity || this.unreachable.has(w.id)) continue;
        if (w.side > 0) fl = 0; else if (w.side < 0) fr = 0;
      }
    }
    if (fl === this.favourCmdL && fr === this.favourCmdR) return;
    const bal = this.character.behaviours.layers.find((l) => l.behaviour === this.opts.balanceId && l.status === 'running');
    if (!bal?.setParams) return;
    bal.setParams({ favourLeft: fl, favourRight: fr } as never);
    this.favourCmdL = fl; this.favourCmdR = fr;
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
