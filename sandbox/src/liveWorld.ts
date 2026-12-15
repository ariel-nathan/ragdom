/**
 * Live mode on the real World: terrain preset + N characters running bodyBalance by default,
 * a tone-override layer, user-started behaviour layers, pushing tools, pinning, recording
 * with the harness Recorder, and the text for the HUD.
 */
import { FIXED_DT } from '../../src/core/types';
import { createWorld } from '../../src/world/index';
import { applyTrunkImpulse, createHumanoid } from '../../src/rig/variants';
import type { Character, World } from '../../src/world/types';
import type { BehaviourDef, LayerHandle, LayerOptions } from '../../src/behaviours/types';
import * as library from '../../src/behaviours/library/index';
import { bodyBalance } from '../../src/behaviours/library/balance/index';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index';
import { armsCounterbalance } from '../../src/behaviours/library/armsCounterbalance';
import { PRIORITY } from '../../src/behaviours/types';
import { balanceDef, type BalanceImpl } from '../../src/harness/scenarios/phase2/balanceImpl';
import { Recorder } from '../../src/harness/recorder';
import { LIMP_NUDGE, createToneController, createToneOverride, spawnStanding } from '../../src/harness/scenarios/kit';
import { buildTerrain, type Terrain, type TerrainPreset } from '../../src/harness/scenarios/terrain';
import type { Recording } from '../../src/harness/types';
import type { FootEvent } from './footMarkers';
import { characterState, conditionWords, worstBleed, type CharacterState } from './words';
import { recoverFromAir, startFall } from '../../src/behaviours/library/falls/index';
import { AnimatedLocomotion, createClipGait } from '../../src/behaviours/library/locomotion/animated/index';
import { AnimatedGetUp } from '../../src/behaviours/library/getup/index';
import { InjuryDirector, JOINT_SLOTS, type HitKind, type InjuryEvent, type Wound } from '../../src/behaviours/library/injury/index';
import type { Vec3 } from '../../src/core/types';
import { bodyLocalPoint } from './recordedWounds';

/** Bleed speed-up for the playground: a serious wound bleeds out in tens of seconds, not many minutes. */
export const DEFAULT_BLEED_TIMESCALE = 10;

/** Settings of the injury directors that the developer drawer can change. */
export interface InjurySettings {
  /** Multiplier on bleed rates of new wounds (InjuryConfig.timeScale). */
  timeScale: number;
  /** Physiology frozen (no bleeding, no recovery). */
  frozen: boolean;
}

const SPACING = 1.6;
const EVENT_LOG = 60;
const DIAG_INTERVAL_MS = 200;

function fmt(x: number, digits = 3): string {
  if (!Number.isFinite(x)) return String(x);
  if (x === 0) return '0';
  return Number(x.toPrecision(digits)).toString();
}

export interface LiveOptions {
  readonly characters: number;
  readonly seed: number;
  readonly tone: number;
  readonly pin: boolean;
  readonly terrain: TerrainPreset;
  /** Start the balance behaviour on every character (default true; `?balance=0` disables). */
  readonly balance: boolean;
  /** Which implementation: A = bodyBalance, B = bodyBalanceB (`?balance=B`). */
  readonly balanceImpl: BalanceImpl;
  /** Arms layer over the balance: natural (default), classic (the old held arms that windmill when threatened), off. */
  readonly arms?: ArmsChoice;
  /** Falls: protective (bodyFall, owned by the injury director: collapse 'falls', default) or old (collapse 'limp': the
   *  balance's give-up pose, limp when unconscious). */
  readonly falls?: FallsChoice;
  /** Walking: animation-driven locomotion (AnimatedLocomotion per character: kinematic while undisturbed, physical on
   *  a hit, back to animation once balanced). Needs balance B. */
  readonly walking?: boolean;
  /** Get up after falls: an AnimatedGetUp per character (the clip matching how it lies, once at rest; ends in the walk
   *  animation when walking is on, else on the balance). Default off. */
  readonly getUp?: boolean;
  /** Unhurt characters tire in long staggers (bodyBalanceB staggerFatigue + hipsLow; B only). Default off. */
  readonly tire?: boolean;
  /** Spine segments of the body (`?spine=4`: the 21-part four-segment spine variant, src/rig/variants.ts). Default 2 (today's 19-part body). */
  readonly spine?: 2 | 4;
  /** Pose source of animated walking (`?gait=procedural`): the baked Quaternius clips (createClipGait, default here) or
   *  the procedural stand-in (the library default). */
  readonly gait?: 'clip' | 'procedural';
}

/** bodyBalanceB params of "Tire in long staggers" (on) and their defaults (off). */
export const TIRE_PARAMS = { staggerFatigue: 0.15, hipsLow: 0.8 } as const;
const TIRE_OFF = { staggerFatigue: 0, hipsLow: 0 } as const;

/** Walking speeds offered (m/s; animated locomotion, src/behaviours/library/locomotion/animated). */
export const WALK_SPEEDS = [0.5, 1.0, 1.4, 2.0, 3.0] as const;
/** Heading change of one A / D press (rad). */
export const WALK_TURN = Math.PI / 8;

export const FALLS_CHOICES = ['protective', 'old'] as const;
export type FallsChoice = (typeof FALLS_CHOICES)[number];
export function parseFalls(v: string | null | undefined): FallsChoice | undefined {
  return (FALLS_CHOICES as readonly string[]).includes(v ?? '') ? (v as FallsChoice) : undefined;
}

/** The fall layer of a character and what it is doing (for the state pill). */
interface FallTrack { handle: LayerHandle; phase: 'falling' | 'down' }

export const ARMS_CHOICES = ['natural', 'classic', 'off'] as const;
export type ArmsChoice = (typeof ARMS_CHOICES)[number];
export function parseArms(v: string | null | undefined): ArmsChoice | undefined {
  return (ARMS_CHOICES as readonly string[]).includes(v ?? '') ? (v as ArmsChoice) : undefined;
}

type AnyDef = BehaviourDef<Record<string, number | boolean | string>>;

/** A layer started from the sandbox (we remember what is needed to restart it with other params). */
export interface LayerInfo {
  readonly character: number;
  handle: LayerHandle;
  readonly def: AnyDef;
  params: Record<string, number | boolean | string>;
  readonly options: LayerOptions;
}

/** Every behaviour the sandbox can start: the library's `LIBRARY` array when it exists, else the defs known to exist. */
export function behaviourLibrary(): AnyDef[] {
  const lib = (library as unknown as Record<string, unknown>).LIBRARY;
  let defs: AnyDef[];
  if (Array.isArray(lib)) defs = lib as AnyDef[];
  else {
    const l = library as unknown as Record<string, unknown>;
    defs = ['holdPose', 'relax', 'limp'].map((k) => l[k]).filter((d): d is AnyDef => typeof d === 'object' && d !== null && 'create' in d);
  }
  const all = [...defs];
  if (!all.some((d) => d.id === bodyBalance.id)) all.unshift(bodyBalance as unknown as AnyDef);
  if (!all.some((d) => d.id === bodyBalanceB.id)) all.splice(1, 0, bodyBalanceB as unknown as AnyDef);
  return all;
}

function defaultsOf(def: AnyDef): Record<string, number | boolean | string> {
  const out: Record<string, number | boolean | string> = {};
  for (const [k, spec] of Object.entries(def.params as Record<string, { default: number | boolean | string }>)) out[k] = spec.default;
  return out;
}

export class LiveSession {
  readonly tone = createToneOverride(1);
  readonly eventLog: string[] = [];
  readonly userLayers: LayerInfo[] = [];
  terrain!: Terrain;
  private toneLayers: LayerHandle[] = [];
  private armsLayers: LayerInfo[] = [];
  private armsChoice: ArmsChoice = 'natural';
  private fallsChoice: FallsChoice = 'protective';
  private walkingOn = false;
  private tireOn = false;
  private getUpOn = false;
  getUps: (AnimatedGetUp | undefined)[] = [];
  /** Per character (walking on): the locomotion controller, its start heading (rad, 0 = +Z) and the commanded speed. */
  walkers: (AnimatedLocomotion | undefined)[] = [];
  private walkHeading: number[] = [];
  private walkCmd: number[] = [];
  private fallenFor: number[] = [];
  private walkT0 = 0;
  private dropped: boolean[] = [];
  /** Per character: the running fall layer (protective falls only). */
  private falls: (FallTrack | undefined)[] = [];
  private recorder: Recorder | undefined;
  private pinnedFlag = false;
  private diagText = '';
  private diagAt = -Infinity;
  private diagFor = -1;
  /** Footstep events produced since the last `takeFootEvents()`. */
  private foot: FootEvent[] = [];
  private sustained: { character: Character; part: number | string; vector: readonly [number, number, number] } | undefined;
  /** Per character, from the balance behaviour's events: gave up (balanceLost) and time of the last step. */
  private track: { lost: boolean; lastStep: number }[] = [];
  /** One InjuryDirector per character (recreated on reset). Unwounded, it changes nothing. */
  injuries: InjuryDirector[] = [];
  private poseScratch: Float32Array = new Float32Array(0);
  private readonly woundScratch = new Float64Array(3);
  readonly injurySettings: InjurySettings = { timeScale: DEFAULT_BLEED_TIMESCALE, frozen: false };

  private constructor(readonly world: World, readonly seed: number, private readonly opts: LiveOptions) {}

  static async create(opts: LiveOptions): Promise<LiveSession> {
    const world = await createWorld({ seed: opts.seed });
    const s = new LiveSession(world, opts.seed, opts);
    s.armsChoice = opts.arms ?? 'natural';
    s.fallsChoice = opts.falls ?? 'protective';
    s.walkingOn = (opts.walking ?? false) && opts.balance && opts.balanceImpl === 'B';
    s.tireOn = opts.tire ?? false;
    s.getUpOn = opts.getUp ?? false;
    s.terrain = buildTerrain(world, opts.terrain);
    const definition = createHumanoid({ spineSegments: opts.spine ?? 2 });
    for (let i = 0; i < opts.characters; i++) spawnStanding(world, { position: s.terrain.spawnAt(i * SPACING, 0), definition });
    s.tone.tone = opts.tone;
    s.startBase();
    s.startInjuries();
    s.startWalkers();
    s.startGetUps();
    if (opts.pin) s.setPinned(true);
    return s;
  }

  get characters(): readonly Character[] {
    return this.world.characters;
  }

  get balanceEnabled(): boolean {
    return this.opts.balance;
  }

  /** 'A' | 'B' when balance is on, '0' when off (the `?balance=` value). */
  get balanceChoice(): string {
    return this.opts.balance ? this.opts.balanceImpl : '0';
  }

  get pinned(): boolean {
    return this.pinnedFlag;
  }

  /** What the character is doing, in plain words (status pill). */
  stateOf(ci: number): CharacterState | undefined {
    const c = this.characters[ci];
    if (!c) return undefined;
    const s = c.sensors;
    const t = this.track[ci] ?? { lost: false, lastStep: -Infinity };
    return characterState({
      posture: s.posture,
      postureTime: s.postureTime,
      airborne: s.airborne,
      footContactL: s.footL.contact,
      footContactR: s.footR.contact,
      balanceOn: this.opts.balance,
      balanceLost: t.lost,
      sinceStep: this.world.time - t.lastStep,
      ...(this.injuries[ci] ? { injuryStage: this.injuries[ci]!.stage } : {}),
      ...(this.falls[ci] ? { fall: this.falls[ci]!.phase } : {}),
      ...(this.walkers[ci] && this.walkers[ci]!.mode === 'animated' && (this.walkCmd[ci] ?? 0) > 0 ? { walking: this.walkCmd[ci]! } : {}),
    });
  }

  /**
   * Conditions to show next to the state, in plain words, from the character's InjuryDirector
   * (Wounded / Weakening / Going down, Bleeding, Hand on wound, Bandaged).
   */
  conditionsOf(ci: number): string[] {
    // a hit while walking: its grade for 2 s (light: a flinch, medium: a stagger, heavy: physics takes over)
    const w = this.walkers[ci], lh = w?.lastHit;
    const hit = lh && lh.grade !== '' && this.world.time - lh.time < 2 ? [`Hit: ${lh.grade}`] : [];
    const d = this.injuries[ci];
    if (!d) return hit;
    const held = d.heldWound;
    return [...hit, ...conditionWords({
      stage: d.stage,
      bleeding: d.wounds.some((w) => w.bleeding),
      handOnWound: held >= 0 && d.wounds.some((w) => w.id === held && w.pressure),
      bandaged: d.wounds.length > 0 && d.wounds.every((w) => w.bandaged),
      worst: worstBleed(d.wounds.filter((w) => w.bleeding).map((w) => w.bleedClass)),
    })];
  }

  get fallsMode(): FallsChoice {
    return this.fallsChoice;
  }

  /** Switch falls (protective / old). Resets the scene: the injury directors are built for one or the other. */
  setFalls(choice: FallsChoice): void {
    if (choice === this.fallsChoice) return;
    this.fallsChoice = choice;
    this.reset();
  }

  /** The fall layer of a character, if one is running. */
  fallOf(ci: number): LayerHandle | undefined {
    return this.falls[ci]?.handle;
  }

  /**
   * Once per step, after the step's events. The injury director owns going down (collapse 'falls': startDescent when
   * sinking, startFall at balanceLost or on losing consciousness, strength / consciousness live); the viewer only follows
   * its `fall` handle for the state pill and the recording. A character without a director gets a plain
   * startFall at balanceLost here (one owner per character, never two).
   */
  private manageFalls(ci: number, lost: boolean): void {
    if (this.fallsChoice === 'old') return;
    const c = this.characters[ci];
    if (!c) return;
    if (this.falls[ci]?.handle.status === 'stopped') this.falls[ci] = undefined;
    const d = this.injuries[ci];
    if (d) {
      const h = d.fall;
      if (!h) this.falls[ci] = undefined;
      else if (this.falls[ci]?.handle !== h) {
        this.falls[ci] = { handle: h, phase: 'falling' };
        this.mark('fall', { character: ci, owner: 'injury', stage: d.stage });
      }
    } else if (!this.falls[ci] && lost) {
      this.falls[ci] = { handle: startFall(c), phase: 'falling' };
      this.mark('fall', { character: ci, owner: 'viewer' });
    }
    // a free-fall that landed small and stood back up (airRecover, set by drop()): back to bodyBalanceB, started warm
    if (this.opts.balance && this.opts.balanceImpl === 'B' && recoverFromAir(c, this.tireOn ? TIRE_PARAMS : {})) {
      this.falls[ci] = undefined;
      if (!c.behaviours.layers.some((l) => l.behaviour === armsCounterbalance.id && l.status === 'running')) this.startArms(ci, true); // the fall stopped it
      this.mark('airRecovered', { character: ci });
      return;
    }
    const cur = this.falls[ci];
    if (!cur) return;
    const evs = c.behaviours.events;
    for (let i = 0; i < evs.length; i++) {
      const e = evs[i]!;
      if (e.layer === cur.handle.id && (e.type === 'settling' || e.type === 'atRest')) cur.phase = 'down';
    }
  }

  get arms(): ArmsChoice {
    return this.armsChoice;
  }

  // ---- walking (experimental) ---------------------------------------------------------------------------------------

  get walking(): boolean {
    return this.walkingOn;
  }

  /** Switch walking on / off. Resets the scene (the controller takes over the balance layer). */
  setWalking(on: boolean): void {
    on = on && this.opts.balance && this.opts.balanceImpl === 'B';
    if (on === this.walkingOn) return;
    this.walkingOn = on;
    this.reset();
  }

  /**
   * One AnimatedLocomotion per character. It is enabled after the character has stood for half a second (it stops the
   * running bodyBalanceB and blends into the animation); a hit above its threshold hands the body to physics
   * (bodyBalanceB started warm), smaller ones flinch; once balanced it blends back. Falls stay with the injury director
   * (handleFalls false: the director starts the fall on the balance's balanceLost). The director is the walker's
   * `locomotion` handle (a wounded walker slows; too weak: physics). Called after startInjuries.
   */
  private startWalkers(): void {
    for (const w of this.walkers) w?.dispose();
    this.walkers = [];
    this.walkHeading = [];
    this.walkCmd = [];
    this.fallenFor = [];
    this.walkT0 = this.world.time;
    if (!this.walkingOn) return;
    for (const c of this.characters) {
      const w = new AnimatedLocomotion(this.world, c, { handleFalls: false, seed: Math.imul(this.seed | 0, 9973) + c.id + 1, ...(this.opts.gait === 'procedural' ? {} : { source: createClipGait(c.rig) }) });
      this.walkers[c.id] = w;
      this.injuries[c.id]?.setLocomotion(w);
      this.walkHeading[c.id] = Number.isFinite(c.sensors.heading) ? c.sensors.heading : 0;
      this.walkCmd[c.id] = 0;
      this.fallenFor[c.id] = 0;
    }
  }

  get getUp(): boolean {
    return this.getUpOn;
  }

  /** Switch get-up after falls on / off (live; off hands a get-up in progress back to the fall). */
  setGetUp(on: boolean): void {
    if (on === this.getUpOn) return;
    this.getUpOn = on;
    this.startGetUps();
  }

  /**
   * One AnimatedGetUp per character when get-up is on: armed by the fall's atRest (or the walker going 'fallen'), it waits
   * for the body to settle, then plays the clip matching how it lies; with walking on it ends in the walk animation (the
   * walker's playClip), else on bodyBalanceB. The condition comes from the injury director (unconscious, too weak, dead, or
   * downed by blood loss: stays down; limb capabilities are not passed yet).
   */
  private startGetUps(): void {
    for (const g of this.getUps) { g?.disable(); g?.dispose(); }
    this.getUps = [];
    if (!this.getUpOn) return;
    for (const c of this.characters) {
      const d = this.injuries[c.id];
      this.getUps[c.id] = new AnimatedGetUp(this.world, c, {
        anim: this.walkers[c.id],
        handleFalls: !d,
        condition: () => (d ? { consciousness: d.consciousness, strength: d.strength, dying: d.stage === 'dead', bleeding: d.stage === 'downed' } : {}),
      });
    }
  }

  /** Walk along the walk heading at `speed` m/s (0 = stop). */
  setWalk(ci: number, speed: number): void {
    const w = this.walkers[ci];
    if (!w) return;
    const h = this.walkHeading[ci] ?? 0;
    w.setVelocity(Math.sin(h) * speed, Math.cos(h) * speed);
    w.setFacing(h);
    if (this.walkCmd[ci] !== speed) this.mark('walk', { character: ci, speed });
    this.walkCmd[ci] = speed;
  }

  /** Turn the walk heading by `dh` rad (+ = toward +X, the character's left when facing +Z). */
  turnWalk(ci: number, dh: number): void {
    if (!this.walkers[ci]) return;
    this.walkHeading[ci] = (this.walkHeading[ci] ?? 0) + dh;
    this.setWalk(ci, this.walkCmd[ci] ?? 0);
  }

  /** Walker mode of character ci (off / animated / blending / physical / fallen), '' without walking. */
  walkMode(ci: number): string {
    return this.walkers[ci]?.mode ?? '';
  }

  walkCommand(ci: number): number {
    return this.walkCmd[ci] ?? 0;
  }

  /** Arms over the balance layer (PRIORITY.upperBody: a wound reach and reactions above it still take the arms). */
  private startArms(ci: number, fadeIn: boolean): void {
    if (this.armsChoice === 'off') return;
    const info = this.startBehaviour(ci, armsCounterbalance as unknown as AnyDef, { style: this.armsChoice }, { priority: PRIORITY.upperBody }, fadeIn);
    if (info) this.armsLayers.push(info);
  }

  /** Switch the arms layer live (no reload). */
  setArms(choice: ArmsChoice): void {
    if (choice === this.armsChoice) return;
    this.armsChoice = choice;
    for (const info of this.armsLayers) if (this.userLayers.includes(info)) this.stopLayer(info);
    this.armsLayers = [];
    if (this.opts.balance) for (const c of this.characters) this.startArms(c.id, true);
  }

  get tire(): boolean {
    return this.tireOn;
  }

  /** "Tire in long staggers" on / off, live: sets the params of every running bodyBalanceB (the controller carries them
   *  over when it hands back from walking; startBase applies them after a reset). */
  setTire(on: boolean): void {
    this.tireOn = on;
    const p = on ? TIRE_PARAMS : TIRE_OFF;
    for (const c of this.characters) {
      for (const h of c.behaviours.layers) {
        if (h.behaviour !== bodyBalanceB.id || h.status === 'stopped') continue;
        const info = this.userLayers.find((u) => u.handle === h);
        if (info) info.params = { ...info.params, ...p };
        h.setParams?.(p);
      }
    }
  }

  private startBase(): void {
    this.toneLayers = [];
    this.armsLayers = [];
    for (const c of this.characters) {
      if (this.opts.balance) {
        const tire = this.tireOn && this.opts.balanceImpl === 'B' ? TIRE_PARAMS : {};
        this.startBehaviour(c.id, balanceDef(this.opts.balanceImpl) as unknown as AnyDef, tire, { priority: 0 }, false);
        this.startArms(c.id, false);
      } else c.behaviours.start(createToneController(1).def, {}, { fadeIn: 0, priority: 0 }); // rest pose at nominal tone
      const h = c.behaviours.start(this.tone.def, {}, { fadeIn: 0, priority: 100 });
      h.setWeight(this.tone.tone === 1 ? 0 : 1);
      this.toneLayers.push(h);
    }
  }

  // ---- injuries -------------------------------------------------------------------------------------------------------

  /** A fresh director per character (after the base layers, as in the phase 4 scenarios). */
  private startInjuries(): void {
    const st = this.injurySettings;
    this.injuries = this.characters.map((c) => {
      // Protective falls: the director hands over to bodyFall (collapse 'falls'); old: limp at unconscious / dead.
      const d = new InjuryDirector(c, { config: { timeScale: st.timeScale }, collapse: this.fallsChoice === 'old' ? 'limp' : 'falls' });
      d.setFrozen(st.frozen);
      return d;
    });
  }

  /** Hit a part at a world point. Returns the wound (its severity is what the hit did). */
  hit(ci: number, part: number, point: Vec3, direction: Vec3, impulse: number, kind: HitKind, damage?: number): Wound | undefined {
    const d = this.injuries[ci];
    if (!d) return undefined;
    const w = d.applyHit({ part, point, direction, impulse, kind, ...(damage !== undefined ? { damage } : {}) });
    this.mark('hit', { character: ci, part: w.part, zone: w.zone, kind, impulse, severity: w.severity });
    if (this.recorder) this.markWound(ci, d, w);
    return w;
  }

  /**
   * Self-sufficient wound mark for the recording player: the body (by name) and the wound point in that body's
   * frame, from the same instant's pose, so the player can place it with the recorded poses alone.
   */
  private markWound(ci: number, d: InjuryDirector, w: Wound): void {
    const views = this.world.bodyViews;
    const bi = views.findIndex((b) => b.character === ci && b.part === w.partIndex);
    if (bi < 0) return;
    this.poseScratch = this.world.readPoses(this.poseScratch.length === views.length * 7 ? this.poseScratch : undefined);
    const local: [number, number, number] = [0, 0, 0];
    bodyLocalPoint(this.poseScratch, bi, d.woundWorldPoint(w, this.woundScratch), local);
    this.mark('injury:wound', {
      character: ci, id: w.id, part: views[bi]!.name, lx: local[0], ly: local[1], lz: local[2],
      kind: w.kind, zone: w.zone, severity: w.severity, bleeding: w.bleeding, bandaged: w.bandaged,
      bleedClass: w.bleedClass, arterial: w.arterial ?? '',
    });
  }

  bandage(ci: number): void {
    const d = this.injuries[ci];
    if (!d) return;
    d.bandage();
    if (d.wounds.length > 0) this.mark('injury:bandage', { character: ci });
  }

  /** Close every wound and restore the blood (also brings the dead back; it does not stand the body up). */
  heal(ci: number): void {
    const d = this.injuries[ci];
    if (!d) return;
    d.heal({ blood: Infinity, closeWounds: true, revive: true, pain: true });
    this.mark('injury:heal', { character: ci });
  }

  setBleedTimeScale(x: number): void {
    this.injurySettings.timeScale = x;
    for (const d of this.injuries) d.model.config.timeScale = x; // applies to wounds inflicted from now on
  }

  setInjuryFrozen(on: boolean): void {
    this.injurySettings.frozen = on;
    for (const d of this.injuries) d.setFrozen(on);
  }

  /** Blood lost as a share of the fatal loss (0..1), for the one-glance indicator; 0 when unhurt. */
  bloodShare(ci: number): number {
    const d = this.injuries[ci];
    if (!d) return 0;
    return Math.min(1, d.bloodLoss / d.model.config.deathLoss);
  }

  /** Anything to show about injuries at all (wounds, lost blood, or not healthy). */
  injured(ci: number): boolean {
    const d = this.injuries[ci];
    return !!d && (d.wounds.length > 0 || d.bloodLoss > 0 || d.stage !== 'healthy');
  }

  /** Raw injury numbers for the developer drawer. */
  injuryText(ci: number): string {
    const d = this.injuries[ci];
    if (!d) return '';
    const m = d.model;
    const lines = [
      `stage          ${d.stage}`,
      `consciousness  ${fmt(d.consciousness)}`,
      `strength       ${fmt(d.strength)}`,
      `blood loss     ${(100 * d.bloodLoss).toFixed(1)} %  (${fmt(m.bleedRate * 1000)} ml/s)`,
      `pain / stun    ${fmt(m.pain)} / ${fmt(m.stun)}`,
      `limbs          L arm ${fmt(m.limb[0]!, 2)}  R arm ${fmt(m.limb[1]!, 2)}  L leg ${fmt(m.limb[2]!, 2)}  R leg ${fmt(m.limb[3]!, 2)}`,
      `hand           ${d.heldWound >= 0 ? `${d.heldHand} on #${d.heldWound}` : '-'}`,
      ...jointLines(d.jointCapabilities),
    ];
    for (const w of d.wounds) {
      lines.push(`#${w.id} ${w.kind} ${w.part} (${w.zone}) ${w.damageType} sev ${fmt(w.severity, 2)}  ${fmt(w.bleedRate * 1000)} ml/s ${w.bleedClass}${w.arterial ? ` ${w.arterial} artery` : ''}${w.pressure ? ' pressed' : ''}${w.bandaged ? ' bandaged' : ''}${w.bleeding ? '' : ' stopped'}`);
    }
    return lines.join('\n');
  }

  private logInjury(ci: number, e: InjuryEvent): void {
    let d = '';
    switch (e.type) {
      case 'hit': d = `${e.kind} ${e.part} (${e.zone}) sev=${fmt(e.severity, 2)} J=${fmt(e.impulse)}`; break;
      case 'wound': d = `#${e.wound.id} ${e.wound.part} bleed=${fmt(e.wound.bleedRate0 * 1000)} ml/s`; break;
      case 'limbImpaired': d = `${e.limb} capability=${fmt(e.capability, 2)}`; break;
      case 'jointImpaired': d = `${e.joint} capability=${fmt(e.capability, 2)} loose=${fmt(e.loose, 2)} ${e.damageType} #${e.woundId}`; break;
      case 'legGone': d = `${e.limb} ${e.phase}${e.phase === 'stagger' ? ` ${fmt(e.delay, 2)} s` : ''}`; break;
      case 'bleedClass': d = `#${e.woundId} ${e.from} -> ${e.to}`; break;
      case 'hand': d = `${e.hand} ${e.state} #${e.woundId}`; break;
      case 'bleedStart': d = `#${e.woundId} ${e.part} ${fmt(e.rate * 1000)} ml/s`; break;
      case 'bleedStop': d = `#${e.woundId} ${e.reason}`; break;
      case 'pressure': d = `#${e.woundId} ${e.on ? 'on' : 'off'}`; break;
      case 'stun': d = `level=${fmt(e.level, 2)}`; break;
      case 'knockout': d = `${fmt(e.duration)} s`; break;
      case 'stageChanged': d = `${e.from} -> ${e.to} (blood ${(100 * e.bloodLoss).toFixed(0)} %)`; break;
      case 'unconscious': d = e.cause; break;
      case 'conscious': d = ''; break;
      case 'dead': d = e.cause; break;
    }
    // world time, like the behaviour events (the injury model's own clock restarts with each director)
    this.eventLog.push(`${this.world.time.toFixed(2)}s c${ci} injury: ${e.type}${d ? ' ' + d : ''}`);
    if (this.eventLog.length > EVENT_LOG) this.eventLog.shift();
  }

  // ---- behaviour layers (the behaviours panel) ------------------------------------------------------------

  /** Start `def` on a character and remember it. `params` are merged over the defaults. */
  startBehaviour(character: number, def: AnyDef, params: Record<string, number | boolean | string> = {}, options: LayerOptions = {}, fadeIn = true): LayerInfo | undefined {
    const c = this.characters[character];
    if (!c) return undefined;
    const merged = { ...defaultsOf(def), ...params };
    const handle = c.behaviours.start(def, merged, fadeIn ? options : { fadeIn: 0, ...options });
    const info: LayerInfo = { character, handle, def, params: merged, options };
    this.userLayers.push(info);
    return info;
  }

  /** Change a parameter of a running layer: `setParams` when the stack has it, otherwise restart the layer. */
  setLayerParam(info: LayerInfo, key: string, value: number | boolean | string): void {
    info.params = { ...info.params, [key]: value };
    if (typeof info.handle.setParams === 'function') {
      info.handle.setParams({ [key]: value });
      return;
    }
    const c = this.characters[info.character];
    if (!c) return;
    info.handle.stop(0);
    info.handle = c.behaviours.start(info.def, info.params, { fadeIn: 0, ...info.options });
  }

  stopLayer(info: LayerInfo): void {
    info.handle.stop();
    const i = this.userLayers.indexOf(info);
    if (i >= 0) this.userLayers.splice(i, 1);
  }

  /** Stop every user layer of a character (the tone override stays). */
  stopAllLayers(character: number): void {
    for (const info of [...this.userLayers]) if (info.character === character) this.stopLayer(info);
  }

  /** Layers of the selected character: sandbox-started ones with their def, others (tone override hidden) as plain handles. */
  layersOf(character: number): { info?: LayerInfo; handle: LayerHandle }[] {
    const c = this.characters[character];
    if (!c) return [];
    const out: { info?: LayerInfo; handle: LayerHandle }[] = [];
    for (const handle of c.behaviours.layers) {
      if (handle.behaviour === this.tone.def.id) continue;
      out.push({ info: this.userLayers.find((u) => u.handle === handle || u.handle.id === handle.id), handle });
    }
    return out;
  }

  // ---- tone, pin, reset --------------------------------------------------------------------------------------------

  /** Set the muscle tone (0 = limp). Dropping to ~0 adds the spike's 2 N·s chest nudge: a perfectly symmetric limp body can stay balanced on passive friction. */
  setTone(t: number): void {
    const wasOn = this.tone.tone >= 0.05;
    this.tone.tone = t;
    for (const h of this.toneLayers) h.setWeight(t === 1 ? 0 : 1);
    if (t < 0.05 && wasOn) for (const c of this.characters) applyTrunkImpulse(c, 'spine_upper', LIMP_NUDGE);
  }

  setPinned(on: boolean): void {
    this.pinnedFlag = on;
    for (const c of this.characters) c.setPinned('pelvis', on);
  }

  /**
   * Free-fall control: reset the scene (as Reset) with character ci standing `h` m above its spawn point at rest, and let go:
   * its protective fall starts at once (the fall's airborne stage takes the flight and the landing; a small landing that
   * stands back up hands back to bodyBalanceB, see manageFalls). With falls 'old' it only lifts and lets go.
   */
  drop(ci: number, h: number): void {
    this.reset({ ci, h });
    const c = this.characters[ci];
    if (!c || this.fallsChoice === 'old') return;
    // standing back up hands to bodyBalanceB (with walking on, the walker is still off: it starts once the body stands)
    const airRecover = this.opts.balance && this.opts.balanceImpl === 'B';
    this.dropped[ci] = true; // the walker waits for the landing (afterStep)
    this.falls[ci] = { handle: startFall(c, { airRecover }), phase: 'falling' };
    this.mark('drop', { character: ci, h });
  }

  reset(lift?: { ci: number; h: number }): void {
    for (const w of this.walkers) w?.dispose(); // bodies dynamic again before the reset
    this.walkers = [];
    this.userLayers.length = 0;
    this.sustained = undefined;
    this.characters.forEach((c, i) => {
      const p = this.terrain.spawnAt(i * SPACING, 0);
      c.reset(lift && lift.ci === i ? [p[0], p[1] + lift.h, p[2]] : p, 0);
    });
    this.startBase();
    this.startInjuries();
    this.startWalkers();
    this.startGetUps();
    for (let i = 0; i < this.characters.length; i++) this.mark('injury:clear', { character: i });
    if (this.pinnedFlag) for (const c of this.characters) c.setPinned('pelvis', true);
    this.eventLog.length = 0;
    this.foot.length = 0;
    this.track = [];
    this.falls = []; // c.reset() cleared every layer, the fall included
    this.dropped = [];
  }

  // ---- pushes --------------------------------------------------------------------------------------------------------------

  /** Begin a sustained force (N) on a part; `null` ends it. Applied as force * dt each step. */
  setSustained(s: { character: Character; part: number | string; vector: readonly [number, number, number] } | null): void {
    this.sustained = s ?? undefined;
  }

  /** Called before every world.step(). */
  beforeStep(): void {
    const s = this.sustained;
    if (!s) return;
    const dt = FIXED_DT;
    s.character.applyImpulse(s.part, [s.vector[0] * dt, s.vector[1] * dt, s.vector[2] * dt]);
  }

  /** Called after every world.step(): record, collect behaviour events. */
  afterStep(): void {
    // InjuryDirector.update() once after every world step (before anything reads the step's results).
    for (let i = 0; i < this.injuries.length; i++) {
      const d = this.injuries[i]!;
      d.update();
      for (const e of d.events) {
        this.logInjury(i, e);
        if (e.type !== 'hit' && e.type !== 'wound') this.mark(`injury:${e.type}`, injuryMarkData(i, e, d, this.characters[i]!));
      }
    }
    for (let i = 0; i < this.walkers.length; i++) {
      const w = this.walkers[i];
      if (!w) continue;
      const c = this.characters[i]!;
      // enable after half a second of standing; after a fall, back to animation once a balance has stood quietly for 1.5 s
      if (w.mode !== 'off') this.dropped[i] = false; // a get-up took the body
      else if (this.dropped[i]) {
        // dropped from a height: the animation must not take the body in the air; wait until it has stood for half a second
        const standing = c.behaviours.layers.some((l) => l.status === 'running' && l.behaviour === bodyBalanceB.id) && !c.sensors.airborne && c.sensors.footL.contact && c.sensors.footR.contact;
        this.fallenFor[i] = standing ? (this.fallenFor[i] ?? 0) + FIXED_DT : 0;
        if ((this.fallenFor[i] ?? 0) > 0.5) { this.dropped[i] = false; this.fallenFor[i] = 0; w.enable(); }
      } else if (this.world.time - this.walkT0 > 0.5) w.enable();
      if (w.mode === 'fallen') {
        const standing = c.behaviours.layers.some((l) => l.status === 'running' && l.behaviour === bodyBalanceB.id) && !c.sensors.airborne && c.sensors.footL.contact && c.sensors.footR.contact;
        this.fallenFor[i] = standing ? (this.fallenFor[i] ?? 0) + FIXED_DT : 0;
        if ((this.fallenFor[i] ?? 0) > 1.5) { w.resumeAnimation(); this.fallenFor[i] = 0; }
      }
      w.update();
      for (const e of w.events) {
        this.eventLog.push(`${e.time.toFixed(2)}s c${i} walk: ${e.type}${'reason' in e ? ' ' + e.reason : ''}${'part' in e ? ' ' + e.part : ''}`);
        if (this.eventLog.length > EVENT_LOG) this.eventLog.shift();
        if (e.type === 'takeover' || e.type === 'fallen') this.mark(`walk:${e.type}`, { character: i });
      }
    }
    for (let i = 0; i < this.getUps.length; i++) {
      const g = this.getUps[i];
      if (!g) continue;
      g.update();
      for (const e of g.events) {
        const extra = Object.entries(e).filter(([k]) => k !== 'type' && k !== 'time').map(([k, v]) => `${k}=${typeof v === 'number' ? fmt(v, 2) : String(v)}`).join(' ');
        this.eventLog.push(`${e.time.toFixed(2)}s c${i} getUp: ${e.type} ${extra}`);
        if (this.eventLog.length > EVENT_LOG) this.eventLog.shift();
        if (e.type !== 'getUp') this.mark(`getup:${e.type}`, { character: i });
      }
    }
    this.recorder?.capture();
    for (const c of this.characters) {
      const evs = c.behaviours.events;
      let lost = false;
      for (let i = 0; i < evs.length; i++) {
        const e = evs[i]!;
        const d = e.data ? ' ' + Object.entries(e.data).map(([k, v]) => `${k}=${typeof v === 'number' ? fmt(v, 3) : String(v)}`).join(' ') : '';
        this.eventLog.push(`${e.time.toFixed(2)}s c${c.id} ${e.behaviour}: ${e.type}${d}`);
        if (this.eventLog.length > EVENT_LOG) this.eventLog.shift();
        const tr = (this.track[c.id] ??= { lost: false, lastStep: -Infinity });
        if (e.type === 'balanceLost') { tr.lost = true; lost = true; }
        else if (e.type === 'balanceRecovered') tr.lost = false;
        else if (e.type === 'step' || e.type === 'footDown') tr.lastStep = e.time;
        if ((e.type === 'step' || e.type === 'footDown') && e.data && c.id === 0) {
          const x = e.data.x;
          const z = e.data.z;
          if (typeof x === 'number' && typeof z === 'number') {
            this.foot.push({ type: e.type, foot: e.data.foot === 'r' ? 'r' : 'l', x, z, y: this.terrain.heightAt(x, z), time: e.time });
          }
        }
      }
      this.manageFalls(c.id, lost);
    }
  }

  takeFootEvents(): FootEvent[] {
    const out = this.foot;
    this.foot = [];
    return out;
  }

  // ---- recording -------------------------------------------------------------------------------------------------------------

  get recording(): boolean {
    return this.recorder !== undefined;
  }

  startRecording(): void {
    this.recorder = new Recorder(this.world, { scenario: 'live-session', seed: this.seed, diagnosticsEvery: 5, expectedSteps: 3600 });
    this.recorder.setMeta({ source: 'sandbox live', characters: this.characters.length, tone: this.tone.tone, pinned: this.pinnedFlag, terrain: this.opts.terrain, balance: this.opts.balance ? this.opts.balanceImpl : 'off', arms: this.armsChoice, falls: this.fallsChoice, walking: this.walkingOn, tire: this.tireOn });
    // Wounds that already exist when recording starts, so the recording stands on its own.
    this.injuries.forEach((d, ci) => {
      if (d.stage !== 'healthy') this.mark('injury:stageChanged', { character: ci, from: 'healthy', to: d.stage, bloodLoss: d.bloodLoss });
      for (const w of d.wounds) {
        this.markWound(ci, d, w);
        if (w.pressure) this.mark('injury:pressure', { character: ci, wound: w.id, on: true, hand: d.heldHand });
      }
    });
  }

  /** Mark an event on the recording timeline (e.g. a click-to-shoot hit). */
  mark(type: string, data?: Readonly<Record<string, number | string | boolean>>): void {
    this.recorder?.mark(type, data);
  }

  get recordedSteps(): number {
    return this.recorder?.steps ?? 0;
  }

  stopRecording(): Recording | undefined {
    const r = this.recorder;
    this.recorder = undefined;
    return r && r.steps > 0 ? r.finish() : undefined;
  }

  /** Abort recording (error path). */
  discardRecording(): void {
    this.recorder = undefined;
  }

  /** One sample for the strip chart: stability margin, COM speed, COM height, assist force. */
  stripSample(ci: number): readonly number[] | undefined {
    const c = this.characters[ci];
    if (!c) return undefined;
    const s = c.sensors;
    const v = s.comVel;
    return [s.stabilityMargin, Math.hypot(v[0] ?? 0, v[2] ?? 0), s.comHeight, c.diagnostics().assistForce];
  }

  /** Text list of the layers of a character for the HUD. */
  layersText(ci: number): string {
    return this.layersOf(ci).map(({ handle }) => `#${handle.id} ${handle.behaviour} w=${fmt(handle.weight, 2)} ${handle.status}`).join('\n');
  }

  // ---- HUD -----------------------------------------------------------------------------------------------------------------------

  sensorsText(ci: number): string {
    const c = this.characters[ci];
    if (!c) return '';
    const s = c.sensors;
    return [
      `posture        ${s.posture} (${fmt(s.postureTime, 2)} s)`,
      `comHeight      ${fmt(s.comHeight)} m`,
      `stabilityMargin ${fmt(s.stabilityMargin)} m`,
      `uprightness    ${fmt(s.uprightness)}`,
      `airborne       ${s.airborne}`,
      `foot contact   L ${s.footL.contact ? 'yes' : 'no'}  R ${s.footR.contact ? 'yes' : 'no'}`,
      `restTime       ${fmt(s.restTime, 2)} s`,
    ].join('\n');
  }

  timingsText(): string {
    const t = this.world.timings;
    return [
      `sensors ${fmt(t.sensors, 2)}  behav ${fmt(t.behaviours, 2)}  muscles ${fmt(t.muscles, 2)}`,
      `physics ${fmt(t.physics, 2)}  total ${fmt(t.total, 2)} ms`,
      `substeps (last) ${this.world.backend.lastSubsteps}`,
    ].join('\n');
  }

  /** Diagnostics are not free: refreshed at ~5 Hz. */
  diagnosticsText(ci: number, nowMs: number): string {
    if (ci !== this.diagFor || nowMs - this.diagAt >= DIAG_INTERVAL_MS) {
      const c = this.characters[ci];
      if (c) {
        const d = c.diagnostics();
        this.diagText = Object.entries(d).map(([k, v]) => `${k.padEnd(20)} ${typeof v === 'number' ? fmt(v) : String(v)}`).join('\n');
      }
      this.diagAt = nowMs;
      this.diagFor = ci;
    }
    return this.diagText;
  }

  dispose(): void {
    this.recorder = undefined;
    this.world.dispose();
  }
}

/** Recording mark data for an injury event: enough for the player to rebuild wounds and conditions. */
/** Per-joint capability, 0..1 (1 = unhurt), as a small table: a row per limb, proximal to distal (JOINT_SLOTS order). */
function jointLines(j: ArrayLike<number>): string[] {
  const cols = (xs: string[]): string => xs.map((x) => x.padEnd(9)).join('').trimEnd();
  const row = (name: string, l: number): string => `  ${name}   ${cols([0, 1, 2].map((k) => j[l * 3 + k]!.toFixed(2)))}`;
  return [
    `joints    ${cols(['shoulder', 'elbow', 'wrist'])}`, row('L arm', 0), row('R arm', 1),
    `          ${cols(['hip', 'knee', 'ankle'])}`, row('L leg', 2), row('R leg', 3),
  ];
}

function injuryMarkData(ci: number, e: InjuryEvent, d: InjuryDirector, c: Character): Record<string, number | string | boolean> {
  switch (e.type) {
    case 'bleedStart': return { character: ci, wound: e.woundId, part: e.part };
    case 'bleedStop': return { character: ci, wound: e.woundId, reason: e.reason };
    case 'bleedClass': return { character: ci, wound: e.woundId, from: e.from, to: e.to };
    case 'pressure': {
      // The hand that actually reached / let go (the reach's own event), else the director's choice ('auto' lets the reach pick).
      const r = c.behaviours.events.find((x) => x.type === (e.on ? 'reached' : 'lost') && typeof x.data?.hand === 'string');
      return { character: ci, wound: e.woundId, on: e.on, hand: (r?.data?.hand as string | undefined) ?? d.heldHand };
    }
    case 'stageChanged': return { character: ci, from: e.from, to: e.to, bloodLoss: e.bloodLoss };
    case 'limbImpaired': return { character: ci, limb: e.limb, capability: e.capability };
    case 'jointImpaired': return { character: ci, joint: e.joint, capability: e.capability, loose: e.loose, wound: e.woundId, damageType: e.damageType };
    case 'legGone': return { character: ci, limb: e.limb, phase: e.phase, delay: e.delay };
    case 'stun': return { character: ci, level: e.level };
    case 'knockout': return { character: ci, duration: e.duration };
    case 'unconscious': case 'dead': return { character: ci, cause: e.cause };
    default: return { character: ci };
  }
}
