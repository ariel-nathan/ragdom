/**
 * Hands: the host-facing object, one per character, that owns
 *   - the finger pose layer (fingers.left / fingers.right: what a renderer applies to a skinned hand), driven by what the
 *     body is doing (wound hold -> pressing, protective fall / brace / reach -> splayed, flinch -> fist, limp or dead ->
 *     limp, grab -> grip round the object's radius);
 *   - the grab primitive: a hand reaches a world point, a point on a dynamic body or an edge (armReach, or the direct arm
 *     IK for fast reaches and catches), and on contact a breakable point constraint (anchored on the edge axis for bars
 *     and ledges; options.edgeJoint 'hinge' about the edge instead) joins the hand body to the target (static world or a
 *     dynamic body) through the physics engine; a grip
 *     budget (grip.ts) breaks it when the load the constraint carries exceeds the hand's capacity, which decays with
 *     fatigue and with the host-set condition (wounds, bleeding);
 *   - optionally the brace layer (armBrace) with its stagger hook, and the ledge / rail catch (tryCatch, autoCatch).
 *
 * Every feature is opt-in: constructing Hands adds no behaviour layer and touches no physics until a grab, a catch or the
 * brace is asked for; the finger layer only reads.
 *
 *   const hands = new Hands(world, character, { edges, brace: true, braceOnStagger: true, autoCatch: true });
 *   hands.grab('left', { point: [0.3, 1.2, 0.5] });
 *   // every fixed step, after world.step():
 *   world.step(); hands.update();
 *   for (const e of hands.events) ...            // grabbed / gripBroken / released / grabFailed / catchAttempt / ...
 *   renderer.apply(hands.fingers.left.curl, hands.fingers.left.spread, hands.fingers.left.thumb)
 *
 * Determinism: the finger noise is seeded (options.seed, default 1 + character id); everything else is deterministic
 * given the simulation. Steady state allocates nothing (events are pooled objects reused per update only when emitted).
 */
import { FIXED_DT, STATE_STRIDE, type Vec3 } from '../core/types.js';
import type { BodyId, JointId } from '../backend/types.js';
import type { Character, World } from '../world/types.js';
import { PRIORITY, type LayerHandle } from '../behaviours/types.js';
import { armReach } from '../behaviours/library/armReach.js';
import { fingerPadOffset } from '../behaviours/ik/arm.js';
import { FingerPose, type HandState } from './fingers.js';
import { GripBudget, type GripParams } from './grip.js';
import { closestOnEdge, EdgeRegistry, type Edge, type EdgeDesc } from './edges.js';
import { ARM_HOLD, ARM_OFF, ARM_REACH, armBrace, armGeometry, createHandArmsDef, HandArmsCommand, shoulderWorld, type ArmGeo } from './arms.js';

export type HandSide = 'left' | 'right';
export type HandPhase = 'free' | 'reaching' | 'holding';

export interface GrabTarget {
  /** World point of the object surface to grab (with `radius`, the object's centre line or centre). */
  readonly point?: Vec3;
  /** Or an edge (registered or a description). */
  readonly edge?: Edge | EdgeDesc;
  /** Body the point belongs to (-1 / undefined = static world). A dynamic body is followed while the hand reaches. */
  readonly body?: BodyId;
  /** Radius (m) of the object at the point (a knob, a handle): finger wrap and where the palm stops. Default 0.02. */
  readonly radius?: number;
  /** 'armReach' (the full reach behaviour: balance-aware, trunk assistance) or 'direct' (arm IK straight to the target, fast). Default: armReach for points, direct for edges. */
  readonly via?: 'armReach' | 'direct';
}

export interface HandsOptions {
  /** Seed of the finger noise (default 1 + character.id). */
  readonly seed?: number;
  /** Grip budget of both hands (or per hand). */
  readonly grip?: Partial<GripParams> | { readonly left?: Partial<GripParams>; readonly right?: Partial<GripParams> };
  /** Grabbable edges for tryCatch (shared between characters). Default: a private registry (hands.edges). */
  readonly edges?: EdgeRegistry;
  /** Start the armBrace layer (with these params when an object). Default off. */
  readonly brace?: boolean | Readonly<Record<string, number | boolean | string>>;
  /** Stagger hook: arm the brace for `braceArmTime` s after every balancer recovery step / balanceLost event. Default false. */
  readonly braceOnStagger?: boolean;
  readonly braceArmTime?: number;
  /** Catch registered edges automatically while falling (supportless or capture point well outside, COM going down). Default false. */
  readonly autoCatch?: boolean;
  /** Edges are within catch reach up to arm length + this (m): the body keeps falling toward them while the arm swings.
   *  Default 0.9 (measured: at 0.2 / 0.6 the trigger came too late for a 1.5 m crumble). */
  readonly catchSlack?: number;
  /** A reaching hand attaches when its surface is within this of the target surface (m). Default 0.04. */
  readonly attachDistance?: number;
  /** A reach that has not attached after this long (s) fails. Default 3 (catches: 1.2). */
  readonly reachTimeout?: number;
  /** armReach peak speed (m/s). Default 1.5. */
  readonly reachSpeed?: number;
  /** Arm tone while reaching directly (catch) and while holding. Defaults 2.5 and 0.9. */
  readonly reachTone?: number;
  readonly holdTone?: number;
  /**
   * Constraint for edges: 'point' (default) anchored ON the edge axis, so the hand orbits a bar / pivots over a lip and
   * keeps its wrist freedom; 'hinge' about the edge also locks the hand's tilt (measured: with both hands on a bar the
   * closed loop then carries a ±300 N sideways squeeze and loads the shoulders 2.3 deg into their limits).
   */
  readonly edgeJoint?: 'point' | 'hinge';
}

export interface HandsEvent {
  readonly type: string;
  readonly hand: HandSide;
  readonly time: number;
  readonly data: Readonly<Record<string, number | string | boolean>>;
}

interface HandRec {
  readonly side: HandSide;
  readonly i: number;
  readonly geo: ArmGeo;
  readonly body: BodyId;
  readonly fingers: FingerPose;
  readonly grip: GripBudget;
  phase: HandPhase;
  // reach
  via: 'armReach' | 'direct';
  catching: boolean;
  reachLayer: LayerHandle | null;
  reachStart: number;
  reachTimeout: number;
  edge: Edge | null;
  targetBody: BodyId;
  radius: number;
  /** Object point (world) for point targets; for dynamic bodies its local offset in the body frame. */
  readonly point: Float64Array;
  readonly pointLocal: Float64Array;
  readonly goal: Float64Array;
  readonly palm: Float64Array;
  /** Finger direction for bars (wrapping round the bar), NaN x otherwise. */
  readonly fingerDir: Float64Array;
  /** Bars: grab side normal (unit, from the bar axis toward the hand), fixed at reach start. */
  readonly barNormal: Float64Array;
  // hold
  joint: JointId;
  readonly jointArr: Int32Array;
  kind: 'point' | 'hinge';
  holdStart: number;
  // finger drivers
  pressLayer: number;
  bracing: boolean;
  /** Joint reaction telemetry (N): shoulder / elbow raw and low-passed, and peaks of the low-passed values while holding. */
  shoulderLoad: number;
  elbowLoad: number;
  shoulderPeak: number;
  elbowPeak: number;
  maxDrift: number;
}

const registry = new WeakMap<Character, Hands>();
/** Seconds over which a catching arm's tone eases from the reach tone to the hold tone. */
const CATCH_EASE = 1.5;

/** The Hands object attached to a character (the last one constructed for it), or undefined. */
export function handsOf(character: Character): Hands | undefined {
  return registry.get(character);
}

/**
 * Catch API for other modules (e.g. a free-fall controller): ask the character's Hands, if any, to catch the nearest
 * registered edge within reach now. Returns true when at least one hand is reaching for or holding an edge.
 */
export function tryCatch(character: Character): boolean {
  return registry.get(character)?.tryCatch() ?? false;
}

function isSplit(g: Partial<GripParams> | { left?: Partial<GripParams>; right?: Partial<GripParams> } | undefined): g is { left?: Partial<GripParams>; right?: Partial<GripParams> } {
  return !!g && ('left' in g || 'right' in g);
}

export class Hands {
  readonly edges: EdgeRegistry;
  readonly fingers: { readonly left: FingerPose; readonly right: FingerPose };
  /** Events of the last update(). */
  readonly events: HandsEvent[] = [];
  readonly hands: readonly [HandRec, HandRec];
  readonly options: HandsOptions;
  /** The brace layer, when enabled. */
  braceLayer: LayerHandle | null = null;

  private readonly cmd = new HandArmsCommand();
  private readonly armsDef;
  private armsLayer: LayerHandle | null = null;
  private readonly myLayers = new Set<number>();
  private readonly rdBody = new Int32Array(1);
  private readonly rdState = new Float32Array(STATE_STRIDE);
  private readonly react = new Float32Array(6 * 4);
  private readonly loadJoints: Int32Array;
  private readonly sh = new Float64Array(3);
  private readonly tmp = new Float64Array(3);
  private readonly tmp2 = new Float64Array(3);
  private readonly limp = new Uint8Array(2);
  private readonly fingerPad: number;
  private falling = false;
  private braceArmedUntil = -1;
  private braceArmed = false;
  private catchCooldownUntil = -1;
  private time = 0;
  private readonly attachDistance: number;
  private readonly catchSlack: number;

  constructor(readonly world: World, readonly character: Character, options: HandsOptions = {}) {
    this.options = options;
    this.edges = options.edges ?? new EdgeRegistry();
    this.attachDistance = options.attachDistance ?? 0.04;
    this.catchSlack = options.catchSlack ?? 0.9;
    const seed = options.seed ?? 1 + character.id;
    this.fingerPad = fingerPadOffset(character.rig, 'left');
    const geo = armGeometry(character.rig);
    const g = options.grip;
    const gl = isSplit(g) ? g.left : (g as Partial<GripParams> | undefined), gr = isSplit(g) ? g.right : (g as Partial<GripParams> | undefined);
    const mk = (side: HandSide, i: number, gp: Partial<GripParams> | undefined): HandRec => ({
      side, i, geo: geo[i]!, body: character.bodies[geo[i]!.hand]!,
      fingers: new FingerPose({ seed, side }), grip: new GripBudget(gp ?? {}),
      phase: 'free', via: 'direct', catching: false, reachLayer: null, reachStart: 0, reachTimeout: 3, edge: null, targetBody: -1, radius: 0.02,
      point: new Float64Array(3), pointLocal: new Float64Array(3), goal: new Float64Array(3), palm: new Float64Array(3), fingerDir: new Float64Array(3).fill(Number.NaN), barNormal: new Float64Array(3),
      joint: -1, jointArr: new Int32Array(1), kind: 'point', holdStart: 0,
      pressLayer: -1, bracing: false, shoulderLoad: 0, elbowLoad: 0, shoulderPeak: 0, elbowPeak: 0, maxDrift: 0,
    });
    this.hands = [mk('left', 0, gl), mk('right', 1, gr)];
    this.fingers = { left: this.hands[0].fingers, right: this.hands[1].fingers };
    const j = character.joints;
    this.loadJoints = Int32Array.of(j[geo[0].chain.shoulder]!, j[geo[0].chain.elbow]!, j[geo[1].chain.shoulder]!, j[geo[1].chain.elbow]!);
    this.armsDef = createHandArmsDef(this.cmd);
    this.cmd.tone[0] = this.cmd.tone[1] = options.reachTone ?? 2.5;
    if (options.brace) this.enableBrace(typeof options.brace === 'object' ? options.brace : undefined);
    registry.set(character, this);
  }

  // ---- public API --------------------------------------------------------------------------------------------------

  /** Start the armBrace layer (no-op when running). */
  enableBrace(params?: Readonly<Record<string, number | boolean | string>>): void {
    if (this.braceLayer && this.braceLayer.status === 'running') return;
    this.braceLayer = this.character.behaviours.start(armBrace, params as never, { priority: PRIORITY.upperBodyHigh, regions: ['arm_l', 'arm_r'], fadeIn: 0 });
    this.braceArmed = false;
  }

  disableBrace(): void {
    this.braceLayer?.stop();
    this.braceLayer = null;
  }

  /** Grip condition 0..1 per hand (wounds, bleeding, exhaustion): scales the capacity. */
  setGripCondition(left: number, right = left): void {
    this.hands[0].grip.condition = left;
    this.hands[1].grip.condition = right;
  }

  phase(side: HandSide): HandPhase {
    return this.hands[side === 'left' ? 0 : 1].phase;
  }

  grip(side: HandSide): GripBudget {
    return this.hands[side === 'left' ? 0 : 1].grip;
  }

  /** The constraint joint of a holding hand (-1 otherwise). */
  jointOf(side: HandSide): JointId {
    return this.hands[side === 'left' ? 0 : 1].joint;
  }

  /** Reach for and grab a target with one hand. Releases what that hand held. */
  grab(side: HandSide, target: GrabTarget): void {
    const h = this.hands[side === 'left' ? 0 : 1];
    this.releaseHand(h, 'regrab');
    h.catching = false;
    let edge: Edge | null = null;
    if (target.edge) edge = 'id' in target.edge ? (target.edge as Edge) : this.edges.add(target.edge as EdgeDesc);
    this.beginReach(h, edge, target, target.via ?? (edge ? 'direct' : 'armReach'), this.options.reachTimeout ?? 3);
  }

  /** Let go (one hand or both). */
  release(side?: HandSide): void {
    for (const h of this.hands) if (!side || h.side === side) this.releaseHand(h, 'released');
  }

  /**
   * Catch the nearest registered edge within reach of a free hand now (both free hands go for it). Returns true when at
   * least one hand is reaching for or holding an edge after the call.
   */
  tryCatch(): boolean {
    for (const h of this.hands) if (h.edge && h.phase !== 'free') return true;
    if (this.time < this.catchCooldownUntil) return false;
    const st = this.character.sensors.states;
    let best: Edge | null = null, bestD = Infinity;
    for (const e of this.edges.edges) {
      for (const h of this.hands) {
        if (h.phase !== 'free') continue;
        shoulderWorld(this.character.rig, h.geo, st, this.sh);
        const d = closestOnEdge(e, this.sh[0]!, this.sh[1]!, this.sh[2]!, this.tmp, 0.05) - e.radius;
        if (d <= h.geo.length + this.catchSlack && d < bestD) { bestD = d; best = e; }
      }
    }
    if (!best) return false;
    let started = false;
    for (const h of this.hands) {
      if (h.phase !== 'free') continue;
      shoulderWorld(this.character.rig, h.geo, st, this.sh);
      const d = closestOnEdge(best, this.sh[0]!, this.sh[1]!, this.sh[2]!, this.tmp, 0.05) - best.radius;
      if (d > h.geo.length + this.catchSlack) continue;
      h.catching = true;
      this.beginReach(h, best, {}, 'direct', 1.2);
      this.emit(h, 'catchAttempt', 'edge', best.name, 'distance', d);
      started = true;
    }
    return started;
  }

  /** Per-hand public state for renderers and tools. */
  state(side: HandSide): {
    phase: HandPhase; fingers: HandState; load: number; capacity: number; fatigue: number; shoulderLoad: number; elbowLoad: number;
  } {
    const h = this.hands[side === 'left' ? 0 : 1];
    return {
      phase: h.phase, fingers: h.fingers.state, load: h.grip.load, capacity: h.grip.capacity, fatigue: h.grip.fatigue,
      shoulderLoad: h.shoulderLoad, elbowLoad: h.elbowLoad,
    };
  }

  /** Telemetry of a hand (peaks since its last attach). */
  telemetry(side: HandSide): { shoulderPeak: number; elbowPeak: number; maxDrift: number; holdTime: number } {
    const h = this.hands[side === 'left' ? 0 : 1];
    return { shoulderPeak: h.shoulderPeak, elbowPeak: h.elbowPeak, maxDrift: h.maxDrift, holdTime: h.phase === 'holding' ? this.time - h.holdStart : 0 };
  }

  /** Remove constraints and layers (the character keeps its other layers). */
  dispose(): void {
    this.release();
    this.armsLayer?.stop(0);
    this.disableBrace();
    if (registry.get(this.character) === this) registry.delete(this.character);
  }

  // ---- per step ------------------------------------------------------------------------------------------------------

  /** Call once per fixed step, after world.step(). */
  update(): void {
    const dt = FIXED_DT;
    this.time = this.world.time;
    this.events.length = 0;
    this.readBehaviourEvents();
    const limp = this.limp;
    limp[0] = this.armLimp(0) ? 1 : 0;
    limp[1] = this.armLimp(1) ? 1 : 0;
    if (this.hands[0].phase === 'holding' || this.hands[1].phase === 'holding') this.readArmLoads(dt);
    for (const h of this.hands) {
      if (h.phase === 'reaching') this.updateReach(h);
      else if (h.phase === 'holding') this.updateHold(h, dt, limp[h.i] === 1);
      else h.grip.stepFree(dt);
    }
    if (this.options.autoCatch && this.edges.edges.length > 0 && this.isFalling()) this.tryCatch();
    this.updateBraceHook();
    this.updateFingers(limp, dt);
    if (this.armsLayer && this.cmd.mode[0] === ARM_OFF && this.cmd.mode[1] === ARM_OFF && this.cmd.weight[0] === 0 && this.cmd.weight[1] === 0) {
      this.armsLayer.stop(0);
      this.armsLayer = null;
    }
  }

  // ---- internals -----------------------------------------------------------------------------------------------------

  private emit(h: HandRec, type: string, ...kv: (string | number | boolean)[]): void {
    const data: Record<string, number | string | boolean> = { hand: h.side };
    for (let i = 0; i + 1 < kv.length; i += 2) data[kv[i] as string] = kv[i + 1]!;
    this.events.push({ type, hand: h.side, time: this.time, data });
  }

  private ensureArms(): void {
    if (this.armsLayer && this.armsLayer.status === 'running') return;
    this.armsLayer = this.character.behaviours.start(this.armsDef, {}, { priority: PRIORITY.upperBodyHigh + 2, regions: ['arm_l', 'arm_r'], fadeIn: 0 });
  }

  private handState(h: HandRec): Float32Array {
    this.rdBody[0] = h.body;
    this.world.backend.readStates(this.rdBody, this.rdState);
    return this.rdState;
  }

  private beginReach(h: HandRec, edge: Edge | null, target: GrabTarget, via: 'armReach' | 'direct', timeout: number): void {
    h.edge = edge;
    h.targetBody = edge ? edge.body : target.body ?? -1;
    h.radius = edge ? edge.radius : target.radius ?? 0.02;
    h.via = via;
    h.reachStart = this.time;
    h.reachTimeout = timeout;
    h.phase = 'reaching';
    if (!edge) {
      const p = target.point ?? [0, 0, 0];
      h.point[0] = p[0]; h.point[1] = p[1]; h.point[2] = p[2];
      if (h.targetBody >= 0) this.toBodyLocal(h.targetBody, h.point, h.pointLocal);
    }
    const st = this.character.sensors.states;
    shoulderWorld(this.character.rig, h.geo, st, this.sh);
    if (edge && edge.kind === 'bar') {
      closestOnEdge(edge, this.sh[0]!, this.sh[1]!, this.sh[2]!, this.tmp, 0.05);
      this.perpUnit(edge, this.sh[0]! - this.tmp[0]!, this.sh[1]! - this.tmp[1]!, this.sh[2]! - this.tmp[2]!, h.barNormal);
    }
    this.computeGoal(h);
    if (via === 'armReach') {
      const layer = this.character.behaviours.start(armReach, {
        target: 'point', x: h.goal[0]!, y: h.goal[1]!, z: h.goal[2]!, hand: h.side, speed: this.options.reachSpeed ?? 1.5,
        press: 0, trunk: 0.6, tolerance: 0.03,
      }, { priority: PRIORITY.upperBodyHigh });
      h.reachLayer = layer;
      this.myLayers.add(layer.id);
    } else {
      this.ensureArms();
      this.cmd.mode[h.i] = ARM_REACH;
      this.cmd.tone[h.i] = this.options.reachTone ?? 2.5;
      this.cmd.damping[h.i] = 1;
      this.writeCmdTarget(h);
    }
    this.emit(h, 'reach', 'via', via, 'edge', edge ? edge.name : '');
  }

  /** Unit component of v perpendicular to the edge (fallback: the edge's up). */
  private perpUnit(e: Edge, x: number, y: number, z: number, out: Float64Array): void {
    const d = e.dir;
    const t = x * d[0]! + y * d[1]! + z * d[2]!;
    x -= t * d[0]!; y -= t * d[1]!; z -= t * d[2]!;
    const n = Math.sqrt(x * x + y * y + z * z);
    if (n < 1e-6) { out[0] = e.up[0]!; out[1] = e.up[1]!; out[2] = e.up[2]!; return; }
    out[0] = x / n; out[1] = y / n; out[2] = z / n;
  }

  /** Hand-centre goal and palm normal for the current target (edges follow the shoulder along the segment). */
  private computeGoal(h: HandRec): void {
    const R = h.geo.handRadius;
    const st = this.character.sensors.states;
    if (h.edge) {
      const e = h.edge;
      shoulderWorld(this.character.rig, h.geo, st, this.sh);
      closestOnEdge(e, this.sh[0]!, this.sh[1]!, this.sh[2]!, this.tmp, 0.05);
      if (e.kind === 'ledge') {
        // over the top face, a little in from the lip, palm down onto it (a tilted palm was tried: the hand still lies flat
        // on the top face under load, and the wrist limit violation of a hanging catch did not shrink)
        for (let k = 0; k < 3; k++) h.goal[k] = this.tmp[k]! + e.up[k]! * (R + 0.005) - e.out[k]! * 0.035;
        for (let k = 0; k < 3; k++) h.palm[k] = -e.up[k]!;
      } else {
        for (let k = 0; k < 3; k++) h.goal[k] = this.tmp[k]! + h.barNormal[k]! * (e.radius + R);
        for (let k = 0; k < 3; k++) h.palm[k] = -h.barNormal[k]!;
        // fingers round the bar: ⊥ the bar axis and the palm, the way that points up, else away from the body
        const d = e.dir, n = h.barNormal;
        let fx = d[1]! * -n[2]! - d[2]! * -n[1]!, fy = d[2]! * -n[0]! - d[0]! * -n[2]!, fz = d[0]! * -n[1]! - d[1]! * -n[0]!;
        const fl = Math.sqrt(fx * fx + fy * fy + fz * fz) || 1;
        fx /= fl; fy /= fl; fz /= fl;
        const pel = this.character.sensors.states;
        const away = (this.tmp[0]! - pel[0]!) * fx + (this.tmp[2]! - pel[2]!) * fz;
        const sgn = Math.abs(fy) > 0.3 ? Math.sign(fy) : away >= 0 ? 1 : -1;
        h.fingerDir[0] = fx * sgn; h.fingerDir[1] = fy * sgn; h.fingerDir[2] = fz * sgn;
        return;
      }
      h.fingerDir[0] = Number.NaN;
      return;
    }
    if (h.targetBody >= 0) this.fromBodyLocal(h.targetBody, h.pointLocal, h.point);
    // palm centre one hand radius off the object surface, on the shoulder's side
    shoulderWorld(this.character.rig, h.geo, st, this.sh);
    let dx = this.sh[0]! - h.point[0]!, dy = this.sh[1]! - h.point[1]!, dz = this.sh[2]! - h.point[2]!;
    const n = Math.sqrt(dx * dx + dy * dy + dz * dz) || 1;
    dx /= n; dy /= n; dz /= n;
    const off = h.radius + R;
    h.goal[0] = h.point[0]! + dx * off; h.goal[1] = h.point[1]! + dy * off; h.goal[2] = h.point[2]! + dz * off;
    h.palm[0] = -dx; h.palm[1] = -dy; h.palm[2] = -dz;
    h.fingerDir[0] = Number.NaN;
  }

  private writeCmdTarget(h: HandRec): void {
    const o = 3 * h.i;
    this.cmd.target[o] = h.goal[0]!; this.cmd.target[o + 1] = h.goal[1]!; this.cmd.target[o + 2] = h.goal[2]!;
    this.cmd.palm[o] = h.palm[0]!; this.cmd.palm[o + 1] = h.palm[1]!; this.cmd.palm[o + 2] = h.palm[2]!;
    this.cmd.fingers[o] = h.fingerDir[0]!; this.cmd.fingers[o + 1] = h.fingerDir[1]!; this.cmd.fingers[o + 2] = h.fingerDir[2]!;
  }

  private updateReach(h: HandRec): void {
    this.computeGoal(h);
    if (h.via === 'direct') this.writeCmdTarget(h);
    else if (h.reachLayer && h.targetBody >= 0) h.reachLayer.setParams?.({ x: h.goal[0]!, y: h.goal[1]!, z: h.goal[2]! } as never);
    const s = this.handState(h);
    const hx = s[0]!, hy = s[1]!, hz = s[2]!;
    const R = h.geo.handRadius;
    let gap: number;
    if (h.edge) {
      const e = h.edge;
      const d = closestOnEdge(e, hx, hy, hz, this.tmp2, 0.02);
      gap = d - e.radius - R;
      // a ledge is held from above the top face only
      if (e.kind === 'ledge') {
        const above = (hx - this.tmp2[0]!) * e.up[0]! + (hy - this.tmp2[1]!) * e.up[1]! + (hz - this.tmp2[2]!) * e.up[2]!;
        if (above < -0.01) gap = Infinity;
        else {
          // hook grip: the finger pads (fingers = the hand's rest -Y axis) over the lip count too
          this.fingerOffset(h, s);
          const fx = hx + this.tmp[0]!, fy = hy + this.tmp[1]!, fz = hz + this.tmp[2]!;
          const fa = (fy - e.a[1]!) * e.up[1]! + (fx - e.a[0]!) * e.up[0]! + (fz - e.a[2]!) * e.up[2]!;
          const df = closestOnEdge(e, fx, fy, fz, this.tmp, 0.02) - R;
          if (fa > -0.01 && df < gap) gap = df;
        }
      }
    } else {
      const dx = hx - h.point[0]!, dy = hy - h.point[1]!, dz = hz - h.point[2]!;
      gap = Math.sqrt(dx * dx + dy * dy + dz * dz) - h.radius - R;
      // fingers first: the finger pads touching the object count too
      this.fingerOffset(h, s);
      const fx = hx + this.tmp[0]! - h.point[0]!, fy = hy + this.tmp[1]! - h.point[1]!, fz = hz + this.tmp[2]! - h.point[2]!;
      const gf = Math.sqrt(fx * fx + fy * fy + fz * fz) - h.radius - R;
      if (gf < gap) gap = gf;
    }
    if (gap <= this.attachDistance) {
      this.attach(h, hx, hy, hz, gap);
      return;
    }
    const age = this.time - h.reachStart;
    const lost = h.reachLayer !== null && h.reachLayer.status === 'stopped';
    if (age > h.reachTimeout || lost) {
      const type = h.catching ? 'catchMissed' : 'grabFailed';
      this.emit(h, type, 'gap', gap);
      this.endReach(h);
      h.phase = 'free';
      if (h.catching) this.catchCooldownUntil = this.time + 0.3;
      h.catching = false;
      h.edge = null;
    }
  }

  /** this.tmp = finger-pad offset (world) of the hand from its state s: the hand's rest -Y axis × fingerPadOffset. */
  private fingerOffset(h: HandRec, s: Float32Array): void {
    const r0 = this.character.rig.partRestRotation, o = 4 * h.geo.hand;
    // q = R · R0⁻¹, finger direction = q · (0, -1, 0)
    const ax = s[3]!, ay = s[4]!, az = s[5]!, aw = s[6]!;
    const bx = -r0[o]!, by = -r0[o + 1]!, bz = -r0[o + 2]!, bw = r0[o + 3]!;
    const qx = aw * bx + ax * bw + ay * bz - az * by, qy = aw * by - ax * bz + ay * bw + az * bx;
    const qz = aw * bz + ax * by - ay * bx + az * bw, qw = aw * bw - ax * bx - ay * by - az * bz;
    rotate(qx, qy, qz, qw, 0, -this.fingerPad, 0, this.tmp);
  }

  private endReach(h: HandRec): void {
    if (h.reachLayer) {
      h.reachLayer.stop(0.3);
      this.myLayers.delete(h.reachLayer.id);
      h.reachLayer = null;
    }
    if (this.cmd.mode[h.i] === ARM_REACH) this.cmd.mode[h.i] = ARM_OFF;
  }

  private attach(h: HandRec, hx: number, hy: number, hz: number, gap: number): void {
    const anchor: [number, number, number] = [0, 0, 0];
    const be = this.world.backend;
    if (h.edge) {
      closestOnEdge(h.edge, hx, hy, hz, this.tmp2, 0.02);
      anchor[0] = this.tmp2[0]!; anchor[1] = this.tmp2[1]!; anchor[2] = this.tmp2[2]!;
      const d = h.edge.dir;
      if (this.options.edgeJoint === 'hinge') {
        h.joint = be.createJoint({
          type: 'hinge', name: `grip_${h.side}`, parent: h.targetBody, child: h.body, anchor, axis: [d[0]!, d[1]!, d[2]!], range: [-Math.PI, Math.PI],
        });
        h.kind = 'hinge';
      } else {
        // a point ON the edge axis: the hand orbits the bar / pivots over the lip (the hinge's freedom) and the wrist keeps its own
        h.joint = be.createJoint({ type: 'point', name: `grip_${h.side}`, parent: h.targetBody, child: h.body, anchor });
        h.kind = 'point';
      }
    } else {
      if (h.targetBody >= 0) this.fromBodyLocal(h.targetBody, h.pointLocal, h.point);
      let dx = hx - h.point[0]!, dy = hy - h.point[1]!, dz = hz - h.point[2]!;
      const n = Math.sqrt(dx * dx + dy * dy + dz * dz) || 1;
      dx /= n; dy /= n; dz /= n;
      anchor[0] = h.point[0]! + dx * h.radius; anchor[1] = h.point[1]! + dy * h.radius; anchor[2] = h.point[2]! + dz * h.radius;
      h.joint = be.createJoint({ type: 'point', name: `grip_${h.side}`, parent: h.targetBody, child: h.body, anchor });
      h.kind = 'point';
    }
    h.jointArr[0] = h.joint;
    h.grip.attach();
    h.phase = 'holding';
    h.holdStart = this.time;
    h.shoulderPeak = 0; h.elbowPeak = 0; h.maxDrift = 0;
    this.endReach(h);
    this.ensureArms();
    this.cmd.mode[h.i] = ARM_HOLD;
    this.cmd.holdWristNeutral[h.i] = h.edge && h.edge.kind === 'ledge' ? 0.5 : 0;
    this.cmd.tone[h.i] = this.options.holdTone ?? 0.9;
    this.cmd.damping[h.i] = 1.3;
    this.emit(h, h.catching ? 'caught' : 'grabbed', 'kind', h.kind, 'body', h.targetBody, 'gap', gap, 'edge', h.edge ? h.edge.name : '');
  }

  private updateHold(h: HandRec, dt: number, limp: boolean): void {
    // the arm takes a catch eccentrically: it starts at the reach tone and eases to the hold tone over CATCH_EASE s
    const hold = this.options.holdTone ?? 0.9, reachT = this.options.reachTone ?? 2.5;
    const u = Math.min(1, (this.time - h.holdStart) / CATCH_EASE);
    this.cmd.tone[h.i] = h.catching ? reachT + (hold - reachT) * u : hold;
    const be = this.world.backend;
    const broken = be.isJointBroken(h.joint);
    let force = 0;
    if (!broken) {
      be.readJointReactions(h.jointArr, this.react);
      force = Math.hypot(this.react[0]!, this.react[1]!, this.react[2]!) / dt;
    }
    const drift = be.jointSeparation(h.joint);
    if (drift > h.maxDrift) h.maxDrift = drift;
    const failed = h.grip.stepAttached(force, dt);
    if (broken || failed || limp) {
      const g = h.grip;
      this.emit(h, 'gripBroken', 'reason', limp ? 'limp' : 'overload', 'load', g.load, 'capacity', g.capacity, 'fatigue', g.fatigue, 'held', this.time - h.holdStart);
      this.dropConstraint(h);
      if (h.catching) this.catchCooldownUntil = this.time + 1;
    }
  }

  private readArmLoads(dt: number): void {
    const be = this.world.backend;
    be.readJointReactions(this.loadJoints, this.react);
    const a = 1 - Math.exp(-dt / 0.05);
    for (const h of this.hands) {
      const o = 12 * h.i;
      const fs = Math.hypot(this.react[o]!, this.react[o + 1]!, this.react[o + 2]!) / dt;
      const fe = Math.hypot(this.react[o + 6]!, this.react[o + 7]!, this.react[o + 8]!) / dt;
      h.shoulderLoad += (fs - h.shoulderLoad) * a;
      h.elbowLoad += (fe - h.elbowLoad) * a;
      if (h.phase === 'holding') {
        if (h.shoulderLoad > h.shoulderPeak) h.shoulderPeak = h.shoulderLoad;
        if (h.elbowLoad > h.elbowPeak) h.elbowPeak = h.elbowLoad;
      }
    }
  }

  private dropConstraint(h: HandRec): void {
    if (h.joint >= 0) this.world.backend.removeJoint(h.joint);
    h.joint = -1;
    h.phase = 'free';
    h.edge = null;
    h.catching = false;
    if (this.cmd.mode[h.i] !== ARM_OFF) this.cmd.mode[h.i] = ARM_OFF;
  }

  private releaseHand(h: HandRec, reason: string): void {
    if (h.phase === 'holding') {
      this.emit(h, 'released', 'reason', reason, 'held', this.time - h.holdStart);
      this.dropConstraint(h);
    } else if (h.phase === 'reaching') {
      this.endReach(h);
      h.phase = 'free';
      h.edge = null;
    }
  }

  private toBodyLocal(body: BodyId, p: Float64Array, out: Float64Array): void {
    this.rdBody[0] = body;
    this.world.backend.readStates(this.rdBody, this.rdState);
    const s = this.rdState;
    // out = R⁻¹ (p − x)
    const x = p[0]! - s[0]!, y = p[1]! - s[1]!, z = p[2]! - s[2]!;
    rotate(-s[3]!, -s[4]!, -s[5]!, s[6]!, x, y, z, out);
  }

  private fromBodyLocal(body: BodyId, l: Float64Array, out: Float64Array): void {
    this.rdBody[0] = body;
    this.world.backend.readStates(this.rdBody, this.rdState);
    const s = this.rdState;
    rotate(s[3]!, s[4]!, s[5]!, s[6]!, l[0]!, l[1]!, l[2]!, out);
    out[0] = out[0]! + s[0]!; out[1] = out[1]! + s[1]!; out[2] = out[2]! + s[2]!;
  }

  private isFalling(): boolean {
    const S = this.character.sensors;
    return (S.supportCount === 0 && S.comVel[1]! < -0.2) || (S.stabilityMargin < -0.15 && S.comVel[1]! < -0.4);
  }

  private armLimp(i: number): boolean {
    const c = this.character.control, g = this.hands[i]!.geo.chain;
    return c.tone[g.elbow]! < 0.08 && c.tone[g.wrist]! < 0.08 && c.tone[g.shoulder]! < 0.08;
  }

  private readBehaviourEvents(): void {
    const evs = this.character.behaviours.events;
    for (let k = 0; k < evs.length; k++) {
      const e = evs[k]!;
      const b = e.behaviour, t = e.type;
      if (b === 'armReach' && e.layer !== undefined && !this.myLayers.has(e.layer)) {
        const hand = e.data?.hand;
        if (t === 'reached') {
          for (const h of this.hands) if (hand === undefined || hand === h.side || hand === 'both') h.pressLayer = e.layer;
        } else if (t === 'releasing' || t === 'lost') {
          for (const h of this.hands) if (h.pressLayer === e.layer && (hand === undefined || hand === h.side)) h.pressLayer = -1;
        }
      } else if (b === 'bodyFall') {
        if (t === 'fallStart') this.falling = true;
        else if (t === 'settling' || t === 'atRest' || t === 'lowered') this.falling = false;
      } else if (b === 'armBrace') {
        const hand = e.data?.hand;
        for (const h of this.hands) if (hand === h.side) h.bracing = t !== 'braceRelease';
      } else if (this.options.braceOnStagger && b === 'bodyBalanceB' && (t === 'step' || t === 'balanceLost')) {
        this.braceArmedUntil = this.time + (this.options.braceArmTime ?? 1.0);
      }
    }
    // stale drivers: layers gone
    const layers = this.character.behaviours.layers;
    for (const h of this.hands) {
      if (h.pressLayer < 0) continue;
      let alive = false;
      for (let i = 0; i < layers.length; i++) if (layers[i]!.id === h.pressLayer && layers[i]!.status !== 'stopped') alive = true;
      if (!alive) h.pressLayer = -1;
    }
    if (this.falling && !this.character.behaviours.isRunning('bodyFall')) this.falling = false;
    if (!this.braceLayer || this.braceLayer.status === 'stopped') for (const h of this.hands) h.bracing = false;
  }

  private updateBraceHook(): void {
    if (!this.braceLayer || !this.options.braceOnStagger) return;
    const armed = this.time < this.braceArmedUntil;
    if (armed !== this.braceArmed) {
      this.braceArmed = armed;
      this.braceLayer.setParams?.({ armed } as never);
    }
  }

  private flinchIntensity(): number {
    const layers = this.character.behaviours.layers;
    let w = 0;
    for (let i = 0; i < layers.length; i++) {
      const l = layers[i]!;
      if (l.behaviour === 'flinch' && l.status === 'running' && l.weight > w) w = l.weight;
    }
    return w;
  }

  private updateFingers(limp: Uint8Array, dt: number): void {
    const flinch = this.flinchIntensity();
    for (const h of this.hands) {
      let s: HandState = 'relaxed', radius = h.radius, intensity = 1;
      if (limp[h.i]) s = 'limp';
      else if (h.phase === 'holding') { s = 'grip'; radius = h.edge ? (h.edge.kind === 'ledge' ? 0 : h.edge.radius) : h.radius; }
      else if (h.pressLayer >= 0) s = 'pressing';
      else if (h.bracing || this.falling || h.phase === 'reaching') s = 'splayed';
      else if (flinch > 0.05) { s = 'fist'; intensity = flinch; }
      h.fingers.setState(s, radius, intensity);
      h.fingers.update(dt);
    }
  }
}

function rotate(qx: number, qy: number, qz: number, qw: number, vx: number, vy: number, vz: number, out: Float64Array): void {
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
}
