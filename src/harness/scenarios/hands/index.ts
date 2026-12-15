/**
 * Hands judge (npm run grab:report): grab, hang, brace and ledge-catch scenarios for src/hands. Each scenario is a plain
 * function of (name, seed) that builds its own world, runs it and returns an analysis; `handsChecks` turns that into
 * pass/fail checks. Seeds vary the setup deterministically (push time ±0.1 s, push direction ±5 deg, wall distance
 * ±2 cm, target point ±1.5 cm, spawn heading ±3 deg) so ten seeds are ten different runs. The rig is the default
 * humanoid (RAGDOM_SPINE=4 selects the 21-part body).
 *
 * Families:
 *   grab-<L|R>-<x>-<y>-<z>   stand (bodyBalanceB), reach a static knob (r 2.5 cm) with armReach, attach, hold 1 s, release
 *                            x = lateral offset from the hand's own shoulder line (+ outward), y height, z forward (m)
 *   grab-prop-<L|R>          the same on a 1 kg dynamic box resting on a slim pedestal; the hand holds it 1 s, then lets go
 *   hang-<strong|endure|weak|wounded>  both hands catch an overhead bar (direct reach), the support under the feet is lowered
 *                            0.25 m at 0.15 m/s and removed; grip budgets above / below body weight; the measured release
 *                            time is compared with GripBudget's closed-form prediction from the measured mean load
 *   brace-<off|on|hook>-<D>-<J>-<dir>  standing, a wall D m away in the push direction, chest push J N·s from dir deg (0 =
 *                            forward, 45, 90 = left); off: no Hands; on: Hands with brace; hook: brace + stagger hook
 *   ledge-<off|on>-<kind>    a 1.5 m edge: stumble-back-30/45, stumble-side-30/45 (pushed off the dry edge) and crumble (the
 *                            last 0.45 m of the platform under the feet gives way, the character facing the solid part);
 *                            catch (autoCatch) off / on; grip 1.5 body weights per hand
 */
import { createRng } from '../../../core/rng.js';
import { GRAVITY, type Vec3 } from '../../../core/types.js';
import type { BodyId } from '../../../backend/types.js';
import { createWorld } from '../../../world/index.js';
import type { Character, World } from '../../../world/types.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';
import { Hands, predictReleaseTime, type HandSide } from '../../../hands/index.js';
import type { Check } from '../../types.js';

export const HANDS_SEEDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10] as const;

const GRID_X = [-0.15, 0.1, 0.35], GRID_Y = [0.9, 1.25, 1.6], GRID_Z = [0.4, 0.55];
const BRACE_D = [0.4, 0.55, 0.7], BRACE_J = [40, 60, 75], BRACE_DIR = [0, 45, 90];
const LEDGE_KINDS = ['stumble-back-30', 'stumble-back-45', 'stumble-side-30', 'stumble-side-45', 'crumble'];

export interface HandsScenario {
  readonly name: string;
  readonly family: 'grab' | 'hang' | 'brace' | 'ledge';
}

export const HANDS_SCENARIOS: readonly HandsScenario[] = [
  ...(['L', 'R'] as const).flatMap((h) => GRID_X.flatMap((x) => GRID_Y.flatMap((y) => GRID_Z.map((z) => ({ name: `grab-${h}-${x}-${y}-${z}`, family: 'grab' as const }))))),
  { name: 'grab-prop-L', family: 'grab' }, { name: 'grab-prop-R', family: 'grab' },
  ...['strong', 'endure', 'weak', 'wounded'].map((k) => ({ name: `hang-${k}`, family: 'hang' as const })),
  ...['off', 'on', 'hook'].flatMap((m) => BRACE_D.flatMap((d) => BRACE_J.flatMap((j) => BRACE_DIR.map((dir) => ({ name: `brace-${m}-${d}-${j}-${dir}`, family: 'brace' as const }))))),
  ...['off', 'on'].flatMap((m) => LEDGE_KINDS.map((k) => ({ name: `ledge-${m}-${k}`, family: 'ledge' as const }))),
];

export interface HandsAnalysis {
  readonly scenario: string;
  readonly family: string;
  readonly parts: number;
  /** Final-state hash (determinism). */
  readonly hash: string;
  readonly nan: boolean;
  readonly maxPartSpeed: number;
  readonly maxLimitDeg: number;
  /** Limit violation only over steps where a hand held or braced. */
  readonly maxLimitHandsDeg: number;
  readonly maxSeparation: number;
  /** Grip invariant: steps where a held grip's judged load exceeded its capacity, and the largest load/capacity ratio. */
  readonly gripViolations: number;
  readonly maxLoadRatio: number;
  readonly peakGripLoad: number;
  readonly peakRawGripLoad: number;
  /** Low-passed (50 ms) shoulder / elbow joint force peaks while holding (N), and body weight (N). */
  readonly shoulderPeak: number;
  readonly elbowPeak: number;
  readonly bodyWeight: number;
  readonly maxDrift: number;
  // family-specific
  readonly attached?: boolean;
  readonly attachTime?: number;
  readonly standingAtEnd?: boolean;
  readonly propFollowed?: boolean;
  readonly releaseTime?: number;
  readonly predictedRelease?: number;
  readonly heldFor?: number;
  readonly recovered?: boolean;
  readonly braced?: boolean;
  readonly caught?: boolean;
  readonly catchHeld?: number;
  /** Largest downward pelvis speed after the push / collapse (m/s). */
  readonly impactSpeed?: number;
  readonly events?: string;
}

const W_OF = (c: Character): number => c.rig.totalMass * GRAVITY;

function hashStates(c: Character): string {
  const s = c.sensors.states;
  let h = 2166136261;
  const u = new Uint32Array(s.buffer, s.byteOffset, s.length);
  for (let i = 0; i < u.length; i++) { h ^= u[i]!; h = Math.imul(h, 16777619) >>> 0; }
  return h.toString(16);
}

/** Per-step safety bookkeeping shared by all families. */
class Monitor {
  nan = false; maxSpeed = 0; maxLimit = 0; maxLimitHands = 0; maxSep = 0;
  violations = 0; maxRatio = 0; peakLoad = 0; peakRaw = 0; shoulderPeak = 0; elbowPeak = 0; maxDrift = 0;
  constructor(readonly c: Character, readonly hands: Hands | null) {}
  step(): void {
    const c = this.c, d = c.diagnostics();
    if (d.hasNaN) this.nan = true;
    if (c.sensors.maxPartSpeed > this.maxSpeed) this.maxSpeed = c.sensors.maxPartSpeed;
    if (!Number.isFinite(c.sensors.maxPartSpeed)) this.nan = true;
    if (d.maxLimitViolationDeg > this.maxLimit) this.maxLimit = d.maxLimitViolationDeg;
    if (d.maxJointSeparation > this.maxSep) this.maxSep = d.maxJointSeparation;
    const h = this.hands;
    if (!h) return;
    let active = false;
    for (const side of ['left', 'right'] as HandSide[]) {
      const st = h.state(side);
      if (st.phase === 'holding') {
        active = true;
        // the grip survived this step: its judged load must be within capacity
        if (st.load > st.capacity + 1e-9) this.violations++;
        const r = st.capacity > 0 ? st.load / st.capacity : Infinity;
        if (r > this.maxRatio) this.maxRatio = r;
        const g = h.grip(side);
        if (g.load > this.peakLoad) this.peakLoad = g.load;
        if (g.rawLoad > this.peakRaw) this.peakRaw = g.rawLoad;
        if (st.shoulderLoad > this.shoulderPeak) this.shoulderPeak = st.shoulderLoad;
        if (st.elbowLoad > this.elbowPeak) this.elbowPeak = st.elbowLoad;
        const t = h.telemetry(side);
        if (t.maxDrift > this.maxDrift) this.maxDrift = t.maxDrift;
      }
    }
    if (h.braceLayer && h.braceLayer.status === 'running') {
      const ev = c.behaviours.events;
      for (let i = 0; i < ev.length; i++) if (ev[i]!.behaviour === 'armBrace') active = true;
    }
    if (active || this.bracingNow()) if (d.maxLimitViolationDeg > this.maxLimitHands) this.maxLimitHands = d.maxLimitViolationDeg;
  }
  private bracingNow(): boolean {
    const h = this.hands!;
    return h.fingers.left.state === 'splayed' || h.fingers.right.state === 'splayed';
  }
  base(scenario: string, family: string): HandsAnalysis {
    return {
      scenario, family, parts: this.c.rig.partCount, hash: hashStates(this.c), nan: this.nan, maxPartSpeed: this.maxSpeed, maxLimitDeg: this.maxLimit,
      maxLimitHandsDeg: this.maxLimitHands, maxSeparation: this.maxSep, gripViolations: this.violations, maxLoadRatio: this.maxRatio,
      peakGripLoad: this.peakLoad, peakRawGripLoad: this.peakRaw, shoulderPeak: this.shoulderPeak, elbowPeak: this.elbowPeak,
      bodyWeight: W_OF(this.c), maxDrift: this.maxDrift,
    };
  }
}

function floor(w: World, y = 0): void {
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, y - 0.5, 0] });
}

function settle(w: World, c: Character, hands: Hands | null, mon: Monitor, steps: number): void {
  for (let i = 0; i < steps; i++) { w.step(); hands?.update(); mon.step(); }
}

function evText(hands: Hands, t: number, out: string[]): void {
  for (const e of hands.events) out.push(`${t.toFixed(2)}:${e.type}/${e.hand[0]}`);
}

// ---- grab -----------------------------------------------------------------------------------------------------------

async function runGrab(name: string, seed: number): Promise<HandsAnalysis> {
  const rng = createRng(seed).fork(11);
  const w = await createWorld({ seed });
  floor(w);
  const c = w.spawnCharacter({ position: [0, 0, 0], heading: rng.range(-3, 3) * Math.PI / 180 });
  c.behaviours.start(bodyBalanceB);
  const hands = new Hands(w, c, { seed });
  const mon = new Monitor(c, hands);
  const prop = name.startsWith('grab-prop');
  const side: HandSide = name.split('-')[prop ? 2 : 1] === 'L' ? 'left' : 'right';
  const sx = side === 'left' ? 1 : -1;
  let target: Vec3, body: BodyId = -1, radius = 0.025;
  if (prop) {
    // a 1 kg box on a slim pedestal at about elbow height in front of the hand
    const px = sx * 0.22 + rng.range(-0.015, 0.015);
    w.addStatic({ name: 'pedestal', shape: { kind: 'box', halfExtents: [0.03, 0.5, 0.03] }, position: [px, 0.5, 0.45] });
    body = w.addProp({ name: 'box', shape: { kind: 'box', halfExtents: [0.04, 0.04, 0.04] }, mass: 1, position: [px, 1.04, 0.45] });
    target = [px, 1.04, 0.45]; radius = 0.04;
  } else {
    const m = /^grab-[LR]-(-?[\d.]+)-([\d.]+)-([\d.]+)$/.exec(name)!;
    const x = Number(m[1]), y = Number(m[2]), z = Number(m[3]);
    target = [sx * (0.18 + x) + rng.range(-0.015, 0.015), y + rng.range(-0.015, 0.015), z + rng.range(-0.015, 0.015)];
    w.addStatic({ name: 'knob', shape: { kind: 'sphere', radius }, position: target });
  }
  const evs: string[] = [];
  settle(w, c, hands, mon, 30);
  const t0 = w.time;
  hands.grab(side, { point: target, body, radius });
  let attachT = NaN, releaseAt = NaN, prop0: Float32Array | null = null;
  const st = new Float32Array(13), ids = Int32Array.of(body);
  for (let i = 0; i < 60 * 5; i++) {
    w.step(); hands.update(); mon.step(); evText(hands, w.time, evs);
    if (Number.isNaN(attachT) && hands.phase(side) === 'holding') {
      attachT = w.time - t0; releaseAt = w.time + 1;
      if (prop) { w.backend.readStates(ids, st); prop0 = st.slice(0, 3); }
    }
    if (!Number.isNaN(releaseAt) && w.time >= releaseAt && hands.phase(side) === 'holding') hands.release(side);
    if (Number.isNaN(attachT) && hands.phase(side) === 'free' && w.time - t0 > 0.1) break;
    if (!Number.isNaN(releaseAt) && w.time > releaseAt + 1.2) break;
  }
  let propFollowed: boolean | undefined;
  if (prop && prop0) {
    // the box went with the hand off the table or stayed jointed: it must not have been teleported (speed bound) and be off its rest
    w.backend.readStates(ids, st);
    propFollowed = Math.hypot(st[0]! - prop0[0]!, st[1]! - prop0[1]!, st[2]! - prop0[2]!) < 0.5;
  }
  const pel = c.sensors.states[1]!;
  const res: HandsAnalysis = { ...mon.base(name, 'grab'), attached: !Number.isNaN(attachT), attachTime: attachT, standingAtEnd: pel > 0.8, propFollowed, events: evs.join(' ') };
  w.dispose();
  return res;
}

// ---- hang -----------------------------------------------------------------------------------------------------------

async function runHang(name: string, seed: number): Promise<HandsAnalysis> {
  const rng = createRng(seed).fork(12);
  const kind = name.slice(5);
  const w = await createWorld({ seed });
  floor(w, -1.2);
  let py = -0.25;
  const plat = w.addProp({ name: 'step', shape: { kind: 'box', halfExtents: [0.5, 0.25, 0.5] }, position: [0, py, 0], mass: 100, kinematic: true });
  const barZ = 0.05 + rng.range(-0.02, 0.02), barY = 2.0 + rng.range(-0.015, 0.015);
  w.addStatic({ name: 'bar', shape: { kind: 'capsule', radius: 0.02, halfHeight: 0.8 }, position: [0, barY, barZ], rotation: [0, 0, Math.sin(Math.PI / 4), Math.cos(Math.PI / 4)] });
  const c = w.spawnCharacter({ position: [0, 0, 0] });
  const W = W_OF(c);
  const grip = kind === 'strong' ? { strength: 1.2 * W, endurance: 40 }
    : kind === 'endure' ? { strength: 0.8 * W, endurance: 5 }
    : kind === 'weak' ? { strength: 0.4 * W, endurance: 40 }
    : { strength: 1.2 * W, endurance: 8 };
  const hands = new Hands(w, c, { seed, grip });
  if (kind === 'wounded') hands.setGripCondition(0.55);
  const bar = hands.edges.add({ name: 'bar', a: [-0.8, barY, barZ], b: [0.8, barY, barZ], kind: 'bar', radius: 0.02 });
  const mon = new Monitor(c, hands);
  const evs: string[] = [];
  settle(w, c, hands, mon, 30);
  hands.grab('left', { edge: bar });
  hands.grab('right', { edge: bar });
  let tHeld = -1, tFull = -1, removed = false, releaseT = NaN;
  const F0 = [0, 0], li = [0, 0];
  let ln = 0;
  const HOLD = 6;
  for (let i = 0; i < 60 * 12; i++) {
    w.step(); hands.update(); mon.step(); evText(hands, w.time, evs);
    const both = hands.phase('left') === 'holding' && hands.phase('right') === 'holding';
    if (tHeld < 0 && both) tHeld = w.time;
    if (tHeld >= 0 && !removed) {
      if (w.time > tHeld + 0.3) { py -= 0.15 / 60; w.moveProp(plat, [0, py, 0], [0, 0, 0, 1]); }
      if (py < -0.5) { w.removeBody(plat); removed = true; tFull = w.time + 0.3; }
    }
    if (tHeld >= 0 && Number.isNaN(releaseT) && !both) releaseT = w.time;
    if (tFull > 0 && w.time >= tFull && both) {
      if (ln === 0) { F0[0] = hands.grip('left').fatigue; F0[1] = hands.grip('right').fatigue; }
      li[0] = li[0]! + hands.grip('left').load; li[1] = li[1]! + hands.grip('right').load; ln++;
    }
    if (tFull > 0 && w.time > tFull + HOLD + 0.1 && Number.isNaN(releaseT) && kind === 'strong') break;
    if (!Number.isNaN(releaseT) && w.time > releaseT + 0.5) break;
  }
  let predicted = Infinity;
  if (kind === 'weak') {
    predicted = NaN; // breaks while the support is lowered: compared against the load reaching the capacity (see checks)
  } else if (ln > 0) {
    const p = hands.grip('left').params, cond = kind === 'wounded' ? 0.55 : 1;
    predicted = tFull + Math.min(predictReleaseTime(p, li[0]! / ln, cond, F0[0]), predictReleaseTime(p, li[1]! / ln, cond, F0[1]));
  }
  const res: HandsAnalysis = {
    ...mon.base(name, 'hang'), attached: tHeld >= 0, attachTime: tHeld, releaseTime: releaseT, predictedRelease: predicted,
    heldFor: (Number.isNaN(releaseT) ? w.time : releaseT) - (tFull > 0 ? tFull : tHeld), events: evs.join(' '),
  };
  w.dispose();
  return res;
}

// ---- brace ----------------------------------------------------------------------------------------------------------

async function runBrace(name: string, seed: number): Promise<HandsAnalysis> {
  const rng = createRng(seed).fork(13);
  const [, mode, ds, js, dirs] = name.split('-');
  const D = Number(ds) + rng.range(-0.02, 0.02), J = Number(js), dirDeg = Number(dirs) + rng.range(-5, 5);
  const tPush = 0.5 + rng.range(-0.1, 0.1);
  const w = await createWorld({ seed });
  floor(w);
  const a = (dirDeg * Math.PI) / 180, dx = Math.sin(a), dz = Math.cos(a);
  w.addStatic({ name: 'wall', shape: { kind: 'box', halfExtents: [1.5, 1.5, 0.1] }, position: [dx * (D + 0.1), 1.5, dz * (D + 0.1)], rotation: [0, Math.sin(a / 2), 0, Math.cos(a / 2)] });
  const c = w.spawnCharacter({ position: [0, 0, 0] });
  c.behaviours.start(bodyBalanceB);
  const hands = mode === 'off' ? null : new Hands(w, c, { seed, brace: true, braceOnStagger: mode === 'hook' });
  const mon = new Monitor(c, hands);
  const y0 = c.sensors.states[1] || 0.98;
  let braced = false;
  const evs: string[] = [];
  const pushStep = Math.round(tPush * 60);
  for (let i = 0; i < 60 * 5; i++) {
    if (i === pushStep) applyTrunkImpulse(c, 'spine_upper', [dx * J, 0, dz * J]);
    w.step(); hands?.update(); mon.step();
    for (const e of c.behaviours.events) {
      if (e.type === 'brace') braced = true;
      if (['brace', 'braceContact', 'braceRelease', 'balanceLost', 'balanceRecovered'].includes(e.type)) evs.push(`${w.time.toFixed(2)}:${e.type}`);
    }
  }
  const S = c.sensors;
  const v = Math.hypot(S.comVel[0]!, S.comVel[1]!, S.comVel[2]!);
  const recovered = S.uprightness > 0.85 && S.states[1]! > 0.85 * Math.max(0.9, y0) && v < 0.25 && S.stabilityMargin > 0;
  const res: HandsAnalysis = { ...mon.base(name, 'brace'), recovered, braced, events: evs.join(' ') };
  w.dispose();
  return res;
}

// ---- ledge ----------------------------------------------------------------------------------------------------------

async function runLedge(name: string, seed: number): Promise<HandsAnalysis> {
  const rng = createRng(seed).fork(14);
  const on = name.startsWith('ledge-on');
  const kind = name.slice(on ? 9 : 10);
  const w = await createWorld({ seed });
  floor(w);
  const H = 1.5;
  const crumble = kind === 'crumble';
  const side = kind.startsWith('stumble-side');
  // the drop lies along `out` from the edge line through the origin; the character's push goes along `out`
  const out: Vec3 = side ? [1, 0, 0] : [0, 0, -1];
  let trap: BodyId = -1;
  let spawn: Vec3;
  if (crumble) {
    const gap = 0.45;
    w.addStatic({ name: 'platform', shape: { kind: 'box', halfExtents: [2, H / 2, 2] }, position: [0, H / 2, gap + 2] });
    trap = w.addStatic({ name: 'trapdoor', shape: { kind: 'box', halfExtents: [2, 0.05, (gap + 0.5) / 2] }, position: [0, H - 0.05, (gap - 0.5) / 2] });
    spawn = [rng.range(-0.05, 0.05), H, 0.2 + rng.range(-0.02, 0.02)];
  } else {
    w.addStatic({ name: 'platform', shape: { kind: 'box', halfExtents: [2, H / 2, 2] }, position: [-out[0] * 2, H / 2, -out[2] * 2] });
    const z0 = 0.15 + rng.range(-0.02, 0.02);
    spawn = [-out[0] * z0, H, -out[2] * z0];
  }
  const c = w.spawnCharacter({ position: spawn });
  c.behaviours.start(bodyBalanceB);
  const W = W_OF(c);
  const hands = new Hands(w, c, { seed, autoCatch: on, grip: { strength: 1.5 * W } });
  const edgeZ = crumble ? 0.45 : 0;
  const lipOut: Vec3 = crumble ? [0, 0, -1] : out;
  const ed: Vec3 = [-lipOut[2], 0, lipOut[0]];
  const ep: Vec3 = crumble ? [0, H, edgeZ] : [0, H, 0];
  hands.edges.add({ name: 'lip', a: [ep[0] - ed[0] * 1.8, H, ep[2] - ed[2] * 1.8], b: [ep[0] + ed[0] * 1.8, H, ep[2] + ed[2] * 1.8], kind: 'ledge', up: [0, 1, 0], out: lipOut });
  const mon = new Monitor(c, hands);
  const J = crumble ? 0 : Number(kind.split('-')[2]);
  const tEvent = Math.round((0.5 + rng.range(-0.1, 0.1)) * 60);
  const evs: string[] = [];
  let caught = false, heldSteps = 0, impact = 0;
  for (let i = 0; i < 60 * 5; i++) {
    if (i === tEvent) {
      if (crumble) w.removeBody(trap);
      else {
        const a = rng.range(-5, 5) * Math.PI / 180, ca = Math.cos(a), sa = Math.sin(a);
        applyTrunkImpulse(c, 'spine_upper', [(out[0] * ca - out[2] * sa) * J, 0, (out[0] * sa + out[2] * ca) * J]);
      }
    }
    w.step(); hands.update(); mon.step(); evText(hands, w.time, evs);
    for (const e of hands.events) if (e.type === 'caught') caught = true;
    if (hands.phase('left') === 'holding' || hands.phase('right') === 'holding') heldSteps++;
    // fall speed: the largest downward pelvis speed after the event (a drop of 1.5 m without a catch is about 5 m/s)
    if (i > tEvent && -c.sensors.states[8]! > impact) impact = -c.sensors.states[8]!;
  }
  const res: HandsAnalysis = { ...mon.base(name, 'ledge'), caught, catchHeld: heldSteps / 60, impactSpeed: impact, events: evs.join(' ') };
  w.dispose();
  return res;
}

export async function runHandsScenario(name: string, seed: number): Promise<HandsAnalysis> {
  if (name.startsWith('grab-')) return runGrab(name, seed);
  if (name.startsWith('hang-')) return runHang(name, seed);
  if (name.startsWith('brace-')) return runBrace(name, seed);
  if (name.startsWith('ledge-')) return runLedge(name, seed);
  throw new Error(`unknown hands scenario ${name}`);
}

// ---- checks ---------------------------------------------------------------------------------------------------------

const chk = (name: string, value: number, op: Check['op'], limit: number, unit = ''): Check => {
  const pass = op === '<=' ? value <= limit : op === '>=' ? value >= limit : op === '<' ? value < limit : op === '>' ? value > limit : value === limit;
  return { name, pass, value, limit, unit, op };
};

/** Safety limits of the judge. */
export const HANDS_LIMITS = Object.freeze({
  /** The repo's sanity limits (phase 2 SANITY). */
  maxLimitViolationDeg: 5,
  maxPartSpeed: 50,
  maxJointSeparation: 0.03,
  /** Constraint drift of a grip (m). */
  maxGripDrift: 0.02,
  /** Low-passed (50 ms) shoulder / elbow joint force while holding, in body weights: hanging by one arm is about 0.9 W at the
   *  shoulder, a caught fall a few W for a moment; 3 W is the bound stated for the arm. */
  maxArmLoadW: 3,
  /** Hang release time vs prediction: within max(0.3 s, 10 %). */
  releaseTolS: 0.3,
  releaseTolRel: 0.1,
  /** hang-strong must hold this long after the full load (s). */
  hangHold: 6,
});

export function handsChecks(a: HandsAnalysis): Check[] {
  const L = HANDS_LIMITS;
  const out: Check[] = [
    chk('no NaN', a.nan ? 1 : 0, '==', 0),
    chk('max part speed', a.maxPartSpeed, '<=', L.maxPartSpeed, 'm/s'),
    chk('joint separation', a.maxSeparation, '<=', L.maxJointSeparation, 'm'),
    chk('grip load within capacity while held (violating steps)', a.gripViolations, '==', 0),
    chk('grip drift', a.maxDrift, '<=', L.maxGripDrift, 'm'),
    chk('shoulder load (W)', a.shoulderPeak / a.bodyWeight, '<=', L.maxArmLoadW, 'W'),
    chk('elbow load (W)', a.elbowPeak / a.bodyWeight, '<=', L.maxArmLoadW, 'W'),
  ];
  // joint limits: the whole run for standing families; for ledge falls only while a hand acts (the landing is the falls' business)
  if (a.family === 'ledge') out.push(chk('joint limit while holding', a.maxLimitHandsDeg, '<=', L.maxLimitViolationDeg, 'deg'));
  else out.push(chk('joint limit', a.maxLimitDeg, '<=', L.maxLimitViolationDeg, 'deg'));
  if (a.family === 'grab') {
    out.push(chk('attached', a.attached ? 1 : 0, '==', 1));
    out.push(chk('standing at end', a.standingAtEnd ? 1 : 0, '==', 1));
    if (a.propFollowed !== undefined) out.push(chk('prop stayed with the hand (no jump)', a.propFollowed ? 1 : 0, '==', 1));
  }
  if (a.family === 'hang') {
    out.push(chk('both hands on the bar', a.attached ? 1 : 0, '==', 1));
    if (a.scenario === 'hang-strong') out.push(chk('held under full load', a.heldFor ?? 0, '>=', L.hangHold, 's'));
    else if (a.scenario === 'hang-weak') out.push(chk('released (grip below body weight)', Number.isNaN(a.releaseTime ?? NaN) ? 0 : 1, '==', 1));
    else {
      const err = Math.abs((a.releaseTime ?? NaN) - (a.predictedRelease ?? NaN));
      const tol = Math.max(L.releaseTolS, L.releaseTolRel * ((a.predictedRelease ?? 0) - (a.attachTime ?? 0)));
      out.push(chk('release time vs prediction', Number.isFinite(err) ? err : 99, '<=', tol, 's'));
    }
  }
  return out;
}
