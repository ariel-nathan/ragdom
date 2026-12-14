/**
 * Animated locomotion report scenarios (npm run -s anim:report): undisturbed walking on the animation (flat, turns,
 * start / stop, slopes, stairs) and take-overs while walking (pushes, shots, a wall, a ledge) with the judgements of
 * docs/ANIMATED-LOCOMOTION-NOTES.md. One run = one scenario × seed; everything is measured from the physics states
 * read after every step (not from the stale sensor frame), except the foot slip, which uses the sensors' sole corners
 * and contact flags like the walking report (walking.ts).
 */
import type { Vec3 } from '../../../core/types.js';
import { STATE_STRIDE } from '../../../core/types.js';
import type { World } from '../../../world/types.js';
import { createWorld } from '../../../world/index.js';
import { createHumanoid } from '../../../rig/index.js';
import { flatGround } from '../kit.js';
import { ledgeGround, slopeGround, type Terrain } from '../terrain.js';
import { spawnOnTerrain } from '../terrainSpawn.js';
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { InjuryDirector } from '../../../behaviours/library/injury/index.js';
import { AnimatedLocomotion, createClipGait, type AnimEvent } from '../../../behaviours/library/locomotion/animated/index.js';

export type AnimTerrain = 'flat' | 'slope' | 'stairsUp' | 'stairsDown' | 'wall' | 'ledge';

export interface AnimSpec {
  readonly name: string;
  readonly kind: 'undisturbed' | 'takeover';
  readonly terrain: AnimTerrain;
  readonly slope?: number;
  readonly duration: number;
  /** Root-motion command at time t (s): forward speed (m/s), turn rate (rad/s). */
  readonly command: (t: number, out: { speed: number; turn: number }) => void;
  /** Steady window [t0, t1) for the speed / turn judgement (undisturbed). */
  readonly steady?: readonly [number, number];
  readonly speed?: number;
  readonly turn?: number;
  /** Disturbance: a push (Character.applyImpulse on `part`), a shot (InjuryDirector.applyHit, bullet) or a host take-over
   *  with no impulse (the cost of the hand-over itself). */
  readonly disturb?: { readonly t: number; readonly type: 'push' | 'shot' | 'host'; readonly part: string; readonly impulse: number; readonly dirDeg: number };
}

const T0 = 1; // the animation is enabled at T0 (after standing on bodyBalanceB for 1 s)
const STAIR = { rise: 0.12, run: 0.32, count: 6, z0: 2.5 };
const WALL_Z = 5;
const LEDGE_Z = 4, LEDGE_DROP = 0.6;

const steadyCmd = (v: number, w = 0, from = T0 + 0.2, to = Infinity) => (t: number, o: { speed: number; turn: number }): void => {
  const on = t >= from && t < to;
  o.speed = on ? v : 0; o.turn = on ? w : 0;
};

function undisturbed(): AnimSpec[] {
  const out: AnimSpec[] = [];
  for (const v of [0.5, 1.0, 1.4, 2.0, 3.0]) {
    out.push({ name: `walk-${v.toFixed(1)}`, kind: 'undisturbed', terrain: 'flat', duration: T0 + 7, command: steadyCmd(v), steady: [T0 + 3, T0 + 7], speed: v });
  }
  out.push({ name: 'turn-1.0-0.8', kind: 'undisturbed', terrain: 'flat', duration: T0 + 7, command: steadyCmd(1.0, 0.8), steady: [T0 + 3, T0 + 7], speed: 1.0, turn: 0.8 });
  out.push({ name: 'turn-2.0-0.8', kind: 'undisturbed', terrain: 'flat', duration: T0 + 7, command: steadyCmd(2.0, 0.8), steady: [T0 + 3, T0 + 7], speed: 2.0, turn: 0.8 });
  out.push({ name: 'turn-in-place-1.2', kind: 'undisturbed', terrain: 'flat', duration: T0 + 6, command: steadyCmd(0, 1.2), steady: [T0 + 2, T0 + 6], speed: 0, turn: 1.2 });
  out.push({ name: 'start-stop-1.4', kind: 'undisturbed', terrain: 'flat', duration: T0 + 9, command: steadyCmd(1.4, 0, T0 + 1, T0 + 5) });
  out.push({ name: 'idle', kind: 'undisturbed', terrain: 'flat', duration: T0 + 5, command: steadyCmd(0), steady: [T0 + 1, T0 + 5], speed: 0 });
  for (const d of [5, -5, 10, -10]) {
    out.push({ name: `slope${d > 0 ? '+' : ''}${d}-1.0`, kind: 'undisturbed', terrain: 'slope', slope: d, duration: T0 + 7, command: steadyCmd(1.0), steady: [T0 + 3, T0 + 7], speed: 1.0 });
  }
  out.push({ name: 'stairs-up-0.8', kind: 'undisturbed', terrain: 'stairsUp', duration: T0 + 8, command: steadyCmd(0.8), speed: 0.8 });
  out.push({ name: 'stairs-down-0.8', kind: 'undisturbed', terrain: 'stairsDown', duration: T0 + 8, command: steadyCmd(0.8), speed: 0.8 });
  return out;
}

const DIRS: readonly [string, number][] = [['fwd', 0], ['left', 90], ['back', 180], ['right', 270]];
const SHOTS: readonly [string, string][] = [['head', 'head'], ['chest', 'spine_upper'], ['thigh', 'thigh_l'], ['shin', 'shin_l']];
export const ANIM_SPEEDS = [1.0, 2.0, 3.0] as const;

function takeovers(): AnimSpec[] {
  const out: AnimSpec[] = [];
  for (const v of ANIM_SPEEDS) {
    const dur = T0 + 12;
    for (const J of [30, 60, 100, 150]) {
      for (const [dn, deg] of DIRS) {
        out.push({ name: `push-${v.toFixed(1)}-${dn}-${J}`, kind: 'takeover', terrain: 'flat', duration: dur, command: steadyCmd(v), speed: v, disturb: { t: T0 + 3, type: 'push', part: 'pelvis', impulse: J, dirDeg: deg } });
      }
    }
    for (const [label, part] of SHOTS) {
      // a bullet from the front (moving toward -Z relative to the walker), 25 N·s (phase 4 zone impulse)
      out.push({ name: `shot-${v.toFixed(1)}-${label}`, kind: 'takeover', terrain: 'flat', duration: dur, command: steadyCmd(v), speed: v, disturb: { t: T0 + 3, type: 'shot', part, impulse: 25, dirDeg: 180 } });
    }
    out.push({ name: `host-${v.toFixed(1)}`, kind: 'takeover', terrain: 'flat', duration: dur, command: steadyCmd(v), speed: v, disturb: { t: T0 + 3, type: 'host', part: 'pelvis', impulse: 0, dirDeg: 0 } });
    out.push({ name: `wall-${v.toFixed(1)}`, kind: 'takeover', terrain: 'wall', duration: T0 + 8, command: steadyCmd(v), speed: v });
    out.push({ name: `ledge-${v.toFixed(1)}`, kind: 'takeover', terrain: 'ledge', duration: T0 + 8, command: steadyCmd(v), speed: v });
  }
  return out;
}

export const ANIM_SCENARIOS: readonly AnimSpec[] = [...undisturbed(), ...takeovers()];

function terrainFn(name: string, h: (x: number, z: number) => number): Terrain {
  return {
    name, heightAt: h,
    spawnAt(x: number, z: number): Vec3 {
      let m = -Infinity;
      for (const dx of [-0.25, 0, 0.25]) for (const dz of [-0.2, 0, 0.2]) m = Math.max(m, h(x + dx, z + dz));
      return [x, m + 0.002, z];
    },
  };
}

function buildTerrain(world: World, spec: AnimSpec): Terrain {
  switch (spec.terrain) {
    case 'slope': return slopeGround(world, spec.slope ?? 0);
    case 'ledge': return ledgeGround(world, LEDGE_Z, LEDGE_DROP);
    case 'wall': {
      flatGround(world);
      world.addStatic({ name: 'wall', shape: { kind: 'box', halfExtents: [3, 1.5, 0.1] }, position: [0, 1.5, WALL_Z + 0.1], friction: 0.6 });
      return terrainFn('wall', () => 0);
    }
    case 'stairsUp':
    case 'stairsDown': {
      const { rise, run, count, z0 } = STAIR;
      const up = spec.terrain === 'stairsUp';
      flatGround(world);
      const H = rise * count;
      // up: steps rising from z0, then a platform; down: a platform before z0, steps falling to 0
      for (let i = 0; i < count; i++) {
        const h = up ? rise * (i + 1) : H - rise * (i + 1);
        if (h <= 0) continue;
        world.addStatic({ name: `step${i}`, shape: { kind: 'box', halfExtents: [2, h / 2, run / 2] }, position: [0, h / 2, z0 + run * (i + 0.5)], friction: 0.9 });
      }
      const zEnd = z0 + run * count;
      if (up) world.addStatic({ name: 'top', shape: { kind: 'box', halfExtents: [2, H / 2, 10] }, position: [0, H / 2, zEnd + 10], friction: 0.9 });
      else world.addStatic({ name: 'top', shape: { kind: 'box', halfExtents: [2, H / 2, 5] }, position: [0, H / 2, z0 - 5], friction: 0.9 });
      return terrainFn(spec.terrain, (_x, z) => {
        if (up) { if (z < z0) return 0; const i = Math.floor((z - z0) / run); return i >= count ? H : rise * (i + 1); }
        if (z < z0) return H; const i = Math.floor((z - z0) / run); return i >= count ? 0 : H - rise * (i + 1);
      });
    }
    default:
      flatGround(world);
      return terrainFn('flat', () => 0);
  }
}

function spawnZ(spec: AnimSpec): number {
  return spec.terrain === 'stairsDown' ? STAIR.z0 - 1.2 : 0;
}

export type AnimOutcome = 'recovered' | 'cleanFall' | 'failed' | 'none';

export interface AnimRun {
  readonly scenario: string;
  readonly seed: number;
  readonly spine: number;
  readonly kind: AnimSpec['kind'];
  // undisturbed
  readonly slipMean: number;
  readonly slipP95: number;
  readonly slipMax: number;
  readonly footPenMax: number;
  readonly speed: number;
  readonly speedErr: number;
  readonly turnRate: number;
  readonly turnErr: number;
  // all
  readonly takeovers: number;
  readonly takeoverReason: string;
  readonly takeoverPart: string;
  readonly takeoverAt: number;
  /** Largest part position change made by the switch itself (m): states read just before and just after it. */
  readonly switchPosJump: number;
  /** COM velocity change made by the switch itself (m/s): the velocities set at the switch vs the last animated ones,
   *  minus the applied impulse / total mass. */
  readonly switchComJump: number;
  /** Horizontal COM velocity change over the first physical step minus impulse / mass (m/s): the physics response
   *  (ground contacts, a wall), not a discontinuity. */
  readonly switchComStep: number;
  readonly velClamp: number;
  readonly outcome: AnimOutcome;
  readonly fellAt: number;
  readonly fallReason: string;
  readonly balanceSteps: number;
  /** bodyBalanceB movingStart run-out (its runOutEnd event): steps and COM distance (m) from the take-over until the body is
   *  below about 0.9 m/s; NaN when there was no run-out or it did not end. */
  readonly runOutSteps: number;
  readonly runOutDist: number;
  /** Braking impulse (N s) the run-out assist applied (its runOutAssist event; 0 when runOutAssist is 0 or never fired). */
  readonly runOutAssistImpulse: number;
  /** From the take-over until the horizontal COM speed first falls below 0.2 m/s (not fallen): balance steps and COM
   *  distance (m); NaN when it never does. */
  readonly stopSteps: number;
  readonly stopDist: number;
  readonly returned: boolean;
  readonly returnAt: number;
  /** During the blend back and 0.5 s after it: largest pelvis velocity change per step (m/s) and height change (m). */
  readonly returnSpeedJump: number;
  readonly returnHeightJump: number;
  /** The same per-step pelvis velocity change in ordinary animated walking before the disturbance (p95, m/s). */
  readonly baseSpeedJump: number;
  readonly maxPenetration: number;
  readonly maxLimitDeg: number;
  readonly hasNaN: boolean;
  readonly msAnimated: number;
  readonly msPhysical: number;
  readonly hash: string;
  readonly events: string[];
}

function quantile(a: number[], q: number): number {
  if (a.length === 0) return Number.NaN;
  const s = [...a].sort((x, y) => x - y);
  return s[Math.min(s.length - 1, Math.floor(q * (s.length - 1)))]!;
}

/** source: the pose source of the animated mode ('procedural' = the built-in default, 'clip' = createClipGait). */
export async function runAnim(spec: AnimSpec, seed: number, spine = 2, source: 'procedural' | 'clip' = 'procedural'): Promise<AnimRun> {
  const world = await createWorld({ seed });
  const terrain = buildTerrain(world, spec);
  const definition = spine === 4 ? createHumanoid({ spineSegments: 4 }) : undefined;
  const c = spawnOnTerrain(world, terrain, { z: spawnZ(spec), heading: 0, ...(definition ? { definition } : {}) });
  c.behaviours.start(bodyBalanceB);
  const injury = spec.disturb?.type === 'shot' ? new InjuryDirector(c, {}) : null;
  const anim = new AnimatedLocomotion(world, c, source === 'clip' ? { source: createClipGait(c.rig) } : {});
  injury?.setLocomotion(anim);
  const dt = 1 / 60, n = Math.round(spec.duration / dt);
  const rig = c.rig, P = rig.partCount, M = rig.totalMass;
  const st = new Float32Array(P * STATE_STRIDE), prev = new Float32Array(P * STATE_STRIDE), mid = new Float32Array(P * STATE_STRIDE);
  const maxDiff = (a: Float32Array, b: Float32Array): number => { let m = 0; for (let i = 0; i < P; i++) { const o = STATE_STRIDE * i; m = Math.max(m, Math.hypot(a[o]! - b[o]!, a[o + 1]! - b[o + 1]!, a[o + 2]! - b[o + 2]!)); } return m; };
  const cmd = { speed: 0, turn: 0 };
  // seed variation: the disturbance lands at a different gait phase (0 .. 0.7 s later), the speed by up to ±3 %
  let rs = (seed * 2654435761) >>> 0;
  const rnd = (): number => { rs = (Math.imul(rs, 1664525) + 1013904223) >>> 0; return rs / 4294967296; };
  const tOff = 0.7 * rnd(), vScale = 1 + 0.06 * (rnd() - 0.5);
  const dist = spec.disturb;
  const distStep = dist ? Math.round((dist.t + tOff) / dt) : -1;
  const slips: number[] = [];
  let slipMax = 0, footPen = 0;
  let speedSum = 0, speedN = 0, yawAcc = 0, yawPrev = 0, tY0 = 0, tY1 = 0, path = 0, px = 0, pz = 0;
  let takeovers = 0, reason = '', tPart = '', tAt = Number.NaN, velClamp = 0;
  let switchPos = Number.NaN, switchCom = Number.NaN, switchNow = Number.NaN, pendingSwitch = -1;
  const comBefore = [0, 0, 0], impulse: [number, number, number] = [0, 0, 0];
  let fellAt = Number.NaN, fallReason = '', balSteps = 0, returned = false, returnAt = Number.NaN;
  let roAssist = 0;
  let roSteps = Number.NaN, roDist = Number.NaN, stopSteps = Number.NaN, stopDist = Number.NaN;
  const com0 = [Number.NaN, 0, 0];
  const comPos = (s: Float32Array, out: number[]): void => {
    out[0] = 0; out[1] = 0; out[2] = 0;
    for (let q = 0; q < P; q++) { const m = rig.partMass[q]!, o = STATE_STRIDE * q; out[0] += m * s[o]!; out[1] += m * s[o + 1]!; out[2] += m * s[o + 2]!; }
    out[0] /= M; out[1] /= M; out[2] /= M;
  };
  const cp = [0, 0, 0];
  let blendFrom = -1, blendY0 = 0, retSpeedJump = 0, retHeightJump = 0, retUntil = -1;
  const baseJumps: number[] = [];
  let maxPen = 0, maxLim = 0, nan = false, msA = 0, nA = 0, msP = 0, nP = 0;
  const pv = [Number.NaN, Number.NaN, Number.NaN];
  const events: string[] = [];
  let h = 2166136261 >>> 0;
  const mix = (x: number): void => { const q = Math.round(x * 1e5) | 0; h = Math.imul(h ^ (q & 0xffff), 16777619) >>> 0; h = Math.imul(h ^ (q >>> 16), 16777619) >>> 0; };
  const comVel = (s: Float32Array, out: number[]): void => {
    out[0] = 0; out[1] = 0; out[2] = 0;
    for (let i = 0; i < P; i++) { const m = rig.partMass[i]!, o = STATE_STRIDE * i; out[0] += m * s[o + 7]!; out[1] += m * s[o + 8]!; out[2] += m * s[o + 9]!; }
    out[0] /= M; out[1] /= M; out[2] /= M;
  };
  const cv = [0, 0, 0];
  const pel = rig.pelvis * STATE_STRIDE;
  const fshape = rig.def.parts[rig.footL]!.shape;
  const footHX = fshape.kind === 'box' ? fshape.halfExtents[0] : 0.045, footHY = fshape.kind === 'box' ? fshape.halfExtents[1] : 0.03, footHZ = fshape.kind === 'box' ? fshape.halfExtents[2] : 0.13;
  for (let i = 0; i < n; i++) {
    const t = i * dt;
    if (i === Math.round(T0 / dt)) anim.enable();
    spec.command(t, cmd);
    if (spec.terrain === 'wall' && takeovers > 0) { cmd.speed = 0; cmd.turn = 0; } // the host stops walking into the wall
    anim.setCommand(cmd.speed * vScale, cmd.turn);
    const modeBefore = anim.mode;
    if (i === distStep && dist) {
      const a = (dist.dirDeg * Math.PI) / 180;
      // direction in the walker's heading frame (fwd = its facing), to world
      const hd = anim.heading, ch = Math.cos(hd), sh = Math.sin(hd);
      const lx = Math.sin(a), lz = Math.cos(a);
      const d: Vec3 = [ch * lx + sh * lz, 0, -sh * lx + ch * lz];
      world.backend.readStates(c.bodies, st);
      comVel(st, cv); comBefore[0] = cv[0]!; comBefore[1] = cv[1]!; comBefore[2] = cv[2]!;
      impulse[0] = d[0] * dist.impulse; impulse[1] = 0; impulse[2] = d[2] * dist.impulse;
      if (dist.type === 'host') anim.takeOver('host');
      else if (dist.type === 'push') c.applyImpulse(dist.part, impulse);
      else {
        const pi = rig.partIndex(dist.part), o = STATE_STRIDE * pi;
        const point: Vec3 = [st[o]! - 0.1 * d[0], st[o + 1]!, st[o + 2]! - 0.1 * d[2]];
        injury!.applyHit({ part: dist.part, point, direction: d, impulse: dist.impulse, kind: 'bullet' });
      }
      if (modeBefore !== anim.mode && anim.mode === 'physical') {
        pendingSwitch = i;
        world.backend.readStates(c.bodies, mid);
        switchPos = maxDiff(st, mid);
        comVel(mid, cv);
        switchNow = Math.hypot(cv[0]! - comBefore[0]! - impulse[0] / M, cv[1]! - comBefore[1]! - impulse[1] / M, cv[2]! - comBefore[2]! - impulse[2] / M);
      }
    }
    world.backend.readStates(c.bodies, prev);
    const wasAnimated = anim.mode === 'animated' || anim.mode === 'blending';
    world.step();
    injury?.update();
    world.backend.readStates(c.bodies, mid);
    const before: string = anim.mode;
    anim.update();
    world.backend.readStates(c.bodies, st);
    const after: string = anim.mode;
    if (before !== 'physical' && after === 'physical' && !(switchPos === switchPos)) {
      // a switch inside update (contact, wall, ledge, ...): continuity against the last animated step, checked after the next
      switchPos = maxDiff(mid, st);
      comVel(mid, cv); comBefore[0] = cv[0]!; comBefore[1] = cv[1]!; comBefore[2] = cv[2]!;
      { const a = [0, 0, 0]; comVel(st, a); switchNow = Math.hypot(a[0]! - cv[0]!, a[1]! - cv[1]!, a[2]! - cv[2]!); }
      impulse[0] = 0; impulse[1] = 0; impulse[2] = 0;
      pendingSwitch = i + 1;
    }
    const ms = world.timings.total;
    if (wasAnimated && after !== 'physical') { msA += ms; nA++; } else if (!wasAnimated) { msP += ms; nP++; }
    for (const e of anim.events) {
      events.push(`${t.toFixed(2)} ${e.type}${'reason' in e ? ` ${e.reason}` : ''}${'part' in e ? ` ${e.part}` : ''}`);
      onEvent(e, i);
    }
    for (const e of c.behaviours.events) {
      if (e.behaviour !== bodyBalanceB.id) continue;
      if (e.type === 'step') balSteps++;
      else if (e.type === 'runOutEnd' && !(roSteps === roSteps)) { roSteps = Number(e.data?.steps); roDist = Number(e.data?.distance); }
      else if (e.type === 'runOutAssist') roAssist += Number(e.data?.impulse);
    }
    // run-out / stopping distance from the take-over
    if (takeovers > 0 && !(stopDist === stopDist) && !(fellAt === fellAt)) {
      comPos(st, cp);
      if (!(com0[0] === com0[0])) { com0[0] = cp[0]!; com0[2] = cp[2]!; }
      comVel(st, cv);
      if (Math.hypot(cv[0]!, cv[2]!) < 0.2 && anim.mode === 'physical') { stopDist = Math.hypot(cp[0]! - com0[0]!, cp[2]! - com0[2]!); stopSteps = balSteps; }
    }
    // switch continuity: the step in which the body became physical
    if (pendingSwitch >= 0 && pendingSwitch <= i) {
      // horizontal COM velocity after the first physical step vs the last animated one, minus the applied impulse / mass
      comVel(mid, cv);
      const J = impulse;
      switchCom = Math.hypot(cv[0]! - comBefore[0]! - J[0] / M, cv[2]! - comBefore[2]! - J[2] / M);
      pendingSwitch = -1;
    }
    // pelvis kinematics
    const vx = (st[pel]! - prev[pel]!) / dt, vy = (st[pel + 1]! - prev[pel + 1]!) / dt, vz = (st[pel + 2]! - prev[pel + 2]!) / dt;
    if (pv[0] === pv[0]) {
      const jump = Math.hypot(vx - pv[0]!, vy - pv[1]!, vz - pv[2]!);
      if (anim.mode === 'animated' && takeovers === 0 && t > T0 + 1.5) baseJumps.push(jump);
      if (blendFrom >= 0 && i <= retUntil && anim.mode !== 'physical' && anim.mode !== 'fallen') { retSpeedJump = Math.max(retSpeedJump, jump); retHeightJump = Math.max(retHeightJump, Math.abs(st[pel + 1]! - blendY0)); }
    }
    pv[0] = vx; pv[1] = vy; pv[2] = vz;
    // diagnostics
    const d = c.diagnostics();
    if (d.maxPenetration > maxPen) maxPen = d.maxPenetration;
    if (process.env.ANIM_PEN && d.maxPenetration > 0.02) {
      const cs = world.backend.contacts;
      for (let q = 0; q < cs.count; q++) {
        const sep = cs.separation![q]!;
        if (sep > -0.02) continue;
        const pa = c.bodies.indexOf(cs.bodyA[q]!), pb = c.bodies.indexOf(cs.bodyB[q]!);
        if ((pa < 0) === (pb < 0)) continue;
        console.log('pen', t.toFixed(2), anim.mode, 'sole', Array.from(anim.solver.sole).map((x) => x.toFixed(3)).join(','), 'g', Array.from(anim.solver.ground).map((x) => x.toFixed(3)).join(','), 'pl', anim.solver.planted.join(','), 'fq', Array.from(anim.solver.footQ).slice(0, 4).map((x) => x.toFixed(3)).join(','), rig.partNames[pa >= 0 ? pa : pb], sep.toFixed(3), 'pt', cs.data[9 * q]!.toFixed(2), cs.data[9 * q + 1]!.toFixed(3), cs.data[9 * q + 2]!.toFixed(3), 'n', cs.data[9 * q + 3]!.toFixed(2), cs.data[9 * q + 4]!.toFixed(2), cs.data[9 * q + 5]!.toFixed(2));
      }
    }
    if (d.maxLimitViolationDeg > maxLim) maxLim = d.maxLimitViolationDeg;
    if (d.hasNaN) nan = true;
    for (let q = 0; q < 7; q++) mix(st[pel + q]!);
    // undisturbed metrics (animated mode only)
    const s = c.sensors;
    if (anim.mode === 'animated' && t > T0 + 1) {
      for (let k = 0; k < 2; k++) {
        const f = k === 0 ? s.footL : s.footR, b = (k === 0 ? rig.footL : rig.footR) * STATE_STRIDE, cr = f.corners;
        if (!cr) continue;
        let lo = 0;
        for (let q = 0; q < 4; q++) {
          if (cr[3 * q + 1]! < cr[3 * lo + 1]!) lo = q;
        }
        if (f.contact && f.load > 0.5) {
          const ss = s.states;
          const rx = cr[3 * lo]! - ss[b]!, ry = cr[3 * lo + 1]! - ss[b + 1]!, rz = cr[3 * lo + 2]! - ss[b + 2]!;
          const wx = ss[b + 10]!, wy = ss[b + 11]!, wz = ss[b + 12]!;
          const v = Math.hypot(ss[b + 7]! + wy * rz - wz * ry, ss[b + 9]! + wx * ry - wy * rx);
          slips.push(v); if (v > slipMax) slipMax = v;
        }
      }
    }
    // foot penetration from the current physics states (corners of the foot boxes vs the terrain, 5 mm inside the sole
    // so a corner exactly over a riser is not counted as inside the upper step)
    if (anim.mode === 'animated' && t > T0 + 1) {
      for (const fi of [rig.footL, rig.footR]) {
        const o = STATE_STRIDE * fi;
        for (let q = 0; q < 4; q++) {
          const lx = (q & 1 ? -1 : 1) * (footHX - 0.005), lz = (q & 2 ? -1 : 1) * (footHZ - 0.005);
          const x = st[o + 3]!, y = st[o + 4]!, z = st[o + 5]!, w = st[o + 6]!;
          const vx0 = lx, vy0 = -footHY, vz0 = lz;
          const tx = 2 * (y * vz0 - z * vy0), ty = 2 * (z * vx0 - x * vz0), tz = 2 * (x * vy0 - y * vx0);
          const cx = st[o]! + vx0 + w * tx + (y * tz - z * ty), cy = st[o + 1]! + vy0 + w * ty + (z * tx - x * tz), cz = st[o + 2]! + vz0 + w * tz + (x * ty - y * tx);
          const pen = terrain.heightAt(cx, cz) - cy;
          if (pen > footPen) footPen = pen;
          if (process.env.ANIM_PEN && pen > 0.02) console.log('fpen', t.toFixed(2), fi, q, cx.toFixed(3), cy.toFixed(3), cz.toFixed(3), 'pl', anim.solver.planted.join(','), 'sole', Array.from(anim.solver.sole).map((v) => v.toFixed(3)).join(','));
        }
      }
    }
    if (spec.steady && anim.mode === 'animated' && t >= spec.steady[0] && t < spec.steady[1]) {
      if (speedN === 0) { tY0 = t; px = st[pel]!; pz = st[pel + 2]!; yawPrev = anim.heading; }
      path += Math.hypot(st[pel]! - px, st[pel + 2]! - pz); px = st[pel]!; pz = st[pel + 2]!;
      { let d = anim.heading - yawPrev; d -= 2 * Math.PI * Math.round(d / (2 * Math.PI)); if (speedN > 0) yawAcc += d; } yawPrev = anim.heading;
      speedN++; tY1 = t; speedSum = path;
    }
  }
  function onEvent(e: AnimEvent, i: number): void {
    const t = i * dt;
    if (e.type === 'takeover') {
      takeovers++;
      if (takeovers === 1) {
        reason = e.reason; tPart = e.part; tAt = t; velClamp = e.velClamp;
        if (pendingSwitch < 0 && i !== distStep) { pendingSwitch = i + 1; comVel(st, cv); comBefore[0] = cv[0]!; comBefore[1] = cv[1]!; comBefore[2] = cv[2]!; impulse[0] = 0; impulse[1] = 0; impulse[2] = 0; }
      }
    } else if (e.type === 'fallen') { if (!(fellAt === fellAt)) { fellAt = t; fallReason = e.reason; } }
    else if (e.type === 'blendStart' && takeovers > 0 && !returned) { blendFrom = i; blendY0 = st[pel + 1]!; retUntil = i + Math.round((anim.params.returnBlend + 0.5) / dt); }
    else if (e.type === 'animated' && takeovers > 0 && !returned) { returned = true; returnAt = t; }
  }
  const unclean = maxPen > 0.05 || nan || maxLim > 10;
  let outcome: AnimOutcome = 'none';
  if (takeovers > 0) {
    if (fellAt === fellAt) outcome = unclean ? 'failed' : 'cleanFall';
    else if (returned || anim.mode === 'physical') outcome = unclean ? 'failed' : 'recovered';
    else outcome = 'failed';
  }
  const dur = tY1 - tY0;
  const speed = speedN > 1 && dur > 0 ? speedSum / dur : Number.NaN;
  const turnRate = speedN > 1 && dur > 0 ? yawAcc / dur : Number.NaN;
  const want = (spec.speed ?? 0) * vScale;
  anim.dispose();
  world.dispose();
  return {
    scenario: spec.name, seed, spine, kind: spec.kind,
    slipMean: slips.length ? slips.reduce((a, b) => a + b, 0) / slips.length : Number.NaN, slipP95: quantile(slips, 0.95), slipMax,
    footPenMax: footPen, speed, speedErr: Math.abs(speed - want), turnRate, turnErr: spec.turn !== undefined && turnRate === turnRate ? Math.abs(turnRate - spec.turn) : Number.NaN,
    takeovers, takeoverReason: reason, takeoverPart: tPart, takeoverAt: tAt, switchPosJump: switchPos, switchComJump: switchNow, switchComStep: switchCom, velClamp,
    outcome, fellAt, fallReason, balanceSteps: balSteps, runOutSteps: roSteps, runOutDist: roDist, runOutAssistImpulse: roAssist, stopSteps, stopDist, returned, returnAt, returnSpeedJump: returned ? retSpeedJump : Number.NaN,
    returnHeightJump: returned ? retHeightJump : Number.NaN, baseSpeedJump: quantile(baseJumps, 0.95),
    maxPenetration: maxPen, maxLimitDeg: maxLim, hasNaN: nan, msAnimated: nA ? msA / nA : Number.NaN, msPhysical: nP ? msP / nP : Number.NaN,
    hash: h.toString(16).padStart(8, '0'), events,
  };
}
