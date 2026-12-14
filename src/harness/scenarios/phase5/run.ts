/**
 * Phase 5 (get-up) runs. Each run is a real fall followed by a get-up, no staged poses: the character stands under
 * bodyBalanceB, falls (a push, a collapse, a knockout, on flat ground or a slope), bodyFall brings it to rest, and a
 * GetUpHost starts bodyGetUp at the fall's atRest (and again after every failed or interrupted attempt). After a hand-over
 * the balancer must hold for HOLD s and survive a light push (LIGHT_PUSH N·s from the front, PUSH_AFTER s after the
 * hand-over).
 *
 * Kinds:
 *   getUp      judged on standing up: hand-over, then HOLD s without balanceLost, light push included
 *   refuse     the character must stay down (unconscious all along, or a disabled leg): judged on never acting
 *   interrupt  a shove (INTERRUPT_PUSH N·s) 1 s into the first get-up attempt: judged on getUpInterrupted and bodyFall
 *              running again
 * Measured per run: the furthest stage of the prone plan reached, the pose class at the first get-up start, time from the
 * first get-up action to the hand-over, peak head speed while getting up, deepest part origin below the ground, peak joint
 * limit violation, and an FNV-1a hash of the final body states (determinism).
 */
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { startFall } from '../../../behaviours/library/falls/index.js';
import { GetUpHost, getUpImpl, type GetUpParams } from '../../../behaviours/library/getup/index.js';
import { STATE_STRIDE, type Vec3 } from '../../../core/types.js';
import { createWorld } from '../../../world/index.js';
import { flatTerrain, slopeGround, type Terrain } from '../terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';
import type { World } from '../../../world/types.js';
import { PRONE_PLAN, ROLL_PLAN, SEATED_PLAN, SIDE_PLAN, type StageSpec } from '../../../behaviours/library/getup/plans.js';

/**
 * Tuning sweeps under Node: P5_PATCH='{"kneelUp":{"minTime":3,"pose":{"hip_l":[0,10]}}}' merges into the named stages of
 * the get-up plans (pose merged joint-wise) before any run; workers inherit the environment. No effect elsewhere.
 */
function applyPatch(): void {
  const env = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env?.P5_PATCH;
  if (!env) return;
  const patch = JSON.parse(env) as Record<string, Record<string, unknown>>;
  for (const st of new Set<StageSpec>([...PRONE_PLAN, ...ROLL_PLAN, ...SIDE_PLAN, ...SEATED_PLAN])) {
    const p = patch[st.name];
    if (!p) continue;
    const m = st as unknown as Record<string, unknown>;
    for (const [k, v] of Object.entries(p)) m[k] = k === 'pose' ? { ...(m.pose as object), ...(v as object) } : v;
  }
}
applyPatch();

export const PHASE5_SEEDS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10] as const;
export const DURATION = 60;
export const PUSH_TIME = 1;
export const PUSH_IMPULSE = 150;
export const HOLD = 3;
export const PUSH_AFTER = 1.5;
export const LIGHT_PUSH = 30;
export const INTERRUPT_PUSH = 150;
export const WAKE_TIME = 10;
const DEG = Math.PI / 180;

export type Phase5Kind = 'getUp' | 'refuse' | 'interrupt';

export interface Phase5Scenario {
  readonly name: string;
  readonly family: string;
  readonly kind: Phase5Kind;
  readonly description: string;
  /** Push direction in the character's frame (deg, 0 = forward, 90 = toward its left); undefined = no push. */
  readonly pushDir?: number;
  /** Start bodyFall directly at PUSH_TIME (collapse, knockout). */
  readonly direct?: boolean;
  readonly slope?: number;
  readonly heading?: number;
  /** Unconscious from PUSH_TIME until this time (Infinity = never wakes). */
  readonly wakeAt?: number;
  readonly getUp?: Partial<GetUpParams>;
}

const DIRS = [0, 45, 90, 135, 180, 225, 270, 315] as const;

export const PHASE5_SCENARIOS: readonly Phase5Scenario[] = [
  ...DIRS.map((d): Phase5Scenario => ({ name: `push150/${d}`, family: 'push150', kind: 'getUp', pushDir: d, description: `150 N·s at the upper spine from ${d} deg, flat ground.` })),
  { name: 'collapse/standing', family: 'collapse', kind: 'getUp', direct: true, description: 'Collapse from quiet standing (bodyFall started directly).' },
  { name: 'slope/down-forward', family: 'slope', kind: 'getUp', slope: 15, heading: Math.PI, pushDir: 0, description: '15 deg slope facing downhill, 150 N·s forward.' },
  { name: 'slope/up-backward', family: 'slope', kind: 'getUp', slope: 15, heading: 0, pushDir: 180, description: '15 deg slope facing uphill, 150 N·s backward.' },
  { name: 'knockout/wake', family: 'knockout', kind: 'getUp', direct: true, wakeAt: WAKE_TIME, description: `Knocked out standing (consciousness 0), wakes at ${WAKE_TIME} s.` },
  { name: 'refuse/unconscious', family: 'refuse', kind: 'refuse', direct: true, wakeAt: Number.POSITIVE_INFINITY, description: 'Knocked out standing, never wakes: must stay down.' },
  { name: 'refuse/legDisabled', family: 'refuse', kind: 'refuse', pushDir: 0, getUp: { capLegL: 0.3 }, description: 'Push forward with the left leg at capability 0.3: must stay down.' },
  { name: 'interrupt/shove', family: 'interrupt', kind: 'interrupt', pushDir: 0, description: `Push forward; a ${INTERRUPT_PUSH} N·s shove 1 s into the first get-up attempt.` },
];

export interface Phase5Analysis {
  readonly fell: boolean;
  readonly acted: boolean;
  readonly startPose: string;
  readonly attempts: number;
  readonly handovers: number;
  readonly interrupted: number;
  readonly failed: number;
  readonly refused: string;
  /** Furthest prone-plan stage index reached (-1 none) and its name. */
  readonly furthest: number;
  readonly furthestName: string;
  /** Seconds from the first get-up action to the hand-over (NaN without). */
  readonly timeToStand: number;
  /** Hand-over, then HOLD s without balanceLost (light push included). */
  readonly stood: boolean;
  readonly peakHeadSpeed: number;
  readonly penetration: number;
  readonly limitViolationDeg: number;
  readonly fallRestarted: boolean;
  readonly hash: string;
  readonly events: readonly string[];
}

function fnv(h: number, x: number): number {
  const b = new Float32Array([x]);
  const u = new Uint8Array(b.buffer);
  for (let i = 0; i < 4; i++) { h ^= u[i]!; h = Math.imul(h, 16777619) >>> 0; }
  return h;
}

function dirVector(degrees: number, heading: number): Vec3 {
  const a = degrees * DEG + heading;
  return [Math.sin(a), 0, Math.cos(a)];
}

/** Run one scenario/seed; returns the analysis. */
export async function runPhase5(s: Phase5Scenario, seed: number): Promise<Phase5Analysis> {
  const world: World = await createWorld({ seed });
  try {
    return runIn(world, s);
  } finally {
    world.dispose();
  }
}

function runIn(world: World, s: Phase5Scenario): Phase5Analysis {
  const terrain: Terrain = s.slope ? slopeGround(world, s.slope) : flatTerrain(world);
  const heading = s.heading ?? 0;
  const c = spawnOnTerrain(world, terrain, { heading });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  const rig = c.rig, P = rig.partNames.length;
  const head = rig.partNames.indexOf('head');
  const unconscious = (t: number): boolean => s.wakeAt !== undefined && t >= PUSH_TIME && t < s.wakeAt;
  let simT = 0;
  const host = new GetUpHost(c, {
    params: s.getUp ?? {},
    condition: () => ({ consciousness: unconscious(simT) ? 0 : 1 }),
  });
  const N = Math.round(DURATION * 60);
  let fell = false, acted = false, startPose = '', furthest = -1, furthestName = '', refused = '';
  let actTime = Number.NaN, handoverT = Number.NaN, stood = false, lostAfter = false, peakHead = 0, pen = 0, lim = 0;
  let interruptAt = Number.NaN, fallRestarted = false, firstGetUpStart = Number.NaN;
  const events: string[] = [];
  for (let i = 0; i < N; i++) {
    simT = i / 60;
    if (i === Math.round(PUSH_TIME * 60)) {
      if (s.direct) {
        fell = true;
        startFall(c, { start: 'direct', ...(s.wakeAt !== undefined ? { consciousness: 0 } : {}) });
      } else if (s.pushDir !== undefined) {
        const d = dirVector(s.pushDir, heading);
        c.applyImpulse('spine_upper', [d[0] * PUSH_IMPULSE, 0, d[2] * PUSH_IMPULSE]);
      }
    }
    // wake: the fall layer learns the new consciousness (the injury director's live update)
    if (s.wakeAt !== undefined && Number.isFinite(s.wakeAt) && i === Math.round(s.wakeAt * 60)) {
      for (const l of c.behaviours.layers) if (l.behaviour === 'bodyFall' && l.status === 'running') l.setParams?.({ consciousness: 1 } as never);
    }
    if (s.kind === 'interrupt' && Number.isFinite(firstGetUpStart) && Number.isNaN(interruptAt) && simT >= firstGetUpStart + 1) {
      interruptAt = simT;
      c.applyImpulse('spine_upper', [0, 0, -INTERRUPT_PUSH]);
    }
    if (Number.isFinite(handoverT) && Math.abs(simT - (handoverT + PUSH_AFTER)) < 0.5 / 60) {
      const d = dirVector(180, heading);
      c.applyImpulse('spine_upper', [d[0] * LIGHT_PUSH, 0, d[2] * LIGHT_PUSH]);
    }
    world.step();
    const ev = c.behaviours.events;
    for (let k = 0; k < ev.length; k++) {
      const e = ev[k]!;
      if (e.type === 'balanceLost' && !fell) { fell = true; startFall(c); }
      else if (e.type === 'balanceLost' && Number.isFinite(handoverT) && simT < handoverT + HOLD) lostAfter = true;
      if (e.type === 'getUpStart' && !startPose) startPose = String((e.data as { pose?: string } | undefined)?.pose ?? '');
      if (e.type === 'getUp') {
        const d = e.data as { plan: string; index: number; stage: string };
        if (!acted) { acted = true; actTime = simT; firstGetUpStart = simT; }
        if (d.plan === 'prone' && d.index > furthest) { furthest = d.index; furthestName = d.stage; }
      }
      if (e.type === 'getUpRefused') refused = String((e.data as { reason?: string } | undefined)?.reason ?? '');
      if (e.type === 'getUpHandover' && Number.isNaN(handoverT)) handoverT = simT;
      if (/^getUp(Start|StageFailed|Interrupted|Failed|Handover|Refused)$/.test(e.type) || e.type === 'atRest') {
        if (events.length < 60) events.push(`${simT.toFixed(2)} ${e.type}${e.type === 'getUpStageFailed' ? ':' + String((e.data as { stage?: string }).stage) + '/' + String((e.data as { reason?: string }).reason) : ''}${e.type === 'getUpStart' ? ':' + String((e.data as { pose?: string }).pose) + '/' + String((e.data as { plan?: string }).plan) : ''}`);
      }
    }
    host.update();
    if (s.kind === 'interrupt' && Number.isFinite(interruptAt) && simT > interruptAt && host.state === 'falling') {
      if (c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running')) fallRestarted = true;
    }
    // measures while a get-up acts
    if (acted && Number.isNaN(handoverT)) {
      const st = c.sensors.states;
      const hs = Math.hypot(st[head * STATE_STRIDE + 7]!, st[head * STATE_STRIDE + 8]!, st[head * STATE_STRIDE + 9]!);
      if (getUpImpl(host.getUp)?.debug.mode === 1 && hs > peakHead) peakHead = hs;
    }
    if (i % 6 === 0) {
      const st = c.sensors.states;
      for (let p = 0; p < P; p++) {
        const o = p * STATE_STRIDE;
        const d = st[o + 1]! - terrain.heightAt(st[o]!, st[o + 2]!);
        if (-d > pen) pen = -d;
      }
      const dg = c.diagnostics();
      if (dg.maxLimitViolationDeg > lim) lim = dg.maxLimitViolationDeg;
    }
    if (Number.isFinite(handoverT) && simT >= handoverT + HOLD + 0.1) { stood = !lostAfter; break; }
    if (s.kind === 'interrupt' && fallRestarted && simT > interruptAt + 1) break;
  }
  let h = 2166136261;
  const st = c.sensors.states;
  for (let k = 0; k < st.length; k++) h = fnv(h, st[k]!);
  return {
    fell, acted, startPose, attempts: host.counts.started, handovers: host.counts.handovers, interrupted: host.counts.interrupted,
    failed: host.counts.failed, refused, furthest, furthestName, timeToStand: Number.isFinite(handoverT) ? handoverT - actTime : Number.NaN,
    stood, peakHeadSpeed: peakHead, penetration: pen, limitViolationDeg: lim, fallRestarted, hash: h.toString(16), events,
  };
}
