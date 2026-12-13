/**
 * Bottom-up stage trials for bodyBalance (used by scripts/balance-report.ts):
 *  S1 swing tracking with the pelvis pinned, S2 single-leg stance, S3 voluntary steps.
 * Steps are measured from the raw foot contact (`touching`), like the phase-2 judge: a step is
 * a span of >= 3 frames without real contact.
 */
import { createWorld } from '../../../src/world/index.js';
import { BALANCE_TUNING, requestVoluntaryStep, resetBalanceTuning } from '../../../src/behaviours/library/balance/internal.js';
import { STATE_STRIDE } from '../../../src/core/types.js';
import { capturingBalance } from './run.js';

export interface StepCase { readonly side: 0 | 1; readonly lat: number; readonly lon: number; readonly T: number; readonly label: string }

async function standingWorld(seed = 1) {
  const w = await createWorld({ seed });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, -0.5, 0], friction: 0.9 });
  const ch = w.spawnCharacter({ position: [0, 0, 0] });
  const cap = capturingBalance();
  ch.behaviours.start(cap.def);
  return { w, ch, cap };
}

const footOf = (ch: Awaited<ReturnType<typeof standingWorld>>['ch'], f: number) => (f === 0 ? ch.sensors.footL : ch.sensors.footR);

export interface S1Result {
  readonly label: string;
  /** RMS 3-D error between the sole and the swing reference during the swing (m). */
  readonly rms: number;
  /** Distance of the sole from the target at touchdown (m). */
  readonly arrival: number;
  /** Touchdown time minus planned end of the swing (s). */
  readonly lateness: number;
  readonly peakClearance: number;
  /** Deepest the sole went below the ground during the swing (m, >= 0). */
  readonly groundOvershoot: number;
  /** The target lies within the pinned leg's reach (stance at standing height). */
  readonly reachable: boolean;
}

/** S1: pelvis pinned (at standing height), forced swing without weight shift. */
export async function runS1(c: StepCase): Promise<S1Result> {
  resetBalanceTuning();
  requestVoluntaryStep({ side: c.side, lat: c.lat, lon: c.lon, duration: c.T, at: 0.6, noShift: true });
  const { w, ch, cap } = await standingWorld();
  let err2 = 0, n = 0, peak = 0, lifted = -1, landed = -1, arrival = NaN, under = 0, planned = NaN;
  let tgt: [number, number] | null = null;
  for (let k = 0; k < 120; k++) {
    if (k === 30) ch.setPinned('pelvis', true);
    w.step();
    const d = cap.get()!.debug;
    const f = footOf(ch, c.side);
    if (d.mode === 1 && d.swingPhase > 0 && landed < 0) {
      if (lifted < 0) { lifted = w.time; planned = c.T; }
      const ex = f.position[0]! - d.swingRef[0]!, ey = f.position[1]! - d.swingRef[1]!, ez = f.position[2]! - d.swingRef[2]!;
      err2 += ex * ex + ey * ey + ez * ez; n++;
      peak = Math.max(peak, f.clearance);
      if (f.touching) under = Math.max(under, -f.clearance);
      tgt = [d.swingTarget[0]!, d.swingTarget[2]!];
    } else if (lifted >= 0 && landed < 0) {
      landed = w.time;
      if (tgt) arrival = Math.hypot(f.position[0]! - tgt[0], f.position[2]! - tgt[1]);
    }
  }
  w.dispose();
  resetBalanceTuning();
  // leg reach with the pelvis at standing height: hip-to-target horizontal offset vs leg length
  const reachable = Math.hypot(c.lat - 0.09, c.lon) <= 0.3;
  return { label: c.label, rms: Math.sqrt(err2 / Math.max(1, n)), arrival, lateness: landed - lifted - planned, peakClearance: peak, groundOvershoot: Math.max(0, under), reachable };
}

export interface S2Result {
  readonly side: string;
  /** Time the foot stayed off the ground (s) and its clearance while held (m). */
  readonly airTime: number;
  readonly holdClearanceMin: number;
  /** Pelvis drop during the hold relative to standing before the lift (m). */
  readonly pelvisDrop: number;
  /** Smallest distance of the COM ground projection inside the stance sole while lifted (m; < 0 = outside). */
  readonly comInSoleMin: number;
  /** Stance foot slide while lifted (m). */
  readonly stanceSlide: number;
  readonly lost: string;
}

/** Signed distance of (x, z) inside the sole quad given by `corners` (12 floats, any winding). */
function insideQuad(corners: Float64Array, x: number, z: number): number {
  let area = 0;
  for (let i = 0; i < 4; i++) { const j = (i + 1) % 4; area += corners[3 * i]! * corners[3 * j + 2]! - corners[3 * j]! * corners[3 * i + 2]!; }
  const s = area >= 0 ? 1 : -1;
  let m = Infinity;
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    const ax = corners[3 * i]!, az = corners[3 * i + 2]!, ex = corners[3 * j]! - ax, ez = corners[3 * j + 2]! - az;
    const len = Math.hypot(ex, ez) || 1;
    m = Math.min(m, (s * (ex * (z - az) - ez * (x - ax))) / len);
  }
  return m;
}

/** S2: lift one foot ~8 cm (stepHeight) in place and hold it for `hold` seconds. */
export async function runS2(side: 0 | 1, hold = 1.5): Promise<S2Result> {
  resetBalanceTuning();
  requestVoluntaryStep({ side, lat: 0.176, lon: 0, duration: 0.4, at: 0.8, hold });
  const { w, ch, cap } = await standingWorld();
  const pelvis = ch.rig.pelvis;
  let pelvis0 = NaN, pelvisMin = Infinity, comIn = Infinity, holdClear = Infinity, air = 0, lost = '', slide = 0;
  let sup: [number, number] | null = null;
  for (let k = 0; k < Math.round((1.6 + hold) * 60); k++) {
    w.step();
    for (const e of ch.behaviours.events) if (e.behaviour === 'bodyBalance' && e.type === 'balanceLost') lost = String(e.data?.reason);
    const py = ch.sensors.states[pelvis * STATE_STRIDE + 1]!;
    if (w.time > 0.6 && w.time < 0.8) pelvis0 = Number.isNaN(pelvis0) ? py : Math.max(pelvis0, py);
    const f = footOf(ch, side), st = footOf(ch, 1 - side);
    const d = cap.get()!.debug;
    if (!f.touching && w.time > 0.8) {
      air += 1 / 60;
      if (d.mode === 1 && BALANCE_TUNING.liftHold > 0) {
        pelvisMin = Math.min(pelvisMin, py);
        if (f.clearance > 0.02) holdClear = Math.min(holdClear, f.clearance);
        if (st.corners) comIn = Math.min(comIn, insideQuad(st.corners, ch.sensors.com[0]!, ch.sensors.com[2]!));
        if (!sup) sup = [st.position[0]!, st.position[2]!];
        slide = Math.max(slide, Math.hypot(st.position[0]! - sup![0], st.position[2]! - sup![1]));
      }
    }
  }
  w.dispose();
  resetBalanceTuning();
  return { side: side === 0 ? 'l' : 'r', airTime: air, holdClearanceMin: holdClear, pelvisDrop: pelvis0 - pelvisMin, comInSoleMin: comIn, stanceSlide: slide, lost };
}

export interface S3Result {
  readonly label: string;
  /** Raw-contact steps of the stepping foot: swing (air) time and length. */
  readonly steps: { foot: string; air: number; length: number }[];
  /** Landing error of the first real step vs its 'step' event target (m). */
  readonly landingError: number;
  readonly peakClearance: number;
  /** Support-foot slide during the swing (m). */
  readonly supportSlide: number;
  readonly stepEvents: number;
  readonly footDownEvents: number;
  /** Real lifts of the stepping foot without a 'step' event (within 3 frames). */
  readonly unreported: number;
  /** Ends upright and still (COM speed < 0.05 m/s) without balanceLost. */
  readonly balanced: boolean;
  readonly lost: string;
}

/** S3: one voluntary step from quiet standing (no push); the foot stays where it lands. */
export async function runS3(c: StepCase): Promise<S3Result> {
  resetBalanceTuning();
  requestVoluntaryStep({ side: c.side, lat: c.lat, lon: c.lon, duration: c.T, at: 0.8, stay: true });
  const { w, ch } = await standingWorld();
  const air = [0, 0], liftPos: [number, number][] = [[0, 0], [0, 0]], liftFrame = [0, 0];
  const steps: { foot: string; air: number; length: number; x: number; z: number; liftFrame: number }[] = [];
  const evs: { frame: number; type: string; foot?: string; x?: number; z?: number }[] = [];
  let peak = 0, slide = 0, lost = '';
  let sup: [number, number] | null = null;
  let frame = 0;
  for (; frame < 240; frame++) {
    w.step();
    for (const e of ch.behaviours.events) {
      if (e.behaviour !== 'bodyBalance') continue;
      const dd = e.data as Record<string, number | string> | undefined;
      evs.push({ frame, type: e.type, foot: dd?.foot as string | undefined, x: dd?.x as number | undefined, z: dd?.z as number | undefined });
      if (e.type === 'balanceLost') lost = String(dd?.reason);
    }
    for (let f = 0; f < 2; f++) {
      const s = footOf(ch, f);
      if (!s.touching) {
        if (air[f] === 0) { liftPos[f] = [s.position[0]!, s.position[2]!]; liftFrame[f] = frame; }
        air[f] = air[f]! + 1;
        if (f === c.side) peak = Math.max(peak, s.clearance);
      } else {
        if (air[f]! >= 3) steps.push({ foot: 'lr'[f]!, air: air[f]! / 60, length: Math.hypot(s.position[0]! - liftPos[f]![0], s.position[2]! - liftPos[f]![1]), x: s.position[0]!, z: s.position[2]!, liftFrame: liftFrame[f]! });
        air[f] = 0;
      }
    }
    const st = footOf(ch, 1 - c.side);
    if (air[c.side]! > 0) {
      if (!sup) sup = [st.position[0]!, st.position[2]!];
      slide = Math.max(slide, Math.hypot(st.position[0]! - sup![0], st.position[2]! - sup![1]));
    }
  }
  const speed = Math.hypot(ch.sensors.comVel[0]!, ch.sensors.comVel[2]!);
  w.dispose();
  resetBalanceTuning();
  const stepEv = evs.filter((e) => e.type === 'step');
  const mine = steps.filter((s) => s.foot === 'lr'[c.side]);
  const first = mine[0];
  const ev = first ? stepEv.find((e) => e.foot === first.foot && first.liftFrame >= e.frame - 3 && first.liftFrame <= e.frame + 24) : undefined;
  const landingError = first && ev && ev.x !== undefined && ev.z !== undefined ? Math.hypot(first.x - ev.x, first.z - ev.z) : NaN;
  const unreported = steps.filter((s) => !stepEv.some((e) => e.foot === s.foot && s.liftFrame >= e.frame - 3 && s.liftFrame <= e.frame + 24)).length;
  return {
    label: c.label,
    steps: steps.map((s) => ({ foot: s.foot, air: s.air, length: s.length })),
    landingError, peakClearance: peak, supportSlide: slide,
    stepEvents: stepEv.length, footDownEvents: evs.filter((e) => e.type === 'footDown').length, unreported,
    balanced: !lost && speed < 0.05, lost,
  };
}

/** S1 trajectories: 8 directions, 0.2–0.6 m from the swing foot, 0.3–0.45 s. Right foot (lat measured from the left foot). */
export const S1_CASES: StepCase[] = [
  { side: 1, lat: 0.18, lon: 0.25, T: 0.35, label: 'fwd 0.25' },
  { side: 1, lat: 0.18, lon: -0.2, T: 0.35, label: 'back 0.2' },
  { side: 1, lat: 0.38, lon: 0, T: 0.35, label: 'out 0.2' },
  { side: 1, lat: 0.3, lon: 0.2, T: 0.4, label: 'out-fwd 0.23' },
  { side: 1, lat: 0.3, lon: -0.2, T: 0.4, label: 'out-back 0.23' },
  { side: 1, lat: 0.1, lon: 0.25, T: 0.4, label: 'in-fwd 0.26' },
  { side: 1, lat: 0.1, lon: -0.2, T: 0.4, label: 'in-back 0.21' },
  { side: 1, lat: 0.18, lon: 0.45, T: 0.45, label: 'fwd 0.45 (beyond pinned reach)' },
  { side: 1, lat: 0.6, lon: 0, T: 0.45, label: 'out 0.42 (beyond pinned reach)' },
];

/** S3 voluntary steps (lat measured from the stance foot; negative = crossover). */
export const S3_CASES: StepCase[] = [
  { side: 1, lat: 0.176, lon: 0, T: 0.35, label: 'R in place' },
  { side: 1, lat: 0.18, lon: 0.35, T: 0.4, label: 'R fwd 0.35' },
  { side: 0, lat: 0.18, lon: 0.35, T: 0.4, label: 'L fwd 0.35' },
  { side: 1, lat: 0.18, lon: -0.3, T: 0.4, label: 'R back 0.3' },
  { side: 0, lat: 0.18, lon: -0.3, T: 0.4, label: 'L back 0.3' },
  { side: 1, lat: 0.45, lon: 0, T: 0.4, label: 'R side 0.27' },
  { side: 0, lat: 0.45, lon: 0, T: 0.4, label: 'L side 0.27' },
  { side: 1, lat: 0.4, lon: 0.35, T: 0.42, label: 'R diag 0.42' },
  { side: 0, lat: 0.4, lon: 0.35, T: 0.42, label: 'L diag 0.42' },
  { side: 1, lat: -0.08, lon: 0.25, T: 0.42, label: 'R cross front' },
  { side: 1, lat: -0.08, lon: -0.2, T: 0.42, label: 'R cross behind' },
];
