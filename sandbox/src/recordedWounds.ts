/**
 * Wounds in recordings. Live mode writes self-sufficient marks (source 'scenario') on the recording:
 *
 *   injury:wound     character, id, part (body name), lx ly lz (point in the body's frame), kind, zone, severity,
 *                    bleeding, bandaged, bleedClass, arterial (artery or '') (written at the hit, and for wounds
 *                    already there when recording starts)
 *   injury:bleedClass    character, wound, from, to   (none | trickle | steady | heavy | arterial)
 *   injury:bleedStart / injury:bleedStop   character, wound (id), reason (stop: clotted | bandaged | healed)
 *   injury:bandage   character            (every open wound bandaged)
 *   injury:heal      character            (every wound closed)
 *   injury:pressure  character, wound, on, hand
 *   injury:stageChanged  character, from, to
 *   injury:clear     character            (reset: a fresh director)
 *
 * The player rebuilds the wound state at any step from these alone (so scrubbing backwards is exact), and
 * draws the point with the recorded pose of that body. Recordings without these marks show no wounds.
 */
import { POSE_STRIDE } from '../../src/core/types';
import type { RecordedEvent, Recording } from '../../src/harness/types';
import { conditionWords, worstBleed } from './words';

export interface RecWound {
  readonly id: number;
  readonly character: number;
  /** Index into `rec.bodies` (-1 if the body is not in the recording). */
  readonly body: number;
  readonly local: readonly [number, number, number];
  bleeding: boolean;
  bandaged: boolean;
  pressure: boolean;
  /** Bleed class ('' in recordings made before classes existed). */
  bleedClass: string;
  readonly arterial: string;
}

export interface RecWoundState {
  readonly wounds: RecWound[];
  /** Stage per character (missing = healthy). */
  readonly stage: Map<number, string>;
}

const num = (v: unknown, d = 0): number => (typeof v === 'number' && Number.isFinite(v) ? v : d);

/** Does the recording carry wound marks at all? */
export function hasWoundMarks(rec: Recording): boolean {
  return rec.events.some((e) => e.type === 'injury:wound' && e.data !== undefined && typeof e.data.lx === 'number');
}

/** The injury marks of a recording, in order (others dropped), for fast rebuilds. */
export function woundEventsOf(rec: Recording): RecordedEvent[] {
  return rec.events.filter((e) => e.source === 'scenario' && e.type.startsWith('injury:') && e.data !== undefined && typeof e.data.character === 'number');
}

/** Body index of `character`'s part named `part` (names may carry a character prefix, as in `c1.thigh_l`). */
function bodyIndex(rec: Recording, character: number, part: string): number {
  const exact = rec.bodies.findIndex((b) => b.character === character && b.name === part);
  if (exact >= 0) return exact;
  return rec.bodies.findIndex((b) => b.character === character && b.name.endsWith(`.${part}`));
}

/** Wound state after every mark with step <= `step` has been applied. */
export function woundStateAt(rec: Recording, events: readonly RecordedEvent[], step: number): RecWoundState {
  const wounds: RecWound[] = [];
  const stage = new Map<number, string>();
  for (const e of events) {
    if (e.step > step) break;
    const d = e.data!;
    const ci = num(d.character, -1);
    const id = num(d.wound, -1);
    const mine = (w: RecWound): boolean => w.character === ci;
    switch (e.type) {
      case 'injury:wound': {
        if (typeof d.lx !== 'number' || typeof d.part !== 'string') break;
        wounds.push({
          id: num(d.id, -1), character: ci, body: bodyIndex(rec, ci, d.part), local: [num(d.lx), num(d.ly), num(d.lz)],
          bleeding: d.bleeding !== false, bandaged: d.bandaged === true, pressure: false,
          bleedClass: typeof d.bleedClass === 'string' ? d.bleedClass : '', arterial: typeof d.arterial === 'string' ? d.arterial : '',
        });
        break;
      }
      case 'injury:bleedStart': for (const w of wounds) if (mine(w) && w.id === id) w.bleeding = true; break;
      case 'injury:bleedStop': for (const w of wounds) if (mine(w) && w.id === id) w.bleeding = false; break;
      case 'injury:bleedClass': if (typeof d.to === 'string') for (const w of wounds) if (mine(w) && w.id === id) w.bleedClass = d.to; break;
      case 'injury:bandage': for (const w of wounds) if (mine(w)) w.bandaged = true; break;
      case 'injury:pressure': for (const w of wounds) if (mine(w)) w.pressure = w.id === id ? d.on === true : false; break;
      case 'injury:stageChanged': if (typeof d.to === 'string') stage.set(ci, d.to); break;
      case 'injury:heal':
      case 'injury:clear':
        for (let i = wounds.length - 1; i >= 0; i--) if (mine(wounds[i]!)) wounds.splice(i, 1);
        if (e.type === 'injury:clear') stage.delete(ci);
        break;
    }
  }
  return { wounds, stage };
}

/** Condition chips for one character, the same words as live. */
export function recConditions(s: RecWoundState, character: number): string[] {
  const ws = s.wounds.filter((w) => w.character === character);
  return conditionWords({
    stage: (s.stage.get(character) ?? 'healthy') as Parameters<typeof conditionWords>[0]['stage'],
    bleeding: ws.some((w) => w.bleeding),
    handOnWound: ws.some((w) => w.pressure),
    bandaged: ws.length > 0 && ws.every((w) => w.bandaged),
    worst: worstBleed(ws.filter((w) => w.bleeding).map((w) => w.bleedClass)),
  });
}

/** World point of a recorded wound for a frame of poses (POSE_STRIDE per body: p xyz, q xyzw). */
export function recWoundWorld(w: RecWound, frame: Float32Array, out: Float64Array): boolean {
  if (w.body < 0) return false;
  const o = w.body * POSE_STRIDE;
  const px = frame[o]!, py = frame[o + 1]!, pz = frame[o + 2]!;
  const qx = frame[o + 3]!, qy = frame[o + 4]!, qz = frame[o + 5]!, qw = frame[o + 6]!;
  const [vx, vy, vz] = w.local;
  // v' = v + 2w(q×v) + 2 q×(q×v)
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[0] = px + vx + qw * tx + (qy * tz - qz * ty);
  out[1] = py + vy + qw * ty + (qz * tx - qx * tz);
  out[2] = pz + vz + qw * tz + (qx * ty - qy * tx);
  return true;
}

/** Inverse of recWoundWorld for one body pose: the body-frame point of a world point. */
export function bodyLocalPoint(poses: Float32Array, body: number, p: readonly [number, number, number] | Float64Array, out: [number, number, number]): void {
  const o = body * POSE_STRIDE;
  const vx = p[0]! - poses[o]!, vy = p[1]! - poses[o + 1]!, vz = p[2]! - poses[o + 2]!;
  // rotate by the conjugate quaternion
  const qx = -poses[o + 3]!, qy = -poses[o + 4]!, qz = -poses[o + 5]!, qw = poses[o + 6]!;
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
}
