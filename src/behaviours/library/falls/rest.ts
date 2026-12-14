/**
 * The "at rest" hand-over description for a get-up (phase 5): how the body lies, where its limbs are and what carries it.
 * Computed from the sensor frame alone, so a get-up layer can call it at any time; `bodyFall` sends it with its `atRest` event.
 * Allocates (an object and a string): call it on events, not every step.
 */
import type { RigInfo } from '../../../rig/types.js';
import type { SensorFrame } from '../../../sensors/types.js';

export interface RestDescription {
  /** Sensor posture (prone / supine / side_l / side_r when lying; anything else otherwise). */
  readonly posture: string;
  readonly lying: boolean;
  /** Seconds the posture and the near-rest state have been held. */
  readonly postureTime: number;
  readonly restTime: number;
  /** Heading of the body (rad, sensor convention) and the head's world position. */
  readonly heading: number;
  readonly headX: number; readonly headY: number; readonly headZ: number;
  /** Chest up axis (world y component): -1 face down, +1 face up. */
  readonly chestUpY: number;
  /** Hands and knees in the chest's frame (m): x = toward the character's left, y = toward the head, z = out of the chest's front. */
  readonly handLX: number; readonly handLY: number; readonly handLZ: number;
  readonly handRX: number; readonly handRY: number; readonly handRZ: number;
  readonly kneeLFlexion: number; readonly kneeRFlexion: number;
  readonly elbowLFlexion: number; readonly elbowRFlexion: number;
  /** Parts touching the ground, comma separated, and the share of the weight carried by hands+forearms, knees+shins, pelvis, trunk. */
  readonly support: string;
  readonly loadHands: number; readonly loadKnees: number; readonly loadPelvis: number; readonly loadTrunk: number;
}

const STRIDE = 13;

function relAngle(st: ArrayLike<number>, a: number, b: number): number {
  if (a < 0 || b < 0) return Number.NaN;
  const oa = a * STRIDE + 3, ob = b * STRIDE + 3;
  const d = Math.abs(st[oa]! * st[ob]! + st[oa + 1]! * st[ob + 1]! + st[oa + 2]! * st[ob + 2]! + st[oa + 3]! * st[ob + 3]!);
  return 2 * Math.acos(Math.min(1, d));
}

export function describeRest(rig: RigInfo, s: SensorFrame): RestDescription {
  const st = s.states;
  const p = (n: string): number => rig.partNames.indexOf(n);
  const c = rig.chest * STRIDE, h = rig.head * STRIDE;
  const local = (part: number): [number, number, number] => {
    if (part < 0) return [Number.NaN, Number.NaN, Number.NaN];
    const o = part * STRIDE;
    const dx = st[o]! - st[c]!, dy = st[o + 1]! - st[c + 1]!, dz = st[o + 2]! - st[c + 2]!;
    const L = s.chestLeft, U = s.chestUp, F = s.chestForward;
    return [dx * L[0]! + dy * L[1]! + dz * L[2]!, dx * U[0]! + dy * U[1]! + dz * U[2]!, dx * F[0]! + dy * F[1]! + dz * F[2]!];
  };
  const hl = local(rig.handL), hr = local(rig.handR);
  const parts: string[] = [];
  let tot = 0, hands = 0, knees = 0, pel = 0, trunk = 0;
  const f = s.partForce;
  for (let i = 0; i < rig.partCount; i++) {
    if (s.partContact[i] !== 1) continue;
    const n = rig.partNames[i]!;
    parts.push(n);
    const F = f ? f[i]! : 0;
    tot += F;
    if (/^(hand|forearm)_/.test(n)) hands += F;
    else if (/^(shin|thigh)_/.test(n)) knees += F;
    else if (i === rig.pelvis) pel += F;
    else if (/^spine_/.test(n)) trunk += F;
  }
  const share = (x: number): number => (tot > 0 ? x / tot : 0);
  const lying = s.posture === 'prone' || s.posture === 'supine' || s.posture === 'side_l' || s.posture === 'side_r';
  return {
    posture: s.posture, lying, postureTime: s.postureTime, restTime: s.restTime, heading: s.heading,
    headX: st[h]!, headY: st[h + 1]!, headZ: st[h + 2]!, chestUpY: s.chestUp[1]!,
    handLX: hl[0], handLY: hl[1], handLZ: hl[2], handRX: hr[0], handRY: hr[1], handRZ: hr[2],
    kneeLFlexion: relAngle(st, p('thigh_l'), p('shin_l')), kneeRFlexion: relAngle(st, p('thigh_r'), p('shin_r')),
    elbowLFlexion: relAngle(st, p('upperarm_l'), p('forearm_l')), elbowRFlexion: relAngle(st, p('upperarm_r'), p('forearm_r')),
    support: parts.join(','), loadHands: share(hands), loadKnees: share(knees), loadPelvis: share(pel), loadTrunk: share(trunk),
  };
}
