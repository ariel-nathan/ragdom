/**
 * Get-up clips as data: the pose-source interface a get-up animation implements, the sample it fills, a baked
 * keyframe clip (dense frames, the built-in clips are baked into it by author.ts) and the left/right mirror of any source.
 *
 * CONTRACT (GetUpPoseSource; the get-up counterpart of the gait's GaitPoseSource, gaitSource.ts). A host supplies its own
 * get-up animations by implementing it (a mocap or hand-keyed clip retargeted to the rig's joints) and passing them to
 * AnimatedGetUp in `clips`. Per step the player calls `sample(t, out)` with t in [0, duration], non-decreasing:
 *  - `out.pose`: joint deltas for every joint (pose convention of rig/types.ts, 4 floats per joint, identity = rest). On the
 *    split-spine rig (spine4) write the LEADER joints (lumbar, thoracic) with the rotation of the whole pair and leave the
 *    followers at identity: forward kinematics and the muscles split it (as every other behaviour does).
 *  - `out.rootPosition`: the pelvis centre of mass in the CLIP FRAME: x = left, z = forward, y = height above the clip's
 *    ground plane (y = 0). The clip frame is fixed for the whole clip (root motion is part of the position).
 *  - `out.rootRotation`: the pelvis rotation in the clip frame (xyzw; identity = upright, facing +Z).
 *  - `out.contact[k]` (k = CONTACT_*): 1 while that hand / knee / foot bears weight on the ground. The player holds a
 *    flagged hand or foot where it touched down (IK) and judges slip on them; a clip should put them on y = 0 while flagged.
 *  - `out.stage`: index into `stages` of the stage the clip is in (events), -1 before the first.
 * Metadata: `startPose` (the classify.ts class the first frame belongs to; selection only considers clips of the measured
 * class, or every clip for 'other'), `stepLeg` (the leg that steps forward and does the rise; with one disabled leg the
 * clip whose stepLeg is the good one is chosen), `supportArm` (the arm(s) that carry weight; a disabled arm avoids
 * clips that need it), `standTime` (from this clip time on the body stands: a take-over hands to the balancer instead of
 * the fall), `endsStanding` (false: the clip ends in a kneel, e.g. an injured variant; no hand-over to standing).
 * The last frame should be a quiet stance with zero velocity (the hand-over to the idle animation / balancer starts there).
 * Allocation-free per sample on the implementer's side.
 */
import type { PoseArray, RigInfo } from '../../../rig/types.js';
import { mirrorPose } from '../../pose.js';
import { slerpInto, slerpRun } from '../../quat.js';
import type { GetUpPose } from './classify.js';

export const CONTACT_HAND_L = 0;
export const CONTACT_HAND_R = 1;
export const CONTACT_KNEE_L = 2;
export const CONTACT_KNEE_R = 3;
export const CONTACT_FOOT_L = 4;
export const CONTACT_FOOT_R = 5;
export const CONTACT_NAMES = ['handL', 'handR', 'kneeL', 'kneeR', 'footL', 'footR'] as const;
export type ContactName = (typeof CONTACT_NAMES)[number];
/** Mirror partner of each contact slot. */
export const CONTACT_MIRROR = Int8Array.of(1, 0, 3, 2, 5, 4);

export interface GetUpSample {
  readonly pose: PoseArray;
  /** Pelvis COM, clip frame (x left, y height above the clip ground, z forward), m. */
  readonly rootPosition: Float64Array;
  /** Pelvis rotation in the clip frame, xyzw. */
  readonly rootRotation: Float64Array;
  /** 6 contact flags (CONTACT_*), 0..1. */
  readonly contact: Float64Array;
  stage: number;
}

export interface GetUpStageMark {
  readonly name: string;
  readonly time: number;
}

export interface GetUpPoseSource {
  readonly name: string;
  readonly duration: number;
  readonly startPose: GetUpPose;
  readonly stages: readonly GetUpStageMark[];
  readonly stepLeg: 'l' | 'r' | null;
  readonly supportArm: 'l' | 'r' | 'both' | 'none';
  readonly standTime: number;
  readonly endsStanding: boolean;
  /** True when this source is the mirror image of an authored one (informative). */
  readonly mirrored?: boolean;
  /** What the clip asks of the body (selection, select.ts): 'fit' only for a strong uninjured character, 'tired' is
   * preferred by a weakened one; default 'normal'. */
  readonly demand?: GetUpDemand;
  /** Steepest ground (deg) the clip is played on (selection; default: any). */
  readonly maxSlope?: number;
  sample(t: number, out: GetUpSample): void;
}

export type GetUpDemand = 'fit' | 'normal' | 'tired';

export function createGetUpSample(rig: RigInfo): GetUpSample {
  const J = rig.jointCount;
  const pose = new Float32Array(4 * J);
  for (let j = 0; j < J; j++) pose[4 * j + 3] = 1;
  const s: GetUpSample = { pose, rootPosition: new Float64Array(3), rootRotation: Float64Array.of(0, 0, 0, 1), contact: new Float64Array(6), stage: 0.5 };
  s.stage = -1;
  return s;
}

/** Baked frames of a clip (what author.ts produces; a host may build one from its own data too). */
export interface BakedFrames {
  readonly rate: number;
  readonly count: number;
  /** 4·J per frame. */
  readonly pose: Float32Array;
  /** 3 per frame. */
  readonly rootPosition: Float64Array;
  /** 4 per frame. */
  readonly rootRotation: Float64Array;
  /** 6 per frame. */
  readonly contact: Float32Array;
  /** Stage index per frame. */
  readonly stage: Int16Array;
}

export interface KeyframeClipInfo {
  readonly name: string;
  readonly startPose: GetUpPose;
  readonly stages: readonly GetUpStageMark[];
  readonly stepLeg: 'l' | 'r' | null;
  readonly supportArm: 'l' | 'r' | 'both' | 'none';
  readonly standTime: number;
  readonly endsStanding: boolean;
  readonly demand?: GetUpDemand;
  readonly maxSlope?: number;
}

/** A clip sampled from dense baked frames (linear root position, slerped rotations; contacts and stage of the frame). */
export class KeyframeClip implements GetUpPoseSource {
  readonly name: string;
  readonly duration: number;
  readonly startPose: GetUpPose;
  readonly stages: readonly GetUpStageMark[];
  readonly stepLeg: 'l' | 'r' | null;
  readonly supportArm: 'l' | 'r' | 'both' | 'none';
  readonly standTime: number;
  readonly endsStanding: boolean;
  readonly mirrored = false;
  readonly demand: GetUpDemand;
  readonly maxSlope: number;
  readonly frames: BakedFrames;
  private readonly J: number;

  constructor(info: KeyframeClipInfo, frames: BakedFrames, jointCount: number) {
    this.name = info.name;
    this.startPose = info.startPose;
    this.stages = info.stages;
    this.stepLeg = info.stepLeg;
    this.supportArm = info.supportArm;
    this.standTime = info.standTime;
    this.endsStanding = info.endsStanding;
    this.demand = info.demand ?? 'normal';
    this.maxSlope = info.maxSlope ?? 90;
    this.frames = frames;
    this.J = jointCount;
    this.duration = (frames.count - 1) / frames.rate;
  }

  sample(t: number, out: GetUpSample): void {
    const f = this.frames, J = this.J;
    let x = t * f.rate;
    if (!(x > 0)) x = 0;
    const last = f.count - 1;
    if (x > last) x = last;
    const i0 = Math.floor(x), i1 = i0 < last ? i0 + 1 : last, u = x - i0;
    const P = out.pose, fp = f.pose;
    slerpRun(P, 0, fp, (4 * J) * i0, fp, (4 * J) * i1, J, u);
    const rp = f.rootPosition, rr = f.rootRotation;
    for (let k = 0; k < 3; k++) out.rootPosition[k] = rp[3 * i0 + k]! + (rp[3 * i1 + k]! - rp[3 * i0 + k]!) * u;
    slerpInto(out.rootRotation, 0, rr, 4 * i0, rr, 4 * i1, u);
    const ic = u < 0.5 ? i0 : i1;
    for (let k = 0; k < 6; k++) out.contact[k] = f.contact[6 * ic + k]!;
    out.stage = f.stage[ic]!;
  }
}

/** The left/right mirror image of a source (x → −x; _l ↔ _r joints and contacts; rotations reflected). */
export function mirrorGetUpSource(rig: RigInfo, src: GetUpPoseSource): GetUpPoseSource {
  const tmp = createGetUpSample(rig);
  const swapLeg = (l: 'l' | 'r' | null): 'l' | 'r' | null => (l === 'l' ? 'r' : l === 'r' ? 'l' : null);
  const swapArm = (a: 'l' | 'r' | 'both' | 'none'): 'l' | 'r' | 'both' | 'none' => (a === 'l' ? 'r' : a === 'r' ? 'l' : a);
  const startPose: GetUpPose = src.startPose === 'side_l' ? 'side_r' : src.startPose === 'side_r' ? 'side_l' : src.startPose;
  return {
    name: `${src.name}~m`,
    duration: src.duration,
    startPose,
    stages: src.stages,
    stepLeg: swapLeg(src.stepLeg),
    supportArm: swapArm(src.supportArm),
    standTime: src.standTime,
    endsStanding: src.endsStanding,
    mirrored: !src.mirrored,
    demand: src.demand,
    maxSlope: src.maxSlope,
    sample(t: number, out: GetUpSample): void {
      src.sample(t, tmp);
      mirrorPose(rig, tmp.pose, out.pose);
      out.rootPosition[0] = -tmp.rootPosition[0]!; out.rootPosition[1] = tmp.rootPosition[1]!; out.rootPosition[2] = tmp.rootPosition[2]!;
      out.rootRotation[0] = tmp.rootRotation[0]!; out.rootRotation[1] = -tmp.rootRotation[1]!;
      out.rootRotation[2] = -tmp.rootRotation[2]!; out.rootRotation[3] = tmp.rootRotation[3]!;
      for (let k = 0; k < 6; k++) out.contact[CONTACT_MIRROR[k]!] = tmp.contact[k]!;
      out.stage = tmp.stage;
    },
  };
}
