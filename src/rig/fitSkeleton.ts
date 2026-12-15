/**
 * Landmarks of a generic skeleton (bone name -> rest position) for fitHumanoid. Engine-agnostic: the bone names are
 * recognised with the skin binding's tables (src/three/boneMap.ts, which imports nothing from three): Mixamo, VRM,
 * Unreal / MPFB and the rig's own names automatically, a named table, or explicit overrides.
 *
 *   const lm = landmarksFromSkeleton(bones);           // bones: { name, parent, position }[] in rest pose, metres, Y up
 *   const def = fitHumanoid(HUMANOID, lm);
 *
 * A bone's position is its joint (the bone origin): thigh -> hip, shin -> knee, foot -> ankle, upper arm -> shoulder,
 * forearm -> elbow, hand -> wrist, neck -> neck base, head -> head joint. Left and right are averaged. The head top, the
 * hand tip and the foot length come from end bones when the skeleton has them (the child of the head, the deepest
 * descendant of the hand, the toe chain); otherwise they are left out and fitHumanoid infers them.
 */
import type { Vec3 } from '../core/types.js';
import { buildBoneMap, type BoneMapOptions } from '../three/boneMap.js';
import { HUMANOID } from './humanoid.js';
import type { HumanoidLandmarks } from './fit.js';
import type { RigDefinition } from './types.js';

export interface SkeletonBone {
  readonly name: string;
  /** Parent bone name, null for a root. */
  readonly parent: string | null;
  /** Rest-pose position of the bone origin (character standing, Y up). */
  readonly position: Vec3;
}

export interface SkeletonLandmarkOptions extends BoneMapOptions {
  /** Height of the floor in the skeleton's space (default 0). */
  readonly floorY?: number;
  /** Multiplier from skeleton units to metres (default 1). */
  readonly unitScale?: number;
  /** Rig whose part names the bone map targets (default HUMANOID). */
  readonly rig?: RigDefinition;
}

/** Landmarks (heights above the floor, half-widths from the bones' midline) read from a skeleton's rest pose. */
export function landmarksFromSkeleton(bones: readonly SkeletonBone[], options: SkeletonLandmarkOptions = {}): HumanoidLandmarks {
  const names = bones.map((b) => b.name);
  const index = new Map(names.map((n, i) => [n, i]));
  const parents = bones.map((b) => (b.parent === null ? -1 : index.get(b.parent) ?? -1));
  const map = buildBoneMap(names, parents, options.rig ?? HUMANOID, options);
  const k = options.unitScale ?? 1, floor = options.floorY ?? 0;
  const pos = (bone: string | undefined): Vec3 | undefined => {
    const i = bone === undefined ? undefined : index.get(bone);
    if (i === undefined) return undefined;
    const p = bones[i]!.position;
    return [p[0] * k, (p[1] - floor) * k, p[2] * k];
  };
  const part = (n: string): Vec3 | undefined => pos(map.partBones.get(n));
  const children = (i: number): number[] => parents.flatMap((p, c) => (p === i ? [c] : []));
  // midline: the pelvis bone x
  const mid = part('pelvis')?.[0] ?? 0;
  const pair = (n: string): { y?: number; w?: number } => {
    const l = part(`${n}_l`), r = part(`${n}_r`);
    const ps = [l, r].filter((v): v is Vec3 => v !== undefined);
    if (ps.length === 0) return {};
    return { y: ps.reduce((s, p) => s + p[1], 0) / ps.length, w: ps.reduce((s, p) => s + Math.abs(p[0] - mid), 0) / ps.length };
  };
  const out: Record<string, number> = {};
  const set = (key: keyof HumanoidLandmarks, v: number | undefined): void => { if (v !== undefined && Number.isFinite(v)) out[key] = v; };
  const hip = pair('thigh'), sh = pair('upperarm');
  set('hip', hip.y); set('hipHalfWidth', hip.w);
  set('knee', pair('shin').y); set('ankle', pair('foot').y);
  set('shoulder', sh.y); set('shoulderHalfWidth', sh.w);
  set('elbow', pair('forearm').y); set('wrist', pair('hand').y);
  set('neckBase', part('neck')?.[1]); set('headJoint', part('head')?.[1]);
  // end bones
  const headBone = map.partBones.get('head');
  const hi = headBone === undefined ? undefined : index.get(headBone);
  if (hi !== undefined) {
    const tops = children(hi).map((c) => pos(names[c])![1]).filter((y) => y > pos(headBone)![1]);
    if (tops.length) set('headTop', Math.max(...tops));
  }
  const tipOf = (n: string): number | undefined => {
    const b = map.partBones.get(n), i = b === undefined ? undefined : index.get(b);
    if (i === undefined) return undefined;
    let low = Infinity;
    const stack = children(i);
    while (stack.length) { const c = stack.pop()!; low = Math.min(low, pos(names[c])![1]); stack.push(...children(c)); }
    return Number.isFinite(low) ? low : undefined;
  };
  const tips = [tipOf('hand_l'), tipOf('hand_r')].filter((v): v is number => v !== undefined);
  if (tips.length) set('handTip', tips.reduce((s, v) => s + v, 0) / tips.length);
  const toeOf = (n: string): number | undefined => {
    const b = map.partBones.get(n), i = b === undefined ? undefined : index.get(b);
    if (i === undefined) return undefined;
    const a = pos(b)!;
    let far = -Infinity;
    const stack = children(i);
    while (stack.length) { const c = stack.pop()!; far = Math.max(far, Math.abs(pos(names[c])![2] - a[2])); stack.push(...children(c)); }
    return Number.isFinite(far) ? far : undefined;
  };
  // the toe end is ahead of the ankle; the heel behind it is not a bone: foot length = toe reach / (base toe share)
  const toes = [toeOf('foot_l'), toeOf('foot_r')].filter((v): v is number => v !== undefined && v > 0);
  if (toes.length) {
    const reach = toes.reduce((s, v) => s + v, 0) / toes.length;
    const foot = (options.rig ?? HUMANOID).parts.find((p) => p.name === (options.rig ?? HUMANOID).roles.footL);
    if (foot?.shape.kind === 'box' && foot.joint) {
      const toeBase = foot.position[2] + foot.shape.halfExtents[2] - foot.joint.anchor[2];
      set('footLength', reach * ((2 * foot.shape.halfExtents[2]) / toeBase));
    }
  }
  return out as HumanoidLandmarks;
}
