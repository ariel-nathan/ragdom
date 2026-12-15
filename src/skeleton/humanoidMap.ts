/**
 * Bone-name mapping from common humanoid skeleton conventions to the physics rig's parts:
 * Mixamo (mixamorig:Hips, Spine, Spine1, Spine2, Neck, Head, LeftShoulder, LeftArm, LeftForeArm, LeftHand,
 * LeftUpLeg, LeftLeg, LeftFoot, LeftToeBase, fingers), VRM 0/1 humanoid (hips, spine, chest, upperChest, neck, head,
 * leftShoulder, leftUpperArm, leftLowerArm, leftHand, leftUpperLeg, leftLowerLeg, leftFoot, leftToes),
 * Unreal / MPFB "game_engine" (pelvis, spine_01..05, neck_01, head, clavicle_l, upperarm_l, lowerarm_l, hand_l,
 * thigh_l, calf_l, foot_l, ball_l), and the rig's own part names (the procedural mannequin).
 *
 * The stock rig has four trunk parts (spine_lumbar, spine_lower, spine_thoracic, spine_upper; a two-segment custom rig
 * has spine_lower, spine_upper). A mesh spine chain of n bones maps its first bone to the lowest, its last to the top
 * one and the ones between to a blend of the two trunk bodies around their place along the chain. Everything without a match
 * (fingers, toes, twist bones, end bones, eyes, jaw) follows its parent.
 */
import type { RigDefinition } from '../rig/types.js';
import type { BoneDrive } from './types.js';

/** Lower-case, namespace stripped (mixamorig:, Armature|), separators removed. */
export function normalizeBoneName(name: string): string {
  const cut = Math.max(name.lastIndexOf(':'), name.lastIndexOf('|'));
  return name.slice(cut + 1).toLowerCase().replace(/[^a-z0-9]/g, '');
}

type Key = 'hips' | 'neck' | 'head' | 'clav' | 'upper' | 'fore' | 'hand' | 'thigh' | 'shin' | 'foot';
const SIDED: Record<Exclude<Key, 'hips' | 'neck' | 'head'>, readonly string[]> = {
  // {L} = left|right, {s} = l|r suffix
  clav: ['{L}shoulder', 'shoulder{s}', 'clavicle{s}', '{L}clavicle', 'shoulder01{s}'],
  upper: ['{L}arm', '{L}upperarm', 'upperarm{s}', 'upperarm01{s}', 'arm{s}'],
  fore: ['{L}forearm', '{L}lowerarm', 'lowerarm{s}', 'forearm{s}', 'lowerarm01{s}'],
  hand: ['{L}hand', 'hand{s}', 'wrist{s}'],
  thigh: ['{L}upleg', '{L}upperleg', 'thigh{s}', 'upperleg{s}', 'upperleg01{s}', 'upleg{s}'],
  shin: ['{L}leg', '{L}lowerleg', 'calf{s}', 'shin{s}', 'lowerleg{s}', 'lowerleg01{s}'],
  foot: ['{L}foot', 'foot{s}'],
};
const CENTRE: Record<'hips' | 'neck' | 'head', readonly string[]> = {
  hips: ['hips', 'pelvis', 'hip'],
  neck: ['neck', 'neck01', 'neck1'],
  head: ['head'],
};
const SPINE = /^(spine\d*|spine0\d|chest|upperchest)$/;

/** Rig part names for the keys (the standard humanoid's names). */
const PART: Record<Key, string> = {
  hips: 'pelvis', neck: 'neck', head: 'head', clav: 'clavicle', upper: 'upperarm', fore: 'forearm', hand: 'hand',
  thigh: 'thigh', shin: 'shin', foot: 'foot',
};

function lookupTable(): Map<string, string> {
  const t = new Map<string, string>();
  for (const [k, names] of Object.entries(CENTRE)) for (const n of names) t.set(n, PART[k as Key]);
  for (const [k, names] of Object.entries(SIDED)) {
    for (const n of names) {
      t.set(n.replace('{L}', 'left').replace('{s}', 'l'), `${PART[k as Key]}_l`);
      t.set(n.replace('{L}', 'right').replace('{s}', 'r'), `${PART[k as Key]}_r`);
      if (n.includes('{s}')) {
        t.set(n.replace('{s}', 'left'), `${PART[k as Key]}_l`);
        t.set(n.replace('{s}', 'right'), `${PART[k as Key]}_r`);
      }
    }
  }
  return t;
}
const TABLE = lookupTable();

/**
 * Drives for a skeleton's bones by name. Exact rig part names win; then the convention table; the spine chain is
 * distributed over the trunk bodies. Returns only bones that matched (the rest follow).
 */
export function autoDrives(names: readonly string[], parents: ArrayLike<number>, rig: RigDefinition): Map<string, BoneDrive> {
  const parts = new Set(rig.parts.map((p) => p.name));
  const out = new Map<string, BoneDrive>();
  const spine: number[] = [];
  const used = new Set<string>();
  for (let i = 0; i < names.length; i++) {
    const raw = names[i]!;
    if (parts.has(raw) && !used.has(raw)) { out.set(raw, { kind: 'part', part: raw }); used.add(raw); continue; }
    const n = normalizeBoneName(raw);
    if (SPINE.test(n)) { spine.push(i); continue; }
    const part = TABLE.get(n);
    if (part && parts.has(part) && !used.has(part)) { out.set(raw, { kind: 'part', part }); used.add(part); }
  }
  // Spine chain, ordered by depth (parents first), spread evenly over the rig's trunk bodies bottom to top (two on a two-segment rig;
  // the split spine's four): bone k sits at s = k/(n-1)·(m-1) along the m bodies, on one body when s is whole, else a
  // blend of the two around it.
  const trunk = ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'].filter((t) => parts.has(t));
  if (trunk.length >= 2 && !trunk.some((t) => used.has(t)) && spine.length > 0) {
    const depth = (i: number): number => { let d = 0; for (let p = parents[i]!; p >= 0; p = parents[p]!) d++; return d; };
    spine.sort((a, b) => depth(a) - depth(b));
    const n = spine.length, m = trunk.length;
    spine.forEach((bi, k) => {
      const name = names[bi]!;
      if (k === 0) out.set(name, { kind: 'part', part: trunk[0]! });
      else if (k === n - 1) out.set(name, { kind: 'part', part: trunk[m - 1]! });
      else {
        const sPos = (k / (n - 1)) * (m - 1), i0 = Math.min(m - 2, Math.floor(sPos)), t = sPos - i0;
        if (t === 0) out.set(name, { kind: 'part', part: trunk[i0]! });
        else out.set(name, { kind: 'blend', a: trunk[i0]!, b: trunk[i0 + 1]!, t });
      }
    });
  }
  return out;
}
