/**
 * Bone maps: which bone of a visual skeleton follows which physics part. Engine-agnostic (bone names only).
 *
 * The physics rig has 19 parts (pelvis, spine_lower, spine_upper, neck, head, and left/right clavicle, upperarm, forearm,
 * hand, thigh, shin, foot) or, with the four-segment spine, 21 (spine_lumbar, spine_lower, spine_thoracic, spine_upper).
 * A visual skeleton usually has more bones (fingers, toes, twist bones, a longer spine chain) and different names.
 * A map says, per bone, how it is driven (src/skeleton BoneDrive): rigidly by one part, as a blend of two parts (a middle
 * spine bone), or by following its parent (everything unmapped).
 *
 *   const map = buildBoneMap(names, parents, rig);                         // names recognised automatically
 *   const map = buildBoneMap(names, parents, rig, { table: 'mixamo' });    // a named convention
 *   const map = buildBoneMap(names, parents, rig, { overrides: { hand_l: 'wrist.L' } });  // fix single bones
 */
import type { RigDefinition } from '../rig/types.js';
import { autoDrives, normalizeBoneName } from '../skeleton/humanoidMap.js';
import type { BoneDrive } from '../skeleton/types.js';

/** A naming convention: the bone for each non-spine part, and the spine chain from the pelvis up. Names are matched ignoring case, separators and namespaces ("mixamorig:Hips" matches "hips"). */
export interface BoneNameTable {
  readonly parts: Readonly<Record<string, string>>;
  /** Spine chain bones, lowest first (any that exist in the skeleton are used). */
  readonly spine?: readonly string[];
}

function sided(map: Record<string, string>, base: string, left: string, right: string): void {
  map[`${base}_l`] = left;
  map[`${base}_r`] = right;
}

function table(parts: Record<string, string>, spine: readonly string[]): BoneNameTable {
  return Object.freeze({ parts: Object.freeze(parts), spine: Object.freeze([...spine]) });
}

function mixamo(): BoneNameTable {
  const p: Record<string, string> = { pelvis: 'Hips', neck: 'Neck', head: 'Head' };
  sided(p, 'clavicle', 'LeftShoulder', 'RightShoulder');
  sided(p, 'upperarm', 'LeftArm', 'RightArm');
  sided(p, 'forearm', 'LeftForeArm', 'RightForeArm');
  sided(p, 'hand', 'LeftHand', 'RightHand');
  sided(p, 'thigh', 'LeftUpLeg', 'RightUpLeg');
  sided(p, 'shin', 'LeftLeg', 'RightLeg');
  sided(p, 'foot', 'LeftFoot', 'RightFoot');
  return table(p, ['Spine', 'Spine1', 'Spine2']);
}

function vrm(): BoneNameTable {
  const p: Record<string, string> = { pelvis: 'hips', neck: 'neck', head: 'head' };
  sided(p, 'clavicle', 'leftShoulder', 'rightShoulder');
  sided(p, 'upperarm', 'leftUpperArm', 'rightUpperArm');
  sided(p, 'forearm', 'leftLowerArm', 'rightLowerArm');
  sided(p, 'hand', 'leftHand', 'rightHand');
  sided(p, 'thigh', 'leftUpperLeg', 'rightUpperLeg');
  sided(p, 'shin', 'leftLowerLeg', 'rightLowerLeg');
  sided(p, 'foot', 'leftFoot', 'rightFoot');
  return table(p, ['spine', 'chest', 'upperChest']);
}

function unreal(): BoneNameTable {
  const p: Record<string, string> = { pelvis: 'pelvis', neck: 'neck_01', head: 'head' };
  sided(p, 'clavicle', 'clavicle_l', 'clavicle_r');
  sided(p, 'upperarm', 'upperarm_l', 'upperarm_r');
  sided(p, 'forearm', 'lowerarm_l', 'lowerarm_r');
  sided(p, 'hand', 'hand_l', 'hand_r');
  sided(p, 'thigh', 'thigh_l', 'thigh_r');
  sided(p, 'shin', 'calf_l', 'calf_r');
  sided(p, 'foot', 'foot_l', 'foot_r');
  return table(p, ['spine_01', 'spine_02', 'spine_03', 'spine_04', 'spine_05']);
}

/** Ready-made naming conventions of common humanoid skeletons. Part names are the physics rig's. */
export const BONE_TABLES = Object.freeze({ mixamo: mixamo(), vrm: vrm(), unreal: unreal() });
export type BoneTableName = keyof typeof BONE_TABLES;

export interface BoneMapOptions {
  /** A convention by name, your own table, or 'auto' (default: recognise common names without a table). */
  readonly table?: BoneTableName | BoneNameTable | 'auto';
  /** Per rig part, the exact bone that follows it; wins over the table. */
  readonly overrides?: Readonly<Record<string, string>>;
  /** The spine chain, lowest first, spread over the rig's trunk parts; wins over the table's. */
  readonly spine?: readonly string[];
}

export interface BoneMap {
  /** How each mapped bone is driven (bones not listed follow their parent). Pass it as `FitOptions.drives`. */
  readonly drives: ReadonlyMap<string, BoneDrive>;
  /** Rig part -> the bone that follows it rigidly. */
  readonly partBones: ReadonlyMap<string, string>;
  /** Rig parts no bone follows or blends in (their bones are missing or unnamed): the skin holds those limbs at rest. */
  readonly missingParts: readonly string[];
  /** Bones driven by a blend of two parts (middle spine bones). */
  readonly blended: readonly string[];
}

/** The trunk parts of a rig, lowest first. */
function trunkOf(rig: RigDefinition): string[] {
  const names = new Set(rig.parts.map((p) => p.name));
  return ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'].filter((t) => names.has(t));
}

/**
 * Spread a spine chain (bone names, lowest first) over trunk parts (lowest first): the first bone follows the lowest part,
 * the last the highest, the ones between a blend of the two parts around their place along the chain. The same rule as
 * the automatic map; a chain of one bone follows the lowest part.
 */
export function distributeSpine(chain: readonly string[], trunk: readonly string[], out: Map<string, BoneDrive>): void {
  const n = chain.length, m = trunk.length;
  if (n === 0 || m === 0) return;
  if (m === 1 || n === 1) { out.set(chain[0]!, { kind: 'part', part: trunk[0]! }); return; }
  chain.forEach((name, k) => {
    if (k === 0) out.set(name, { kind: 'part', part: trunk[0]! });
    else if (k === n - 1) out.set(name, { kind: 'part', part: trunk[m - 1]! });
    else {
      const s = (k / (n - 1)) * (m - 1), i0 = Math.min(m - 2, Math.floor(s)), t = s - i0;
      if (t === 0) out.set(name, { kind: 'part', part: trunk[i0]! });
      else out.set(name, { kind: 'blend', a: trunk[i0]!, b: trunk[i0 + 1]!, t });
    }
  });
}

function depthOf(i: number, parents: ArrayLike<number>): number {
  let d = 0;
  for (let p = parents[i]!; p >= 0 && d < 1000; p = parents[p]!) d++;
  return d;
}

/**
 * Build the drive map of a skeleton (`boneNames`, with `parents` as indices, -1 for roots) for a rig.
 * Throws when the pelvis or a thigh cannot be found, because nothing sensible can be fitted without them.
 */
export function buildBoneMap(boneNames: readonly string[], parents: ArrayLike<number>, rig: RigDefinition, options: BoneMapOptions = {}): BoneMap {
  const partNames = new Set(rig.parts.map((p) => p.name));
  const tableOpt = options.table ?? 'auto';
  let drives: Map<string, BoneDrive>;
  if (tableOpt === 'auto') {
    drives = autoDrives(boneNames, parents, rig);
  } else {
    const t = typeof tableOpt === 'string' ? BONE_TABLES[tableOpt] : tableOpt;
    if (!t) throw new Error(`buildBoneMap: unknown table '${String(tableOpt)}'`);
    drives = new Map();
    const byNorm = new Map<string, number>();
    boneNames.forEach((n, i) => { const k = normalizeBoneName(n); if (!byNorm.has(k)) byNorm.set(k, i); });
    for (const [part, bone] of Object.entries(t.parts)) {
      if (!partNames.has(part)) continue;
      const i = byNorm.get(normalizeBoneName(bone));
      if (i !== undefined) drives.set(boneNames[i]!, { kind: 'part', part });
    }
    const chain = (t.spine ?? []).map((b) => byNorm.get(normalizeBoneName(b))).filter((i): i is number => i !== undefined);
    chain.sort((a, b) => depthOf(a, parents) - depthOf(b, parents));
    distributeSpine(chain.map((i) => boneNames[i]!), trunkOf(rig), drives);
  }
  if (options.spine) {
    for (const [bone, d] of [...drives]) if (d.kind === 'blend' || (d.kind === 'part' && trunkOf(rig).includes(d.part))) drives.delete(bone);
    distributeSpine(options.spine, trunkOf(rig), drives);
  }
  for (const [part, bone] of Object.entries(options.overrides ?? {})) {
    if (!partNames.has(part)) throw new Error(`buildBoneMap: override for unknown rig part '${part}'`);
    if (!boneNames.includes(bone)) throw new Error(`buildBoneMap: override bone '${bone}' is not in the skeleton`);
    for (const [b, d] of [...drives]) if (d.kind === 'part' && d.part === part) drives.delete(b);
    drives.set(bone, { kind: 'part', part });
  }
  const partBones = new Map<string, string>();
  const blended: string[] = [];
  for (const [bone, d] of drives) {
    if (d.kind === 'part') partBones.set(d.part, bone);
    else if (d.kind === 'blend') blended.push(bone);
  }
  if (!partBones.has(rig.roles.pelvis)) throw new Error(`buildBoneMap: no bone for the pelvis (${rig.roles.pelvis}); pass overrides or a table`);
  const thighs = rig.parts.filter((p) => /^thigh/.test(p.name));
  if (thighs.some((p) => !partBones.has(p.name))) throw new Error('buildBoneMap: no bone for a thigh; pass overrides or a table');
  // a part counts as followed when a bone follows it rigidly or blends it in
  const used = new Set<string>(partBones.keys());
  for (const d of drives.values()) if (d.kind === 'blend') { used.add(d.a); used.add(d.b); }
  const missingParts = rig.parts.map((p) => p.name).filter((n) => !used.has(n));
  return { drives, partBones, missingParts, blended };
}
