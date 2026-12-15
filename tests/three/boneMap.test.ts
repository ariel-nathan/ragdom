import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { HUMANOID_BASE } from '../../src/rig/humanoidBase.js';
import { autoDrives } from '../../src/skeleton/humanoidMap.js';
import { BONE_TABLES, buildBoneMap, distributeSpine } from '../../src/three/boneMap.js';
import type { BoneDrive } from '../../src/skeleton/types.js';

/** A chain-free list of bone names with parents so that depth order follows the list order. */
function chain(names: string[]): { names: string[]; parents: number[] } {
  // pelvis root, spine chain on it, everything else hangs off the last spine bone (order within the spine = depth)
  const spineIdx = names.map((n, i) => (/spine|chest/i.test(n) ? i : -1)).filter((i) => i >= 0);
  const parents = names.map(() => 0);
  parents[0] = -1;
  spineIdx.forEach((i, k) => { parents[i] = k === 0 ? 0 : spineIdx[k - 1]!; });
  return { names, parents };
}

const MIXAMO = ['mixamorig:Hips', 'mixamorig:Spine', 'mixamorig:Spine1', 'mixamorig:Spine2', 'mixamorig:Neck', 'mixamorig:Head',
  'mixamorig:LeftShoulder', 'mixamorig:LeftArm', 'mixamorig:LeftForeArm', 'mixamorig:LeftHand', 'mixamorig:LeftHandThumb1',
  'mixamorig:RightShoulder', 'mixamorig:RightArm', 'mixamorig:RightForeArm', 'mixamorig:RightHand',
  'mixamorig:LeftUpLeg', 'mixamorig:LeftLeg', 'mixamorig:LeftFoot', 'mixamorig:LeftToeBase',
  'mixamorig:RightUpLeg', 'mixamorig:RightLeg', 'mixamorig:RightFoot', 'mixamorig:RightToeBase'];
const VRM = ['hips', 'spine', 'chest', 'upperChest', 'neck', 'head', 'leftShoulder', 'leftUpperArm', 'leftLowerArm', 'leftHand',
  'rightShoulder', 'rightUpperArm', 'rightLowerArm', 'rightHand', 'leftUpperLeg', 'leftLowerLeg', 'leftFoot', 'leftToes',
  'rightUpperLeg', 'rightLowerLeg', 'rightFoot', 'rightToes'];
const UNREAL = ['pelvis', 'spine_01', 'spine_02', 'spine_03', 'neck_01', 'head', 'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l',
  'clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r', 'thigh_l', 'calf_l', 'foot_l', 'ball_l', 'thigh_r', 'calf_r', 'foot_r', 'ball_r'];

function part(map: ReturnType<typeof buildBoneMap>, p: string): string | undefined { return map.partBones.get(p); }

describe('buildBoneMap', () => {
  it.each([['mixamo', MIXAMO, BONE_TABLES.mixamo], ['vrm', VRM, BONE_TABLES.vrm], ['unreal', UNREAL, BONE_TABLES.unreal]] as const)(
    '%s names: automatic recognition and the named table agree on the limbs', (name, names, table) => {
      const { parents } = chain([...names]);
      const auto = buildBoneMap(names, parents, HUMANOID);
      const named = buildBoneMap(names, parents, HUMANOID, { table: name });
      for (const [p, bone] of Object.entries(table.parts)) {
        expect(part(auto, p)).toBeDefined();
        expect(part(named, p)).toBe(part(auto, p));
        expect(part(named, p)!.toLowerCase().replace(/[^a-z]/g, '')).toContain(bone.toLowerCase().replace(/[^a-z]/g, ''));
      }
      expect(auto.missingParts).toEqual([]);
    });

  it('left is +X: Left* bones map to the *_l parts', () => {
    const m = buildBoneMap(MIXAMO, chain(MIXAMO).parents, HUMANOID);
    expect(part(m, 'upperarm_l')).toBe('mixamorig:LeftArm');
    expect(part(m, 'thigh_r')).toBe('mixamorig:RightUpLeg');
    expect(part(m, 'pelvis')).toBe('mixamorig:Hips');
  });

  it('the spine chain is spread over the trunk parts: two parts take the ends, four parts blend the middle', () => {
    const { names, parents } = chain(MIXAMO);
    const two = buildBoneMap(names, parents, HUMANOID_BASE); // a rig with two trunk parts (the base the stock body is split from)
    expect(two.drives.get('mixamorig:Spine')).toEqual({ kind: 'part', part: 'spine_lower' });
    expect(two.drives.get('mixamorig:Spine2')).toEqual({ kind: 'part', part: 'spine_upper' });
    expect(two.drives.get('mixamorig:Spine1')).toEqual({ kind: 'blend', a: 'spine_lower', b: 'spine_upper', t: 0.5 });
    expect(two.blended).toEqual(['mixamorig:Spine1']);
    const four = buildBoneMap(names, parents, HUMANOID);
    expect(four.drives.get('mixamorig:Spine')).toEqual({ kind: 'part', part: 'spine_lumbar' });
    expect(four.drives.get('mixamorig:Spine2')).toEqual({ kind: 'part', part: 'spine_upper' });
    expect(four.drives.get('mixamorig:Spine1')).toEqual({ kind: 'blend', a: 'spine_lower', b: 'spine_thoracic', t: 0.5 });
    // spine_lower / spine_thoracic are followed through the blend, not missing
    expect(four.missingParts).toEqual([]);
  });

  it('the automatic map and the helper distribute the spine the same way', () => {
    const { names, parents } = chain(UNREAL);
    const a = autoDrives(names, parents, HUMANOID);
    const out = new Map<string, BoneDrive>();
    distributeSpine(['spine_01', 'spine_02', 'spine_03'], ['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'], out);
    for (const [k, v] of out) expect(a.get(k)).toEqual(v);
  });

  it('overrides replace a mapping and are validated', () => {
    const { names, parents } = chain(MIXAMO);
    const m = buildBoneMap(names, parents, HUMANOID, { overrides: { hand_l: 'mixamorig:LeftHandThumb1' } });
    expect(part(m, 'hand_l')).toBe('mixamorig:LeftHandThumb1');
    expect(m.drives.get('mixamorig:LeftHand')).toBeUndefined();
    expect(() => buildBoneMap(names, parents, HUMANOID, { overrides: { hand_l: 'nope' } })).toThrow(/not in the skeleton/);
    expect(() => buildBoneMap(names, parents, HUMANOID, { overrides: { wing_l: 'mixamorig:Hips' } })).toThrow(/unknown rig part/);
  });

  it('a custom spine chain wins over the table', () => {
    const { names, parents } = chain(MIXAMO);
    const m = buildBoneMap(names, parents, HUMANOID, { spine: ['mixamorig:Spine1', 'mixamorig:Spine2'] });
    expect(m.drives.get('mixamorig:Spine1')).toEqual({ kind: 'part', part: 'spine_lumbar' });
    expect(m.drives.get('mixamorig:Spine2')).toEqual({ kind: 'part', part: 'spine_upper' });
    expect(m.drives.get('mixamorig:Spine')).toBeUndefined();
  });

  it('reports parts without a bone and refuses a skeleton without pelvis or thighs', () => {
    const { names, parents } = chain(MIXAMO.filter((n) => !/Hand$|Neck/.test(n)));
    const m = buildBoneMap(names, parents, HUMANOID);
    expect(m.missingParts).toEqual(expect.arrayContaining(['hand_l', 'hand_r', 'neck']));
    expect(() => buildBoneMap(['a', 'b'], [-1, 0], HUMANOID)).toThrow(/pelvis/);
    expect(() => buildBoneMap(['hips', 'spine'], [-1, 0], HUMANOID)).toThrow(/thigh/);
  });

  it('matches names ignoring namespace, case and separators', () => {
    const names = ['Armature|Hips', 'Armature|Spine', 'Armature|Spine1', 'Armature|Left_Up_Leg', 'Armature|RightUpLeg'];
    const m = buildBoneMap(names, [-1, 0, 1, 0, 0], HUMANOID, { table: 'mixamo' });
    expect(part(m, 'pelvis')).toBe('Armature|Hips');
    expect(part(m, 'thigh_l')).toBe('Armature|Left_Up_Leg');
    expect(part(m, 'thigh_r')).toBe('Armature|RightUpLeg');
  });
});
