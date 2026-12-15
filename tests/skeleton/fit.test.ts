import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid';
import { SkeletonFit } from '../../src/skeleton/fit';
import { autoDrives } from '../../src/skeleton/humanoidMap';
import { buildMannequin } from '../../src/skeleton/mannequin';
import { m4Point, qMul, qRot } from '../../src/skeleton/math';
import type { BindSkeleton } from '../../src/skeleton/types';

const rig = HUMANOID;
const P = rig.parts.length;
const pidx = (n: string): number => rig.parts.findIndex((p) => p.name === n);
const anchorOf = (n: string): readonly number[] => rig.parts[pidx(n)]!.joint!.anchor;

/** A frame (7 floats per part, in rig part order) for the rest pose. */
function restFrame(): Float32Array {
  const f = new Float32Array(P * 7);
  rig.parts.forEach((p, i) => { f.set(p.position, i * 7); f.set(p.rotation, i * 7 + 3); });
  return f;
}
const identityMap = Int32Array.from({ length: P }, (_, i) => i);

/** Apply a rigid transform (q, t) to part i of a frame about the world origin. */
function moveParts(f: Float32Array, parts: number[], q: number[], t: number[], pivot = [0, 0, 0]): void {
  for (const i of parts) {
    const p = [f[i * 7]! - pivot[0]!, f[i * 7 + 1]! - pivot[1]!, f[i * 7 + 2]! - pivot[2]!];
    qRot(q, 0, p, 0, p, 0);
    for (let k = 0; k < 3; k++) f[i * 7 + k] = p[k]! + pivot[k]! + t[k]!;
    const r = [f[i * 7 + 3]!, f[i * 7 + 4]!, f[i * 7 + 5]!, f[i * 7 + 6]!];
    qMul(q, 0, r, 0, r, 0);
    f.set(r, i * 7 + 3);
  }
}

/** CPU linear blend skinning with the fit's skin matrices. */
function skinVertex(fit: SkeletonFit, pos: Float32Array, si: ArrayLike<number>, sw: ArrayLike<number>, v: number, out: number[]): void {
  out[0] = 0; out[1] = 0; out[2] = 0;
  const t = [0, 0, 0];
  for (let k = 0; k < 4; k++) {
    const w = sw[v * 4 + k]!;
    if (w <= 0) continue;
    m4Point(fit.skin, si[v * 4 + k]! * 16, pos, v * 3, t, 0);
    out[0]! += w * t[0]!; out[1]! += w * t[1]!; out[2]! += w * t[2]!;
  }
}

describe('procedural mannequin', () => {
  const m = buildMannequin(rig);
  const fit = new SkeletonFit(rig, m);

  it('is bound in the rig rest pose: no stretch, baking changes nothing', () => {
    for (let b = 0; b < fit.boneCount; b++) expect(fit.boneStretch[b]).toBeCloseTo(1, 9);
    const baked = fit.bake(m.positions, m.skinIndex, m.skinWeight, 4);
    let max = 0;
    for (let i = 0; i < m.positions.length; i++) max = Math.max(max, Math.abs(baked.positions[i]! - m.positions[i]!));
    expect(max).toBeLessThan(1e-5);
  });

  it('has normalised weights and draws the torso in 4 bands with a skinned belly', () => {
    for (let v = 0; v < m.positions.length / 3; v++) {
      const s = m.skinWeight[v * 4]! + m.skinWeight[v * 4 + 1]! + m.skinWeight[v * 4 + 2]! + m.skinWeight[v * 4 + 3]!;
      expect(s).toBeCloseTo(1, 5);
    }
    const names = m.pieces.map((p) => p.name);
    for (const n of ['pelvis', 'waist', 'belly', 'chest', 'neck', 'head', 'hand_l', 'foot_r']) expect(names).toContain(n);
    const belly = m.pieces.find((p) => p.name === 'belly')!;
    const bones = new Set<number>();
    for (let v = belly.vertexStart; v < belly.vertexStart + belly.vertexCount; v++) if (m.skinWeight[v * 4]! < 0.99) bones.add(m.skinIndex[v * 4]!);
    expect(bones.size).toBeGreaterThan(0); // blended vertices exist
  });

  it('moves rigidly with the whole body (translation + yaw), blended vertices included', () => {
    const f = restFrame();
    const yaw = [0, Math.sin(0.6), 0, Math.cos(0.6)];
    moveParts(f, [...Array(P).keys()], yaw, [1.3, 0.2, -0.7]);
    fit.update(f, identityMap);
    const out = [0, 0, 0], exp = [0, 0, 0];
    let max = 0;
    for (let v = 0; v < m.positions.length / 3; v += 7) {
      skinVertex(fit, m.positions, m.skinIndex, m.skinWeight, v, out);
      qRot(yaw, 0, m.positions, v * 3, exp, 0);
      exp[0]! += 1.3; exp[1]! += 0.2; exp[2]! += -0.7;
      max = Math.max(max, Math.hypot(out[0]! - exp[0]!, out[1]! - exp[1]!, out[2]! - exp[2]!));
    }
    expect(max).toBeLessThan(1e-5);
  });

  it('a bent elbow carries the forearm and hand about the elbow joint', () => {
    const f = restFrame();
    const el = anchorOf('forearm_l');
    const q = [-Math.sin(Math.PI / 4), 0, 0, Math.cos(Math.PI / 4)]; // 90 deg flexion (about -X)
    moveParts(f, [pidx('forearm_l'), pidx('hand_l')], q, [0, 0, 0], [...el]);
    fit.update(f, identityMap);
    const hand = m.pieces.find((p) => p.name === 'hand_l')!;
    const out = [0, 0, 0], exp = [0, 0, 0];
    for (let v = hand.vertexStart; v < hand.vertexStart + hand.vertexCount; v += 5) {
      skinVertex(fit, m.positions, m.skinIndex, m.skinWeight, v, out);
      const rel = [m.positions[v * 3]! - el[0]!, m.positions[v * 3 + 1]! - el[1]!, m.positions[v * 3 + 2]! - el[2]!];
      qRot(q, 0, rel, 0, exp, 0);
      expect(Math.hypot(out[0]! - exp[0]! - el[0]!, out[1]! - exp[1]! - el[1]!, out[2]! - exp[2]! - el[2]!)).toBeLessThan(1e-5);
    }
    // the hand ends up in front of the elbow (+Z), at elbow height
    skinVertex(fit, m.positions, m.skinIndex, m.skinWeight, hand.vertexStart + Math.floor(hand.vertexCount / 2), out);
    expect(out[2]!).toBeGreaterThan(el[2]! + 0.2);
  });
});

/** A Mixamo-named T-pose skeleton in centimetres, facing -Z (so the fitter must turn it), with fingers and toes. */
function mixamoTPose(): BindSkeleton & { heads: number[][] } {
  const bones: [string, string | null, number[]][] = [
    ['Hips', null, [0, 100, 0]], ['Spine', 'Hips', [0, 110, 0]], ['Spine1', 'Spine', [0, 122, 0]], ['Spine2', 'Spine1', [0, 134, 0]],
    ['Neck', 'Spine2', [0, 150, 0]], ['Head', 'Neck', [0, 160, 0]], ['HeadTop_End', 'Head', [0, 180, 0]],
  ];
  for (const [s, x] of [['Left', 1], ['Right', -1]] as const) {
    bones.push(
      [`${s}Shoulder`, 'Spine2', [6 * x, 145, 0]], [`${s}Arm`, `${s}Shoulder`, [18 * x, 145, 0]], [`${s}ForeArm`, `${s}Arm`, [45 * x, 145, 0]],
      [`${s}Hand`, `${s}ForeArm`, [70 * x, 145, 0]], [`${s}HandMiddle1`, `${s}Hand`, [79 * x, 145, 0]], [`${s}HandMiddle2`, `${s}HandMiddle1`, [83 * x, 145, 0]],
      [`${s}UpLeg`, 'Hips', [9 * x, 95, 0]], [`${s}Leg`, `${s}UpLeg`, [9 * x, 52, 0]], [`${s}Foot`, `${s}Leg`, [9 * x, 8, 0]],
      [`${s}ToeBase`, `${s}Foot`, [9 * x, 1, 12]], [`${s}Toe_End`, `${s}ToeBase`, [9 * x, 1, 20]],
    );
  }
  // face -Z: x -> -x, z -> -z
  const heads = bones.map(([, , p]) => [-p[0]!, p[1]!, -p[2]!]);
  const names = bones.map(([n]) => `mixamorig:${n}`);
  const parents = bones.map(([, par]) => (par === null ? -1 : bones.findIndex(([n]) => n === par)));
  const bindWorld = new Float64Array(bones.length * 16);
  heads.forEach((h, i) => {
    // bone axes: arbitrary rotation (90 deg about Z) and the cm scale of an FBX export, to prove neither matters
    const o = i * 16, s = 1;
    bindWorld.set([0, s, 0, 0, -s, 0, 0, 0, 0, 0, s, 0, h[0]!, h[1]!, h[2]!, 1], o);
  });
  return { names, parents, bindWorld, heads };
}

describe('fitting an imported T-pose skeleton (Mixamo names, cm, facing -Z)', () => {
  const sk = mixamoTPose();
  const fit = new SkeletonFit(rig, sk);
  const bi = (n: string): number => sk.names.indexOf(`mixamorig:${n}`);
  const head = (b: number): number[] => [fit.fitWorld[b * 16 + 12]!, fit.fitWorld[b * 16 + 13]!, fit.fitWorld[b * 16 + 14]!];

  it('maps the bones (spine chain spread over the four trunk parts) and turns it to face +Z', () => {
    expect(fit.turned).toBe(true);
    expect(fit.globalScale).toBeCloseTo(anchorOf('thigh_l')[1]! / 95, 6);
    expect(fit.boneDriveKind[bi('Spine1')]).toBe('blend');
    expect(fit.boneDriveKind[bi('LeftHandMiddle1')]).toBe('follow');
    expect(fit.bonePart[bi('LeftForeArm')]).toBe(pidx('forearm_l'));
    expect(fit.bonePart[bi('RightUpLeg')]).toBe(pidx('thigh_r'));
    expect(fit.bonePart[bi('Spine2')]).toBe(pidx('spine_upper'));
  });

  it('puts every driven joint on the physics joint anchor', () => {
    for (const [bone, part] of [['LeftArm', 'upperarm_l'], ['LeftForeArm', 'forearm_l'], ['LeftHand', 'hand_l'], ['RightLeg', 'shin_r'], ['RightFoot', 'foot_r'], ['Neck', 'neck'], ['Spine', 'spine_lumbar'], ['LeftShoulder', 'clavicle_l']] as const) {
      const h = head(bi(bone)), a = anchorOf(part);
      expect(Math.hypot(h[0]! - a[0]!, h[1]! - a[1]!, h[2]! - a[2]!)).toBeLessThan(1e-9);
    }
  });

  it('brings the T-pose arms down to the rig rest pose and stretches mesh vertices into rig proportions', () => {
    // a vertex at mid forearm, weighted to LeftForeArm, lands between the rig's elbow and wrist
    const midForearm = [-(45 + 70) / 2, 145, 0];
    const si = [bi('LeftForeArm'), 0, 0, 0], sw = [1, 0, 0, 0];
    const out = fit.bake(midForearm, si, sw, 4).positions;
    const el = anchorOf('forearm_l'), wr = anchorOf('hand_l');
    // (the rig's rest arm hangs a few degrees abducted: the midpoint, not the elbow's x)
    expect(out[0]).toBeCloseTo((el[0]! + wr[0]!) / 2, 6);
    expect(out[1]).toBeCloseTo((el[1]! + wr[1]!) / 2, 6);
    expect(out[2]).toBeCloseTo(0, 6);
    // a fingertip-side vertex follows the hand and points down
    const finger = fit.bake([-81, 145, 0], [bi('LeftHandMiddle1'), 0, 0, 0], [1, 0, 0, 0], 4).positions;
    expect(finger[1]).toBeLessThan(wr[1]!);
    // on the forearm's line (forearm and hand are collinear at rest)
    expect(finger[0]).toBeCloseTo(wr[0]! + ((wr[0]! - el[0]!) / (el[1]! - wr[1]!)) * (wr[1]! - finger[1]!), 2);
  });

  it('at rest every skinning matrix is the identity; moving one part moves only its bones', () => {
    fit.update(restFrame(), identityMap);
    for (let i = 0; i < fit.skin.length; i++) expect(fit.skin[i]).toBeCloseTo(i % 16 % 5 === 0 ? 1 : 0, 5);
    const f = restFrame();
    moveParts(f, [pidx('hand_l')], [0, 0, Math.sin(0.4), Math.cos(0.4)], [0, 0, 0], [...anchorOf('hand_l')]);
    fit.update(f, identityMap);
    const moved = (b: number): boolean => Math.abs(fit.skin[b * 16]! - 1) > 1e-4 || Math.abs(fit.skin[b * 16 + 12]!) > 1e-4;
    expect(moved(bi('LeftHand'))).toBe(true);
    expect(moved(bi('LeftHandMiddle2'))).toBe(true); // follows its parent
    expect(moved(bi('LeftForeArm'))).toBe(false);
    expect(moved(bi('RightHand'))).toBe(false);
  });

  it("'none' proportions keeps the mesh's own segment lengths", () => {
    const f2 = new SkeletonFit(rig, sk, { proportions: 'none' });
    const a = bi('LeftForeArm') * 16 + 12, b = bi('LeftHand') * 16 + 12, w = f2.fitWorld;
    expect(Math.hypot(w[a]! - w[b]!, w[a + 1]! - w[b + 1]!, w[a + 2]! - w[b + 2]!)).toBeCloseTo(25 * f2.globalScale, 6);
  });
});

describe('bone-name conventions', () => {
  const chain = (names: string[]): number[] => names.map((_, i) => i - 1);
  it('VRM', () => {
    const names = ['hips', 'spine', 'chest', 'upperChest', 'neck', 'head', 'leftShoulder', 'leftUpperArm', 'leftLowerArm', 'leftHand', 'rightUpperLeg', 'rightLowerLeg', 'rightFoot', 'rightToes'];
    const d = autoDrives(names, chain(names), rig);
    expect(d.get('leftLowerArm')).toEqual({ kind: 'part', part: 'forearm_l' });
    expect(d.get('rightLowerLeg')).toEqual({ kind: 'part', part: 'shin_r' });
    expect(d.get('chest')).toEqual({ kind: 'blend', a: 'spine_lower', b: 'spine_thoracic', t: 0.5 });
    expect(d.get('upperChest')).toEqual({ kind: 'part', part: 'spine_upper' });
    expect(d.has('rightToes')).toBe(false);
  });
  it('Unreal / MPFB game_engine', () => {
    const names = ['root', 'pelvis', 'spine_01', 'spine_02', 'spine_03', 'neck_01', 'head', 'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l', 'thigh_r', 'calf_r', 'foot_r', 'ball_r'];
    const d = autoDrives(names, chain(names), rig);
    expect(d.get('pelvis')).toEqual({ kind: 'part', part: 'pelvis' });
    expect(d.get('calf_r')).toEqual({ kind: 'part', part: 'shin_r' });
    expect(d.get('lowerarm_l')).toEqual({ kind: 'part', part: 'forearm_l' });
    expect(d.get('spine_01')).toEqual({ kind: 'part', part: 'spine_lumbar' });
    expect(d.has('root')).toBe(false);
  });
});
