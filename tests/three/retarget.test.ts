/**
 * Retarget maths: the skeleton fit driven by physics body poses. A known pose goes in, bone transforms come out, and an
 * independent recomputation (rest offsets from the rig definition) must agree; then the body poses are recovered from the
 * bones (round trip). Both the 19-part and the 21-part body, and the Three.js skin layer on top.
 */
import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createHumanoid } from '../../src/rig/variants.js';
import type { RigDefinition } from '../../src/rig/types.js';
import { SkeletonFit } from '../../src/skeleton/fit.js';
import { buildMannequin } from '../../src/skeleton/mannequin.js';
import { m4Decompose } from '../../src/skeleton/math.js';
import { RagdomSkinSource } from '../../src/three/skin.js';
import { buildBoneMap } from '../../src/three/boneMap.js';
import { lcg, mixamoToy, qaxis, qangle, qconj, qmul, qrot } from './helpers.js';
import type { Q } from './helpers.js';

const RIGS: [string, RigDefinition][] = [['19 parts', HUMANOID], ['21 parts', createHumanoid({ spineSegments: 4 })]];

/** Pose frame (7 floats per part): the rest pose moved by `move(part rest position, rest rotation)`. */
function frameOf(rig: RigDefinition, move: (pos: number[], rot: Q, i: number) => { pos: number[]; rot: Q }): Float32Array {
  const f = new Float32Array(rig.parts.length * 7);
  rig.parts.forEach((p, i) => {
    const r = move([...p.position], [...p.rotation] as Q, i);
    f.set(r.pos, i * 7); f.set(r.rot, i * 7 + 3);
  });
  return f;
}
const identityMap = (n: number): Int32Array => Int32Array.from({ length: n }, (_, i) => i);

function boneWorldOf(fit: SkeletonFit, b: number): { pos: number[]; rot: Q } {
  const pos = [0, 0, 0], rot: Q = [0, 0, 0, 1];
  m4Decompose(fit.boneWorld, b * 16, pos, 0, rot, 0);
  return { pos, rot };
}
function fitWorldOf(fit: SkeletonFit, b: number): { pos: number[]; rot: Q } {
  const pos = [0, 0, 0], rot: Q = [0, 0, 0, 1];
  m4Decompose(fit.fitWorld, b * 16, pos, 0, rot, 0);
  return { pos, rot };
}

describe.each(RIGS)('retarget maths, %s', (_name, rig) => {
  const m = buildMannequin(rig);
  const fit = new SkeletonFit(rig, m);
  const map = identityMap(rig.parts.length);

  it('the rest pose gives the fitted bind pose', () => {
    fit.update(frameOf(rig, (pos, rot) => ({ pos, rot })), map);
    for (let b = 0; b < fit.boneCount; b++) {
      for (let k = 0; k < 16; k++) expect(fit.boneWorld[b * 16 + k]!).toBeCloseTo(fit.fitWorld[b * 16 + k]!, 4);
    }
  });

  it('a rigid move of the whole body moves every bone the same way', () => {
    const T = qaxis(0.3, 1, -0.2, 0.7), t = [1.5, 0.2, -2];
    fit.update(frameOf(rig, (pos, rot) => {
      const p = qrot(T, pos);
      return { pos: [p[0] + t[0]!, p[1] + t[1]!, p[2] + t[2]!], rot: qmul(T, rot) };
    }), map);
    for (let b = 0; b < fit.boneCount; b++) {
      const w = boneWorldOf(fit, b), r = fitWorldOf(fit, b);
      const e = qrot(T, r.pos);
      expect(w.pos[0]).toBeCloseTo(e[0] + t[0]!, 4); expect(w.pos[1]).toBeCloseTo(e[1] + t[1]!, 4); expect(w.pos[2]).toBeCloseTo(e[2] + t[2]!, 4);
      expect(qangle(w.rot, qmul(T, r.rot))).toBeLessThan(1e-3);
    }
  });

  it('a known random pose: bones equal body motion times the rest offset, and the bodies come back out of the bones', () => {
    const rnd = lcg(7);
    const motion: { A: Q; pos: number[] }[] = [];
    const frame = frameOf(rig, (pos, rot, i) => {
      const A = qaxis(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5, (rnd() - 0.5) * 2);
      const d = [(rnd() - 0.5) * 0.3, (rnd() - 0.5) * 0.3, (rnd() - 0.5) * 0.3];
      const p = [pos[0]! + d[0]!, pos[1]! + d[1]!, pos[2]! + d[2]!];
      motion[i] = { A, pos: p };
      return { pos: p, rot: qmul(A, rot) };
    });
    fit.update(frame, map);
    let driven = 0;
    for (let b = 0; b < fit.boneCount; b++) {
      const p = fit.bonePart[b]!;
      if (p < 0 || fit.boneDriveKind[b] !== 'part') continue;
      driven++;
      const part = rig.parts[p]!;
      const { A, pos } = motion[p]!;
      const r = fitWorldOf(fit, b);
      // expected: world = A * (fit - restPos) + bodyPos (A about the body's centre of mass), rotation A * fitRot
      const off = qrot(A, [r.pos[0]! - part.position[0], r.pos[1]! - part.position[1], r.pos[2]! - part.position[2]]);
      const w = boneWorldOf(fit, b);
      for (let k = 0; k < 3; k++) expect(w.pos[k]!).toBeCloseTo(pos[k]! + off[k]!, 4);
      expect(qangle(w.rot, qmul(A, r.rot))).toBeLessThan(1e-3);
      // round trip: the body's rotation and position recovered from the bone
      const A2 = qmul(w.rot, qconj(r.rot));
      expect(qangle(qmul(A2, part.rotation as unknown as Q), [frame[p * 7 + 3]!, frame[p * 7 + 4]!, frame[p * 7 + 5]!, frame[p * 7 + 6]!])).toBeLessThan(1e-3);
      const back = qrot(A2, [r.pos[0]! - part.position[0], r.pos[1]! - part.position[1], r.pos[2]! - part.position[2]]);
      for (let k = 0; k < 3; k++) expect(w.pos[k]! - back[k]!).toBeCloseTo(frame[p * 7 + k]!, 4);
    }
    expect(driven).toBe(rig.parts.length);
  });

  it('joints of the fitted skeleton sit on the rig anchors (rig dimensions read at runtime)', () => {
    fit.update(null, null);
    rig.parts.forEach((part, p) => {
      if (!part.joint) return;
      const b = fit.partBone[p]!;
      const r = fitWorldOf(fit, b);
      for (let k = 0; k < 3; k++) expect(r.pos[k]!).toBeCloseTo(part.joint.anchor[k]!, 5);
    });
  });
});

describe('a model skeleton (Mixamo names, T-pose) fitted to the rig', () => {
  for (const [name, rig] of RIGS) {
    it(`${name}: joints land on the rig anchors, the mesh is scaled to the rig, limbs follow their bodies`, () => {
      const toy = mixamoToy();
      const src = RagdomSkinSource.fromModel(toy.root, rig);
      expect(src.boneMap!.missingParts).toEqual([]);
      const fit = src.makeFit();
      rig.parts.forEach((part, p) => {
        if (!part.joint) return;
        const b = fit.partBone[p]!;
        // a 3-bone spine over 4 trunk parts follows two of them rigidly and blends the middle ones
        if (b < 0) { expect(['spine_lower', 'spine_thoracic']).toContain(part.name); return; }
        const r = fitWorldOf(fit, b);
        // bones of a part chain are stretched onto the rig's segments: the joint is where the physics joint is
        for (let k = 0; k < 3; k++) expect(r.pos[k]!).toBeCloseTo(part.joint.anchor[k]!, 4);
      });
      // pose: left upper arm raised 90 degrees about +Z; its bone follows, the right one does not
      const rest = frameOf(rig, (pos, rot) => ({ pos, rot }));
      const li = rig.parts.findIndex((p) => p.name === 'upperarm_l');
      const A = qaxis(0, 0, 1, Math.PI / 2);
      const moved = Float32Array.from(rest);
      const anchor = rig.parts[li]!.joint!.anchor;
      const rel = qrot(A, [rig.parts[li]!.position[0] - anchor[0], rig.parts[li]!.position[1] - anchor[1], rig.parts[li]!.position[2] - anchor[2]]);
      moved.set([anchor[0] + rel[0], anchor[1] + rel[1], anchor[2] + rel[2]], li * 7);
      moved.set(qmul(A, rig.parts[li]!.rotation as unknown as Q), li * 7 + 3);
      fit.update(moved, identityMap(rig.parts.length));
      const bl = fit.partBone[li]!, br = fit.partBone[rig.parts.findIndex((p) => p.name === 'upperarm_r')]!;
      expect(qangle(boneWorldOf(fit, bl).rot, qmul(A, fitWorldOf(fit, bl).rot))).toBeLessThan(1e-3);
      expect(qangle(boneWorldOf(fit, br).rot, fitWorldOf(fit, br).rot)).toBeLessThan(1e-3);
      src.dispose();
    });
  }

  it('explicit bone map overrides and a blended middle spine bone', () => {
    const toy = mixamoToy();
    const parents = toy.mesh.skeleton.bones.map((b) => toy.mesh.skeleton.bones.indexOf(b.parent as THREE.Bone));
    const map = buildBoneMap(toy.names, parents, createHumanoid({ spineSegments: 4 }), { table: 'mixamo' });
    // 3 spine bones over 4 trunk parts: first and last on the ends, the middle one blends parts 1 and 2 at t = 0.5
    expect(map.drives.get('mixamorig:Spine')).toEqual({ kind: 'part', part: 'spine_lumbar' });
    expect(map.drives.get('mixamorig:Spine2')).toEqual({ kind: 'part', part: 'spine_upper' });
    const mid = map.drives.get('mixamorig:Spine1')!;
    expect(mid.kind).toBe('blend');
    if (mid.kind === 'blend') expect([mid.a, mid.b, mid.t]).toEqual(['spine_lower', 'spine_thoracic', 0.5]);
  });
});

describe('RagdomSkin bones against the fit (Three.js layer)', () => {
  it('the skinned vertices of a mannequin part move with their body', () => {
    const rig = HUMANOID;
    const src = RagdomSkinSource.mannequin(rig);
    const fit = src.makeFit();
    const rnd = lcg(3);
    const frame = frameOf(rig, (pos, rot) => {
      const A = qaxis(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5, (rnd() - 0.5) * 1.5);
      return { pos: [pos[0]! + 0.1, pos[1]! + 0.05, pos[2]! - 0.2], rot: qmul(A, rot) };
    });
    fit.update(frame, identityMap(rig.parts.length));
    // THREE: build a skeleton with the fit's matrices and skin one rigid vertex per bone by hand
    const g = src.parts[0]!.geometry;
    const pos = g.attributes.position!, si = g.attributes.skinIndex!, sw = g.attributes.skinWeight!;
    const bind = new THREE.Matrix4(), world = new THREE.Matrix4(), inv = new THREE.Matrix4();
    let checked = 0;
    for (let v = 0; v < pos.count && checked < 200; v += 7) {
      if (sw.getX(v) < 0.999) continue;
      const b = si.getX(v);
      const p = fit.bonePart[b]!;
      const rest = new THREE.Vector3().fromBufferAttribute(pos, v);
      // skinning matrix = bone world * inverse(fit world)
      world.fromArray(fit.boneWorld, b * 16);
      inv.fromArray(fit.fitInverse, b * 16);
      bind.multiplyMatrices(world, inv);
      const out = rest.clone().applyMatrix4(bind);
      // independent: the part's rigid motion from rest, applied to the vertex
      const part = rig.parts[p]!;
      const A = qmul([frame[p * 7 + 3]!, frame[p * 7 + 4]!, frame[p * 7 + 5]!, frame[p * 7 + 6]!], qconj(part.rotation as unknown as Q));
      const r = qrot(A, [rest.x - part.position[0], rest.y - part.position[1], rest.z - part.position[2]]);
      expect(out.x).toBeCloseTo(frame[p * 7]! + r[0], 3);
      expect(out.y).toBeCloseTo(frame[p * 7 + 1]! + r[1], 3);
      expect(out.z).toBeCloseTo(frame[p * 7 + 2]! + r[2], 3);
      checked++;
    }
    expect(checked).toBeGreaterThan(20);
    src.dispose();
  });
});
