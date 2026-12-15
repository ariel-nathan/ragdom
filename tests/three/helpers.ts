/** Shared helpers of the binding tests: a Mixamo-style T-pose skeleton as a SkinnedMesh, small quaternion maths, hashing. */
import * as THREE from 'three';

/** FNV-1a over the bit patterns of float arrays (and plain integers). */
export function hashFloats(h: number, a: ArrayLike<number>): number {
  const f = new Float32Array(1);
  const u = new Uint32Array(f.buffer);
  for (let i = 0; i < a.length; i++) {
    f[0] = a[i]!;
    h = Math.imul(h ^ u[0]!, 16777619) >>> 0;
  }
  return h;
}
export const HASH0 = 2166136261;

export type Q = [number, number, number, number];
export const qmul = (a: ArrayLike<number>, b: ArrayLike<number>): Q => [
  a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!,
  a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
  a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!,
  a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!,
];
export const qconj = (a: ArrayLike<number>): Q => [-a[0]!, -a[1]!, -a[2]!, a[3]!];
export function qrot(q: ArrayLike<number>, v: ArrayLike<number>): [number, number, number] {
  const r = qmul(qmul(q, [v[0]!, v[1]!, v[2]!, 0]), qconj(q));
  return [r[0], r[1], r[2]];
}
export function qaxis(ax: number, ay: number, az: number, angle: number): Q {
  const l = Math.hypot(ax, ay, az), s = Math.sin(angle / 2) / l;
  return [ax * s, ay * s, az * s, Math.cos(angle / 2)];
}
/** Angle (rad) between two rotations. */
export function qangle(a: ArrayLike<number>, b: ArrayLike<number>): number {
  // from the relative rotation conj(b) * a: 2 atan2(|vector part|, |w|). (2 acos(|a . b|) has a noise floor of about
  // 1e-3 rad from rounding in the dot product near 1: with the arms' 3 deg rest abduction a float32 bone rotation read 5.3e-4
  // where the true difference is far below it.)
  const w = b[3]! * a[3]! + b[0]! * a[0]! + b[1]! * a[1]! + b[2]! * a[2]!;
  const x = b[3]! * a[0]! - b[0]! * a[3]! - b[1]! * a[2]! + b[2]! * a[1]!;
  const y = b[3]! * a[1]! - b[1]! * a[3]! - b[2]! * a[0]! + b[0]! * a[2]!;
  const z = b[3]! * a[2]! - b[2]! * a[3]! - b[0]! * a[1]! + b[1]! * a[0]!;
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w));
}

/** Seeded pseudo random numbers for test poses. */
export function lcg(seed: number): () => number {
  let s = seed >>> 0;
  return () => { s = (Math.imul(s, 1664525) + 1013904223) >>> 0; return s / 4294967296; };
}

export interface ToyModel { readonly root: THREE.Group; readonly mesh: THREE.SkinnedMesh; readonly names: string[] }

/**
 * A Mixamo-named T-pose humanoid (about 1.8 m, hip height 0.95 m, arms along X, facing +Z, left at +X), as a SkinnedMesh
 * with one small tetrahedron per bone weighted fully to it. Fingers and toes are single end bones.
 */
export function mixamoToy(prefix = 'mixamorig:'): ToyModel {
  const root = new THREE.Group();
  const bones: THREE.Bone[] = [];
  const add = (name: string, parent: THREE.Bone | undefined, x: number, y: number, z: number): THREE.Bone => {
    const b = new THREE.Bone();
    b.name = prefix + name;
    // world position given: store as local to the parent
    b.position.set(x, y, z);
    if (parent) { b.position.sub(worldOf.get(parent)!); parent.add(b); }
    worldOf.set(b, new THREE.Vector3(x, y, z));
    bones.push(b);
    return b;
  };
  const worldOf = new Map<THREE.Bone, THREE.Vector3>();
  const hips = add('Hips', undefined, 0, 0.95, 0);
  const spine = add('Spine', hips, 0, 1.05, 0);
  const spine1 = add('Spine1', spine, 0, 1.2, 0);
  const spine2 = add('Spine2', spine1, 0, 1.35, 0);
  const neck = add('Neck', spine2, 0, 1.5, 0);
  const head = add('Head', neck, 0, 1.6, 0);
  add('HeadTop_End', head, 0, 1.85, 0);
  for (const [side, sx] of [['Left', 1], ['Right', -1]] as const) {
    const sh = add(`${side}Shoulder`, spine2, sx * 0.05, 1.46, 0);
    const arm = add(`${side}Arm`, sh, sx * 0.2, 1.46, 0);
    const fore = add(`${side}ForeArm`, arm, sx * 0.5, 1.46, 0);
    const hand = add(`${side}Hand`, fore, sx * 0.75, 1.46, 0);
    add(`${side}HandMiddle1`, hand, sx * 0.85, 1.46, 0);
    const up = add(`${side}UpLeg`, hips, sx * 0.1, 0.92, 0);
    const leg = add(`${side}Leg`, up, sx * 0.1, 0.5, 0);
    const foot = add(`${side}Foot`, leg, sx * 0.1, 0.1, 0);
    add(`${side}ToeBase`, foot, sx * 0.1, 0.0, 0.15);
  }
  root.add(hips);
  root.updateMatrixWorld(true);
  // one tetrahedron per bone, weighted to it
  const pos: number[] = [], si: number[] = [], sw: number[] = [], idx: number[] = [];
  bones.forEach((b, i) => {
    const w = worldOf.get(b)!;
    const base = pos.length / 3;
    for (const d of [[0.02, 0, 0], [-0.02, 0, 0.02], [-0.02, 0, -0.02], [0, 0.04, 0]]) {
      pos.push(w.x + d[0]!, w.y + d[1]!, w.z + d[2]!);
      si.push(i, 0, 0, 0); sw.push(1, 0, 0, 0);
    }
    idx.push(base, base + 1, base + 2, base, base + 3, base + 1, base + 1, base + 3, base + 2, base + 2, base + 3, base);
  });
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('skinIndex', new THREE.Uint16BufferAttribute(si, 4));
  g.setAttribute('skinWeight', new THREE.Float32BufferAttribute(sw, 4));
  g.setIndex(idx);
  g.computeVertexNormals();
  const mesh = new THREE.SkinnedMesh(g, new THREE.MeshStandardMaterial());
  mesh.add(hips);
  const skeleton = new THREE.Skeleton(bones);
  mesh.bind(skeleton);
  root.add(mesh);
  root.updateMatrixWorld(true);
  return { root, mesh, names: bones.map((b) => b.name) };
}
