/**
 * Procedural mannequin ("dummy"): the physics shapes drawn as smooth rounded volumes, generated from the rig's own
 * dimensions (no asset, no licence). Capsule limbs with a gentle taper, bevelled-box hands and feet, an egg head on
 * a short neck, and the torso as stacked rounded bands (chest, upper belly, waist, pelvis "briefs"), leaving small
 * gaps or overlaps at the joints as an artist's dummy does.
 *
 * The rig has two torso bodies between pelvis and neck; the upper-belly band is SKINNED across them (its weights
 * blend spine_lower -> spine_upper with height), so it bends between the two simulated boxes. Every other piece is
 * rigid on its own part (weight 1). One bone per rig part, bound in the rig rest pose, so it goes through
 * SkeletonFit unchanged (stretch 1, no alignment).
 */
import type { Vec3 } from '../core/types.js';
import type { RigDefinition } from '../rig/types.js';
import type { BindSkeleton } from './types.js';

export interface MannequinPiece {
  readonly name: string;
  /** Rig part the piece mostly belongs to (for measurement and tinting). */
  readonly part: string;
  readonly side: 'l' | 'r' | 'c';
  /** Triangle index range (into `indices`, in indices, not triangles). */
  readonly start: number;
  readonly count: number;
  readonly vertexStart: number;
  readonly vertexCount: number;
}

export interface SkinnedMeshData extends BindSkeleton {
  readonly positions: Float32Array;
  readonly normals: Float32Array;
  readonly indices: Uint32Array;
  /** 4 influences per vertex. */
  readonly skinIndex: Uint16Array;
  readonly skinWeight: Float32Array;
  readonly pieces: readonly MannequinPiece[];
}

type Weights = (p: Vec3) => Record<string, number>;

const smooth = (t: number): number => { const x = Math.min(1, Math.max(0, t)); return x * x * (3 - 2 * x); };

class Builder {
  pos: number[] = []; idx: number[] = []; si: number[] = []; sw: number[] = [];
  pieces: MannequinPiece[] = [];
  constructor(private readonly bone: Map<string, number>) {}

  private push(name: string, part: string, side: 'l' | 'r' | 'c', verts: Vec3[], tris: number[], weights: Weights): void {
    const base = this.pos.length / 3, start = this.idx.length;
    for (const v of verts) {
      this.pos.push(v[0], v[1], v[2]);
      const e = Object.entries(weights(v)).filter(([, x]) => x > 1e-4).sort((a, b) => b[1] - a[1]).slice(0, 4);
      const s = e.reduce((a, [, x]) => a + x, 0) || 1;
      for (let k = 0; k < 4; k++) {
        const pe = e[k];
        const b = pe ? this.bone.get(pe[0]) : 0;
        if (b === undefined) throw new Error(`mannequin: rig has no part ${pe![0]}`);
        this.si.push(b); this.sw.push(pe ? pe[1] / s : 0);
      }
    }
    for (const t of tris) this.idx.push(base + t);
    this.pieces.push({ name, part, side, start, count: tris.length, vertexStart: base, vertexCount: verts.length });
  }

  /**
   * Superellipsoid centred at c with half extents h in the frame (ex, ey, ez); `round` 1 = ellipsoid, small =
   * bevelled box (edge radius about round * min(h)). `shape(y01)` scales x/z by height (taper, egg).
   */
  blob(name: string, part: string, side: 'l' | 'r' | 'c', c: Vec3, h: Vec3, round: number, weights: Weights, shape?: (y01: number) => [number, number, number]): void {
    const LAT = 18, LON = 28;
    const verts: Vec3[] = [];
    const tris: number[] = [];
    const f = (x: number, e: number): number => Math.sign(x) * Math.abs(x) ** e;
    for (let i = 0; i <= LAT; i++) {
      const phi = -Math.PI / 2 + (i / LAT) * Math.PI;
      for (let j = 0; j < LON; j++) {
        const th = (j / LON) * Math.PI * 2;
        let x = f(Math.cos(phi), round) * f(Math.cos(th), round);
        const y = f(Math.sin(phi), round);
        let z = f(Math.cos(phi), round) * f(Math.sin(th), round);
        let dz = 0;
        if (shape) { const [sx, sz, oz] = shape((y + 1) / 2); x *= sx; z *= sz; dz = oz; }
        verts.push([c[0] + x * h[0], c[1] + y * h[1], c[2] + z * h[2] + dz]);
      }
    }
    for (let i = 0; i < LAT; i++) {
      for (let j = 0; j < LON; j++) {
        const a = i * LON + j, b = i * LON + ((j + 1) % LON), d = a + LON, e = b + LON;
        tris.push(a, d, b, b, d, e);
      }
    }
    this.push(name, part, side, verts, tris, weights);
  }

  /**
   * Capsule from a to b (end-cap centres) with radius r0 at a and r1 at b (a gently tapered capsule).
   */
  capsule(name: string, part: string, side: 'l' | 'r' | 'c', a: Vec3, b: Vec3, r0: number, r1: number, weights: Weights): void {
    const axis: Vec3 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const len = Math.hypot(...axis) || 1;
    const d: Vec3 = [axis[0] / len, axis[1] / len, axis[2] / len];
    const ref: Vec3 = Math.abs(d[1]) < 0.9 ? [0, 1, 0] : [0, 0, 1];
    const u0: Vec3 = [d[1] * ref[2] - d[2] * ref[1], d[2] * ref[0] - d[0] * ref[2], d[0] * ref[1] - d[1] * ref[0]];
    const ul = Math.hypot(...u0);
    const u: Vec3 = [u0[0] / ul, u0[1] / ul, u0[2] / ul];
    const v: Vec3 = [d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0]];
    const CAP = 8, MID = 6, LON = 24;
    const rings: { t: number; r: number }[] = [];
    // t = distance along the axis from a; hemisphere at a, cylinder (linear taper), hemisphere at b
    for (let i = 0; i <= CAP; i++) { const p = -Math.PI / 2 + (i / CAP) * (Math.PI / 2); rings.push({ t: r0 * Math.sin(p), r: r0 * Math.cos(p) }); }
    for (let i = 1; i < MID; i++) { const s = i / MID; rings.push({ t: s * len, r: r0 + (r1 - r0) * s }); }
    for (let i = 0; i <= CAP; i++) { const p = (i / CAP) * (Math.PI / 2); rings.push({ t: len + r1 * Math.sin(p), r: r1 * Math.cos(p) }); }
    const verts: Vec3[] = [];
    const tris: number[] = [];
    for (const { t, r } of rings) {
      for (let j = 0; j < LON; j++) {
        const th = (j / LON) * Math.PI * 2;
        const cu = Math.cos(th) * r, cv = Math.sin(th) * r;
        verts.push([a[0] + d[0] * t + u[0] * cu + v[0] * cv, a[1] + d[1] * t + u[1] * cu + v[1] * cv, a[2] + d[2] * t + u[2] * cu + v[2] * cv]);
      }
    }
    for (let i = 0; i + 1 < rings.length; i++) {
      for (let j = 0; j < LON; j++) {
        const p0 = i * LON + j, p1 = i * LON + ((j + 1) % LON), q0 = p0 + LON, q1 = p1 + LON;
        tris.push(p0, p1, q0, q0, p1, q1);
      }
    }
    this.push(name, part, side, verts, tris, weights);
  }
}

const only = (part: string): Weights => () => ({ [part]: 1 });

/** Build the dummy mannequin for a humanoid rig (standard part names; see src/rig/humanoid.ts). */
export function buildMannequin(rig: RigDefinition): SkinnedMeshData {
  const part = (n: string) => { const p = rig.parts.find((x) => x.name === n); if (!p) throw new Error(`mannequin: rig has no part ${n}`); return p; };
  const anchor = (n: string): Vec3 => part(n).joint?.anchor ?? part(n).position;
  const capsuleOf = (n: string): { a: Vec3; b: Vec3; r: number } => {
    const p = part(n);
    const s = p.shape;
    if (s.kind !== 'capsule') throw new Error(`mannequin: ${n} is not a capsule`);
    // capsule axis = local Y rotated by the rest rotation
    const [x, y, z, w] = p.rotation;
    const ay: Vec3 = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
    const c = p.position;
    return { a: [c[0] - ay[0] * s.halfHeight, c[1] - ay[1] * s.halfHeight, c[2] - ay[2] * s.halfHeight], b: [c[0] + ay[0] * s.halfHeight, c[1] + ay[1] * s.halfHeight, c[2] + ay[2] * s.halfHeight], r: s.radius };
  };
  const box = (n: string): { c: Vec3; h: Vec3 } => { const p = part(n); const s = p.shape; if (s.kind !== 'box') throw new Error(`mannequin: ${n} is not a box`); return { c: p.position, h: s.halfExtents }; };

  const names = rig.parts.map((p) => p.name);
  const bone = new Map(names.map((n, i) => [n, i]));
  const B = new Builder(bone);
  const GAP = 0.006; // visible seam between torso bands

  // --- torso bands (from the physics boxes) ---
  const pel = box('pelvis'), sl = box('spine_lower'), su = box('spine_upper');
  const yT = anchor('spine_upper')[1];
  const yP0 = pel.c[1] - pel.h[1], yP1 = pel.c[1] + pel.h[1];
  const yS0 = sl.c[1] - sl.h[1];
  const yU1 = su.c[1] + su.h[1];
  // pelvis "briefs": full pelvis box, wider at the top, rounded under the crotch
  B.blob('pelvis', 'pelvis', 'c', [pel.c[0], (yP0 + yP1) / 2 - 0.005, pel.c[2]], [pel.h[0] * 1.0, (yP1 - yP0) / 2 - GAP / 2 + 0.005, pel.h[2] * 1.02], 0.5, only('pelvis'),
    (y) => [0.86 + 0.16 * smooth(y * 1.4), 0.92 + 0.1 * smooth(y * 1.4), 0]);
  // waist: lower 45% of spine_lower
  const yW1 = yS0 + (yT - yS0) * 0.45;
  B.blob('waist', 'spine_lower', 'c', [sl.c[0], (yS0 + yW1) / 2, sl.c[2]], [sl.h[0] * 0.97, (yW1 - yS0) / 2 - GAP / 2, sl.h[2] * 0.97], 0.55, only('spine_lower'));
  // upper belly: from the waist to a little above the thoracic joint, skinned across spine_lower -> spine_upper
  const yB1 = yT + 0.02;
  B.blob('belly', 'spine_lower', 'c', [sl.c[0], (yW1 + yB1) / 2, sl.c[2]], [(sl.h[0] + su.h[0]) / 2 * 0.97, (yB1 - yW1) / 2 - GAP / 2, (sl.h[2] + su.h[2]) / 2 * 0.98], 0.55,
    (p) => { const t = smooth((p[1] - (yW1 + 0.01)) / (yB1 - yW1 - 0.01)); return { spine_lower: 1 - t, spine_upper: t }; });
  // chest: the rest of spine_upper, a little fuller at the top (shoulder line), tapering to the neck
  B.blob('chest', 'spine_upper', 'c', [su.c[0], (yB1 + yU1) / 2 - 0.004, su.c[2]], [su.h[0] * 1.0, (yU1 - yB1) / 2 - GAP / 2 - 0.004, su.h[2] * 1.0], 0.5, only('spine_upper'),
    (y) => [0.93 + 0.08 * Math.sin(Math.min(1, y * 1.15) * Math.PI * 0.8), 0.96 + 0.05 * Math.sin(y * Math.PI), 0]);

  // --- neck and egg head ---
  const nk = capsuleOf('neck');
  B.capsule('neck', 'neck', 'c', nk.a, nk.b, nk.r * 0.95, nk.r * 0.85, only('neck'));
  const hd = part('head'); const hr = hd.shape.kind === 'sphere' ? hd.shape.radius : 0.1;
  // egg: taller than wide, fuller at the crown and the back, narrower at the chin
  B.blob('head', 'head', 'c', [hd.position[0], hd.position[1] + 0.004, hd.position[2] - 0.004], [hr * 0.84, hr * 1.06, hr * 0.98], 1, only('head'),
    (y) => [0.86 + 0.18 * smooth(y * 1.3), 0.9 + 0.12 * smooth(y * 1.2), 0.012 * (1 - smooth(y * 2))]);

  // --- limbs, left then right ---
  for (const s of ['l', 'r'] as const) {
    const n = (base: string): string => `${base}_${s}`;
    const cl = capsuleOf(n('clavicle'));
    B.capsule(n('clavicle'), n('clavicle'), s, cl.a, cl.b, cl.r * 1.25, cl.r * 1.45, only(n('clavicle')));
    for (const [seg, r0, r1] of [['upperarm', 1.08, 0.92], ['forearm', 1.05, 0.82], ['thigh', 1.06, 0.84], ['shin', 1.06, 0.78]] as const) {
      const c = capsuleOf(n(seg));
      // capsules are defined bottom (a) to top (b): taper from the top (r0) to the bottom (r1)
      B.capsule(n(seg), n(seg), s, c.b, c.a, c.r * r0, c.r * r1, only(n(seg)));
    }
    // hand: a bevelled box, flat in the sagittal plane (palm to the thigh), from the physics capsule's length
    const hc = capsuleOf(n('hand'));
    const hl = Math.abs(hc.b[1] - hc.a[1]) / 2 + hc.r;
    const hp = part(n('hand')).position;
    B.blob(n('hand'), n('hand'), s, [hp[0], hp[1] + 0.008, hp[2] + 0.004], [hc.r * 0.7, hl * 0.92, hc.r * 1.25], 0.35, only(n('hand')), (y) => [0.8 + 0.25 * y, 0.85 + 0.2 * y, 0]);
    // foot: the physics box with bevelled edges, a little lower at the toe
    const ft = box(n('foot'));
    B.blob(n('foot'), n('foot'), s, ft.c, [ft.h[0] * 1.0, ft.h[1] * 1.0, ft.h[2] * 0.98], 0.3, only(n('foot')));
  }

  const positions = Float32Array.from(B.pos);
  const indices = Uint32Array.from(B.idx);
  const normals = vertexNormals(positions, indices);
  const bindWorld = new Float64Array(names.length * 16);
  rig.parts.forEach((p, i) => {
    const a = p.joint?.anchor ?? p.position;
    const [x, y, z, w] = p.rotation;
    const o = i * 16;
    bindWorld[o] = 1 - 2 * (y * y + z * z); bindWorld[o + 1] = 2 * (x * y + w * z); bindWorld[o + 2] = 2 * (x * z - w * y);
    bindWorld[o + 4] = 2 * (x * y - w * z); bindWorld[o + 5] = 1 - 2 * (x * x + z * z); bindWorld[o + 6] = 2 * (y * z + w * x);
    bindWorld[o + 8] = 2 * (x * z + w * y); bindWorld[o + 9] = 2 * (y * z - w * x); bindWorld[o + 10] = 1 - 2 * (x * x + y * y);
    bindWorld[o + 12] = a[0]; bindWorld[o + 13] = a[1]; bindWorld[o + 14] = a[2]; bindWorld[o + 15] = 1;
  });
  const parents = rig.parts.map((p) => (p.parent === null ? -1 : bone.get(p.parent)!));
  return { names, parents, bindWorld, positions, normals, indices, skinIndex: Uint16Array.from(B.si), skinWeight: Float32Array.from(B.sw), pieces: B.pieces };
}

/** Area-weighted smooth vertex normals (seams at duplicated vertices stay soft enough for this use). */
export function vertexNormals(pos: ArrayLike<number>, idx: ArrayLike<number>): Float32Array {
  const n = new Float32Array(pos.length);
  for (let i = 0; i < idx.length; i += 3) {
    const a = idx[i]! * 3, b = idx[i + 1]! * 3, c = idx[i + 2]! * 3;
    const ux = pos[b]! - pos[a]!, uy = pos[b + 1]! - pos[a + 1]!, uz = pos[b + 2]! - pos[a + 2]!;
    const vx = pos[c]! - pos[a]!, vy = pos[c + 1]! - pos[a + 1]!, vz = pos[c + 2]! - pos[a + 2]!;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    for (const k of [a, b, c]) { n[k]! += nx; n[k + 1]! += ny; n[k + 2]! += nz; }
  }
  for (let i = 0; i < n.length; i += 3) {
    const l = Math.hypot(n[i]!, n[i + 1]!, n[i + 2]!) || 1;
    n[i]! /= l; n[i + 1]! /= l; n[i + 2]! /= l;
  }
  return n;
}
