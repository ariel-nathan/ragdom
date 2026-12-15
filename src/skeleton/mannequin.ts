/**
 * Procedural mannequin ("dummy"): the physics shapes drawn as smooth rounded volumes, generated from the rig's own
 * dimensions (no asset, no licence). Capsule limbs with a gentle taper, bevelled-box hands and feet, an egg head on
 * a short neck, and the torso as stacked rounded bands (chest, upper belly, waist, pelvis "briefs"), leaving small
 * gaps or overlaps at the joints as an artist's dummy does.
 *
 * The rig has two torso bodies between pelvis and neck; the upper-belly band is SKINNED across them (its weights
 * blend spine_lower -> spine_upper with height), so it bends between the two simulated boxes. Every other piece is
 * rigid on its own part (weight 1). The split-spine rig (four torso bodies) gets the same bands, skinned by height
 * over the four bodies. One bone per rig part, bound in the rig rest pose, so it goes through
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

/** Skin weights by height over a column of bodies (bottom to top, touching): rigid inside each body, a smooth blend
 *  over ±SEAM (m) across each seam; below the first / above the last: that body. */
function columnWeights(bodies: readonly { name: string; y0: number; y1: number }[]): Weights {
  const SEAM = 0.03;
  return (p) => {
    const y = p[1];
    for (let i = 0; i + 1 < bodies.length; i++) {
      const ys = bodies[i]!.y1;
      if (y < ys - SEAM) return { [bodies[i]!.name]: 1 };
      if (y <= ys + SEAM) { const t = smooth((y - (ys - SEAM)) / (2 * SEAM)); return { [bodies[i]!.name]: 1 - t, [bodies[i + 1]!.name]: t }; }
    }
    return { [bodies[bodies.length - 1]!.name]: 1 };
  };
}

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
  /** Torso bands overlap their neighbours by this much at rest: the crease comes from shading, not air. */
  const OVER = 0.008;

  // --- torso bands (heights from the physics boxes; girth fuller than the boxes, as a rounded figure) ---
  // split spine (21 parts): the base's two trunk boxes are each split in two; the bands are laid out on the union boxes
  // (the same figure) and skinned by height over the four bodies (column), blending across each seam
  const split = rig.parts.some((p) => p.name === 'spine_lumbar');
  const union = (lo: string, hi: string): { c: Vec3; h: Vec3 } => {
    const a = box(lo), b = box(hi), y0 = a.c[1] - a.h[1], y1 = b.c[1] + b.h[1];
    return { c: [a.c[0], (y0 + y1) / 2, a.c[2]], h: [a.h[0], (y1 - y0) / 2, a.h[2]] };
  };
  const pel = box('pelvis');
  const sl = split ? union('spine_lumbar', 'spine_lower') : box('spine_lower');
  const su = split ? union('spine_thoracic', 'spine_upper') : box('spine_upper');
  const yT = anchor(split ? 'spine_thoracic' : 'spine_upper')[1];
  const column: Weights | null = split ? columnWeights(['spine_lumbar', 'spine_lower', 'spine_thoracic', 'spine_upper'].map((n) => {
    const b = box(n);
    return { name: n, y0: b.c[1] - b.h[1], y1: b.c[1] + b.h[1] };
  })) : null;
  const yP0 = pel.c[1] - pel.h[1], yP1 = pel.c[1] + pel.h[1];
  const yS0 = sl.c[1] - sl.h[1];
  const yU1 = su.c[1] + su.h[1];
  const yW1 = yS0 + (yT - yS0) * 0.45; // waist / upper belly boundary
  const yB1 = yT + 0.02; // upper belly / chest boundary
  const band = (y0: number, y1: number): [number, number] => [(y0 + y1) / 2, (y1 - y0) / 2 + OVER];
  // pelvis "briefs": rounded, wider at the top, narrowing under the crotch; reaches down over the hip joints
  {
    const [cy, hy] = band(yP0 - 0.025, yP1);
    B.blob('pelvis', 'pelvis', 'c', [pel.c[0], cy, pel.c[2] - 0.005], [pel.h[0] * 1.04, hy, pel.h[2] * 1.18], 0.62, only('pelvis'),
      (y) => [0.72 + 0.3 * smooth(y * 1.6), 0.86 + 0.15 * smooth(y * 1.5), 0]);
  }
  {
    const [cy, hy] = band(yS0, yW1);
    B.blob('waist', 'spine_lower', 'c', [sl.c[0], cy, sl.c[2]], [sl.h[0] * 1.03, hy, sl.h[2] * 1.22], 0.7, column ?? only('spine_lower'));
  }
  {
    // upper belly: skinned across spine_lower -> spine_upper so it bends between the two simulated boxes
    const [cy, hy] = band(yW1, yB1);
    B.blob('belly', 'spine_lower', 'c', [sl.c[0], cy, sl.c[2] + 0.004], [(sl.h[0] + su.h[0]) / 2 * 1.04, hy, (sl.h[2] + su.h[2]) / 2 * 1.26], 0.7,
      column ?? ((p) => { const t = smooth((p[1] - (yW1 + 0.01)) / (yB1 - yW1 - 0.01)); return { spine_lower: 1 - t, spine_upper: t }; }));
  }
  {
    // chest: a barrel, fullest at the pectorals, rounding in to the neck
    const [cy, hy] = band(yB1, yU1 + 0.022); // raised a little above the box so the neck seats in it
    B.blob('chest', 'spine_upper', 'c', [su.c[0], cy, su.c[2] + 0.004], [su.h[0] * 1.1, hy, su.h[2] * 1.3], 0.62, column ?? only('spine_upper'),
      (y) => [0.9 + 0.1 * Math.sin(Math.min(1, y * 1.1) * Math.PI * 0.75), 0.9 + 0.1 * Math.sin(y * Math.PI), 0]);
  }

  // --- short thick neck seated in the chest and the head; egg head ---
  const yN = anchor('neck')[1], yH = anchor('head')[1];
  B.capsule('neck', 'neck', 'c', [0, yN - 0.03, -0.005], [0, yH + 0.015, 0], 0.068, 0.058, only('neck'));
  const hd = part('head'); const hr = hd.shape.kind === 'sphere' ? hd.shape.radius : 0.1;
  B.blob('head', 'head', 'c', [hd.position[0], hd.position[1] + 0.006, hd.position[2] - 0.004], [hr * 0.88, hr * 1.1, hr * 1.02], 1, only('head'),
    (y) => [0.84 + 0.2 * smooth(y * 1.3), 0.88 + 0.14 * smooth(y * 1.2), 0.014 * (1 - smooth(y * 2))]);

  // --- limbs: each segment a capsule from joint centre to joint centre, so the two segments of a joint share
  // a sphere there and the joint stays covered at any angle (elbow 145, knee 140, hip and shoulder extremes) ---
  for (const s of ['l', 'r'] as const) {
    const n = (base: string): string => `${base}_${s}`;
    const sh = anchor(n('upperarm')), el = anchor(n('forearm')), wr = anchor(n('hand'));
    const hip = anchor(n('thigh')), kn = anchor(n('shin')), an = anchor(n('foot'));
    const cl0 = anchor(n('clavicle'));
    const rUA = capsuleOf(n('upperarm')).r, rFA = capsuleOf(n('forearm')).r, rTh = capsuleOf(n('thigh')).r, rSh = capsuleOf(n('shin')).r;
    // clavicle / trapezius slope, mostly inside the chest
    B.capsule(n('clavicle'), n('clavicle'), s, [cl0[0], cl0[1] - 0.01, cl0[2]], [sh[0] - 0.02 * Math.sign(sh[0]), sh[1] - 0.005, sh[2]], 0.04, 0.045, only(n('clavicle')));
    // shoulder cap: a rounded cap over the top of the upper arm, centred on the shoulder joint
    B.blob(n('shoulder'), n('upperarm'), s, [sh[0], sh[1], sh[2]], [rUA * 1.58, rUA * 1.58, rUA * 1.58], 1, only(n('upperarm')));
    B.capsule(n('upperarm'), n('upperarm'), s, sh, el, rUA * 1.45, rFA * 1.25, only(n('upperarm')));
    B.capsule(n('forearm'), n('forearm'), s, el, wr, rFA * 1.25, rFA * 0.95, only(n('forearm')));
    // hand: a flat mitt, palm to the thigh, overlapping the wrist
    const hc = capsuleOf(n('hand'));
    const handEnd = 2 * part(n('hand')).position[1] - wr[1];
    const hlen = wr[1] - handEnd;
    B.blob(n('hand'), n('hand'), s, [wr[0], wr[1] - hlen / 2 + 0.006, wr[2] + 0.004], [hc.r * 0.66, hlen / 2 + 0.008, hc.r * 1.3], 0.45, only(n('hand')),
      (y) => [0.85 + 0.2 * y, 0.8 + 0.25 * Math.sin(Math.min(1, y * 1.3) * Math.PI * 0.6), 0]);
    B.capsule(n('thigh'), n('thigh'), s, hip, kn, rTh * 1.25, rSh * 1.24, only(n('thigh')));
    B.capsule(n('shin'), n('shin'), s, kn, an, rSh * 1.24, rSh * 0.84, only(n('shin')));
    // foot: the physics box with rounded edges, reaching up over the ankle sphere
    const ft = box(n('foot'));
    B.blob(n('foot'), n('foot'), s, [ft.c[0], ft.c[1] + 0.004, ft.c[2]], [ft.h[0] * 1.08, ft.h[1] * 1.1, ft.h[2] * 1.0], 0.4, only(n('foot')),
      (y) => [1, 0.92 + 0.08 * y, 0]);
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
