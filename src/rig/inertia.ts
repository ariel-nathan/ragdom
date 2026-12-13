/**
 * Mass-property helpers for rigs: exact shape inertia, the "stabilised" inertia
 * used for simulation, and chain inertia about a joint.
 */
import type { ShapeDesc } from '../core/types.js';
import type { RigDefinition } from './types.js';

export type Diag = [number, number, number];

/** Principal moments of a uniform-density shape about its centre (body axes). */
export function shapeInertiaDiag(shape: ShapeDesc, m: number): Diag {
  switch (shape.kind) {
    case 'sphere': {
      const i = 0.4 * m * shape.radius * shape.radius;
      return [i, i, i];
    }
    case 'box': {
      const x = 2 * shape.halfExtents[0], y = 2 * shape.halfExtents[1], z = 2 * shape.halfExtents[2];
      return [(m * (y * y + z * z)) / 12, (m * (x * x + z * z)) / 12, (m * (x * x + y * y)) / 12];
    }
    case 'capsule': {
      // Cylinder of height 2h plus two hemispherical caps, mass split by volume.
      const r = shape.radius;
      const hc = 2 * shape.halfHeight;
      const vCyl = Math.PI * r * r * hc;
      const vSph = (4 / 3) * Math.PI * r * r * r;
      const mc = (m * vCyl) / (vCyl + vSph);
      const ms = m - mc;
      const ia = 0.5 * mc * r * r + 0.4 * ms * r * r;
      const it = mc * ((hc * hc) / 12 + (r * r) / 4) + ms * (0.4 * r * r + (hc * hc) / 4 + (3 * hc * r) / 8);
      return [it, ia, it];
    }
    case 'convexHull':
    case 'mesh': {
      // Approximation: solid box spanning the point cloud's bounds.
      const p = shape.kind === 'convexHull' ? shape.points : shape.vertices;
      let ax = 0, ay = 0, az = 0;
      for (let i = 0; i + 2 < p.length; i += 3) {
        ax = Math.max(ax, Math.abs(p[i]!));
        ay = Math.max(ay, Math.abs(p[i + 1]!));
        az = Math.max(az, Math.abs(p[i + 2]!));
      }
      return shapeInertiaDiag({ kind: 'box', halfExtents: [ax, ay, az] }, m);
    }
    case 'heightField':
      return shapeInertiaDiag({ kind: 'box', halfExtents: [shape.size / 2, 0.5, shape.size / 2] }, m);
  }
}

/**
 * Inertia used for simulation ("stabilised", as Jolt's RagdollSettings::Stabilize
 * step 2 does, but masses unchanged): every parent's principal moments are raised to
 * at least min(2 x its own largest moment, sum of its descendants' largest moments).
 * This reduces the inertia ratio across joints, which the iterative solver handles badly.
 * Finally every part's moments are raised to its PartDef.minInertia, when given.
 */
export function stabilisedInertia(def: RigDefinition): Diag[] {
  const parts = def.parts;
  const diag = parts.map((p) => shapeInertiaDiag(p.shape, p.mass));
  const largest = diag.map((d) => Math.max(d[0], d[1], d[2]));
  const childSum = parts.map(() => 0);
  const idx = new Map(parts.map((p, i) => [p.name, i]));
  for (let i = parts.length - 1; i > 0; i--) {
    const parent = parts[i]!.parent;
    if (parent === null) continue;
    const pi = idx.get(parent);
    if (pi === undefined) continue;
    childSum[pi] = childSum[pi]! + largest[i]! + childSum[i]!;
  }
  for (let i = 0; i < parts.length; i++) {
    if (childSum[i]! === 0) continue;
    const minimum = Math.min(2 * largest[i]!, childSum[i]!);
    const d = diag[i]!;
    diag[i] = [Math.max(d[0], minimum), Math.max(d[1], minimum), Math.max(d[2], minimum)];
  }
  // explicit per-part floors (PartDef.minInertia)
  for (let i = 0; i < parts.length; i++) {
    const f = parts[i]!.minInertia;
    if (f === undefined || !(f > 0)) continue;
    const d = diag[i]!;
    diag[i] = [Math.max(d[0], f), Math.max(d[1], f), Math.max(d[2], f)];
  }
  return diag;
}

/** Rotate v by unit quaternion q (allocation-free variant writing into out). */
function rotInto(q: readonly number[], v: readonly number[], out: number[]): void {
  const qx = q[0]!, qy = q[1]!, qz = q[2]!, qw = q[3]!;
  const vx = v[0]!, vy = v[1]!, vz = v[2]!;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = vx + qw * tx + (qy * tz - qz * ty);
  out[1] = vy + qw * ty + (qz * tx - qx * tz);
  out[2] = vz + qw * tz + (qx * ty - qy * tx);
}

/**
 * Moment of inertia of part `childIdx` and all its descendants about the line through
 * `anchor` along unit `axis` (rest pose), using the given per-part principal moments.
 */
export function chainInertiaAbout(
  def: RigDefinition,
  childIdx: number,
  anchor: readonly number[],
  axis: readonly number[],
  inertia: readonly Diag[],
): number {
  const parts = def.parts;
  const inChain = new Set<string>([parts[childIdx]!.name]);
  const aLocal = [0, 0, 0];
  let total = 0;
  for (let i = childIdx; i < parts.length; i++) {
    const p = parts[i]!;
    if (i !== childIdx) {
      if (p.parent === null || !inChain.has(p.parent)) continue;
      inChain.add(p.name);
    }
    const d = inertia[i]!;
    const q = p.rotation;
    rotInto([-q[0], -q[1], -q[2], q[3]], axis, aLocal);
    const own = d[0] * aLocal[0]! * aLocal[0]! + d[1] * aLocal[1]! * aLocal[1]! + d[2] * aLocal[2]! * aLocal[2]!;
    const rx = p.position[0] - anchor[0]!, ry = p.position[1] - anchor[1]!, rz = p.position[2] - anchor[2]!;
    const along = rx * axis[0]! + ry * axis[1]! + rz * axis[2]!;
    total += own + p.mass * (rx * rx + ry * ry + rz * rz - along * along);
  }
  return total;
}
