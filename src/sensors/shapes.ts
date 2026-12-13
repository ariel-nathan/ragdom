/**
 * Shape geometry needed by the sensors: principal inertia, lowest point at an
 * orientation, and the sole rectangle of a foot. Pure functions, no engine.
 */
import type { ShapeDesc } from '../core/types.js';

export const SHAPE_SPHERE = 0;
export const SHAPE_CAPSULE = 1;
export const SHAPE_BOX = 2;
/** Shapes with no meaningful extent for a dynamic part (mesh / height field): treated as a point. */
export const SHAPE_POINT = 3;

/** Compact description: sphere (a = r), capsule (a = halfHeight, b = radius), box (a, b, c = half extents). */
export interface ShapeParams {
  readonly kind: number;
  readonly a: number;
  readonly b: number;
  readonly c: number;
}

/**
 * Reduce a ShapeDesc to ShapeParams. Convex hulls are approximated by their
 * axis-aligned bounding box about the body origin (half extent = max |coord| per
 * axis), which slightly over-estimates inertia and extent; meshes and height
 * fields are static-only per the contract and become points.
 */
export function shapeParams(shape: ShapeDesc): ShapeParams {
  switch (shape.kind) {
    case 'sphere':
      return { kind: SHAPE_SPHERE, a: shape.radius, b: 0, c: 0 };
    case 'capsule':
      return { kind: SHAPE_CAPSULE, a: shape.halfHeight, b: shape.radius, c: 0 };
    case 'box':
      return { kind: SHAPE_BOX, a: shape.halfExtents[0], b: shape.halfExtents[1], c: shape.halfExtents[2] };
    case 'convexHull': {
      let hx = 0, hy = 0, hz = 0;
      const p = shape.points;
      for (let i = 0; i + 2 < p.length; i += 3) {
        hx = Math.max(hx, Math.abs(p[i]!));
        hy = Math.max(hy, Math.abs(p[i + 1]!));
        hz = Math.max(hz, Math.abs(p[i + 2]!));
      }
      return { kind: SHAPE_BOX, a: hx, b: hy, c: hz };
    }
    default:
      return { kind: SHAPE_POINT, a: 0, b: 0, c: 0 };
  }
}

/**
 * Principal moments of inertia (body axes, about the centre) of a uniform-density
 * shape of mass m; same formulas as the spike's shapeInertiaDiag. Writes 3 floats.
 */
export function inertiaDiag(s: ShapeParams, m: number, out: Float64Array, o: number): void {
  switch (s.kind) {
    case SHAPE_SPHERE: {
      const i = 0.4 * m * s.a * s.a;
      out[o] = i;
      out[o + 1] = i;
      out[o + 2] = i;
      return;
    }
    case SHAPE_BOX: {
      const x = 2 * s.a, y = 2 * s.b, z = 2 * s.c;
      out[o] = (m * (y * y + z * z)) / 12;
      out[o + 1] = (m * (x * x + z * z)) / 12;
      out[o + 2] = (m * (x * x + y * y)) / 12;
      return;
    }
    case SHAPE_CAPSULE: {
      // Cylinder of height 2h plus two hemispherical caps, mass split by volume.
      const r = s.b;
      const hc = 2 * s.a;
      const vCyl = Math.PI * r * r * hc;
      const vSph = (4 / 3) * Math.PI * r * r * r;
      const mc = vCyl + vSph > 0 ? (m * vCyl) / (vCyl + vSph) : 0;
      const ms = m - mc;
      const ia = 0.5 * mc * r * r + 0.4 * ms * r * r;
      const it = mc * ((hc * hc) / 12 + (r * r) / 4) + ms * (0.4 * r * r + (hc * hc) / 4 + (3 * hc * r) / 8);
      out[o] = it;
      out[o + 1] = ia;
      out[o + 2] = it;
      return;
    }
    default:
      out[o] = 0;
      out[o + 1] = 0;
      out[o + 2] = 0;
  }
}

/** Sole of a foot in its body frame: centre (0, -depth, 0) and rectangle half extents along local X / Z. */
export interface SoleParams {
  readonly depth: number;
  readonly halfX: number;
  readonly halfZ: number;
}

/**
 * The sole is the lowest face of the foot in its own frame: for a box the -Y
 * face (half-height below the origin); for a capsule / sphere the bottom point
 * with a square of side 2r around it (a rough contact patch).
 */
export function soleParams(s: ShapeParams): SoleParams {
  switch (s.kind) {
    case SHAPE_BOX:
      return { depth: s.b, halfX: s.a, halfZ: s.c };
    case SHAPE_CAPSULE:
      return { depth: s.a + s.b, halfX: s.b, halfZ: s.b };
    case SHAPE_SPHERE:
      return { depth: s.a, halfX: s.a, halfZ: s.a };
    default:
      return { depth: 0, halfX: 0.01, halfZ: 0.01 };
  }
}
