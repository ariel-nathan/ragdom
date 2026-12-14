/**
 * Shape geometry helpers for the get-up (pure, allocation-free): the lowest point of a part's collision shape along a
 * ground normal, and the body's centre of mass, from part poses (any stride: 7 for pose targets, STATE_STRIDE for states).
 */
import type { RigInfo } from '../../../rig/types.js';

/** Per part: kind (0 box, 1 capsule, 2 sphere), and dims (box hx, hy, hz | capsule halfHeight, radius | sphere radius). */
export interface PartShapes {
  readonly kind: Uint8Array;
  readonly dims: Float64Array;
  /** Largest distance of the shape's surface from the body origin (m). */
  readonly reach: Float64Array;
}

const CACHE = new WeakMap<RigInfo, PartShapes>();

export function partShapes(rig: RigInfo): PartShapes {
  let v = CACHE.get(rig);
  if (v) return v;
  const P = rig.partCount;
  const kind = new Uint8Array(P), dims = new Float64Array(3 * P), reach = new Float64Array(P);
  for (let i = 0; i < P; i++) {
    const s = rig.def.parts[i]!.shape;
    if (s.kind === 'box') { kind[i] = 0; dims[3 * i] = s.halfExtents[0]; dims[3 * i + 1] = s.halfExtents[1]; dims[3 * i + 2] = s.halfExtents[2]; reach[i] = Math.hypot(s.halfExtents[0], s.halfExtents[1], s.halfExtents[2]); }
    else if (s.kind === 'capsule') { kind[i] = 1; dims[3 * i] = s.halfHeight; dims[3 * i + 1] = s.radius; reach[i] = s.halfHeight + s.radius; }
    else if (s.kind === 'sphere') { kind[i] = 2; dims[3 * i] = s.radius; reach[i] = s.radius; }
    else { kind[i] = 2; dims[3 * i] = 0.05; reach[i] = 0.05; }
  }
  v = { kind, dims, reach };
  CACHE.set(rig, v);
  return v;
}

/** n · (R e_axis) for unit quaternion q at st[o+3..o+6] (axis 0 = x, 1 = y, 2 = z). */
function axisDot(st: ArrayLike<number>, o: number, axis: number, nx: number, ny: number, nz: number): number {
  const x = st[o + 3]!, y = st[o + 4]!, z = st[o + 5]!, w = st[o + 6]!;
  let ax: number, ay: number, az: number;
  if (axis === 0) { ax = 1 - 2 * (y * y + z * z); ay = 2 * (x * y + w * z); az = 2 * (x * z - w * y); }
  else if (axis === 1) { ax = 2 * (x * y - w * z); ay = 1 - 2 * (x * x + z * z); az = 2 * (y * z + w * x); }
  else { ax = 2 * (x * z + w * y); ay = 2 * (y * z - w * x); az = 1 - 2 * (x * x + y * y); }
  return nx * ax + ny * ay + nz * az;
}

/**
 * Signed height of the lowest point of part i's shape above the plane through `py` at (px, pz) ... in the direction of
 * the unit normal (nx, ny, nz): n · (lowest point − plane point). Part pose from st at stride.
 */
export function partClearance(
  rig: RigInfo, st: ArrayLike<number>, stride: number, i: number,
  planeX: number, planeY: number, planeZ: number, nx: number, ny: number, nz: number,
): number {
  const sh = partShapes(rig), o = stride * i, d = 3 * i;
  const c = nx * (st[o]! - planeX) + ny * (st[o + 1]! - planeY) + nz * (st[o + 2]! - planeZ);
  const k = sh.kind[i]!;
  if (k === 0) {
    return c - sh.dims[d]! * Math.abs(axisDot(st, o, 0, nx, ny, nz)) - sh.dims[d + 1]! * Math.abs(axisDot(st, o, 1, nx, ny, nz))
      - sh.dims[d + 2]! * Math.abs(axisDot(st, o, 2, nx, ny, nz));
  }
  if (k === 1) return c - sh.dims[d]! * Math.abs(axisDot(st, o, 1, nx, ny, nz)) - sh.dims[d + 1]!;
  return c - sh.dims[d]!;
}

/** Lowest world y of part i's shape. */
export function partLowestY(rig: RigInfo, st: ArrayLike<number>, stride: number, i: number): number {
  return partClearance(rig, st, stride, i, 0, 0, 0, 0, 1, 0);
}

/** Whole-body centre of mass (x, y, z) into out. */
export function bodyCom(rig: RigInfo, st: ArrayLike<number>, stride: number, out: Float64Array): void {
  let x = 0, y = 0, z = 0, m = 0;
  for (let i = 0; i < rig.partCount; i++) {
    const w = rig.partMass[i]!, o = stride * i;
    x += w * st[o]!; y += w * st[o + 1]!; z += w * st[o + 2]!; m += w;
  }
  out[0] = x / m; out[1] = y / m; out[2] = z / m;
}
