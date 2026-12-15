/**
 * The body's own surface, from the parts' collision shapes (capsule, box,
 * sphere): project a part-attached point onto the surface, get its outward
 * normal, measure how far a world point is from a part, and a table of named
 * body sites (wound / touch locations) for reaching.
 *
 * Coordinates: part rest axes (anatomical: X left, Y up, Z forward at rest),
 * relative to the part's centre of mass, as in bodyFrame.ts. All functions are
 * allocation-free (results go into caller arrays) except `bodySite` lookups.
 */
import { STATE_STRIDE } from '../core/types.js';
import type { RigInfo } from '../rig/types.js';
import { conjInto, rotateInto } from './quat.js';
import { legacyBodiesOf, spineSplitOf } from '../rig/variants.js';
import { HUMANOID } from '../rig/humanoid.js';
import { createRigInfo } from '../rig/rigInfo.js';

const KIND_SPHERE = 0, KIND_CAPSULE = 1, KIND_BOX = 2, KIND_OTHER = 3;

interface ShapeCache {
  readonly kind: Uint8Array;
  /** sphere: r; capsule: halfHeight, r; box: hx, hy, hz */
  readonly dims: Float64Array;
  /** rest rotation R0 per part (shape local → rest axes) */
  readonly r0: Float64Array;
}
const caches = new WeakMap<RigInfo, ShapeCache>();

function shapes(rig: RigInfo): ShapeCache {
  let c = caches.get(rig);
  if (c) return c;
  const P = rig.partCount;
  const kind = new Uint8Array(P), dims = new Float64Array(3 * P), r0 = new Float64Array(4 * P);
  for (let p = 0; p < P; p++) {
    const s = rig.def.parts[p]!.shape;
    r0.set(rig.partRestRotation.subarray(4 * p, 4 * p + 4), 4 * p);
    if (s.kind === 'sphere') { kind[p] = KIND_SPHERE; dims[3 * p] = s.radius; }
    else if (s.kind === 'capsule') { kind[p] = KIND_CAPSULE; dims[3 * p] = s.halfHeight; dims[3 * p + 1] = s.radius; }
    else if (s.kind === 'box') { kind[p] = KIND_BOX; dims.set(s.halfExtents, 3 * p); }
    else kind[p] = KIND_OTHER;
  }
  c = { kind, dims, r0 };
  caches.set(rig, c);
  return c;
}

const Q = new Float64Array(8);
const L = new Float64Array(6);

/**
 * Radial projection of a part-attached point onto the part's surface: the point
 * on the surface along the ray from the shape's core (centre; capsule: nearest
 * point of its axis segment) through `offset`. Writes the surface point (rest
 * axes, from the centre of mass) to outPoint and the outward unit normal to
 * outNormal. A point at the core itself projects along +Z (forward).
 */
export function projectToSurface(
  rig: RigInfo, part: number, offset: ArrayLike<number>, outPoint: Float64Array | Float32Array, outNormal: Float64Array | Float32Array,
): void {
  const c = shapes(rig);
  const k = c.kind[part]!, d = 3 * part;
  // into shape-local axes
  conjInto(Q, 0, c.r0, 4 * part);
  L[0] = offset[0]!; L[1] = offset[1]!; L[2] = offset[2]!;
  rotateInto(L, 0, Q, 0, L, 0);
  let px = L[0]!, py = L[1]!, pz = L[2]!, nx = 0, ny = 0, nz = 1;
  if (k === KIND_SPHERE || k === KIND_CAPSULE || k === KIND_OTHER) {
    const r = k === KIND_CAPSULE ? c.dims[d + 1]! : k === KIND_SPHERE ? c.dims[d]! : 0.05;
    const hh = k === KIND_CAPSULE ? c.dims[d]! : 0;
    const cy = py > hh ? hh : py < -hh ? -hh : py; // capsule axis = local Y
    let dx = px, dy = py - cy, dz = pz;
    const l = Math.sqrt(dx * dx + dy * dy + dz * dz);
    if (l < 1e-9) { dx = 0; dy = 0; dz = 1; } else { dx /= l; dy /= l; dz /= l; }
    px = dx * r; py = cy + dy * r; pz = dz * r;
    nx = dx; ny = dy; nz = dz;
  } else {
    const hx = c.dims[d]!, hy = c.dims[d + 1]!, hz = c.dims[d + 2]!;
    const ax = Math.abs(px), ay = Math.abs(py), az = Math.abs(pz);
    if (ax + ay + az < 1e-9) { px = 0; py = 0; pz = hz; nz = 1; }
    else {
      const tx = ax > 1e-12 ? hx / ax : Infinity, ty = ay > 1e-12 ? hy / ay : Infinity, tz = az > 1e-12 ? hz / az : Infinity;
      let t = tx;
      nx = px < 0 ? -1 : 1; ny = 0; nz = 0;
      if (ty < t) { t = ty; nx = 0; ny = py < 0 ? -1 : 1; nz = 0; }
      if (tz < t) { t = tz; nx = 0; ny = 0; nz = pz < 0 ? -1 : 1; }
      px *= t; py *= t; pz *= t;
    }
  }
  // back to rest axes
  L[0] = px; L[1] = py; L[2] = pz; L[3] = nx; L[4] = ny; L[5] = nz;
  rotateInto(L, 0, c.r0, 4 * part, L, 0);
  rotateInto(L, 3, c.r0, 4 * part, L, 3);
  outPoint[0] = L[0]!; outPoint[1] = L[1]!; outPoint[2] = L[2]!;
  outNormal[0] = L[3]!; outNormal[1] = L[4]!; outNormal[2] = L[5]!;
}

/**
 * Signed distance (m) from a world point to the surface of `part` (negative
 * inside), using the measured part states; written to out[0]. Also writes the
 * nearest surface point (world) to out[1..3]. Non-primitive shapes count as a
 * 5 cm sphere.
 */
export function surfaceDistance(
  rig: RigInfo, states: ArrayLike<number>, part: number, world: ArrayLike<number>, out: Float64Array, stride = STATE_STRIDE,
): void {
  const c = shapes(rig);
  const s = stride * part;
  // local = R⁻¹·(x − X), R = body rotation (shape local → world)
  L[0] = world[0]! - states[s]!; L[1] = world[1]! - states[s + 1]!; L[2] = world[2]! - states[s + 2]!;
  Q[4] = -states[s + 3]!; Q[5] = -states[s + 4]!; Q[6] = -states[s + 5]!; Q[7] = states[s + 6]!;
  rotateInto(L, 0, Q, 4, L, 0);
  const k = c.kind[part]!, d = 3 * part;
  const px = L[0]!, py = L[1]!, pz = L[2]!;
  let dist: number;
  let qx = 0, qy = 0, qz = 0;
  if (k === KIND_BOX) {
    const hx = c.dims[d]!, hy = c.dims[d + 1]!, hz = c.dims[d + 2]!;
    const ex = Math.abs(px) - hx, ey = Math.abs(py) - hy, ez = Math.abs(pz) - hz;
    if (ex <= 0 && ey <= 0 && ez <= 0) {
      // inside: nearest face
      dist = Math.max(ex, ey, ez);
      qx = px; qy = py; qz = pz;
      if (dist === ex) qx = px < 0 ? -hx : hx; else if (dist === ey) qy = py < 0 ? -hy : hy; else qz = pz < 0 ? -hz : hz;
    } else {
      qx = px > hx ? hx : px < -hx ? -hx : px;
      qy = py > hy ? hy : py < -hy ? -hy : py;
      qz = pz > hz ? hz : pz < -hz ? -hz : pz;
      dist = Math.sqrt((px - qx) ** 2 + (py - qy) ** 2 + (pz - qz) ** 2);
    }
  } else {
    const r = k === KIND_CAPSULE ? c.dims[d + 1]! : k === KIND_SPHERE ? c.dims[d]! : 0.05;
    const hh = k === KIND_CAPSULE ? c.dims[d]! : 0;
    const cy = py > hh ? hh : py < -hh ? -hh : py;
    const dx = px, dy = py - cy, dz = pz;
    const l = Math.sqrt(dx * dx + dy * dy + dz * dz);
    dist = l - r;
    if (l > 1e-9) { qx = (dx / l) * r; qy = cy + (dy / l) * r; qz = (dz / l) * r; } else { qx = 0; qy = cy; qz = r; }
  }
  L[0] = qx; L[1] = qy; L[2] = qz;
  rotateInto(L, 0, states, s + 3, L, 0);
  out[0] = dist;
  out[1] = L[0]! + states[s]!; out[2] = L[1]! + states[s + 1]!; out[3] = L[2]! + states[s + 2]!;
}

/** A named body site: a point on `part` given in its rest axes (projected onto the surface when used). */
export interface BodySite {
  readonly part: string;
  readonly offset: readonly [number, number, number];
  readonly doc: string;
  /**
   * Part of the hand that touches the site: 'palm' (palm centre, the default) or 'fingers'
   * (finger pads, the distal end of the hand: where a person uses the fingers, e.g. the side
   * or back of the neck, the back of the head). Either way the contact point sits one hand
   * radius off the skin when touching (ik/arm.ts handContactPoint).
   */
  readonly contact?: 'palm' | 'fingers';
}

function sided(name: string, part: string, offset: [number, number, number], doc: string, out: Record<string, BodySite>, contact?: 'palm' | 'fingers'): void {
  out[`${name}_l`] = { part: `${part}_l`, offset, doc: `${doc} (left)`, ...(contact ? { contact } : {}) };
  out[`${name}_r`] = { part: `${part}_r`, offset: [-offset[0], offset[1], offset[2]], doc: `${doc} (right)`, ...(contact ? { contact } : {}) };
}

function buildSites(): Record<string, BodySite> {
  const s: Record<string, BodySite> = {
    head_front: { part: 'head', offset: [0, 0.03, 1], doc: 'Forehead.' },
    face: { part: 'head', offset: [0, -0.04, 1], doc: 'Face (cheeks / mouth).' },
    head_top: { part: 'head', offset: [0, 1, 0], doc: 'Top of the head.' },
    head_back: { part: 'head', offset: [0, 0.02, -1], doc: 'Back of the head.' },
    throat: { part: 'neck', offset: [0, 0, 1], doc: 'Throat (front of the neck).' },
    neck_back: { part: 'neck', offset: [0, 0, -1], doc: 'Nape of the neck.' },
    chest_center: { part: 'spine_upper', offset: [0, 0.02, 1], doc: 'Sternum.' },
    abdomen: { part: 'spine_lower', offset: [0, -0.02, 1], doc: 'Belly.' },
    lower_back: { part: 'spine_lower', offset: [0, -0.02, -1], doc: 'Lower back (lumbar midline).' },
    upper_back: { part: 'spine_upper', offset: [0, -0.03, -1], doc: 'Upper back between the shoulder blades.' },
    pelvis_front: { part: 'pelvis', offset: [0, 0.02, 1], doc: 'Lower belly / front of the pelvis.' },
    groin: { part: 'pelvis', offset: [0, -0.06, 0.08], doc: 'Groin (front of the pelvis, low).' },
  };
  const out = s as Record<string, BodySite>;
  // midline parts with left/right sites are written out explicitly (part has no side suffix)
  for (const [name, part, off, doc] of [
    ['head_side', 'head', [1, 0, 0.1], 'Side of the head / ear'],
    ['neck_side', 'neck', [1, 0, 0], 'Side of the neck'],
    ['chest', 'spine_upper', [0.09, 0.0, 1], 'Chest (pectoral)'],
    ['flank', 'spine_lower', [1, 0, 0.1], 'Flank (side of the waist)'],
    ['kidney', 'spine_lower', [0.08, 0, -1], 'Kidney area (lower back, off the midline)'],
    ['hip', 'pelvis', [1, -0.02, 0], 'Side of the hip'],
    ['buttock', 'pelvis', [0.08, -0.03, -1], 'Buttock'],
  ] as const) {
    out[`${name}_l`] = { part, offset: [off[0], off[1], off[2]], doc: `${doc} (left)` };
    out[`${name}_r`] = { part, offset: [-off[0], off[1], off[2]], doc: `${doc} (right)` };
  }
  // the side of the neck is touched with the finger pads: the same-side palm cannot get there (the elbow stops at 145 deg
  // with the shoulder joint 0.19 m out; with the palm the hand stopped 3.6 cm short, in contact)
  for (const k of ['neck_side_l', 'neck_side_r']) out[k] = { ...out[k]!, contact: 'fingers' };
  sided('shoulder', 'upperarm', [0.3, 1, 0.3], 'Top / front of the shoulder', out);
  sided('upperarm', 'upperarm', [0.6, 0, 1], 'Upper arm, front-outer side (where it is gripped)', out);
  sided('elbow', 'forearm', [0.6, 1, -0.6], 'Elbow (back-outer point; cupped with the fingers)', out, 'fingers');
  sided('forearm', 'forearm', [0.3, 0, 1], 'Forearm', out);
  sided('hand', 'hand', [1, 0, 0], 'Back of the hand', out);
  sided('thigh_front', 'thigh', [0, 0, 1], 'Thigh, front', out);
  sided('thigh_outer', 'thigh', [1, 0, 0], 'Thigh, outer side', out);
  sided('thigh_inner', 'thigh', [-1, 0, 0], 'Thigh, inner side', out);
  sided('knee', 'shin', [0, 1, 1], 'Knee (front)', out);
  sided('shin', 'shin', [0, 0, 1], 'Shin', out);
  sided('foot', 'foot', [0, 1, 0.2], 'Top of the foot', out);
  return out;
}

/** Named body sites for reaching (armReach `site`), keyed by name. Sided sites end in _l / _r. */
export const BODY_SITES: Readonly<Record<string, BodySite>> = Object.freeze(buildSites());
export const BODY_SITE_NAMES: readonly string[] = Object.freeze(Object.keys(BODY_SITES));

const siteCache = new WeakMap<RigInfo, Map<string, BodySite | undefined>>();
let refRig: RigInfo | undefined;
const LP = new Float64Array(3);

/**
 * projectToSurface for a point given on one of TODAY's parts by name (`legacyPart`, `local` in its rest axes relative to
 * its centre). Today's rig, or any part that is not split: projectToSurface on that part, returns its index. On a
 * spine4-variant rig, for 'spine_lower' / 'spine_upper': the point is projected onto today's box (the union of the two
 * halves) and handed to the half that holds it, `sp` relative to that half's centre; returns the half's index. The
 * point (at rest) is then the same as on today's rig. Allocation-free after the first call.
 */
export function projectLegacy(rig: RigInfo, legacyPart: string, local: ArrayLike<number>, sp: Float64Array, n: Float64Array): number {
  const split = spineSplitOf(rig.def);
  const pair = split ? split.pairs.find((p) => p.oldPart === legacyPart) : undefined;
  if (!pair) {
    const i = rig.partIndex(legacyPart);
    projectToSurface(rig, i, local, sp, n);
    return i;
  }
  refRig ??= createRigInfo(HUMANOID);
  const op = refRig.partIndex(legacyPart);
  projectToSurface(refRig, op, local, LP, n);
  const R = refRig.partRestPosition, P = rig.partRestPosition;
  const wy = R[3 * op + 1]! + LP[1]!;
  let best = -1, bestD = Infinity;
  for (let k = 0; k < 2; k++) {
    const i = rig.partIndex(pair.parts[k]!), s = rig.def.parts[i]!.shape;
    const hy = s.kind === 'box' ? s.halfExtents[1] : 0.05;
    const dy = Math.max(0, Math.abs(wy - P[3 * i + 1]!) - hy);
    if (dy < bestD) { bestD = dy; best = i; }
  }
  sp[0] = R[3 * op]! + LP[0]! - P[3 * best]!;
  sp[1] = wy - P[3 * best + 1]!;
  sp[2] = R[3 * op + 2]! + LP[2]! - P[3 * best + 2]!;
  return best;
}

/**
 * The named site on this rig. Today's rig: BODY_SITES[name] itself. On a spine4-variant rig a site on one of today's
 * trunk bodies (spine_lower / spine_upper) is moved to the half of that body holding the same rest surface point
 * (today's box surface, see projectLegacy), with the offset pointing from the new body's centre at that point.
 * Undefined for unknown names.
 */
export function siteFor(rig: RigInfo, name: string): BodySite | undefined {
  const site = BODY_SITES[name];
  if (!site || !spineSplitOf(rig.def)) return site;
  let m = siteCache.get(rig);
  if (!m) { m = new Map(); siteCache.set(rig, m); }
  if (m.has(name)) return m.get(name);
  let out: BodySite = site;
  if (legacyBodiesOf(rig.def, site.part).length === 2) {
    const pt = new Float64Array(3), nrm = new Float64Array(3);
    const best = projectLegacy(rig, site.part, site.offset, pt, nrm);
    out = { ...site, part: rig.partNames[best]!, offset: [pt[0]!, pt[1]!, pt[2]!] };
  }
  m.set(name, out);
  return out;
}
