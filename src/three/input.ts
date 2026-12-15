/**
 * Input helpers: turn a pointer / ray on the screen into a ragdom hit, shot or push, as the playground does.
 *
 *   const picker = new CharacterPicker(sim);
 *   canvas.addEventListener('pointerdown', (e) => {
 *     const hit = picker.pickPointer(camera, canvas, e.clientX, e.clientY);   // null: ground, props, sky
 *     if (hit) shoot(hit, { kind: 'bullet' });                                // or push(hit, 40)
 *   });
 *
 * Picking uses the PHYSICS shapes (world.raycast), exactly like the playground. A model's skin is a little fuller than the
 * shapes, so a ray that grazes the skin can miss the body; `pickSkin` / `resolvePoint` map a hit on the drawn mesh to the
 * nearest part instead. The result object of a pick is reused by the next pick of the same picker: copy what you keep.
 * No pick allocates.
 */
import * as THREE from 'three';
import type { QueryHit } from '../backend/types.js';
import type { ShapeDesc, Vec3 } from '../core/types.js';
import { POSE_STRIDE } from '../core/types.js';
import { KIND_SPECS } from '../behaviours/library/injury/index.js';
import type { HitKind, Wound } from '../behaviours/library/injury/index.js';
import type { RagdomCharacter } from './character.js';
import type { RagdomSim } from './sim.js';
import type { RagdomSkin } from './skin.js';

/** What a pick found: the character part under the ray and where. Reused by the picker's next pick. */
export interface CharacterHit {
  character: RagdomCharacter;
  /** Rig part index and name. */
  part: number;
  partName: string;
  /** World point on the part's physics surface (or the point given to `resolvePoint`). */
  point: [number, number, number];
  /** Unit direction the ray travelled: the direction a shot or push goes. */
  direction: [number, number, number];
  /** Distance from the ray origin (m); 0 for `resolvePoint`. */
  distance: number;
}

export interface PickerOptions {
  /** Longest ray (m). Default 100. */
  readonly maxDistance?: number;
}

/** Signed distance (m) from a point in a body's frame to its shape's surface (negative inside). Boxes and capsules exactly; others by bounds. */
export function distanceToShape(shape: ShapeDesc, x: number, y: number, z: number): number {
  switch (shape.kind) {
    case 'capsule': {
      const cy = Math.max(-shape.halfHeight, Math.min(shape.halfHeight, y));
      return Math.hypot(x, y - cy, z) - shape.radius;
    }
    case 'sphere': return Math.hypot(x, y, z) - shape.radius;
    case 'box': {
      const qx = Math.abs(x) - shape.halfExtents[0], qy = Math.abs(y) - shape.halfExtents[1], qz = Math.abs(z) - shape.halfExtents[2];
      const out = Math.hypot(Math.max(qx, 0), Math.max(qy, 0), Math.max(qz, 0));
      return out + Math.min(Math.max(qx, qy, qz), 0);
    }
    default: return Infinity;
  }
}

export class CharacterPicker {
  /** The result of the last successful pick (also returned by it). */
  readonly hit: CharacterHit;
  private readonly q: QueryHit = { body: -1, userData: -1, distance: 0, point: [0, 0, 0], normal: [0, 0, 0] };
  private readonly maxDistance: number;
  private readonly raycaster = new THREE.Raycaster();
  private readonly ndc = new THREE.Vector2();
  private readonly o3: [number, number, number] = [0, 0, 0];
  private readonly d3: [number, number, number] = [0, 0, 1];
  private readonly meshHits: THREE.Intersection[] = [];

  constructor(readonly sim: RagdomSim, options: PickerOptions = {}) {
    this.maxDistance = options.maxDistance ?? 100;
    this.hit = { character: undefined as unknown as RagdomCharacter, part: -1, partName: '', point: [0, 0, 0], direction: [0, 0, 1], distance: 0 };
  }

  /** The first thing a world ray meets, if it is a character part. `direction` need not be unit. */
  pickRay(origin: ArrayLike<number>, direction: ArrayLike<number>): CharacterHit | null {
    return this.cast(origin[0]!, origin[1]!, origin[2]!, direction[0]!, direction[1]!, direction[2]!);
  }

  private cast(ox: number, oy: number, oz: number, dx: number, dy: number, dz: number): CharacterHit | null {
    const l = Math.hypot(dx, dy, dz);
    if (!(l > 0)) return null;
    const o = this.o3, d = this.d3;
    o[0] = ox; o[1] = oy; o[2] = oz;
    d[0] = dx / l; d[1] = dy / l; d[2] = dz / l;
    const world = this.sim.world;
    if (!world.raycast(o, d, this.maxDistance, this.q)) return null;
    const owner = world.partOf(this.q.body);
    if (!owner) return null;
    const ch = this.sim.characterOf(owner.character);
    if (!ch) return null;
    const h = this.hit;
    h.character = ch;
    h.part = owner.part;
    h.partName = ch.rig.partNames[owner.part]!;
    h.point[0] = this.q.point[0]; h.point[1] = this.q.point[1]; h.point[2] = this.q.point[2];
    h.direction[0] = d[0]; h.direction[1] = d[1]; h.direction[2] = d[2];
    h.distance = this.q.distance;
    return h;
  }

  /** Pick through a Three.js camera at normalised device coordinates (-1..1, y up). */
  pickNdc(camera: THREE.Camera, ndcX: number, ndcY: number): CharacterHit | null {
    this.raycaster.setFromCamera(this.ndc.set(ndcX, ndcY), camera);
    const r = this.raycaster.ray;
    return this.cast(r.origin.x, r.origin.y, r.origin.z, r.direction.x, r.direction.y, r.direction.z);
  }

  /** Pick under a pointer event position (client pixels) on `element` (the canvas). */
  pickPointer(camera: THREE.Camera, element: HTMLElement, clientX: number, clientY: number): CharacterHit | null {
    const r = element.getBoundingClientRect();
    return this.pickNdc(camera, ((clientX - r.left) / r.width) * 2 - 1, -((clientY - r.top) / r.height) * 2 + 1);
  }

  /**
   * The part of any character nearest to a world point, within `maxDistance` of its surface (default 0.15 m), judged on
   * the DRAWN pose. For points that did not come from the physics ray: a hit on a skinned mesh, a projectile's impact.
   * `direction` (default +Z) becomes the hit's direction. Returns null when nothing is that close.
   */
  resolvePoint(point: ArrayLike<number>, direction: ArrayLike<number> = [0, 0, 1], maxDistance = 0.15): CharacterHit | null {
    const px = point[0]!, py = point[1]!, pz = point[2]!;
    let best = maxDistance, bc: RagdomCharacter | undefined, bp = -1;
    const chars = this.sim.characters;
    for (let c = 0; c < chars.length; c++) {
      const ch = chars[c]!, f = ch.frame, parts = ch.rig.def.parts;
      for (let i = 0; i < parts.length; i++) {
        const o = i * POSE_STRIDE;
        // into the body's frame: conj(q) * (p - pos)
        const vx = px - f[o]!, vy = py - f[o + 1]!, vz = pz - f[o + 2]!;
        const qx = -f[o + 3]!, qy = -f[o + 4]!, qz = -f[o + 5]!, qw = f[o + 6]!;
        const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
        const lx = vx + qw * tx + (qy * tz - qz * ty), ly = vy + qw * ty + (qz * tx - qx * tz), lz = vz + qw * tz + (qx * ty - qy * tx);
        const d = distanceToShape(parts[i]!.shape, lx, ly, lz);
        if (d < best) { best = d; bc = ch; bp = i; }
      }
    }
    if (!bc) return null;
    const dl = Math.hypot(direction[0]!, direction[1]!, direction[2]!) || 1;
    const h = this.hit;
    h.character = bc;
    h.part = bp;
    h.partName = bc.rig.partNames[bp]!;
    h.point[0] = px; h.point[1] = py; h.point[2] = pz;
    h.direction[0] = direction[0]! / dl; h.direction[1] = direction[1]! / dl; h.direction[2] = direction[2]! / dl;
    h.distance = 0;
    return h;
  }

  /**
   * Pick on the drawn skins: cast a Three.js raycaster against their meshes (posed bounds refreshed first), take the
   * nearest face and map it to the nearest part with `resolvePoint`. `raycaster` is yours (set it from the camera).
   */
  pickSkin(raycaster: THREE.Raycaster, skins: readonly RagdomSkin[]): CharacterHit | null {
    const hits = this.meshHits;
    hits.length = 0;
    for (const s of skins) {
      for (const m of s.meshes) {
        m.computeBoundingSphere(); // the posed bounds: the cached ones are from another pose
        m.raycast(raycaster, hits);
      }
    }
    let best: THREE.Intersection | undefined;
    for (const h of hits) if (!best || h.distance < best.distance) best = h;
    if (!best) return null;
    const r = raycaster.ray.direction;
    return this.resolvePoint([best.point.x, best.point.y, best.point.z], [r.x, r.y, r.z], 0.25);
  }
}

// ---- from a pick to a hit or a push ------------------------------------------------------------------------------

/** Impulse (N·s) of a plain click push in the playground. */
export const CLICK_PUSH_IMPULSE = 40;
/** Impulse (N·s) of the longest drag push in the playground. */
export const MAX_DRAG_PUSH_IMPULSE = 300;

/** Impulse (N·s) of a drag push of strength `t` (0..1): quadratic, so short drags give fine control; at least 5. */
export function dragImpulse(t: number, max = MAX_DRAG_PUSH_IMPULSE): number {
  const s = t < 0 ? 0 : t > 1 ? 1 : t;
  return Math.max(5, Math.round(max * s * s));
}

/**
 * Impulse (N·s) of a hit of `kind`, scaled to the kind's reference impulse (the one that gives severity 1): a click
 * (`t` undefined) is half of it, a drag of strength `t` goes from a tenth to one and a half times it (quadratic).
 */
export function hitImpulse(kind: HitKind, t?: number): number {
  const ref = KIND_SPECS[kind].refImpulse;
  const j = t === undefined ? 0.5 * ref : Math.max(0.1 * ref, 1.5 * ref * t * t);
  return Math.round(j * 10) / 10;
}

export interface ShootOptions {
  /** Default 'bullet'. */
  readonly kind?: HitKind;
  /** N·s; default `hitImpulse(kind)` (half the kind's reference impulse: a serious wound). */
  readonly impulse?: number;
  /** Severity 0..1; default from the impulse. */
  readonly damage?: number;
  /** Direction override (world, need not be unit); default the pick's direction. */
  readonly direction?: Vec3;
}

/** Shoot / stab / strike the picked part: a wound and a reaction. Returns the wound. */
export function shoot(hit: CharacterHit, options: ShootOptions = {}): Wound {
  const kind = options.kind ?? 'bullet';
  const d = options.direction ?? hit.direction;
  return hit.character.hit({
    part: hit.part,
    point: [hit.point[0], hit.point[1], hit.point[2]],
    direction: [d[0], d[1], d[2]],
    impulse: options.impulse ?? hitImpulse(kind),
    kind,
    ...(options.damage !== undefined ? { damage: options.damage } : {}),
  });
}

/** Push the picked part (no wound): `impulse` N·s along the pick's direction (or `direction`), at the picked point. */
export function push(hit: CharacterHit, impulse: number = CLICK_PUSH_IMPULSE, direction?: ArrayLike<number>): void {
  const d = direction ?? hit.direction;
  const l = Math.hypot(d[0]!, d[1]!, d[2]!) || 1;
  hit.character.push(hit.part, [(d[0]! / l) * impulse, (d[1]! / l) * impulse, (d[2]! / l) * impulse], [hit.point[0], hit.point[1], hit.point[2]]);
}

// ---- drag to aim -----------------------------------------------------------------------------------------------------

/** Pixels of movement before a press becomes a drag. */
export const AIM_SLOP_PX = 6;

/**
 * Press on a part, drag to aim, release to apply: the direction is the drag in the camera's plane, the strength grows with
 * the drag length. A press without a drag uses the pick's own direction (the camera ray). Mirrors the playground's push gesture.
 *
 *   down: aim.begin(hit, e.clientX, e.clientY)      move: aim.drag(camera, e.clientX, e.clientY)
 *   up:   const a = aim.end(); if (a) push(a.hit, dragImpulse(a.strength), a.direction)
 */
export class DragAim {
  /** The pick the gesture started on (copied: the picker may be reused meanwhile). */
  readonly hit: CharacterHit = { character: undefined as unknown as RagdomCharacter, part: -1, partName: '', point: [0, 0, 0], direction: [0, 0, 1], distance: 0 };
  /** Unit world direction: the camera ray until the drag starts, then the drag in the camera plane. */
  readonly direction: [number, number, number] = [0, 0, 1];
  /** Drag strength 0..1 (0 until the drag starts). */
  strength = 0;
  dragged = false;
  active = false;
  private x0 = 0;
  private y0 = 0;
  private readonly right = new THREE.Vector3();
  private readonly up = new THREE.Vector3();
  private readonly v = new THREE.Vector3();

  /** @param fullDragPx drag length for full strength; default a share of the smaller window side (at least 120 px). */
  constructor(private readonly fullDragPx: () => number = () => Math.max(120, 0.4 * Math.min(globalThis.innerWidth ?? 800, globalThis.innerHeight ?? 600))) {}

  begin(hit: CharacterHit, clientX: number, clientY: number): void {
    const h = this.hit;
    h.character = hit.character; h.part = hit.part; h.partName = hit.partName; h.distance = hit.distance;
    for (let i = 0; i < 3; i++) { h.point[i] = hit.point[i]!; h.direction[i] = hit.direction[i]!; this.direction[i] = hit.direction[i]!; }
    this.x0 = clientX; this.y0 = clientY;
    this.strength = 0; this.dragged = false; this.active = true;
  }

  drag(camera: THREE.Camera, clientX: number, clientY: number): void {
    if (!this.active) return;
    const dx = clientX - this.x0, dy = clientY - this.y0;
    const len = Math.hypot(dx, dy);
    if (!this.dragged && len < AIM_SLOP_PX) return;
    this.dragged = true;
    this.strength = Math.min(1, len / this.fullDragPx());
    const m = camera.matrixWorld.elements;
    this.right.set(m[0]!, m[1]!, m[2]!);
    this.up.set(m[4]!, m[5]!, m[6]!);
    // screen y grows downward: pull the aim the way the pointer moved
    const d = this.v.copy(this.right).multiplyScalar(dx).addScaledVector(this.up, -dy).normalize();
    this.direction[0] = d.x; this.direction[1] = d.y; this.direction[2] = d.z;
  }

  /** Finish; returns what was aimed (this object's own fields: use them now), or undefined when no gesture was active. */
  end(): { hit: CharacterHit; direction: [number, number, number]; strength: number; dragged: boolean } | undefined {
    if (!this.active) return undefined;
    this.active = false;
    return { hit: this.hit, direction: this.direction, strength: this.strength, dragged: this.dragged };
  }
}
