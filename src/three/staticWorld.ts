/**
 * Static world helpers: turn Three.js meshes into physics colliders through `world.addStatic`.
 *
 *   addBoxCollider(world, crateMesh);        // oriented box from the mesh's bounds and world transform
 *   addPlaneCollider(world, groundMesh);     // a PlaneGeometry (any rotation) as a slab whose top is the plane
 *   addTrimeshCollider(world, levelMesh);    // the triangles, baked to world space (static only)
 *   addStaticMeshes(world, level);           // a whole scene graph, choosing per mesh (see MeshColliderMode)
 *
 * Colliders are built from the mesh's world matrix AT THE TIME OF THE CALL (call `scene.updateMatrixWorld(true)` or let a
 * render happen first). They do not follow the mesh afterwards: static means static. Units are metres, Y up. Setup-time
 * code: it allocates freely and is not meant for the frame loop.
 */
import * as THREE from 'three';
import type { BodyId } from '../backend/types.js';
import type { Quat, ShapeDesc, Vec3 } from '../core/types.js';
import type { World } from '../world/types.js';

export interface ColliderOptions {
  /** Friction coefficient. Default 0.9. */
  readonly friction?: number;
  /** Body name (for viewers and recordings). Default the mesh's name or its type. */
  readonly name?: string;
}

export interface PlaneColliderOptions extends ColliderOptions {
  /** Thickness (m) of the slab under the plane. Default 1. Thin slabs let fast bodies tunnel through. */
  readonly thickness?: number;
}

/** How `addStaticMeshes` turns a mesh into a collider. */
export type MeshColliderMode = 'box' | 'plane' | 'trimesh' | 'ignore';

export interface StaticMeshesOptions extends PlaneColliderOptions {
  /**
   * Decide per mesh. Default: a mesh with `userData.ragdom` set to a mode uses it; BoxGeometry -> 'box'; PlaneGeometry ->
   * 'plane'; everything else -> 'trimesh'. Return 'ignore' to skip a mesh (decoration, triggers).
   */
  readonly mode?: (mesh: THREE.Mesh) => MeshColliderMode | undefined;
  /** Skinned meshes are always skipped; this skips other meshes by predicate, e.g. invisible ones. Default: skip invisible. */
  readonly filter?: (mesh: THREE.Mesh) => boolean;
}

const p = new THREE.Vector3(), q = new THREE.Quaternion(), s = new THREE.Vector3(), c = new THREE.Vector3(), size = new THREE.Vector3();

function bounds(mesh: THREE.Mesh): THREE.Box3 {
  const g = mesh.geometry;
  if (!g.boundingBox) g.computeBoundingBox();
  return g.boundingBox!;
}

function nameOf(mesh: THREE.Mesh, options: ColliderOptions, fallback: string): string {
  return options.name ?? (mesh.name || fallback);
}

const v3 = (v: THREE.Vector3): Vec3 => [v.x, v.y, v.z];
const q4 = (x: THREE.Quaternion): Quat => [x.x, x.y, x.z, x.w];

/** An oriented box: the mesh's local bounding box, scaled and placed by its world matrix. Works for any geometry. */
export function addBoxCollider(world: World, mesh: THREE.Mesh, options: ColliderOptions = {}): BodyId {
  mesh.updateWorldMatrix(true, false);
  mesh.matrixWorld.decompose(p, q, s);
  const box = bounds(mesh);
  box.getCenter(c);
  box.getSize(size);
  // centre in world: position + rotation * (centre * scale)
  c.multiply(s).applyQuaternion(q).add(p);
  return world.addStatic({
    name: nameOf(mesh, options, 'box'),
    shape: { kind: 'box', halfExtents: [Math.abs(size.x * s.x) / 2, Math.abs(size.y * s.y) / 2, Math.abs(size.z * s.z) / 2] },
    position: v3(c), rotation: q4(q), friction: options.friction ?? 0.9,
  });
}

/**
 * A PlaneGeometry (it lies in its local XY plane, facing +Z) as a slab: the plane is the TOP face, the slab goes
 * `thickness` below it, against the plane's normal. A ground plane rotated -90 degrees about X gives a floor facing up.
 */
export function addPlaneCollider(world: World, mesh: THREE.Mesh, options: PlaneColliderOptions = {}): BodyId {
  mesh.updateWorldMatrix(true, false);
  mesh.matrixWorld.decompose(p, q, s);
  const box = bounds(mesh);
  box.getCenter(c);
  box.getSize(size);
  const t = options.thickness ?? 1;
  // slab centre: the plane's centre moved half a thickness against the normal (+Z of the mesh)
  const centre = c.clone().multiply(s).applyQuaternion(q).add(p);
  const normal = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
  centre.addScaledVector(normal, -t / 2);
  return world.addStatic({
    name: nameOf(mesh, options, 'plane'),
    shape: { kind: 'box', halfExtents: [Math.abs(size.x * s.x) / 2, Math.abs(size.y * s.y) / 2, t / 2] },
    position: v3(centre), rotation: q4(q), friction: options.friction ?? 0.9,
  });
}

/** The triangles of a mesh baked to world space, as a static triangle-mesh collider. Non-indexed geometry is supported. */
export function addTrimeshCollider(world: World, mesh: THREE.Mesh, options: ColliderOptions = {}): BodyId {
  mesh.updateWorldMatrix(true, false);
  const g = mesh.geometry;
  const pos = g.attributes.position;
  if (!pos) throw new Error('addTrimeshCollider: geometry has no position attribute');
  const n = pos.count;
  const vertices = new Float32Array(n * 3);
  const v = new THREE.Vector3();
  for (let i = 0; i < n; i++) {
    v.fromBufferAttribute(pos, i).applyMatrix4(mesh.matrixWorld);
    vertices[i * 3] = v.x; vertices[i * 3 + 1] = v.y; vertices[i * 3 + 2] = v.z;
  }
  let indices: Uint32Array;
  if (g.index) {
    indices = Uint32Array.from(g.index.array as ArrayLike<number>);
  } else {
    indices = new Uint32Array(n - (n % 3));
    for (let i = 0; i < indices.length; i++) indices[i] = i;
  }
  // a mirrored mesh (negative scale determinant) flips the winding: put it back so normals face outward
  if (mesh.matrixWorld.determinant() < 0) for (let i = 0; i + 2 < indices.length; i += 3) { const t = indices[i + 1]!; indices[i + 1] = indices[i + 2]!; indices[i + 2] = t; }
  const shape: ShapeDesc = { kind: 'mesh', vertices, indices };
  return world.addStatic({ name: nameOf(mesh, options, 'trimesh'), shape, position: [0, 0, 0], friction: options.friction ?? 0.9 });
}

function defaultMode(mesh: THREE.Mesh): MeshColliderMode {
  const tag = mesh.userData?.ragdom as MeshColliderMode | undefined;
  if (tag === 'box' || tag === 'plane' || tag === 'trimesh' || tag === 'ignore') return tag;
  const g = mesh.geometry as THREE.BufferGeometry & { type?: string };
  if (g.type === 'BoxGeometry') return 'box';
  if (g.type === 'PlaneGeometry') return 'plane';
  return 'trimesh';
}

/** Colliders for every mesh under `root` (see StaticMeshesOptions). Returns the body ids, e.g. to remove them later with `world.removeBody`. */
export function addStaticMeshes(world: World, root: THREE.Object3D, options: StaticMeshesOptions = {}): BodyId[] {
  root.updateWorldMatrix(true, true);
  const out: BodyId[] = [];
  root.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh || (mesh as THREE.SkinnedMesh).isSkinnedMesh) return;
    if (options.filter ? !options.filter(mesh) : !mesh.visible) return;
    const mode = options.mode?.(mesh) ?? defaultMode(mesh);
    if (mode === 'ignore') return;
    if (mode === 'box') out.push(addBoxCollider(world, mesh, options));
    else if (mode === 'plane') out.push(addPlaneCollider(world, mesh, options));
    else out.push(addTrimeshCollider(world, mesh, options));
  });
  return out;
}

/** A big flat floor at height `y` (default 0), `halfSize` metres each way (default 100), no mesh needed. */
export function addGround(world: World, options: { readonly y?: number; readonly halfSize?: number; readonly friction?: number; readonly thickness?: number } = {}): BodyId {
  const t = options.thickness ?? 1;
  const h = options.halfSize ?? 100;
  return world.addStatic({
    name: 'ground', shape: { kind: 'box', halfExtents: [h, t / 2, h] },
    position: [0, (options.y ?? 0) - t / 2, 0], friction: options.friction ?? 0.9,
  });
}
