/**
 * Three.js binding of src/skeleton: draws each character as a SkinnedMesh driven by its physics bodies, from the
 * same body list and pose frames the View uses, so it works live and in the recording player alike.
 *
 * Bones are flat (no hierarchy, not in the scene graph): each frame SkeletonFit writes every bone's world matrix and
 * the layer copies it into bone.matrixWorld; Three computes the skinning matrices. Geometry is shared by all
 * characters of the same source; each character owns its Skeleton and SkeletonFit (per-frame buffers). No
 * allocation per frame.
 *
 * Sources: the procedural dummy (src/skeleton/mannequin.ts, styles ivory / tint) and, if configured, a glTF/GLB
 * humanoid loaded from a URL: `?skinModel=/reports/models/x.glb` or the default `/reports/models/character.glb`
 * (reports/ is git-ignored and served by the dev server, so third-party files never enter the repo).
 */
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { HUMANOID } from '../../../src/rig/humanoid';
import { createHumanoid } from '../../../src/rig/variants';
import type { RigDefinition } from '../../../src/rig/types';
import { SkeletonFit } from '../../../src/skeleton/fit';
import { buildMannequin } from '../../../src/skeleton/mannequin';
import { m4Invert } from '../../../src/skeleton/math';
import type { ViewBody, ViewLayer } from '../view';
import type { BodyStyle } from './bodyPref';

const IVORY = 0xeedcc0;
const HUE = { l: 0x4aa3ff, r: 0xff9a3c, c: 0x5fd08a } as const;

/** A drawable source: shared geometry/material(s) + the bind skeleton the fit is built from. */
interface SkinSource {
  readonly parts: readonly { geometry: THREE.BufferGeometry; material: THREE.Material | THREE.Material[] }[];
  readonly makeFit: () => SkeletonFit;
  readonly boneCount: number;
  /** The same model fitted and baked to another rig (a loaded glTF model: the spine4 variant's characters). */
  readonly forRig?: (rig: RigDefinition) => SkinSource;
  dispose(): void;
}

/** A body-local point on the drawn skin, found for the body-local physics point `phys` (see SkinLayer.skinPoint). */
interface SurfaceHit {
  readonly phys: THREE.Vector3;
  readonly skin: THREE.Vector3;
}

/** How far past the physics surface the drawn skin is searched for (m). */
const SKIN_REACH = 0.12;

interface CharacterSkin {
  readonly character: number;
  readonly bodyOfPart: Int32Array;
  /** Highest body index used (to reject frames from an older, shorter body list). */
  readonly maxBody: number;
  readonly fit: SkeletonFit;
  readonly bones: THREE.Bone[];
  readonly meshes: THREE.SkinnedMesh[];
}

function mannequinSource(rig: RigDefinition): { ivory: SkinSource; tint: SkinSource } {
  const m = buildMannequin(rig);
  const fit0 = new SkeletonFit(rig, m);
  const baked = fit0.bake(m.positions, m.skinIndex, m.skinWeight, 4, m.normals);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(baked.positions, 3));
  g.setAttribute('normal', new THREE.BufferAttribute(baked.normals!, 3));
  g.setAttribute('skinIndex', new THREE.Uint16BufferAttribute(m.skinIndex, 4));
  g.setAttribute('skinWeight', new THREE.Float32BufferAttribute(m.skinWeight, 4));
  g.setIndex(new THREE.BufferAttribute(m.indices, 1));
  const colors = new Float32Array(m.positions.length);
  const c = new THREE.Color();
  for (const p of m.pieces) {
    c.setHex(HUE[p.side]); // setHex already converts sRGB to the linear working space
    for (let v = p.vertexStart; v < p.vertexStart + p.vertexCount; v++) { colors[v * 3] = c.r; colors[v * 3 + 1] = c.g; colors[v * 3 + 2] = c.b; }
  }
  g.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  // warm ivory: matte, with a faint warm self-light so the shadow side falls off gently instead of going grey
  const ivoryMat = new THREE.MeshStandardMaterial({ color: IVORY, roughness: 0.78, metalness: 0, emissive: 0x241a12, emissiveIntensity: 0.5 });
  const tintMat = new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.55, metalness: 0.05 });
  const makeFit = (): SkeletonFit => new SkeletonFit(rig, m);
  let users = 2;
  const dispose = (): void => { if (--users === 0) g.dispose(); };
  return {
    ivory: { parts: [{ geometry: g, material: ivoryMat }], makeFit, boneCount: m.names.length, dispose: () => { ivoryMat.dispose(); dispose(); } },
    tint: { parts: [{ geometry: g, material: tintMat }], makeFit, boneCount: m.names.length, dispose: () => { tintMat.dispose(); dispose(); } },
  };
}

function readAttr(a: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, out: Float32Array, size: number): void {
  for (let i = 0; i < a.count; i++) for (let k = 0; k < size; k++) out[i * size + k] = a.getComponent(i, k);
}

/** Load a glTF/GLB humanoid, fit its skeleton to the rig and bake its meshes into the rig's proportions. */
export async function loadModelSource(url: string, rig: RigDefinition): Promise<SkinSource & { report: string }> {
  const gltf = await new GLTFLoader().loadAsync(url);
  gltf.scene.updateMatrixWorld(true);
  const skinned: THREE.SkinnedMesh[] = [];
  gltf.scene.traverse((o) => { if ((o as THREE.SkinnedMesh).isSkinnedMesh) skinned.push(o as THREE.SkinnedMesh); });
  if (skinned.length === 0) throw new Error(`${url}: no skinned mesh`);
  const skel = skinned[0]!.skeleton;
  const bones = skel.bones;
  const names = bones.map((b) => b.name);
  const parents = bones.map((b) => bones.indexOf(b.parent as THREE.Bone));
  const bindWorld = new Float64Array(bones.length * 16);
  const inv = new Float64Array(16);
  skel.boneInverses.forEach((m, i) => { m4Invert(m.elements, 0, inv, 0); bindWorld.set(inv, i * 16); });
  const bind = { names, parents, bindWorld };
  const build = (rig: RigDefinition): SkinSource & { report: string } => {
  const fit0 = new SkeletonFit(rig, bind);
  const parts: { geometry: THREE.BufferGeometry; material: THREE.Material | THREE.Material[] }[] = [];
  let tris = 0;
  for (const mesh of skinned) {
    if (mesh.skeleton !== skel && mesh.skeleton.bones.some((b, i) => b !== bones[i])) continue; // other skeletons: skip
    const src = mesh.geometry;
    const n = src.attributes.position!.count;
    const pos = new Float32Array(n * 3); readAttr(src.attributes.position!, pos, 3);
    const nor = src.attributes.normal ? new Float32Array(n * 3) : undefined; if (nor) readAttr(src.attributes.normal!, nor, 3);
    const si = new Float32Array(n * 4); readAttr(src.attributes.skinIndex!, si, 4);
    const sw = new Float32Array(n * 4); readAttr(src.attributes.skinWeight!, sw, 4);
    // into world bind space
    const v = new THREE.Vector3(), nm = new THREE.Matrix3().getNormalMatrix(mesh.bindMatrix);
    for (let i = 0; i < n; i++) {
      v.fromArray(pos, i * 3).applyMatrix4(mesh.bindMatrix).toArray(pos, i * 3);
      if (nor) v.fromArray(nor, i * 3).applyMatrix3(nm).normalize().toArray(nor, i * 3);
    }
    const baked = fit0.bake(pos, si, sw, 4, nor);
    const g = src.clone();
    g.setAttribute('position', new THREE.BufferAttribute(baked.positions, 3));
    if (baked.normals) g.setAttribute('normal', new THREE.BufferAttribute(baked.normals, 3));
    g.deleteAttribute('tangent');
    g.morphAttributes = {};
    parts.push({ geometry: g, material: mesh.material });
    tris += (g.index ? g.index.count : n) / 3;
  }
  const mapped = fit0.boneDriveKind.filter((k) => k === 'part').length;
  const report = `${names.length} bones (${mapped} driven by parts, ${fit0.boneDriveKind.filter((k) => k === 'blend').length} blended), ${Math.round(tris)} tris, scale ${fit0.globalScale.toFixed(3)}${fit0.turned ? ', turned 180' : ''}`;
  return {
    parts, boneCount: names.length, report,
    makeFit: () => new SkeletonFit(rig, bind),
    forRig: (r) => build(r),
    dispose: () => { for (const p of parts) p.geometry.dispose(); },
  };
  };
  return build(rig);
}

export class SkinLayer implements ViewLayer {
  private bodies: readonly ViewBody[] = [];
  private chars: CharacterSkin[] = [];
  private style: BodyStyle = 'shapes';
  private readonly group = new THREE.Group();
  /** Warm soft key from the front-left, only while the ivory style is shown (the View's own lights are untouched). */
  private readonly warmKey = new THREE.DirectionalLight(0xffe0c0, 0.9);
  private readonly warmFill = new THREE.HemisphereLight(0xfff0dc, 0x3a2e24, 0.35);
  /** Mannequins per rig (today's body; the spine4 variant when a character with its bodies is shown). */
  private readonly mannequins = new Map<RigDefinition, { ivory: SkinSource; tint: SkinSource }>();
  /** The rig the current body list is drawn with: `rig`, or the spine4 variant when the bodies have its extra trunk bodies. */
  private active: RigDefinition;
  private model?: SkinSource;
  /** The model fitted to the other rigs shown (the spine4 variant), built on first use. */
  private readonly modelFor = new Map<RigDefinition, SkinSource>();
  private readonly identity = new THREE.Matrix4();
  /** Last frame seen (the recording player only sends frames on seek): re-applied after a rebuild. */
  private lastFrame: Float32Array | undefined;
  /** skinPoint cache (key → body-local points), cleared on every rebuild (style or body list change). */
  private readonly surface = new Map<string, SurfaceHit>();
  private readonly raycaster = new THREE.Raycaster();
  private readonly hits: THREE.Intersection[] = [];
  private readonly tq = new THREE.Quaternion();
  private readonly tp = new THREE.Vector3();
  private readonly tl = new THREE.Vector3();
  private readonly ta = new THREE.Vector3();
  private readonly td = new THREE.Vector3();
  /** Mean milliseconds spent in update() over the last frames (pose mapping + bone copies). */
  updateMs = 0;

  constructor(scene: THREE.Scene, readonly rig: RigDefinition = HUMANOID) {
    this.active = rig;
    this.group.name = 'skins';
    scene.add(this.group);
    this.warmKey.position.set(-3, 4, 6);
    this.warmKey.visible = false;
    this.warmFill.visible = false;
    scene.add(this.warmKey, this.warmFill);
  }

  get hasModel(): boolean { return this.model !== undefined; }

  setModel(source: SkinSource | undefined): void {
    this.model?.dispose();
    for (const m of this.modelFor.values()) m.dispose();
    this.modelFor.clear();
    this.model = source;
    if (this.style === 'model') this.rebuild();
  }

  /** Switch style; returns false if the style is not available (model not loaded). */
  setStyle(style: BodyStyle): boolean {
    const ok = style !== 'model' || this.model !== undefined;
    this.style = ok ? style : 'shapes';
    this.rebuild();
    return ok;
  }

  setBodies(bodies: readonly ViewBody[]): void {
    this.bodies = bodies;
    this.rebuild();
  }

  private source(): SkinSource | undefined {
    if (this.style === 'shapes') return undefined;
    // the model is fitted to `rig` (today's body); a spine4-variant character gets it fitted to its own rig
    if (this.style === 'model') {
      if (this.active === this.rig || !this.model?.forRig) return this.active === this.rig ? this.model : undefined;
      let m = this.modelFor.get(this.active);
      if (!m) { m = this.model.forRig(this.active); this.modelFor.set(this.active, m); }
      return m;
    }
    let m = this.mannequins.get(this.active);
    if (!m) { m = mannequinSource(this.active); this.mannequins.set(this.active, m); }
    return m[this.style];
  }

  private clear(): void {
    for (const c of this.chars) for (const m of c.meshes) { this.group.remove(m); m.skeleton.dispose(); }
    this.chars = [];
  }

  private rebuild(): void {
    this.clear();
    this.surface.clear();
    this.warmKey.visible = this.style === 'ivory';
    this.warmFill.visible = this.style === 'ivory';
    this.active = this.bodies.some((b) => b.role === 'character' && b.name.endsWith('spine_lumbar')) ? createHumanoid({ spineSegments: 4 }) : this.rig;
    const src = this.source();
    if (!src) return;
    const partIndex = new Map(this.active.parts.map((p, i) => [p.name, i]));
    const byChar = new Map<number, Int32Array>();
    for (const b of this.bodies) {
      if (b.role !== 'character') continue;
      const name = b.name.replace(/^.*\./, ''); // recordings may prefix "c1."
      const pi = partIndex.get(name);
      if (pi === undefined) continue;
      let arr = byChar.get(b.character);
      if (!arr) { arr = new Int32Array(this.active.parts.length).fill(-1); byChar.set(b.character, arr); }
      arr[pi] = b.id;
    }
    for (const [character, bodyOfPart] of byChar) {
      if (Array.from(bodyOfPart).some((x) => x < 0)) continue; // not this rig
      const fit = src.makeFit();
      const bones: THREE.Bone[] = [];
      const inverses: THREE.Matrix4[] = [];
      for (let i = 0; i < src.boneCount; i++) {
        const b = new THREE.Bone();
        b.matrixAutoUpdate = false;
        b.matrixWorldAutoUpdate = false;
        bones.push(b);
        inverses.push(new THREE.Matrix4().fromArray(fit.fitInverse, i * 16));
      }
      const meshes = src.parts.map((p) => {
        const skeleton = new THREE.Skeleton(bones, inverses);
        const m = new THREE.SkinnedMesh(p.geometry, p.material);
        m.bind(skeleton, this.identity);
        m.frustumCulled = false;
        m.castShadow = true;
        m.receiveShadow = true;
        this.group.add(m);
        return m;
      });
      this.chars.push({ character, bodyOfPart, maxBody: Math.max(...bodyOfPart), fit, bones, meshes });
    }
    this.pose(this.lastFrame ?? null);
  }

  update(frame: Float32Array): void {
    this.lastFrame = frame;
    if (this.chars.length === 0) return;
    const t0 = performance.now();
    this.pose(frame);
    this.updateMs = this.updateMs * 0.95 + (performance.now() - t0) * 0.05;
  }

  private pose(frame: Float32Array | null): void {
    for (const c of this.chars) {
      // a frame from an older body list (wrong length) poses the rest instead
      c.fit.update(frame && frame.length >= (c.maxBody + 1) * 7 ? frame : null, c.bodyOfPart);
      const w = c.fit.boneWorld;
      for (let i = 0; i < c.bones.length; i++) c.bones[i]!.matrixWorld.fromArray(w, i * 16);
    }
  }

  /** Body index of a character's rig part, while that character is drawn as a skin (else -1). */
  bodyOf(character: number, part: number): number {
    const c = this.chars.find((x) => x.character === character);
    return c ? (c.bodyOfPart[part] ?? -1) : -1;
  }

  /**
   * Put a point of a body (world `p`, e.g. a wound on the physics shape) on the drawn skin of the shown style: a ray
   * from the shape's axis (a capsule's local Y segment, a box's long axis, a sphere's centre) outward through the point, to where
   * it leaves the skin nearest the point. Writes the world point to `out`; false when no skin is drawn for that body
   * (shapes style) or the frame is missing, `out` untouched. The result is kept per `key` in the body's frame and
   * found again only when the style or body list changes: one raycast per key, not per frame.
   */
  skinPoint(key: string, body: number, p: ArrayLike<number>, out: Float64Array, local?: ArrayLike<number>): boolean {
    const f = this.lastFrame;
    const c = this.chars.find((x) => body <= x.maxBody && Array.prototype.includes.call(x.bodyOfPart, body));
    if (!f || !c || f.length < (body + 1) * 7) return false;
    const o = body * 7;
    const q = this.tq.set(f[o + 3]!, f[o + 4]!, f[o + 5]!, f[o + 6]!);
    // `local`: the point in the body's own frame, when the caller has it from one instant. Without it the point is taken
    // back through the last drawn frame, which is off by the body's motion when `p` is from another instant.
    const l = local ? this.tl.set(local[0]!, local[1]!, local[2]!) : this.tl.set(p[0]! - f[o]!, p[1]! - f[o + 1]!, p[2]! - f[o + 2]!).applyQuaternion(q.clone().invert());
    let hit = this.surface.get(key);
    // One cast per key, ever (until a rebuild clears the cache). A wound's point is fixed in its body; without `local` it
    // only seems to move (`p` from the sensors, one step behind the drawn frame: centimetres on a fast body). Re-casting on that difference cost ~10 ms per wound per frame (measured: 80–130 ms frames with ten
    // wounds on a falling body).
    if (!hit) {
      hit = { phys: l.clone(), skin: this.castToSkin(c, body, l, q, f, o) };
      this.surface.set(key, hit);
    }
    this.tp.copy(hit.skin).applyQuaternion(q);
    out[0] = this.tp.x + f[o]!; out[1] = this.tp.y + f[o + 1]!; out[2] = this.tp.z + f[o + 2]!;
    return true;
  }

  /**
   * Where a view ray meets the drawn skin, in the frame of `body` (last drawn pose): the first skin face turned toward
   * the viewer within SKIN_REACH of `phys` (the world point the same ray hit on the physics shape). Null when no skin is
   * drawn for the body or the ray meets the skin elsewhere (another limb in front). For a click: the dot goes where the
   * pointer was, not where a ray from the shape's axis through the physics point leaves the skin (lower, seen from above).
   */
  skinLocalOnRay(body: number, origin: ArrayLike<number>, dir: ArrayLike<number>, phys: ArrayLike<number>): THREE.Vector3 | null {
    const f = this.lastFrame;
    const c = this.chars.find((x) => body <= x.maxBody && Array.prototype.includes.call(x.bodyOfPart, body));
    if (!f || !c || body < 0 || f.length < (body + 1) * 7) return null;
    const o = body * 7;
    const d = new THREE.Vector3(dir[0]!, dir[1]!, dir[2]!).normalize();
    const p = new THREE.Vector3(phys[0]!, phys[1]!, phys[2]!);
    const along = p.clone().sub(new THREE.Vector3(origin[0]!, origin[1]!, origin[2]!)).dot(d);
    this.raycaster.set(new THREE.Vector3(origin[0]!, origin[1]!, origin[2]!), d);
    this.raycaster.near = Math.max(0, along - SKIN_REACH);
    this.raycaster.far = along + SKIN_REACH;
    this.hits.length = 0;
    for (const m of c.meshes) {
      m.computeBoundingSphere();
      m.raycast(this.raycaster, this.hits);
    }
    let best: THREE.Intersection | undefined;
    for (const h of this.hits) if (!best || h.distance < best.distance) best = h;
    if (!best) return null;
    const q = new THREE.Quaternion(f[o + 3]!, f[o + 4]!, f[o + 5]!, f[o + 6]!).invert();
    return best.point.clone().sub(new THREE.Vector3(f[o]!, f[o + 1]!, f[o + 2]!)).applyQuaternion(q);
  }

  /** Fix the skin point of `key` (body-local, from skinLocalOnRay): skinPoint(key, ...) returns it from then on. */
  pinSkinPoint(key: string, local: THREE.Vector3): void {
    this.surface.set(key, { phys: local.clone(), skin: local.clone() });
  }

  /** The body-local skin point for body-local physics point `l` (or `l` itself when no ray finds the skin). */
  private castToSkin(c: CharacterSkin, body: number, l: THREE.Vector3, q: THREE.Quaternion, f: Float32Array, o: number): THREE.Vector3 {
    const shape = this.bodies.find((b) => b.id === body)?.shape;
    const a = new THREE.Vector3();
    if (shape?.kind === 'capsule') a.y = Math.max(-shape.halfHeight, Math.min(shape.halfHeight, l.y));
    else if (shape?.kind === 'box') {
      // the box's long axis: Y (torso pieces), unless another extent is far longer (a foot: Z)
      const h = shape.halfExtents;
      const k = h[2] > 2.5 * h[1] && h[2] >= h[0] ? 2 : h[0] > 2.5 * h[1] && h[0] > h[2] ? 0 : 1;
      a.setComponent(k, Math.max(-h[k], Math.min(h[k], l.getComponent(k))));
    }
    let hit = this.castFrom(c, a, l, q, f, o);
    // past the end of the drawn piece (a toe beyond the drawn foot): from the body's centre instead
    if (!hit && a.lengthSq() > 0) hit = this.castFrom(c, a.set(0, 0, 0), l, q, f, o);
    return hit ?? l.clone();
  }

  /** Ray from body-local `a` through `l`: where it leaves the skin (a face turned along the ray) nearest `l`, or null. */
  private castFrom(c: CharacterSkin, a: THREE.Vector3, l: THREE.Vector3, q: THREE.Quaternion, f: Float32Array, o: number): THREE.Vector3 | null {
    const d = this.td.subVectors(l, a);
    const r = d.length();
    if (r < 1e-4) return null;
    d.divideScalar(r);
    // into world (the skins' meshes sit at the origin with identity transforms)
    const origin = this.ta.copy(a).applyQuaternion(q).add(this.tp.set(f[o]!, f[o + 1]!, f[o + 2]!));
    const dir = d.clone().applyQuaternion(q);
    this.raycaster.set(origin, dir);
    this.raycaster.near = 0;
    this.raycaster.far = r + SKIN_REACH;
    this.hits.length = 0;
    for (const m of c.meshes) {
      m.computeBoundingSphere(); // the posed (skinned) bounds: the cached one is from another pose
      const mats = Array.isArray(m.material) ? m.material : [m.material];
      const sides = mats.map((x) => x.side);
      for (const x of mats) x.side = THREE.DoubleSide; // the ray starts inside the body
      try { m.raycast(this.raycaster, this.hits); } finally { mats.forEach((x, i) => { x.side = sides[i]!; }); }
    }
    let best = -1, bestErr = Infinity;
    for (const h of this.hits) {
      if (!h.face || h.face.normal.dot(dir) <= 0) continue;
      const err = Math.abs(h.distance - r);
      if (err < bestErr) { bestErr = err; best = h.distance; }
    }
    return best < 0 ? null : a.clone().addScaledVector(d, best);
  }

  /** Character count currently drawn as skins. */
  get count(): number { return this.chars.length; }

  dispose(): void {
    this.clear();
    this.group.removeFromParent();
    this.warmKey.removeFromParent();
    this.warmFill.removeFromParent();
    for (const m of this.mannequins.values()) { m.ivory.dispose(); m.tint.dispose(); }
    this.mannequins.clear();
    for (const m of this.modelFor.values()) m.dispose();
    this.model?.dispose();
  }
}
