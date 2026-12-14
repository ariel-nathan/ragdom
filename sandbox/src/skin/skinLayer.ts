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
  dispose(): void;
}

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
    dispose: () => { for (const p of parts) p.geometry.dispose(); },
  };
}

export class SkinLayer implements ViewLayer {
  private bodies: readonly ViewBody[] = [];
  private chars: CharacterSkin[] = [];
  private style: BodyStyle = 'shapes';
  private readonly group = new THREE.Group();
  /** Warm soft key from the front-left, only while the ivory style is shown (the View's own lights are untouched). */
  private readonly warmKey = new THREE.DirectionalLight(0xffe0c0, 0.9);
  private readonly warmFill = new THREE.HemisphereLight(0xfff0dc, 0x3a2e24, 0.35);
  private mannequin?: { ivory: SkinSource; tint: SkinSource };
  private model?: SkinSource;
  private readonly identity = new THREE.Matrix4();
  /** Last frame seen (the recording player only sends frames on seek): re-applied after a rebuild. */
  private lastFrame: Float32Array | undefined;
  /** Mean milliseconds spent in update() over the last frames (pose mapping + bone copies). */
  updateMs = 0;

  constructor(scene: THREE.Scene, readonly rig: RigDefinition = HUMANOID) {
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
    if (this.style === 'model') return this.model;
    this.mannequin ??= mannequinSource(this.rig);
    return this.mannequin[this.style];
  }

  private clear(): void {
    for (const c of this.chars) for (const m of c.meshes) { this.group.remove(m); m.skeleton.dispose(); }
    this.chars = [];
  }

  private rebuild(): void {
    this.clear();
    this.warmKey.visible = this.style === 'ivory';
    this.warmFill.visible = this.style === 'ivory';
    const src = this.source();
    if (!src) return;
    const partIndex = new Map(this.rig.parts.map((p, i) => [p.name, i]));
    const byChar = new Map<number, Int32Array>();
    for (const b of this.bodies) {
      if (b.role !== 'character') continue;
      const name = b.name.replace(/^.*\./, ''); // recordings may prefix "c1."
      const pi = partIndex.get(name);
      if (pi === undefined) continue;
      let arr = byChar.get(b.character);
      if (!arr) { arr = new Int32Array(this.rig.parts.length).fill(-1); byChar.set(b.character, arr); }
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

  /** Character count currently drawn as skins. */
  get count(): number { return this.chars.length; }

  dispose(): void {
    this.clear();
    this.group.removeFromParent();
    this.warmKey.removeFromParent();
    this.warmFill.removeFromParent();
    this.mannequin?.ivory.dispose();
    this.mannequin?.tint.dispose();
    this.model?.dispose();
  }
}
