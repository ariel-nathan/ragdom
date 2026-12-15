/**
 * Skeleton retargeting for Three.js: draw a character with any humanoid SkinnedMesh, driven by its physics bodies.
 *
 * How it works (src/skeleton/fit.ts has the maths and the reasoning):
 *  1. At build time the model's bind pose is aligned to the physics rig's rest pose (every driven bone turned by the
 *     shortest arc onto the rig's segment, the whole model scaled to the rig's hip height) and stretched along each
 *     bone so that its joints land exactly on the physics joints. The mesh is re-bound once in that shape ("baked").
 *     The rig's dimensions are read from the rig definition you spawn the character with, never assumed, so a taller or
 *     narrower rig gets a fitted model and a fitted mannequin without changes here.
 *  2. At run time every bone is rigid and flat (no hierarchy, no scale): bone world = (body motion since rest) * (fitted
 *     rest pose). Nothing propagates down a bone chain, so joints cannot tear and no animation clip is needed.
 *
 * What you get back is a NEW SkinnedMesh (geometry cloned and baked, materials shared with your model, bones flat).
 * Your original model is only read, never moved or modified; keep it out of the scene (or dispose it). The new mesh
 * lives in WORLD space: add `skin.object` to the scene root, not to a moved parent. Morph targets and bone-attached
 * children (sockets) of the original are not carried over. Each rendered frame does not allocate.
 */
import * as THREE from 'three';
import type { RigDefinition } from '../rig/types.js';
import { SkeletonFit } from '../skeleton/fit.js';
import { buildMannequin } from '../skeleton/mannequin.js';
import { m4Invert } from '../skeleton/math.js';
import type { BindSkeleton } from '../skeleton/types.js';
import type { RagdomCharacter, RagdomView } from './character.js';
import { buildBoneMap } from './boneMap.js';
import type { BoneMap, BoneMapOptions } from './boneMap.js';

export interface SkinSourceOptions {
  /** A ready map, or options for `buildBoneMap` (default: names recognised automatically). */
  readonly boneMap?: BoneMap | BoneMapOptions;
  /**
   * 'stretch' (default): every bone is stretched to the rig's segment length, joints land on the physics joints.
   * 'none': the model is only aligned and uniformly scaled by hip height; it keeps its own proportions and its joints
   * drift from the physics ones (limbs can look detached when the proportions differ).
   */
  readonly proportions?: 'stretch' | 'none';
}

export interface MannequinOptions {
  /** 'ivory' (default, one warm colour) or 'tint' (left blue, right orange, centre green: shows which side is which). */
  readonly style?: 'ivory' | 'tint';
}

interface SourcePart {
  readonly geometry: THREE.BufferGeometry;
  readonly material: THREE.Material | THREE.Material[];
}

function readAttr(a: THREE.BufferAttribute | THREE.InterleavedBufferAttribute, out: Float32Array, size: number): void {
  for (let i = 0; i < a.count; i++) for (let k = 0; k < size; k++) out[i * size + k] = a.getComponent(i, k);
}

/**
 * A model fitted and baked for one rig. Expensive to build (it bakes the vertices), cheap to instantiate: build one per
 * model and rig, then `instantiate` it for every character that wears it. Geometry and materials are shared.
 */
export class RagdomSkinSource {
  /** A line per fact worth knowing: bone count, how many are driven, scale, triangles. */
  readonly report: string;
  /** The mapping used (undefined for the built-in mannequin, which is one bone per part). */
  readonly boneMap: BoneMap | undefined;

  private constructor(
    readonly rig: RigDefinition,
    readonly parts: readonly SourcePart[],
    private readonly bind: BindSkeleton,
    private readonly fitOptions: ConstructorParameters<typeof SkeletonFit>[2],
    boneMap: BoneMap | undefined,
    report: string,
    private readonly ownedMaterials: readonly THREE.Material[],
  ) {
    this.boneMap = boneMap;
    this.report = report;
  }

  /**
   * Fit a loaded model (the `scene` of a GLTF, or any Object3D containing SkinnedMeshes sharing one skeleton) to `rig`.
   * Meshes bound to other skeletons than the first are skipped. Call `root.updateMatrixWorld(true)` first if you moved it.
   */
  static fromModel(root: THREE.Object3D, rig: RigDefinition, options: SkinSourceOptions = {}): RagdomSkinSource {
    root.updateMatrixWorld(true);
    const skinned: THREE.SkinnedMesh[] = [];
    root.traverse((o) => { if ((o as THREE.SkinnedMesh).isSkinnedMesh) skinned.push(o as THREE.SkinnedMesh); });
    if (skinned.length === 0) throw new Error('RagdomSkinSource.fromModel: no SkinnedMesh found in the model');
    const skel = skinned[0]!.skeleton;
    const bones = skel.bones;
    const names = bones.map((b) => b.name);
    const parents = bones.map((b) => bones.indexOf(b.parent as THREE.Bone));
    const bindWorld = new Float64Array(bones.length * 16);
    const inv = new Float64Array(16);
    skel.boneInverses.forEach((m, i) => { m4Invert(m.elements, 0, inv, 0); bindWorld.set(inv, i * 16); });
    const bind: BindSkeleton = { names, parents, bindWorld };
    const map = options.boneMap && 'drives' in options.boneMap ? options.boneMap : buildBoneMap(names, parents, rig, options.boneMap);
    const fitOptions = { drives: map.drives, ...(options.proportions ? { proportions: options.proportions } : {}) };
    const fit = new SkeletonFit(rig, bind, fitOptions);
    const parts: SourcePart[] = [];
    let tris = 0;
    const v = new THREE.Vector3();
    for (const mesh of skinned) {
      if (mesh.skeleton !== skel && mesh.skeleton.bones.some((b, i) => b !== bones[i])) continue;
      const src = mesh.geometry;
      const n = src.attributes.position!.count;
      if (!src.attributes.skinIndex || !src.attributes.skinWeight) continue;
      const pos = new Float32Array(n * 3); readAttr(src.attributes.position!, pos, 3);
      const nor = src.attributes.normal ? new Float32Array(n * 3) : undefined; if (nor) readAttr(src.attributes.normal!, nor, 3);
      const si = new Float32Array(n * 4); readAttr(src.attributes.skinIndex, si, 4);
      const sw = new Float32Array(n * 4); readAttr(src.attributes.skinWeight, sw, 4);
      // into world bind space (the space the bone inverses are in)
      const nm = new THREE.Matrix3().getNormalMatrix(mesh.bindMatrix);
      for (let i = 0; i < n; i++) {
        v.fromArray(pos, i * 3).applyMatrix4(mesh.bindMatrix).toArray(pos, i * 3);
        if (nor) v.fromArray(nor, i * 3).applyMatrix3(nm).normalize().toArray(nor, i * 3);
      }
      const baked = fit.bake(pos, si, sw, 4, nor);
      const g = src.clone();
      g.setAttribute('position', new THREE.BufferAttribute(baked.positions, 3));
      if (baked.normals) g.setAttribute('normal', new THREE.BufferAttribute(baked.normals, 3));
      g.deleteAttribute('tangent');
      g.morphAttributes = {};
      parts.push({ geometry: g, material: mesh.material });
      tris += (g.index ? g.index.count : n) / 3;
    }
    if (parts.length === 0) throw new Error('RagdomSkinSource.fromModel: no SkinnedMesh with skin weights on the first skeleton');
    const driven = fit.boneDriveKind.filter((k) => k === 'part').length;
    const blended = fit.boneDriveKind.filter((k) => k === 'blend').length;
    const report = `${names.length} bones (${driven} driven by parts, ${blended} blended), ${Math.round(tris)} triangles, scale ${fit.globalScale.toFixed(3)}${fit.turned ? ', turned 180 deg' : ''}`
      + (map.missingParts.length ? `; rig parts without a bone: ${map.missingParts.join(', ')}` : '');
    return new RagdomSkinSource(rig, parts, bind, fitOptions, map, report, []);
  }

  /** The built-in procedural dummy, generated from the rig's own dimensions: no asset, no licence. */
  static mannequin(rig: RigDefinition, options: MannequinOptions = {}): RagdomSkinSource {
    const m = buildMannequin(rig);
    const fit = new SkeletonFit(rig, m);
    const baked = fit.bake(m.positions, m.skinIndex, m.skinWeight, 4, m.normals);
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(baked.positions, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(baked.normals!, 3));
    g.setAttribute('skinIndex', new THREE.Uint16BufferAttribute(m.skinIndex, 4));
    g.setAttribute('skinWeight', new THREE.Float32BufferAttribute(m.skinWeight, 4));
    g.setIndex(new THREE.BufferAttribute(m.indices, 1));
    let material: THREE.Material;
    if (options.style === 'tint') {
      const hue = { l: 0x4aa3ff, r: 0xff9a3c, c: 0x5fd08a } as const;
      const colors = new Float32Array(m.positions.length);
      const c = new THREE.Color();
      for (const p of m.pieces) {
        c.setHex(hue[p.side]);
        for (let v = p.vertexStart; v < p.vertexStart + p.vertexCount; v++) { colors[v * 3] = c.r; colors[v * 3 + 1] = c.g; colors[v * 3 + 2] = c.b; }
      }
      g.setAttribute('color', new THREE.BufferAttribute(colors, 3));
      material = new THREE.MeshStandardMaterial({ color: 0xffffff, vertexColors: true, roughness: 0.55, metalness: 0.05 });
    } else {
      material = new THREE.MeshStandardMaterial({ color: 0xeedcc0, roughness: 0.78, metalness: 0, emissive: 0x241a12, emissiveIntensity: 0.5 });
    }
    const report = `mannequin, ${m.names.length} bones (one per part), ${Math.round(m.indices.length / 3)} triangles`;
    return new RagdomSkinSource(rig, [{ geometry: g, material }], m, undefined, undefined, report, [material]);
  }

  /** @internal A new fitter (per-character buffers) on this source's bind pose. */
  makeFit(): SkeletonFit {
    return new SkeletonFit(this.rig, this.bind, this.fitOptions);
  }

  get boneCount(): number { return this.bind.names.length; }
  /** Bone names of the source skeleton (the mannequin: the rig's part names). */
  get boneNames(): readonly string[] { return this.bind.names; }

  /** Create the drawable for a character whose rig is the one this source was built for. */
  instantiate(character: RagdomCharacter, options: SkinOptions = {}): RagdomSkin {
    return new RagdomSkin(character, this, options, false);
  }

  /** Free the baked geometry and the materials the source created itself (a model's own materials are yours). */
  dispose(): void {
    for (const p of this.parts) p.geometry.dispose();
    for (const m of this.ownedMaterials) m.dispose();
  }
}

export interface SkinOptions {
  /** Added to this parent right away (usually the scene). Without it, add `skin.object` yourself. */
  readonly parent?: THREE.Object3D;
  /** Default true. */
  readonly castShadow?: boolean;
  /** Default true. */
  readonly receiveShadow?: boolean;
}

/** One character's drawable: flat bones driven by the physics bodies and the baked meshes skinned to them. */
export class RagdomSkin implements RagdomView {
  /** The group holding the skinned meshes. World space: add it to the scene root. */
  readonly object = new THREE.Group();
  readonly meshes: THREE.SkinnedMesh[] = [];
  readonly bones: THREE.Bone[] = [];
  readonly fit: SkeletonFit;
  /**
   * Set true to time `update` into `updateMs` (off by default: reading the clock allocates a number per call, and the
   * update path is allocation-free otherwise).
   */
  measure = false;
  /** Mean milliseconds `update` took over the last frames (about 20 frames' smoothing); only moves while `measure` is true. */
  updateMs = 0;
  private readonly identityMap: Int32Array;
  private readonly bindIdentity = new THREE.Matrix4();
  private disposed = false;

  /** @internal use `RagdomSkinSource.instantiate` or `RagdomSkin.create`. */
  constructor(readonly character: RagdomCharacter, readonly source: RagdomSkinSource, options: SkinOptions, private readonly ownsSource: boolean) {
    if (source.rig !== character.rig.def) {
      throw new Error(`RagdomSkin: the skin source was built for rig '${source.rig.name}' (${source.rig.parts.length} parts) but the character uses another rig definition object; build the source from character.rig.def`);
    }
    this.object.name = 'ragdom-skin';
    this.fit = source.makeFit();
    const P = character.rig.partCount;
    this.identityMap = new Int32Array(P);
    for (let i = 0; i < P; i++) this.identityMap[i] = i;
    const inverses: THREE.Matrix4[] = [];
    for (let i = 0; i < source.boneCount; i++) {
      const b = new THREE.Bone();
      b.name = source.boneNames[i]!;
      b.matrixAutoUpdate = false;
      b.matrixWorldAutoUpdate = false;
      this.bones.push(b);
      inverses.push(new THREE.Matrix4().fromArray(this.fit.fitInverse, i * 16));
    }
    for (const p of source.parts) {
      const skeleton = new THREE.Skeleton(this.bones, inverses);
      const mesh = new THREE.SkinnedMesh(p.geometry, p.material);
      mesh.bind(skeleton, this.bindIdentity);
      mesh.frustumCulled = false;
      mesh.castShadow = options.castShadow ?? true;
      mesh.receiveShadow = options.receiveShadow ?? true;
      this.object.add(mesh);
      this.meshes.push(mesh);
    }
    options.parent?.add(this.object);
    character.addView(this);
  }

  /**
   * Fit a model (or the mannequin, when `model` is omitted) to the character's rig and draw it. Convenience for one
   * character; with several characters sharing a model build a `RagdomSkinSource` once and `instantiate` it.
   * The skin owns the source it builds here and frees it on `dispose`.
   */
  static create(character: RagdomCharacter, model?: THREE.Object3D, options: SkinOptions & SkinSourceOptions & MannequinOptions = {}): RagdomSkin {
    const source = model ? RagdomSkinSource.fromModel(model, character.rig.def, options) : RagdomSkinSource.mannequin(character.rig.def, options);
    return new RagdomSkin(character, source, options, true);
  }

  /** Pose the bones from an interpolated frame (POSE_STRIDE floats per rig part). Called by the sim; no allocation. */
  update(frame: Float32Array): void {
    const t0 = this.measure ? performance.now() : 0;
    this.fit.update(frame, this.identityMap);
    const w = this.fit.boneWorld;
    const bones = this.bones;
    for (let i = 0; i < bones.length; i++) bones[i]!.matrixWorld.fromArray(w, i * 16);
    if (this.measure) this.updateMs += (performance.now() - t0 - this.updateMs) * 0.05;
  }

  /** Show or hide the drawable. */
  set visible(v: boolean) { this.object.visible = v; }
  get visible(): boolean { return this.object.visible; }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.character.removeView(this);
    this.object.removeFromParent();
    for (const m of this.meshes) m.skeleton.dispose();
    if (this.ownsSource) this.source.dispose();
  }
}
