/**
 * Debug renderer: the physics bodies of a character as capsules / boxes / spheres, the joint axes as lines, and the
 * wounds as dots. Needs no model; useful to check a fitted skin against the truth, and as the character in a prototype.
 *
 * Colours: the character's left (+X) is blue, right orange, the midline green. Joint axes: hinge axis yellow; swing-twist
 * joints: twist axis blue, the two swing axes red and green. Wounds: red while bleeding, dark red once stopped, white
 * when bandaged. Drawn from the interpolated pose, like the skin. Updates do not allocate.
 */
import * as THREE from 'three';
import { POSE_STRIDE } from '../core/types.js';
import { partPointToWorld, partRestDirToWorld, partRestToWorld } from '../behaviours/bodyFrame.js';
import type { RagdomCharacter, RagdomView } from './character.js';

export interface DebugViewOptions {
  /** Added to this parent right away (usually the scene). */
  readonly parent?: THREE.Object3D;
  /** Draw the body shapes. Default true. */
  readonly shapes?: boolean;
  /** Draw the joint axes. Default true. */
  readonly joints?: boolean;
  /** Draw the wounds. Default true. */
  readonly wounds?: boolean;
  /** Shapes as wireframe instead of translucent fill. Default false. */
  readonly wireframe?: boolean;
  /** Length of the joint axis lines (m). Default 0.07. */
  readonly axisLength?: number;
}

const SIDE_COLOUR = { l: 0x4aa3ff, r: 0xff9a3c, c: 0x5fd08a } as const;
const AXIS_TWIST = new THREE.Color(0x3a6bff), AXIS_SWING1 = new THREE.Color(0xff4a4a), AXIS_SWING2 = new THREE.Color(0x3ad06a), AXIS_HINGE = new THREE.Color(0xffd84a);
const WOUND_GEO = new THREE.SphereGeometry(0.02, 12, 8);
const WOUND_MAT = {
  bleeding: new THREE.MeshBasicMaterial({ color: 0xe0201c }),
  stopped: new THREE.MeshBasicMaterial({ color: 0x5a0d0b }),
  bandaged: new THREE.MeshBasicMaterial({ color: 0xf2efe8 }),
};

function shapeGeometry(shape: import('../core/types.js').ShapeDesc): THREE.BufferGeometry {
  switch (shape.kind) {
    case 'capsule': return new THREE.CapsuleGeometry(shape.radius, shape.halfHeight * 2, 4, 12);
    case 'box': return new THREE.BoxGeometry(shape.halfExtents[0] * 2, shape.halfExtents[1] * 2, shape.halfExtents[2] * 2);
    case 'sphere': return new THREE.SphereGeometry(shape.radius, 16, 12);
    case 'convexHull': {
      const b = new THREE.Box3();
      const v = new THREE.Vector3();
      for (let i = 0; i + 2 < shape.points.length; i += 3) b.expandByPoint(v.set(shape.points[i]!, shape.points[i + 1]!, shape.points[i + 2]!));
      const s = b.getSize(new THREE.Vector3());
      return new THREE.BoxGeometry(s.x, s.y, s.z).translate(...b.getCenter(new THREE.Vector3()).toArray());
    }
    default: return new THREE.BoxGeometry(0.1, 0.1, 0.1);
  }
}

export class RagdomDebugView implements RagdomView {
  readonly object = new THREE.Group();
  /** Show / hide each layer at any time. */
  showShapes: boolean;
  showJoints: boolean;
  showWounds: boolean;

  private readonly meshes: THREE.Mesh[] = [];
  private readonly materials: THREE.Material[] = [];
  private readonly axes: THREE.LineSegments;
  private readonly axisPos: Float32Array;
  private readonly woundMeshes: THREE.Mesh[] = [];
  private readonly woundGroup = new THREE.Group();
  private readonly axisLength: number;
  private readonly tmpA = new Float64Array(3);
  private readonly tmpB = new Float64Array(3);
  private disposed = false;

  constructor(readonly character: RagdomCharacter, options: DebugViewOptions = {}) {
    this.showShapes = options.shapes ?? true;
    this.showJoints = options.joints ?? true;
    this.showWounds = options.wounds ?? true;
    this.axisLength = options.axisLength ?? 0.07;
    this.object.name = 'ragdom-debug';
    const def = character.rig.def;
    for (const part of def.parts) {
      const side = part.name.endsWith('_l') ? 'l' : part.name.endsWith('_r') ? 'r' : 'c';
      const mat = new THREE.MeshBasicMaterial({ color: SIDE_COLOUR[side], transparent: true, opacity: options.wireframe ? 1 : 0.45, wireframe: options.wireframe ?? false, depthWrite: false });
      this.materials.push(mat);
      const mesh = new THREE.Mesh(shapeGeometry(part.shape), mat);
      mesh.frustumCulled = false;
      mesh.name = part.name;
      this.meshes.push(mesh);
      this.object.add(mesh);
    }
    // three axis lines per joint at most (twist, swing1, swing2); a hinge uses one
    const J = character.rig.jointCount;
    this.axisPos = new Float32Array(J * 3 * 2 * 3);
    const colours = new Float32Array(J * 3 * 2 * 3);
    for (let j = 0; j < J; j++) {
      const jd = def.parts[character.rig.jointChild[j]!]!.joint!;
      const cs = jd.type === 'hinge' ? [AXIS_HINGE] : [AXIS_TWIST, AXIS_SWING1, AXIS_SWING2];
      cs.forEach((c, k) => { for (let e = 0; e < 2; e++) c.toArray(colours, ((j * 3 + k) * 2 + e) * 3); });
    }
    const g = new THREE.BufferGeometry();
    const pos = new THREE.BufferAttribute(this.axisPos, 3);
    pos.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('position', pos);
    g.setAttribute('color', new THREE.BufferAttribute(colours, 3));
    this.axes = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false }));
    this.axes.frustumCulled = false;
    this.axes.renderOrder = 10;
    this.object.add(this.axes, this.woundGroup);
    options.parent?.add(this.object);
    character.addView(this);
  }

  update(frame: Float32Array): void {
    const rig = this.character.rig;
    const P = rig.partCount;
    for (let i = 0; i < P; i++) {
      const m = this.meshes[i]!, o = i * POSE_STRIDE;
      m.visible = this.showShapes;
      m.position.set(frame[o]!, frame[o + 1]!, frame[o + 2]!);
      m.quaternion.set(frame[o + 3]!, frame[o + 4]!, frame[o + 5]!, frame[o + 6]!);
    }
    this.axes.visible = this.showJoints;
    if (this.showJoints) this.updateAxes(frame);
    this.woundGroup.visible = this.showWounds;
    if (this.showWounds) this.updateWounds(frame);
  }

  private updateAxes(frame: Float32Array): void {
    const rig = this.character.rig, def = rig.def, a = this.tmpA, b = this.tmpB, L = this.axisLength;
    const out = this.axisPos;
    for (let j = 0; j < rig.jointCount; j++) {
      const c = rig.jointChild[j]!;
      const jd = def.parts[c]!.joint!;
      partRestToWorld(rig, frame, c, jd.anchor, a, POSE_STRIDE);
      for (let k = 0; k < 3; k++) {
        const o = (j * 3 + k) * 6;
        const d = jd.type === 'hinge' ? (k === 0 ? jd.axis : undefined) : k === 0 ? jd.twistAxis : k === 1 ? jd.swing1.axis : jd.swing2.axis;
        if (!d) { out.fill(0, o, o + 6); continue; }
        partRestDirToWorld(rig, frame, c, d, b, POSE_STRIDE);
        out[o] = a[0]!; out[o + 1] = a[1]!; out[o + 2] = a[2]!;
        out[o + 3] = a[0]! + b[0]! * L; out[o + 4] = a[1]! + b[1]! * L; out[o + 5] = a[2]! + b[2]! * L;
      }
    }
    (this.axes.geometry.attributes.position as THREE.BufferAttribute).needsUpdate = true;
  }

  private updateWounds(frame: Float32Array): void {
    const d = this.character.director;
    const wounds = d ? d.wounds : [];
    const rig = this.character.rig, p = this.tmpA;
    for (let i = 0; i < wounds.length; i++) {
      const w = wounds[i]!;
      let m = this.woundMeshes[i];
      if (!m) { m = new THREE.Mesh(WOUND_GEO, WOUND_MAT.bleeding); m.frustumCulled = false; this.woundMeshes.push(m); this.woundGroup.add(m); }
      partPointToWorld(rig, frame, w.partIndex, w.local, p, POSE_STRIDE);
      m.position.set(p[0]!, p[1]!, p[2]!);
      m.material = w.bandaged ? WOUND_MAT.bandaged : w.bleeding ? WOUND_MAT.bleeding : WOUND_MAT.stopped;
      m.visible = true;
    }
    for (let i = wounds.length; i < this.woundMeshes.length; i++) this.woundMeshes[i]!.visible = false;
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.character.removeView(this);
    this.object.removeFromParent();
    for (const m of this.meshes) m.geometry.dispose();
    for (const m of this.materials) m.dispose();
    this.axes.geometry.dispose();
    (this.axes.material as THREE.Material).dispose();
  }
}
