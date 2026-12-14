/**
 * Physics rig -> visual skeleton. Engine-agnostic, allocation-free per frame.
 *
 * DESIGN
 *
 * 1. Rest-pose alignment. The mesh is bound in its own pose (T-pose, A-pose, or our rig's rest pose). At build time
 *    the skeleton is posed into the PHYSICS REST POSE (standing, arms hanging, palms to the thighs, facing +Z): top
 *    down, every driven bone is turned by the shortest arc that takes its mesh direction (bone head -> head of the
 *    bone driven by the next part down the chain) onto the rig's segment direction (joint anchor -> next joint
 *    anchor). Shortest arc keeps the roll a T-pose implies: a T-pose arm turned down about the forward axis ends
 *    palm-in, as the rig's rest. Bone local axis conventions never matter: everything is done with world deltas.
 *
 * 2. Proportions: STRETCH-AND-REBIND, not runtime bone scaling and not moving joints at runtime. Each driven bone is
 *    stretched along its own length (girth unchanged) so its head lands on the physics joint anchor and its length
 *    equals the rig segment; the bind-pose vertices are baked once into that fitted shape (v' = head + S (dR (v -
 *    bindHead)), blended by the skin weights) and the fitted pose becomes the new bind pose. At runtime every bone is
 *    rigid: no scale in the matrices, nothing propagates down a hierarchy, and the joints sit exactly on the physics
 *    joints, so the visible limb pivots where the simulated one pivots. Translating joints at runtime instead would
 *    tear the skin at every joint (LBS only rotates/translates vertices with their bone); runtime per-bone scale
 *    would distort children and break attachments. Rebuilding the physics rig to fit a mesh is out of scope.
 *
 * 3. Runtime. For a bone driven by part p, world = D_p * Fit_b with D_p = P_p(t) * P_p(rest)^-1 (the part's motion
 *    from rest), so its skinning matrix is simply D_p. Blend bones (middle spine, twist) take a slerp of two parts'
 *    rotation deltas and ride on their parent bone. Follow bones (fingers, toes, end bones) keep their fitted local
 *    transform under their parent: a relaxed hold.
 */
import type { RigDefinition } from '../rig/types.js';
import { autoDrives } from './humanoidMap.js';
import {
  m4Compose, m4Decompose, m4InvertRigid, m4Mul, m4Point, qFromUnitVectors, qMul, qMulConj, qRot, qSlerp,
} from './math.js';
import type { BindSkeleton, BoneDrive, FitOptions, SkeletonFitInfo } from './types.js';

const POSE_STRIDE = 7;
const KIND_CODE = { part: 0, blend: 1, follow: 2 } as const;

/** Main child of a part along its chain: the child whose anchor is nearest its own anchor horizontally. */
function mainChildren(rig: RigDefinition, anchors: Float64Array): Int32Array {
  const n = rig.parts.length;
  const out = new Int32Array(n).fill(-1);
  const index = new Map(rig.parts.map((p, i) => [p.name, i]));
  const best = new Float64Array(n).fill(Infinity);
  rig.parts.forEach((p, c) => {
    if (p.parent === null) return;
    const pi = index.get(p.parent)!;
    const d = Math.hypot(anchors[c * 3]! - anchors[pi * 3]!, anchors[c * 3 + 2]! - anchors[pi * 3 + 2]!);
    if (d < best[pi]! - 1e-9) { best[pi] = d; out[pi] = c; }
  });
  return out;
}

export class SkeletonFit implements SkeletonFitInfo {
  readonly boneCount: number;
  readonly bonePart: Int32Array;
  readonly boneDriveKind: BoneDrive['kind'][];
  readonly boneStretch: Float64Array;
  readonly globalScale: number;
  readonly turned: boolean;
  readonly partBone: Int32Array;
  readonly partCount: number;
  /** Parents-first bone order. */
  readonly order: Int32Array;
  readonly parents: Int32Array;
  /** Fitted (rig-rest) bone world matrices, rigid, 16 per bone. The new bind pose. */
  readonly fitWorld: Float64Array;
  /** Inverse of fitWorld (the bind inverse to give the renderer). */
  readonly fitInverse: Float64Array;
  /** Per frame: bone world matrices and skinning matrices (world * fitInverse), 16 per bone. */
  readonly boneWorld: Float32Array;
  readonly skin: Float32Array;

  private readonly kind: Uint8Array;
  private readonly blendA: Int32Array;
  private readonly blendB: Int32Array;
  private readonly blendT: Float64Array;
  /** Bake: v' = head + S (dq (G v - bindHead)). */
  private readonly bakeHead: Float64Array;
  private readonly bakeBindHead: Float64Array;
  private readonly bakeQ: Float64Array;
  private readonly bakeS: Float64Array; // 9 per bone, row-major 3x3
  private readonly g: Float64Array; // global 4x4 (scale + optional turn)
  /** Fit-local transform under the parent bone (for follow / blend positions). */
  private readonly local: Float64Array;
  private readonly restPos: Float64Array;
  private readonly restRot: Float64Array;
  // per-frame scratch
  private readonly dq: Float64Array;
  private readonly dx: Float64Array;
  private readonly ok: Uint8Array;
  private readonly w64: Float64Array;
  private readonly t16 = new Float64Array(16);
  private readonly t4 = new Float64Array(4);
  private readonly t3 = new Float64Array(3);

  constructor(readonly rig: RigDefinition, bind: BindSkeleton, opts: FitOptions = {}) {
    const n = bind.names.length;
    this.boneCount = n;
    this.partCount = rig.parts.length;
    const P = this.partCount;
    const partIndex = new Map(rig.parts.map((p, i) => [p.name, i]));
    const drives = opts.drives ?? autoDrives(bind.names, bind.parents, rig);
    const stretchOn = (opts.proportions ?? 'stretch') === 'stretch';

    // --- rig rest data ---
    this.restPos = new Float64Array(P * 3);
    this.restRot = new Float64Array(P * 4);
    const anchors = new Float64Array(P * 3);
    const ends = new Float64Array(P * 3); // synthetic segment end for parts with no main child
    rig.parts.forEach((p, i) => {
      this.restPos.set(p.position, i * 3);
      this.restRot.set(p.rotation, i * 4);
      const a = p.joint ? p.joint.anchor : p.position;
      anchors.set(a, i * 3);
      for (let k = 0; k < 3; k++) ends[i * 3 + k] = 2 * p.position[k]! - a[k]!; // anchor reflected through the COM
    });
    const mainChild = mainChildren(rig, anchors);

    // --- parents-first order ---
    this.parents = Int32Array.from(bind.parents as ArrayLike<number>);
    const order: number[] = [];
    const placed = new Uint8Array(n);
    const place = (i: number): void => {
      if (placed[i]) return;
      const p = this.parents[i]!;
      if (p >= 0) place(p);
      placed[i] = 1; order.push(i);
    };
    for (let i = 0; i < n; i++) place(i);
    this.order = Int32Array.from(order);

    // --- drives ---
    this.kind = new Uint8Array(n);
    this.bonePart = new Int32Array(n).fill(-1);
    this.blendA = new Int32Array(n).fill(-1);
    this.blendB = new Int32Array(n).fill(-1);
    this.blendT = new Float64Array(n);
    this.boneDriveKind = [];
    for (let i = 0; i < n; i++) {
      const d = drives.get(bind.names[i]!) ?? { kind: 'follow' as const };
      let kind: BoneDrive['kind'] = d.kind;
      if (d.kind === 'part') {
        const pi = partIndex.get(d.part);
        if (pi === undefined) kind = 'follow'; else this.bonePart[i] = pi;
      } else if (d.kind === 'blend') {
        const a = partIndex.get(d.a), b = partIndex.get(d.b);
        if (a === undefined || b === undefined) kind = 'follow';
        else { this.blendA[i] = a; this.blendB[i] = b; this.blendT[i] = d.t; }
      }
      this.kind[i] = KIND_CODE[kind];
      this.boneDriveKind.push(kind);
    }
    this.partBone = new Int32Array(P).fill(-1);
    for (const i of this.order) { const p = this.bonePart[i]!; if (p >= 0 && this.partBone[p]! < 0) this.partBone[p] = i; }

    // --- bind pose -> rigid (pos, quat) + global scale / turn ---
    const bindPos = new Float64Array(n * 3);
    const bindRot = new Float64Array(n * 4);
    for (let i = 0; i < n; i++) m4Decompose(bind.bindWorld as ArrayLike<number> as number[], i * 16, bindPos, i * 3, bindRot, i * 4);
    const avgY = (parts: string[], src: Float64Array, fromBones: boolean): number => {
      let s = 0, c = 0;
      for (const name of parts) {
        const pi = partIndex.get(name);
        if (pi === undefined) continue;
        if (fromBones) { const b = this.partBone[pi]!; if (b < 0) continue; s += src[b * 3 + 1]!; } else s += src[pi * 3 + 1]!;
        c++;
      }
      return c ? s / c : NaN;
    };
    const meshHip = avgY(['thigh_l', 'thigh_r'], bindPos, true);
    const rigHip = avgY(['thigh_l', 'thigh_r'], anchors, false);
    const minBoneY = Math.min(...Array.from({ length: n }, (_, i) => bindPos[i * 3 + 1]!));
    // Hip height above the lowest bone (feet), so a model not standing at y = 0 still scales right.
    const scale = Number.isFinite(meshHip) && meshHip - Math.min(0, minBoneY) > 1e-6 ? rigHip / (meshHip - Math.min(0, minBoneY)) : 1;
    // Facing: the left thigh must be at +X.
    const tl = this.partBone[partIndex.get('thigh_l') ?? -1] ?? -1, tr = this.partBone[partIndex.get('thigh_r') ?? -1] ?? -1;
    const turned = tl >= 0 && tr >= 0 && bindPos[tl * 3]! < bindPos[tr * 3]!;
    this.globalScale = scale;
    this.turned = turned;
    const g = new Float64Array(16);
    const sx = turned ? -scale : scale;
    g[0] = sx; g[5] = scale; g[10] = sx; g[15] = 1;
    if (Math.min(0, minBoneY) < 0) g[13] = -Math.min(0, minBoneY) * scale;
    this.g = g;
    const turnQ = new Float64Array([0, turned ? 1 : 0, 0, turned ? 0 : 1]);
    for (let i = 0; i < n; i++) {
      m4Point(g, 0, bindPos, i * 3, bindPos, i * 3);
      qMul(turnQ, 0, bindRot, i * 4, bindRot, i * 4);
    }

    // --- fit, top down ---
    const delta = new Float64Array(n * 4);
    const head = new Float64Array(n * 3);
    const S = new Float64Array(n * 9);
    this.boneStretch = new Float64Array(n).fill(1);
    const firstOfPart = new Uint8Array(n);
    for (let p = 0; p < P; p++) if (this.partBone[p]! >= 0) firstOfPart[this.partBone[p]!] = 1;
    const tmp = new Float64Array(3), dm = new Float64Array(3), dr = new Float64Array(3), a = new Float64Array(4);
    const setI = (o: number): void => { S.fill(0, o, o + 9); S[o] = 1; S[o + 4] = 1; S[o + 8] = 1; };
    const applyS = (o: number, v: Float64Array): void => {
      const x = v[0]!, y = v[1]!, z = v[2]!;
      v[0] = S[o]! * x + S[o + 1]! * y + S[o + 2]! * z;
      v[1] = S[o + 3]! * x + S[o + 4]! * y + S[o + 5]! * z;
      v[2] = S[o + 6]! * x + S[o + 7]! * y + S[o + 8]! * z;
    };
    /** First descendant (breadth first) of bone b satisfying pred. */
    const children: number[][] = Array.from({ length: n }, () => []);
    for (let i = 0; i < n; i++) if (this.parents[i]! >= 0) children[this.parents[i]!]!.push(i);
    const findDesc = (b: number, pred: (i: number) => boolean): number => {
      const q = [...children[b]!];
      while (q.length) { const i = q.shift()!; if (pred(i)) return i; q.push(...children[i]!); }
      return -1;
    };
    const rootFix = new Float64Array(3);
    for (const b of this.order) {
      const p = this.parents[b]!;
      // provisional head and delta from the parent
      if (p >= 0) {
        for (let k = 0; k < 3; k++) tmp[k] = bindPos[b * 3 + k]! - bindPos[p * 3 + k]!;
        qRot(delta, p * 4, tmp, 0, tmp, 0);
        applyS(p * 9, tmp);
        for (let k = 0; k < 3; k++) head[b * 3 + k] = head[p * 3 + k]! + tmp[k]!;
        delta.set(delta.subarray(p * 4, p * 4 + 4), b * 4);
        S.set(S.subarray(p * 9, p * 9 + 9), b * 9); // follow / blend bones carry the parent's stretch
      } else {
        head.set(bindPos.subarray(b * 3, b * 3 + 3), b * 3);
        delta.set([0, 0, 0, 1], b * 4);
        setI(b * 9);
      }
      const part = this.bonePart[b]!;
      if (this.kind[b] !== KIND_CODE.part || !firstOfPart[b]) continue;
      setI(b * 9);
      const def = rig.parts[part]!;
      if (def.joint) {
        if (stretchOn) head.set(anchors.subarray(part * 3, part * 3 + 3), b * 3);
      } else {
        // Root: keep the mesh's own offset from the hips joints, placed on the rig's hip joints.
        let c = 0; rootFix.fill(0);
        for (let q = 0; q < P; q++) {
          if (rig.parts[q]!.parent !== def.name || !/^thigh/.test(rig.parts[q]!.name)) continue;
          const cb = this.partBone[q]!;
          if (cb < 0) continue;
          for (let k = 0; k < 3; k++) rootFix[k]! += anchors[q * 3 + k]! - bindPos[cb * 3 + k]!;
          c++;
        }
        if (c > 0) for (let k = 0; k < 3; k++) head[b * 3 + k] = bindPos[b * 3 + k]! + rootFix[k]! / c;
      }
      // aim
      const mc = mainChild[part]!;
      let tail = -1; let rigTail: Float64Array | undefined; let stretchable = false;
      if (mc >= 0) {
        tail = findDesc(b, (i) => this.bonePart[i] === mc);
        if (tail >= 0) { rigTail = anchors.subarray(mc * 3, mc * 3 + 3); stretchable = true; }
      }
      if (tail < 0) {
        // No simulated child: aim at the chain's own end (middle finger / toe / head top), align only.
        tail = findDesc(b, (i) => /middle|toe|ball|headtop|end/i.test(bind.names[i]!));
        if (tail < 0 && children[b]!.length === 1) tail = children[b]![0]!;
        rigTail = ends.subarray(part * 3, part * 3 + 3);
      }
      if (tail < 0 || !rigTail) continue;
      for (let k = 0; k < 3; k++) dm[k] = bindPos[tail * 3 + k]! - bindPos[b * 3 + k]!;
      const meshLen = Math.hypot(dm[0]!, dm[1]!, dm[2]!);
      if (meshLen < 1e-6) continue;
      qRot(delta, b * 4, dm, 0, dm, 0);
      // the rig's segment direction (anchor to anchor), whatever the proportions mode
      for (let k = 0; k < 3; k++) { dm[k]! /= meshLen; dr[k] = rigTail[k]! - (def.joint ? anchors[part * 3 + k]! : head[b * 3 + k]!); }
      const rigLen = Math.hypot(dr[0]!, dr[1]!, dr[2]!);
      if (rigLen < 1e-6) continue;
      for (let k = 0; k < 3; k++) dr[k]! /= rigLen;
      qFromUnitVectors(dm, 0, dr, 0, a, 0);
      qMul(a, 0, delta, b * 4, delta, b * 4);
      if (stretchOn && stretchable) {
        const s = rigLen / meshLen;
        this.boneStretch[b] = s;
        for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) S[b * 9 + r * 3 + c] = (r === c ? 1 : 0) + (s - 1) * dr[r]! * dr[c]!;
      }
    }

    // --- fit matrices ---
    this.fitWorld = new Float64Array(n * 16);
    this.fitInverse = new Float64Array(n * 16);
    const fitRot = new Float64Array(4);
    for (let b = 0; b < n; b++) {
      qMul(delta, b * 4, bindRot, b * 4, fitRot, 0);
      m4Compose(head, b * 3, fitRot, 0, this.fitWorld, b * 16);
      m4InvertRigid(this.fitWorld, b * 16, this.fitInverse, b * 16);
    }
    this.local = new Float64Array(n * 16);
    for (let b = 0; b < n; b++) {
      const p = this.parents[b]!;
      if (p >= 0) m4Mul(this.fitInverse, p * 16, this.fitWorld, b * 16, this.local, b * 16);
      else this.local.set(this.fitWorld.subarray(b * 16, b * 16 + 16), b * 16);
    }
    this.bakeHead = head;
    this.bakeBindHead = bindPos;
    this.bakeQ = delta;
    this.bakeS = S;

    this.boneWorld = new Float32Array(n * 16);
    this.skin = new Float32Array(n * 16);
    this.w64 = new Float64Array(n * 16);
    this.dq = new Float64Array(P * 4);
    this.dx = new Float64Array(P * 3);
    this.ok = new Uint8Array(P);
    this.update(null, null); // rest
  }

  /**
   * Bake bind-pose vertices (world bind space, i.e. after the mesh's bind matrix) into the fitted rig-rest shape.
   * `influences` bones per vertex (4 for glTF). Normals (optional) are turned by the blended rotation.
   */
  bake(positions: ArrayLike<number>, skinIndex: ArrayLike<number>, skinWeight: ArrayLike<number>, influences = 4, normals?: ArrayLike<number>): { positions: Float32Array; normals?: Float32Array } {
    const count = positions.length / 3;
    const outP = new Float32Array(count * 3);
    const outN = normals ? new Float32Array(count * 3) : undefined;
    const v = new Float64Array(3), t = new Float64Array(3), nv = new Float64Array(3), acc = new Float64Array(3), accN = new Float64Array(3);
    for (let i = 0; i < count; i++) {
      v[0] = positions[i * 3]!; v[1] = positions[i * 3 + 1]!; v[2] = positions[i * 3 + 2]!;
      m4Point(this.g, 0, v, 0, v, 0);
      acc.fill(0); accN.fill(0);
      let wsum = 0;
      for (let k = 0; k < influences; k++) {
        const w = skinWeight[i * influences + k]!;
        if (w <= 0) continue;
        const b = skinIndex[i * influences + k]!;
        for (let c = 0; c < 3; c++) t[c] = v[c]! - this.bakeBindHead[b * 3 + c]!;
        qRot(this.bakeQ, b * 4, t, 0, t, 0);
        const so = b * 9, S = this.bakeS;
        const x = t[0]!, y = t[1]!, z = t[2]!;
        acc[0]! += w * (this.bakeHead[b * 3]! + S[so]! * x + S[so + 1]! * y + S[so + 2]! * z);
        acc[1]! += w * (this.bakeHead[b * 3 + 1]! + S[so + 3]! * x + S[so + 4]! * y + S[so + 5]! * z);
        acc[2]! += w * (this.bakeHead[b * 3 + 2]! + S[so + 6]! * x + S[so + 7]! * y + S[so + 8]! * z);
        if (normals) {
          nv[0] = normals[i * 3]!; nv[1] = normals[i * 3 + 1]!; nv[2] = normals[i * 3 + 2]!;
          if (this.turned) { nv[0] = -nv[0]!; nv[2] = -nv[2]!; }
          qRot(this.bakeQ, b * 4, nv, 0, nv, 0);
          accN[0]! += w * nv[0]!; accN[1]! += w * nv[1]!; accN[2]! += w * nv[2]!;
        }
        wsum += w;
      }
      if (wsum <= 0) { acc.set(v); wsum = 1; }
      outP[i * 3] = acc[0]! / wsum; outP[i * 3 + 1] = acc[1]! / wsum; outP[i * 3 + 2] = acc[2]! / wsum;
      if (outN) {
        const l = Math.hypot(accN[0]!, accN[1]!, accN[2]!) || 1;
        outN[i * 3] = accN[0]! / l; outN[i * 3 + 1] = accN[1]! / l; outN[i * 3 + 2] = accN[2]! / l;
      }
    }
    return outN ? { positions: outP, normals: outN } : { positions: outP };
  }

  /**
   * Pose from a frame of body transforms (POSE_STRIDE floats per body: px py pz qx qy qz qw). `bodyOfPart[p]` is
   * the frame index of rig part p (or -1: held at rest). Pass nulls for the rest pose. No allocation.
   */
  update(frame: ArrayLike<number> | null, bodyOfPart: ArrayLike<number> | null): void {
    const P = this.partCount;
    const dq = this.dq, dx = this.dx, t3 = this.t3;
    for (let p = 0; p < P; p++) {
      const bi = bodyOfPart ? bodyOfPart[p]! : -1;
      const o = bi * POSE_STRIDE;
      if (!frame || bi < 0 || frame[o]! !== frame[o]!) { dq[p * 4] = 0; dq[p * 4 + 1] = 0; dq[p * 4 + 2] = 0; dq[p * 4 + 3] = 1; dx[p * 3] = 0; dx[p * 3 + 1] = 0; dx[p * 3 + 2] = 0; this.ok[p] = 0; continue; }
      this.ok[p] = 1;
      // D = P(t) * P(rest)^-1: q = qt * conj(qr), x = xt - q * xr
      qMulConj(frame as number[], o + 3, this.restRot, p * 4, dq, p * 4);
      qRot(dq, p * 4, this.restPos, p * 3, t3, 0);
      dx[p * 3] = frame[o]! - t3[0]!; dx[p * 3 + 1] = frame[o + 1]! - t3[1]!; dx[p * 3 + 2] = frame[o + 2]! - t3[2]!;
    }
    const W = this.w64, m = this.t16, q = this.t4;
    for (let k = 0; k < this.order.length; k++) {
      const b = this.order[k]!;
      const bo = b * 16;
      const par = this.parents[b]!;
      const kind = this.kind[b]!;
      if (kind === KIND_CODE.part) {
        const p = this.bonePart[b]!;
        m4Compose(dx, p * 3, dq, p * 4, m, 0);
        m4Mul(m, 0, this.fitWorld, bo, W, bo);
      } else if (kind === KIND_CODE.blend) {
        qSlerp(dq, this.blendA[b]! * 4, dq, this.blendB[b]! * 4, this.blendT[b]!, q, 0);
        // position on the parent; rotation = blended delta * fit rotation
        if (par >= 0) m4Mul(W, par * 16, this.local, bo, m, 0); else m.set(this.fitWorld.subarray(bo, bo + 16));
        t3[0] = m[12]!; t3[1] = m[13]!; t3[2] = m[14]!;
        // rotation part: R(q) * R(fit)
        m4Compose(t3, 0, q, 0, W, bo);
        W[bo + 12] = 0; W[bo + 13] = 0; W[bo + 14] = 0;
        m4Mul(W, bo, this.fitWorld, bo, m, 0);
        m[12] = t3[0]!; m[13] = t3[1]!; m[14] = t3[2]!;
        W.set(m, bo);
      } else if (par >= 0) {
        m4Mul(W, par * 16, this.local, bo, W, bo);
      } else {
        W.set(this.fitWorld.subarray(bo, bo + 16), bo);
      }
    }
    const skin = this.skin, bw = this.boneWorld;
    for (let b = 0; b < this.boneCount; b++) {
      const bo = b * 16;
      m4Mul(W, bo, this.fitInverse, bo, m, 0);
      for (let i = 0; i < 16; i++) { skin[bo + i] = m[i]!; bw[bo + i] = W[bo + i]!; }
    }
  }
}
