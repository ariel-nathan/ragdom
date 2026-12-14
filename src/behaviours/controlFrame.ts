/**
 * Control frames: allocation, neutral/rest initialisation and the layer blend.
 *
 * Blend rules (from the ControlFrame contract), bottom layer first, with
 * wp = layerWeight · poseWeight[j] and wt = layerWeight · toneWeight[j]:
 *   pose         = slerp(pose_below, pose_layer, wp)        (shortest arc)
 *   tone         = lerp(tone_below, tone_layer, wt)
 *   dampingRatio = lerp(ζ_below, ζ_layer, wt)
 *   toneScale    = toneScale_below   · lerp(1, toneScale_layer, layerWeight)
 *   torqueScale  = torqueScale_below · lerp(1, torqueScale_layer, layerWeight)
 * Decisions where the contract is silent:
 *   - Output weights compose like alpha "over": w_out = w_below + (1 − w_below)·w.
 *     The stack's base frame has weight 1, so the final frame always has weight 1.
 *   - Layer inputs are sanitised so one bad behaviour cannot poison the frame:
 *     weights are clamped to [0, 1] (NaN → 0); tone to [0, TONE_MAX]; damping
 *     ratio and scales to >= 0 (NaN → "no influence"); quaternions are
 *     renormalised (zero/NaN → identity).
 *   - Assists of the layer are appended after those of `below`, with vectors
 *     multiplied by layerWeight. A layer with weight 0 contributes no assists.
 */
import { TONE_MAX, type AssistBuffer, type ControlFrame } from './types.js';
import type { Vec3 } from '../core/types.js';
import { SLERP_NLERP_THRESHOLD } from './quat.js';

/** AssistBuffer that counts entries it had to drop because it was full. */
export interface CountingAssistBuffer extends AssistBuffer {
  readonly capacity: number;
  /** Entries dropped since the last `clear()` (including drops inherited through blending). */
  dropped: number;
}

class AssistBufferImpl implements CountingAssistBuffer {
  count = 0;
  dropped = 0;
  readonly capacity: number;
  readonly part: Int32Array;
  readonly kind: Uint8Array;
  readonly vector: Float32Array;
  readonly point: Float32Array;

  constructor(capacity: number) {
    this.capacity = capacity;
    this.part = new Int32Array(capacity);
    this.kind = new Uint8Array(capacity);
    this.vector = new Float32Array(capacity * 3);
    this.point = new Float32Array(capacity * 3);
  }

  addForce(part: number, force: Vec3, worldPoint?: Vec3): void {
    const i = this.count;
    if (i >= this.capacity) {
      this.dropped++;
      return;
    }
    this.part[i] = part;
    this.kind[i] = 0;
    this.vector[3 * i] = force[0];
    this.vector[3 * i + 1] = force[1];
    this.vector[3 * i + 2] = force[2];
    if (worldPoint) {
      this.point[3 * i] = worldPoint[0];
      this.point[3 * i + 1] = worldPoint[1];
      this.point[3 * i + 2] = worldPoint[2];
    } else {
      this.point[3 * i] = NaN;
      this.point[3 * i + 1] = NaN;
      this.point[3 * i + 2] = NaN;
    }
    this.count = i + 1;
  }

  addTorque(part: number, torque: Vec3): void {
    const i = this.count;
    if (i >= this.capacity) {
      this.dropped++;
      return;
    }
    this.part[i] = part;
    this.kind[i] = 1;
    this.vector[3 * i] = torque[0];
    this.vector[3 * i + 1] = torque[1];
    this.vector[3 * i + 2] = torque[2];
    this.point[3 * i] = NaN;
    this.point[3 * i + 1] = NaN;
    this.point[3 * i + 2] = NaN;
    this.count = i + 1;
  }

  clear(): void {
    this.count = 0;
    this.dropped = 0;
  }
}

/** Create an assist buffer holding up to `capacity` entries. */
export function createAssistBuffer(capacity = 32): CountingAssistBuffer {
  if (!Number.isInteger(capacity) || capacity < 0) throw new RangeError(`assist capacity must be a non-negative integer, got ${capacity}`);
  return new AssistBufferImpl(capacity);
}

/** Number of assist entries dropped by this buffer since its last clear (0 for foreign buffers). */
export function assistDroppedCount(buf: AssistBuffer): number {
  return (buf as Partial<CountingAssistBuffer>).dropped ?? 0;
}

function addDropped(buf: AssistBuffer, n: number): void {
  if (n > 0 && typeof (buf as Partial<CountingAssistBuffer>).dropped === 'number') (buf as CountingAssistBuffer).dropped += n;
}

/**
 * Create a frame for `jointCount` joints, initialised to "no influence"
 * (see `clearToNeutral`). The assist buffer holds `maxAssists` entries.
 */
export function createControlFrame(jointCount: number, maxAssists = 32): ControlFrame {
  if (!Number.isInteger(jointCount) || jointCount < 0) throw new RangeError(`jointCount must be a non-negative integer, got ${jointCount}`);
  const f: ControlFrame = {
    pose: new Float32Array(jointCount * 4),
    poseWeight: new Float32Array(jointCount),
    tone: new Float32Array(jointCount),
    toneWeight: new Float32Array(jointCount),
    toneScale: new Float32Array(jointCount),
    torqueScale: new Float32Array(jointCount),
    dampingRatio: new Float32Array(jointCount),
    assists: createAssistBuffer(maxAssists),
    minSubsteps: 0,
    minVelocityIterations: 0,
    frictionScale: new Float32Array(jointCount + 1),
    gravityScale: new Float32Array(jointCount),
  };
  clearToNeutral(f);
  return f;
}

/** Number of joints a frame was created for. */
export function frameJointCount(frame: ControlFrame): number {
  return frame.poseWeight.length;
}

/** "No influence": identity poses, weights 0, tone 1, scales 1, damping ratio 1, assists cleared. */
export function clearToNeutral(frame: ControlFrame): void {
  const J = frame.poseWeight.length;
  const pose = frame.pose;
  for (let j = 0; j < J; j++) {
    pose[4 * j] = 0;
    pose[4 * j + 1] = 0;
    pose[4 * j + 2] = 0;
    pose[4 * j + 3] = 1;
  }
  frame.poseWeight.fill(0);
  frame.tone.fill(1);
  frame.toneWeight.fill(0);
  frame.toneScale.fill(1);
  frame.torqueScale.fill(1);
  frame.dampingRatio.fill(1);
  frame.frictionScale?.fill(1);
  frame.gravityScale?.fill(1);
  frame.assists.clear();
  frame.minSubsteps = 0;
  frame.minVelocityIterations = 0;
}

/** The stack's base: rest pose with pose/tone weight 1, tone 1, scales 1, damping 1, no assists. */
export function setToRest(frame: ControlFrame): void {
  clearToNeutral(frame);
  frame.poseWeight.fill(1);
  frame.toneWeight.fill(1);
}

/** Copy every field of `src` into `dst` (same joint count). Assists beyond dst capacity are dropped and counted. */
export function copyFrame(src: ControlFrame, dst: ControlFrame): void {
  if (src === dst) return;
  checkSameSize(src, dst);
  dst.pose.set(src.pose);
  dst.poseWeight.set(src.poseWeight);
  dst.tone.set(src.tone);
  dst.toneWeight.set(src.toneWeight);
  dst.toneScale.set(src.toneScale);
  dst.torqueScale.set(src.torqueScale);
  dst.dampingRatio.set(src.dampingRatio);
  if (dst.frictionScale) {
    if (src.frictionScale && src.frictionScale.length === dst.frictionScale.length) dst.frictionScale.set(src.frictionScale);
    else dst.frictionScale.fill(1);
  }
  if (dst.gravityScale) {
    if (src.gravityScale && src.gravityScale.length === dst.gravityScale.length) dst.gravityScale.set(src.gravityScale);
    else dst.gravityScale.fill(1);
  }
  dst.assists.clear();
  appendAssists(src.assists, 1, dst.assists);
  dst.minSubsteps = src.minSubsteps ?? 0;
  dst.minVelocityIterations = src.minVelocityIterations ?? 0;
}

/**
 * Append every entry of `src` to `dst` with vectors multiplied by `scale`.
 * Entries that do not fit are dropped and counted on `dst`; drops already
 * recorded on `src` are carried over too.
 */
export function appendAssists(src: AssistBuffer, scale: number, dst: AssistBuffer): void {
  BLEND_SCRATCH[1] = scale;
  appendAssistsCore(src, dst);
}

function appendAssistsCore(src: AssistBuffer, dst: AssistBuffer): void {
  if (src === dst) throw new Error('appendAssists: src and dst must differ');
  const scale = BLEND_SCRATCH[1]!;
  const cap = dst.part.length;
  let n = dst.count;
  let dropped = assistDroppedCount(src);
  for (let i = 0; i < src.count; i++) {
    if (n >= cap) {
      dropped += src.count - i;
      break;
    }
    dst.part[n] = src.part[i]!;
    dst.kind[n] = src.kind[i]!;
    dst.vector[3 * n] = src.vector[3 * i]! * scale;
    dst.vector[3 * n + 1] = src.vector[3 * i + 1]! * scale;
    dst.vector[3 * n + 2] = src.vector[3 * i + 2]! * scale;
    dst.point[3 * n] = src.point[3 * i]!;
    dst.point[3 * n + 1] = src.point[3 * i + 1]!;
    dst.point[3 * n + 2] = src.point[3 * i + 2]!;
    n++;
  }
  dst.count = n;
  addDropped(dst, dropped);
}

function checkSameSize(a: ControlFrame, b: ControlFrame): void {
  if (a.poseWeight.length !== b.poseWeight.length) {
    throw new RangeError(`control frames have different joint counts (${a.poseWeight.length} vs ${b.poseWeight.length})`);
  }
}

/**
 * Numeric arguments of hot internal calls are passed through this scratch
 * array instead of as parameters: V8 boxes a double argument into a fresh
 * HeapNumber whenever the callee is not inlined, which would allocate on every
 * step. [0] = layer weight for blendCore, [1] = scale for appendAssistsCore.
 * Internal; single-threaded use only.
 */
export const BLEND_SCRATCH = new Float64Array(2);

/**
 * Blend `layer` over `below` with overall `layerWeight` into `out` (rules in
 * the file header). `out` may alias `below` (that is how the stack uses it);
 * it must not alias `layer`. Allocation-free.
 */
export function blendLayer(below: ControlFrame, layer: ControlFrame, layerWeight: number, out: ControlFrame): void {
  BLEND_SCRATCH[0] = layerWeight;
  blendCore(below, layer, out);
}

/** blendLayer with the layer weight taken from BLEND_SCRATCH[0]. Internal (used by the stack). */
export function blendCore(below: ControlFrame, layer: ControlFrame, out: ControlFrame): void {
  if (out === layer) throw new Error('blendLayer: out must not alias layer');
  checkSameSize(below, layer);
  checkSameSize(below, out);
  // Everything below is written inline (no calls taking doubles) so the loop never boxes numbers.
  const rawW = BLEND_SCRATCH[0]!;
  const lw = rawW > 0 ? (rawW < 1 ? rawW : 1) : 0;
  // Local numeric copy: a phi mixing a float with an imported binding would make
  // V8 box every non-integral tone value into a HeapNumber.
  const toneMax = +TONE_MAX;
  const J = below.poseWeight.length;
  const bp = below.pose, lp = layer.pose, op = out.pose;
  for (let j = 0; j < J; j++) {
    const o = 4 * j;
    // --- pose
    const rpw = layer.poseWeight[j]!;
    const wp = lw * (rpw > 0 ? (rpw < 1 ? rpw : 1) : 0);
    const bpw = below.poseWeight[j]!;
    if (wp > 0) {
      let ax = bp[o]!, ay = bp[o + 1]!, az = bp[o + 2]!, aw = bp[o + 3]!;
      let bx = lp[o]!, by = lp[o + 1]!, bz = lp[o + 2]!, bw = lp[o + 3]!;
      const la = Math.sqrt(ax * ax + ay * ay + az * az + aw * aw);
      if (la > 1e-12) { ax /= la; ay /= la; az /= la; aw /= la; } else { ax = 0; ay = 0; az = 0; aw = 1; }
      const lb = Math.sqrt(bx * bx + by * by + bz * bz + bw * bw);
      if (lb > 1e-12) { bx /= lb; by /= lb; bz /= lb; bw /= lb; } else { bx = 0; by = 0; bz = 0; bw = 1; }
      let x: number, y: number, z: number, w: number;
      if (wp >= 1) {
        x = bx; y = by; z = bz; w = bw;
      } else {
        let dot = ax * bx + ay * by + az * bz + aw * bw;
        if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; } // shortest arc
        let wa: number, wb: number;
        if (dot > SLERP_NLERP_THRESHOLD) {
          wa = 1 - wp;
          wb = wp;
        } else {
          const theta = Math.acos(dot);
          const sn = Math.sin(theta);
          wa = Math.sin((1 - wp) * theta) / sn;
          wb = Math.sin(wp * theta) / sn;
        }
        x = wa * ax + wb * bx; y = wa * ay + wb * by; z = wa * az + wb * bz; w = wa * aw + wb * bw;
        const l = Math.sqrt(x * x + y * y + z * z + w * w);
        if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
      }
      op[o] = x; op[o + 1] = y; op[o + 2] = z; op[o + 3] = w;
    } else if (out !== below) {
      op[o] = bp[o]!; op[o + 1] = bp[o + 1]!; op[o + 2] = bp[o + 2]!; op[o + 3] = bp[o + 3]!;
    }
    out.poseWeight[j] = bpw + (1 - bpw) * wp;

    // --- tone and damping (both use toneWeight)
    const rtw = layer.toneWeight[j]!;
    const wt = lw * (rtw > 0 ? (rtw < 1 ? rtw : 1) : 0);
    const bt = below.tone[j]!;
    const bz = below.dampingRatio[j]!;
    const btw = below.toneWeight[j]!;
    let lt = layer.tone[j]!;
    lt = lt >= 0 ? (lt <= toneMax ? lt : toneMax) : lt < 0 ? 0 : bt; // NaN → below
    let lz = layer.dampingRatio[j]!;
    lz = lz >= 0 ? lz : bz;
    out.tone[j] = bt + (lt - bt) * wt;
    out.dampingRatio[j] = bz + (lz - bz) * wt;
    out.toneWeight[j] = btw + (1 - btw) * wt;

    // --- multiplicative scales (layer weight only, per contract)
    let ls = layer.toneScale[j]!;
    ls = ls >= 0 ? ls : 1;
    let lq = layer.torqueScale[j]!;
    lq = lq >= 0 ? lq : 1;
    out.toneScale[j] = below.toneScale[j]! * (1 + (ls - 1) * lw);
    out.torqueScale[j] = below.torqueScale[j]! * (1 + (lq - 1) * lw);
  }

  // --- per-part friction scale (multiplicative, layer weight only, like toneScale); untouched when the layer has none
  const of = out.frictionScale, lf = layer.frictionScale, bf = below.frictionScale;
  if (of !== undefined) {
    const n = of.length;
    for (let p = 0; p < n; p++) {
      const b = bf !== undefined && p < bf.length ? bf[p]! : 1;
      let l = lf !== undefined && p < lf.length ? lf[p]! : 1;
      l = l >= 0 ? l : 1;
      of[p] = b * (1 + (l - 1) * lw);
    }
  }

  // --- per-joint gravity-compensation scale (multiplicative, layer weight only, like toneScale)
  const og = out.gravityScale, lg = layer.gravityScale, bg = below.gravityScale;
  if (og !== undefined) {
    const n = og.length;
    for (let j = 0; j < n; j++) {
      const b = bg !== undefined && j < bg.length ? bg[j]! : 1;
      let l = lg !== undefined && j < lg.length ? lg[j]! : 1;
      l = l >= 0 ? l : 1;
      og[j] = b * (1 + (l - 1) * lw);
    }
  }

  // --- substep / velocity-iteration requests: max over layers with weight > 0 (sanitised to a non-negative integer)
  const bs = below.minSubsteps ?? 0;
  let ms = lw > 0 ? (layer.minSubsteps ?? 0) : 0;
  ms = ms > 0 ? Math.ceil(ms) : 0; // NaN/negative → 0
  if (ms > 1e6) ms = 1e6;
  out.minSubsteps = ms > bs ? ms : bs;
  const bv = below.minVelocityIterations ?? 0;
  let mv = lw > 0 ? (layer.minVelocityIterations ?? 0) : 0;
  mv = mv > 0 ? Math.ceil(mv) : 0;
  if (mv > 1e6) mv = 1e6;
  out.minVelocityIterations = mv > bv ? mv : bv;

  // --- assists: below's entries, then the layer's scaled by layer weight
  if (out !== below) {
    out.assists.clear();
    BLEND_SCRATCH[1] = 1;
    appendAssistsCore(below.assists, out.assists);
  }
  if (lw > 0) {
    BLEND_SCRATCH[1] = lw;
    appendAssistsCore(layer.assists, out.assists);
  }
}
