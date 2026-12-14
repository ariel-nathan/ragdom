/**
 * Rest ease (passive straightening): a pose with every joint moved off its limits by a margin. Used by the fall's REST hold
 * (restEase): a limb left at a limit (a knee folded fully under the body, an arm pinned at the end of its range) eases out to
 * the margin instead of being held there.
 *
 * Hinges (knee, elbow) ease only off the FLEXION stop: the extension stop is the joint's natural straight position (a straight
 * knee or elbow is not strained). Swing-twist joints use the physics limit model of poseKernels.clampSTInto (centred swing
 * frame, ellipse or pyramid, twist about the segment axis) with every half range and both twist limits pulled in by the margin
 * (at most a quarter of the range). Clavicles are left as they are (ranges of a few degrees: the rest pose sits at them).
 * Allocation-free.
 */
import type { RigInfo } from '../../../rig/types.js';
import { writeJointDofs } from '../../anatomy.js';
import { KIND_HINGE, rigCache, type RigCache } from '../../rigCache.js';

/** As poseKernels' LIMIT_TOL (rad): a pose within this of an eased limit is left alone (float32 poses sit a hair past a
 *  clamped limit; margin 0 is then the identity). */
const TOL = 1e-6;

/** Per-joint ease mode: 0 none, 1 hinge eased off its upper raw limit, -1 hinge off its lower raw limit, 2 swing-twist. */
export function easeModes(rig: RigInfo): Int8Array {
  const c = rigCache(rig), J = rig.jointCount, m = new Int8Array(J);
  const pose = new Float32Array(4 * J), one = new Float64Array(3);
  for (let j = 0; j < J; j++) {
    if (rig.jointNames[j]!.startsWith('clavicle')) continue;
    if (c.kind[j] === KIND_HINGE) {
      // which raw side is flexion: write flexion +0.5 rad and read the raw hinge angle back
      one[0] = 0.5;
      writeJointDofs(rig, pose, j, one, false);
      const o = 4 * j, b = 3 * j;
      const p = pose[o]! * c.axis[b]! + pose[o + 1]! * c.axis[b + 1]! + pose[o + 2]! * c.axis[b + 2]!;
      m[j] = 2 * Math.atan2(p, pose[o + 3]!) > 0 ? 1 : -1;
    } else m[j] = 2;
  }
  return m;
}

/** dst = src with every joint of mode != 0 moved off its limits by `margin` (rad; at most a quarter of each range); moved[j] = 1
 *  for the joints that changed, 0 otherwise. */
export function easePose(rig: RigInfo, modes: Int8Array, margin: number, src: Float32Array, dst: Float32Array, moved: Uint8Array): void {
  const c = rigCache(rig), J = rig.jointCount;
  for (let j = 0; j < J; j++) {
    const o = 4 * j;
    dst[o] = src[o]!; dst[o + 1] = src[o + 1]!; dst[o + 2] = src[o + 2]!; dst[o + 3] = src[o + 3]!;
    moved[j] = 0;
    const md = modes[j]!;
    if (md === 0) continue;
    if (md !== 2) easeHinge(c, j, md, margin, dst, o);
    else easeST(c, j, margin, dst, o);
    if (dst[o] !== src[o] || dst[o + 1] !== src[o + 1] || dst[o + 2] !== src[o + 2] || dst[o + 3] !== src[o + 3]) moved[j] = 1;
  }
}

function easeHinge(c: RigCache, j: number, md: number, margin: number, q: Float32Array, o: number): void {
  const b = 3 * j;
  const ax = c.axis[b]!, ay = c.axis[b + 1]!, az = c.axis[b + 2]!;
  const l = Math.sqrt(q[o]! * q[o]! + q[o + 1]! * q[o + 1]! + q[o + 2]! * q[o + 2]! + q[o + 3]! * q[o + 3]!) || 1;
  const p = (q[o]! * ax + q[o + 1]! * ay + q[o + 2]! * az) / l;
  let a = 2 * Math.atan2(p, q[o + 3]! / l);
  if (a > Math.PI) a -= 2 * Math.PI; else if (a <= -Math.PI) a += 2 * Math.PI;
  const lo = c.lim[6 * j]!, hi = c.lim[6 * j + 1]!;
  const m = Math.min(margin, (hi - lo) / 4);
  if (md > 0) { if (a > hi - m + TOL) a = hi - m; else return; }
  else { if (a < lo + m - TOL) a = lo + m; else return; }
  const s = Math.sin(a / 2);
  q[o] = ax * s; q[o + 1] = ay * s; q[o + 2] = az * s; q[o + 3] = Math.cos(a / 2);
}

/** As poseKernels.clampSTInto with every limit pulled in by the margin (the same frames and decomposition). */
function easeST(c: RigCache, j: number, margin: number, q: Float32Array, o: number): void {
  const b = 4 * j;
  const cs1 = c.cs1, cs2 = c.cs2;
  let dx = q[o]!, dy = q[o + 1]!, dz = q[o + 2]!, dw = q[o + 3]!;
  const dl = Math.sqrt(dx * dx + dy * dy + dz * dz + dw * dw) || 1;
  dx /= dl; dy /= dl; dz /= dl; dw /= dl;
  // a = CS1⁻¹ · D
  const c1x = -cs1[b]!, c1y = -cs1[b + 1]!, c1z = -cs1[b + 2]!, c1w = cs1[b + 3]!;
  const ax = c1w * dx + c1x * dw + c1y * dz - c1z * dy;
  const ay = c1w * dy - c1x * dz + c1y * dw + c1z * dx;
  const az = c1w * dz + c1x * dy - c1y * dx + c1z * dw;
  const aw = c1w * dw - c1x * dx - c1y * dy - c1z * dz;
  // qc = a · CS2
  const ex = cs2[b]!, ey = cs2[b + 1]!, ez = cs2[b + 2]!, ew = cs2[b + 3]!;
  const qx = aw * ex + ax * ew + ay * ez - az * ey;
  const qy = aw * ey - ax * ez + ay * ew + az * ex;
  const qz = aw * ez + ax * ey - ay * ex + az * ew;
  const qw = aw * ew - ax * ex - ay * ey - az * ez;
  let tx = qx, tw = qw;
  const tl = Math.sqrt(tx * tx + tw * tw);
  if (tl > 1e-12) { tx /= tl; tw /= tl; } else { tx = 0; tw = 1; }
  let sx = qx * tw - qw * tx;
  let sy = qy * tw - qz * tx;
  let sz = qy * tx + qz * tw;
  let sw = qw * tw + qx * tx;
  if (sw < 0) { sx = -sx; sy = -sy; sz = -sz; sw = -sw; tx = -tx; tw = -tw; }
  let changed = false;
  // twist, limits pulled in
  let ta = 2 * Math.atan2(tx, tw);
  if (ta > Math.PI) ta -= 2 * Math.PI; else if (ta <= -Math.PI) ta += 2 * Math.PI;
  const tlo = c.lim[6 * j + 4]!, thi = c.lim[6 * j + 5]!;
  const mt = Math.min(margin, (thi - tlo) / 4);
  const tc = ta < tlo + mt - TOL ? tlo + mt : ta > thi - mt + TOL ? thi - mt : ta;
  if (thi > tlo && tc !== ta) { tx = Math.sin(tc / 2); tw = Math.cos(tc / 2); changed = true; }
  // swing, half ranges pulled in (at most to half)
  const hP0 = c.halfP[j]!, hN0 = c.halfN[j]!;
  const hP = hP0 - Math.min(margin, hP0 / 2), hN = hN0 - Math.min(margin, hN0 / 2);
  if (c.cone[j] === 1) {
    const ky = Math.sin(hP / 2), kz = Math.sin(hN / 2);
    if (ky > 1e-6 && kz > 1e-6) {
      const e = (sy / ky) ** 2 + (sz / kz) ** 2;
      if (e > 1 + TOL) {
        const k = 1 / Math.sqrt(e);
        sy *= k; sz *= k; sx = 0;
        sw = Math.sqrt(Math.max(0, 1 - sy * sy - sz * sz));
        changed = true;
      }
    }
  } else {
    const ty = Math.tan(hP / 2), tz = Math.tan(hN / 2);
    let sc = false;
    if (hP > 1e-6 && Math.abs(2 * Math.atan2(sy, sw)) > hP + TOL) { if (sw < 1e-9) sw = 1e-9; sy = (sy < 0 ? -ty : ty) * sw; sc = true; }
    if (hN > 1e-6 && Math.abs(2 * Math.atan2(sz, sw)) > hN + TOL) { if (sw < 1e-9) sw = 1e-9; sz = (sz < 0 ? -tz : tz) * sw; sc = true; }
    if (sc) {
      sx = 0;
      const l = Math.sqrt(sy * sy + sz * sz + sw * sw);
      sy /= l; sz /= l; sw /= l;
      changed = true;
    }
  }
  if (!changed) return;
  // qc' = swing · twist; D' = CS1 · qc' · CS2⁻¹
  const nx = sw * tx + sx * tw;
  const ny = sy * tw + sz * tx;
  const nz = sz * tw - sy * tx;
  const nw = sw * tw - sx * tx;
  const fx = cs1[b]!, fy = cs1[b + 1]!, fz = cs1[b + 2]!, fw = cs1[b + 3]!;
  const gx = fw * nx + fx * nw + fy * nz - fz * ny;
  const gy = fw * ny - fx * nz + fy * nw + fz * nx;
  const gz = fw * nz + fx * ny - fy * nx + fz * nw;
  const gw = fw * nw - fx * nx - fy * ny - fz * nz;
  const ix = -ex, iy = -ey, iz = -ez, iw = ew;
  let rx = gw * ix + gx * iw + gy * iz - gz * iy;
  let ry = gw * iy - gx * iz + gy * iw + gz * ix;
  let rz = gw * iz + gx * iy - gy * ix + gz * iw;
  let rw = gw * iw - gx * ix - gy * iy - gz * iz;
  const rl = Math.sqrt(rx * rx + ry * ry + rz * rz + rw * rw) || 1;
  rx /= rl; ry /= rl; rz /= rl; rw /= rl;
  q[o] = rx; q[o + 1] = ry; q[o + 2] = rz; q[o + 3] = rw;
}
