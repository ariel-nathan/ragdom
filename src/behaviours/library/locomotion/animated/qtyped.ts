/**
 * Monomorphic quaternion slerp for the clip sampler and the clip gait (inputs unit quaternions, xyzw). The generic
 * quat.ts slerpInto is called with many array types across the code base; there its element loads go megamorphic and box
 * doubles (measured ~300 B per clip sample). One function per array-type combination keeps these paths allocation-free.
 */
export function slerp32(out: Float32Array, o: number, a: Float32Array, ai: number, b: Float32Array, bi: number, t: number): void {
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

/** As slerp32 with t read from tArr[0]: a double argument to a call V8 does not inline is boxed (16 B); indices are Smis. */
export function slerp32t(out: Float32Array, o: number, a: Float32Array, ai: number, b: Float32Array, bi: number, tArr: Float64Array): void {
  const t = tArr[0]!;
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

/** As slerp32to64 with t read from tArr[0]. */
export function slerp32to64t(out: Float64Array, o: number, a: Float32Array, ai: number, b: Float32Array, bi: number, tArr: Float64Array): void {
  const t = tArr[0]!;
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

export function slerp32to64(out: Float64Array, o: number, a: Float32Array, ai: number, b: Float32Array, bi: number, t: number): void {
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

export function slerp64(out: Float64Array, o: number, a: Float64Array, ai: number, b: Float64Array, bi: number, t: number): void {
  let ax = a[ai]!, ay = a[ai + 1]!, az = a[ai + 2]!, aw = a[ai + 3]!;
  let bx = b[bi]!, by = b[bi + 1]!, bz = b[bi + 2]!, bw = b[bi + 3]!;
  let dot = ax * bx + ay * by + az * bz + aw * bw;
  if (dot < 0) { bx = -bx; by = -by; bz = -bz; bw = -bw; dot = -dot; }
  let wa = 1 - t, wb = t;
  if (dot < 0.9995) {
    const th = Math.acos(dot > 1 ? 1 : dot), s = Math.sin(th);
    wa = Math.sin((1 - t) * th) / s; wb = Math.sin(t * th) / s;
  }
  let x = wa * ax + wb * bx, y = wa * ay + wb * by, z = wa * az + wb * bz, w = wa * aw + wb * bw;
  const l = Math.sqrt(x * x + y * y + z * z + w * w);
  if (l > 1e-12) { x /= l; y /= l; z /= l; w /= l; } else { x = 0; y = 0; z = 0; w = 1; }
  out[o] = x; out[o + 1] = y; out[o + 2] = z; out[o + 3] = w;
}

/** out = q · v (all Float64Array; out may alias v). */
export function rotate64(out: Float64Array, o: number, q: Float64Array, qi: number, v: Float64Array, vi: number): void {
  const qx = q[qi]!, qy = q[qi + 1]!, qz = q[qi + 2]!, qw = q[qi + 3]!, vx = v[vi]!, vy = v[vi + 1]!, vz = v[vi + 2]!;
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  out[o] = vx + qw * tx + (qy * tz - qz * ty); out[o + 1] = vy + qw * ty + (qz * tx - qx * tz); out[o + 2] = vz + qw * tz + (qx * ty - qy * tx);
}

/**
 * Reshape the rotation q = pose[o..o+3] about a cycle mean (clip gait, slow-running synthesis):
 *   q' = m' · (m⁻¹ · q)^a,   m' = slerp(ref, m, w)
 * m = mean[o..], ref = ref[o..] (another clip's mean), p[0] = a (excursion scale about the mean, 1 = unchanged), p[1] = w
 * (1 = keep the own mean). Parameters in an array (no boxed double arguments). In place.
 */
export function shapeAbout32(pose: Float32Array, o: number, mean: Float32Array, ref: Float32Array, p: Float64Array): void {
  const a = p[0]!, w = p[1]!;
  const mx = mean[o]!, my = mean[o + 1]!, mz = mean[o + 2]!, mw = mean[o + 3]!;
  const qx = pose[o]!, qy = pose[o + 1]!, qz = pose[o + 2]!, qw = pose[o + 3]!;
  // d = m⁻¹ q
  let dx = mw * qx - mx * qw - my * qz + mz * qy;
  let dy = mw * qy - my * qw - mz * qx + mx * qz;
  let dz = mw * qz - mz * qw - mx * qy + my * qx;
  let dw = mw * qw + mx * qx + my * qy + mz * qz;
  if (dw < 0) { dx = -dx; dy = -dy; dz = -dz; dw = -dw; }
  // d^a
  const vl = Math.sqrt(dx * dx + dy * dy + dz * dz);
  if (vl > 1e-9) {
    const h = a * Math.atan2(vl, dw), s = Math.sin(h) / vl;
    dx *= s; dy *= s; dz *= s; dw = Math.cos(h);
  } else { dx = 0; dy = 0; dz = 0; dw = 1; }
  // m' = slerp(ref, m, w)
  let nx = mx, ny = my, nz = mz, nw = mw;
  if (w < 1) {
    let rx = ref[o]!, ry = ref[o + 1]!, rz = ref[o + 2]!, rw = ref[o + 3]!;
    let dot = rx * mx + ry * my + rz * mz + rw * mw;
    if (dot < 0) { rx = -rx; ry = -ry; rz = -rz; rw = -rw; dot = -dot; }
    let wr = 1 - w, wm = w;
    if (dot < 0.9995) { const th = Math.acos(dot > 1 ? 1 : dot), sn = Math.sin(th); wr = Math.sin((1 - w) * th) / sn; wm = Math.sin(w * th) / sn; }
    nx = wr * rx + wm * mx; ny = wr * ry + wm * my; nz = wr * rz + wm * mz; nw = wr * rw + wm * mw;
    const l = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
    nx /= l; ny /= l; nz /= l; nw /= l;
  }
  // q' = m' d
  let x = nw * dx + nx * dw + ny * dz - nz * dy;
  let y = nw * dy - nx * dz + ny * dw + nz * dx;
  let z = nw * dz + nx * dy - ny * dx + nz * dw;
  let ww = nw * dw - nx * dx - ny * dy - nz * dz;
  const l = Math.sqrt(x * x + y * y + z * z + ww * ww);
  x /= l; y /= l; z /= l; ww /= l;
  pose[o] = x; pose[o + 1] = y; pose[o + 2] = z; pose[o + 3] = ww;
}

/** shapeAbout32 for Float64Array rotations (the pelvis). */
export function shapeAbout64(q4: Float64Array, o: number, mean: Float64Array, ref: Float64Array, p: Float64Array): void {
  const a = p[0]!, w = p[1]!;
  const mx = mean[o]!, my = mean[o + 1]!, mz = mean[o + 2]!, mw = mean[o + 3]!;
  const qx = q4[o]!, qy = q4[o + 1]!, qz = q4[o + 2]!, qw = q4[o + 3]!;
  let dx = mw * qx - mx * qw - my * qz + mz * qy;
  let dy = mw * qy - my * qw - mz * qx + mx * qz;
  let dz = mw * qz - mz * qw - mx * qy + my * qx;
  let dw = mw * qw + mx * qx + my * qy + mz * qz;
  if (dw < 0) { dx = -dx; dy = -dy; dz = -dz; dw = -dw; }
  const vl = Math.sqrt(dx * dx + dy * dy + dz * dz);
  if (vl > 1e-9) {
    const h = a * Math.atan2(vl, dw), s = Math.sin(h) / vl;
    dx *= s; dy *= s; dz *= s; dw = Math.cos(h);
  } else { dx = 0; dy = 0; dz = 0; dw = 1; }
  let nx = mx, ny = my, nz = mz, nw = mw;
  if (w < 1) {
    let rx = ref[o]!, ry = ref[o + 1]!, rz = ref[o + 2]!, rw = ref[o + 3]!;
    let dot = rx * mx + ry * my + rz * mz + rw * mw;
    if (dot < 0) { rx = -rx; ry = -ry; rz = -rz; rw = -rw; dot = -dot; }
    let wr = 1 - w, wm = w;
    if (dot < 0.9995) { const th = Math.acos(dot > 1 ? 1 : dot), sn = Math.sin(th); wr = Math.sin((1 - w) * th) / sn; wm = Math.sin(w * th) / sn; }
    nx = wr * rx + wm * mx; ny = wr * ry + wm * my; nz = wr * rz + wm * mz; nw = wr * rw + wm * mw;
    const l = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
    nx /= l; ny /= l; nz /= l; nw /= l;
  }
  let x = nw * dx + nx * dw + ny * dz - nz * dy;
  let y = nw * dy - nx * dz + ny * dw + nz * dx;
  let z = nw * dz + nx * dy - ny * dx + nz * dw;
  let ww = nw * dw - nx * dx - ny * dy - nz * dz;
  const l = Math.sqrt(x * x + y * y + z * z + ww * ww);
  x /= l; y /= l; z /= l; ww /= l;
  q4[o] = x; q4[o + 1] = y; q4[o + 2] = z; q4[o + 3] = ww;
}
