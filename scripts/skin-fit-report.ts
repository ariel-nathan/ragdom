/**
 * How far the drawn mannequin surface sits from the physics surface, per part, in the rest pose.
 *
 *   marker gap: wound markers are placed ON the physics surface (hits are physics raycasts). For points sampled on
 *     each part's exposed physics surface (not buried in a neighbour's shape), the signed distance to the nearest
 *     drawn triangle: + = the marker floats outside the drawn skin, - = it is sunk inside it.
 *   skin offset: for the drawn vertices of each piece, the signed distance to its own part's physics shape:
 *     + = drawn surface outside the physics, - = inside.
 *
 * Usage: npx tsx scripts/skin-fit-report.ts [samplesPerPart=400]
 */
import { HUMANOID } from '../src/rig/humanoid';
import type { PartDef } from '../src/rig/types';
import { buildMannequin } from '../src/skeleton/mannequin';
import { qRot } from '../src/skeleton/math';

const rig = HUMANOID;
const N = Number(process.argv[2] ?? 400);
const m = buildMannequin(rig);

/** Signed distance from world point p to the part's physics shape at rest. */
function sdf(part: PartDef, p: readonly number[]): number {
  const inv = [-part.rotation[0], -part.rotation[1], -part.rotation[2], part.rotation[3]];
  const l = [p[0]! - part.position[0], p[1]! - part.position[1], p[2]! - part.position[2]];
  qRot(inv, 0, l, 0, l, 0);
  const s = part.shape;
  switch (s.kind) {
    case 'sphere': return Math.hypot(l[0]!, l[1]!, l[2]!) - s.radius;
    case 'capsule': { const y = Math.max(-s.halfHeight, Math.min(s.halfHeight, l[1]!)); return Math.hypot(l[0]!, l[1]! - y, l[2]!) - s.radius; }
    case 'box': {
      const q = [Math.abs(l[0]!) - s.halfExtents[0], Math.abs(l[1]!) - s.halfExtents[1], Math.abs(l[2]!) - s.halfExtents[2]];
      const out = Math.hypot(Math.max(q[0]!, 0), Math.max(q[1]!, 0), Math.max(q[2]!, 0));
      return out + Math.min(Math.max(q[0]!, q[1]!, q[2]!), 0);
    }
    default: return NaN;
  }
}

/** Deterministic points on the part's surface: rays from its centre (Fibonacci directions), bisected on the SDF. */
function surfacePoints(part: PartDef, n: number): number[][] {
  const out: number[][] = [];
  const ga = Math.PI * (3 - Math.sqrt(5));
  for (let i = 0; i < n; i++) {
    const y = 1 - (2 * (i + 0.5)) / n, r = Math.sqrt(1 - y * y), th = ga * i;
    const d = [Math.cos(th) * r, y, Math.sin(th) * r];
    let lo = 0, hi = 0.6;
    for (let k = 0; k < 40; k++) {
      const mid = (lo + hi) / 2;
      const p = [part.position[0] + d[0]! * mid, part.position[1] + d[1]! * mid, part.position[2] + d[2]! * mid];
      if (sdf(part, p) < 0) lo = mid; else hi = mid;
    }
    out.push([part.position[0] + d[0]! * lo, part.position[1] + d[1]! * lo, part.position[2] + d[2]! * lo]);
  }
  return out;
}

const P = m.positions, I = m.indices, Nn = m.normals;
/** Signed distance from p to the drawn mesh (sign from the interpolated vertex normal at the closest point). */
function meshDistance(p: number[]): number {
  let best = Infinity, sign = 1;
  const c = [0, 0, 0];
  for (let t = 0; t < I.length; t += 3) {
    const a = I[t]! * 3, b = I[t + 1]! * 3, cc = I[t + 2]! * 3;
    const bc = closestOnTriangle(p, a, b, cc, c);
    const dx = p[0]! - c[0]!, dy = p[1]! - c[1]!, dz = p[2]! - c[2]!;
    const d2 = dx * dx + dy * dy + dz * dz;
    if (d2 < best) {
      best = d2;
      const nx = Nn[a]! * bc[0]! + Nn[b]! * bc[1]! + Nn[cc]! * bc[2]!, ny = Nn[a + 1]! * bc[0]! + Nn[b + 1]! * bc[1]! + Nn[cc + 1]! * bc[2]!, nz = Nn[a + 2]! * bc[0]! + Nn[b + 2]! * bc[1]! + Nn[cc + 2]! * bc[2]!;
      sign = dx * nx + dy * ny + dz * nz >= 0 ? 1 : -1;
    }
  }
  return sign * Math.sqrt(best);
}

/** Ericson's closest point on triangle; returns barycentric weights and writes the point to out. */
function closestOnTriangle(p: number[], ia: number, ib: number, ic: number, out: number[]): [number, number, number] {
  const ax = P[ia]!, ay = P[ia + 1]!, az = P[ia + 2]!;
  const abx = P[ib]! - ax, aby = P[ib + 1]! - ay, abz = P[ib + 2]! - az;
  const acx = P[ic]! - ax, acy = P[ic + 1]! - ay, acz = P[ic + 2]! - az;
  const apx = p[0]! - ax, apy = p[1]! - ay, apz = p[2]! - az;
  const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
  const set = (u: number, v: number, w: number): [number, number, number] => {
    out[0] = ax + abx * v + acx * w; out[1] = ay + aby * v + acy * w; out[2] = az + abz * v + acz * w; return [u, v, w];
  };
  if (d1 <= 0 && d2 <= 0) return set(1, 0, 0);
  const bpx = apx - abx, bpy = apy - aby, bpz = apz - abz;
  const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) return set(0, 1, 0);
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); return set(1 - v, v, 0); }
  const cpx = apx - acx, cpy = apy - acy, cpz = apz - acz;
  const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) return set(0, 0, 1);
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); return set(1 - w, 0, w); }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { const w = (d4 - d3) / (d4 - d3 + (d5 - d6)); return set(0, 1 - w, w); }
  const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
  return set(1 - v - w, v, w);
}

const cm = (x: number): string => (x * 100).toFixed(1).padStart(5);
const stats = (xs: number[]): { mean: number; absMean: number; min: number; max: number; p90: number } => {
  const s = [...xs].sort((a, b) => a - b);
  const abs = xs.map(Math.abs).sort((a, b) => a - b);
  return { mean: xs.reduce((a, b) => a + b, 0) / xs.length, absMean: abs.reduce((a, b) => a + b, 0) / abs.length, min: s[0]!, max: s[s.length - 1]!, p90: abs[Math.floor(abs.length * 0.9)]! };
};

console.log(`Mannequin: ${m.positions.length / 3} vertices, ${m.indices.length / 3} triangles, ${m.pieces.length} pieces\n`);
console.log('MARKER GAP (physics surface -> drawn skin), cm. + floats outside the skin, - sunk inside');
console.log('part            shape     n    mean  |mean|  p90|d|   min    max');
const sides = (n: string): boolean => !n.endsWith('_r'); // right side mirrors left
for (const part of rig.parts) {
  if (!sides(part.name)) continue;
  const pts = surfacePoints(part, N).filter((p) => rig.parts.every((o) => o === part || sdf(o, p) > 0.001));
  const d = pts.map(meshDistance);
  const s = stats(d);
  console.log(`${part.name.padEnd(15)} ${part.shape.kind.padEnd(8)} ${String(pts.length).padStart(4)}  ${cm(s.mean)}  ${cm(s.absMean)}  ${cm(s.p90)}  ${cm(s.min)}  ${cm(s.max)}`);
}

console.log('\nSKIN OFFSET (drawn vertices -> own part physics shape), cm. + outside, - inside');
console.log('piece           part            mean    min    max');
const partByName = new Map(rig.parts.map((p) => [p.name, p]));
for (const pc of m.pieces) {
  if (pc.side === 'r') continue;
  const part = partByName.get(pc.part)!;
  const d: number[] = [];
  for (let v = pc.vertexStart; v < pc.vertexStart + pc.vertexCount; v++) {
    const p = [P[v * 3]!, P[v * 3 + 1]!, P[v * 3 + 2]!];
    // the skinned belly band belongs to two parts: measure against the nearer one
    d.push(pc.name === 'belly' ? Math.min(sdf(part, p), sdf(partByName.get('spine_upper')!, p)) : sdf(part, p));
  }
  const s = stats(d);
  console.log(`${pc.name.padEnd(15)} ${pc.part.padEnd(15)} ${cm(s.mean)}  ${cm(s.min)}  ${cm(s.max)}`);
}
