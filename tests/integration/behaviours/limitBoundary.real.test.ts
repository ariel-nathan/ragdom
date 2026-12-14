/**
 * Behaviour clamp vs. real physics at the limit boundary, every swing-twist
 * joint, 8 swing directions around the boundary (centred constraint frame, twist
 * at the centre of its range).
 *
 * For each case a pinned, weightless character (gravity factor 0 on all of its
 * bodies, so no sag or tracking load) first holds the predicted boundary point
 * (0.75 s), then is driven with tone 1 towards a target 12° beyond the boundary
 * in that direction (1.25 s) (the rig's limitViolationDelta locates the
 * boundary). At the end we compare the simulated joint delta with
 *  - the rig's limitViolationDelta: the physics holds the limit (≤ 0.5°), and
 *  - clampJointToLimits(target): the physics stops where the behaviour-side
 *    projection says (≤ 0.5°; reported per case, asserted on the median and on
 *    the cases free of self-contact).
 * All other joints hold a 'clear' pose (arms abducted 70°, elbows bent, hips
 * abducted 15°) so the tested limb is away from the body. Cases where the limb is stopped short by touching the body are flagged
 * `contact` (sim inside the limit by > 1° AND short of the clamp).
 */
import { beforeAll, describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { clampJointToLimits, createPose, defineBehaviour, setJointAngles } from '../../../src/behaviours/index.js';
import { createLimitFrames, limitViolationDelta, type JointLimitFrame } from '../../../src/rig/limits.js';
import { DEG, physDelta, quatAngle, readStates, report, simDelta, spawnPinned } from './helpers.js';
import { spineSplitOf } from '../../../src/rig/variants.js';
import { HUMANOID } from '../../../src/rig/humanoid.js';
import { createRigInfo } from '../../../src/rig/rigInfo.js';
import type { RigInfo } from '../../../src/rig/types.js';

/**
 * Limit frames in the pose convention: the physics frames, except on a split-spine rig, where a pose drives each pair
 * through its leader as today's joint (the muscles split it over the two halves): the leader gets today's frame (null =
 * not tested for the followers).
 */
function poseFrames(rig: RigInfo): (JointLimitFrame | null)[] {
  const frames: (JointLimitFrame | null)[] = createLimitFrames(rig);
  const split = spineSplitOf(rig.def);
  if (!split) return frames;
  const legacy = createRigInfo(HUMANOID), lf = createLimitFrames(legacy);
  for (const pr of split.pairs) {
    frames[rig.jointIndex(pr.leader)] = lf[legacy.jointIndex(pr.leader)]!;
    frames[rig.jointIndex(pr.follower)] = null;
  }
  return frames;
}

type Q = [number, number, number, number];
const mul = (a: readonly number[], b: readonly number[]): Q => [
  a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!,
  a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
  a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!,
  a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!,
];
const conj = (q: readonly number[]): Q => [-q[0]!, -q[1]!, -q[2]!, q[3]!];

/** Joint delta D for a swing of `theta` about CS axis (0, cos φ, sin φ) and the centre twist. */
function deltaFor(f: JointLimitFrame, phi: number, theta: number): Q {
  const tc = (f.twistMin + f.twistMax) / 2;
  const twist: Q = [Math.sin(tc / 2), 0, 0, Math.cos(tc / 2)];
  const s = Math.sin(theta / 2);
  const swing: Q = [0, Math.cos(phi) * s, Math.sin(phi) * s, Math.cos(theta / 2)];
  return mul(mul(f.cs1, mul(swing, twist)), conj(f.cs2));
}

function boundaryAngle(f: JointLimitFrame, phi: number): number {
  let lo = 0, hi = Math.PI * 0.995;
  if (limitViolationDelta(f, deltaFor(f, phi, hi)) === 0) return hi;
  for (let k = 0; k < 50; k++) {
    const m = (lo + hi) / 2;
    if (limitViolationDelta(f, deltaFor(f, phi, m)) > 0) hi = m; else lo = m;
  }
  return lo;
}

interface Spec { j: number; dir: number; phi: number; tt: number; tb: number }
interface Case { joint: string; j: number; dir: number; frame: JointLimitFrame; target: Float32Array; clamped: Float32Array; sim: number[]; viol: number }

const DIRS = 8;
const BATCH = 56; // characters per world (19 bodies each; the backend has a 2048-body cap)
const cases: Case[] = [];
const skipped: string[] = [];

beforeAll(async () => {
  const specs: Spec[] = [];
  let frames: (JointLimitFrame | null)[] = [];
  for (let start = 0, first = true; first || start < specs.length; start += BATCH) {
    const world: World = await createWorld({ seed: 3 });
    if (first) {
      const probe = world.spawnCharacter({ position: [-50, 0, -50] });
      frames = poseFrames(probe.rig);
      world.removeCharacter(probe);
      frames.forEach((f, j) => {
        if (f === null || f.type !== 'swingTwist') return;
        for (let d = 0; d < DIRS; d++) {
          const phi = (2 * Math.PI * d) / DIRS;
          const tb = boundaryAngle(f, phi);
          const tt = Math.min(tb + 12 * DEG, Math.PI * 0.97);
          // skip: no room past the boundary before 180°, or a boundary point more than 172° from
          // rest (the pyramid box extends past the 180° wrap there; no drive path reaches it)
          if (tt - tb < 3 * DEG) { skipped.push(`${probe.rig.jointNames[j]} ${d * 45}: boundary within 3° of 180°`); continue; }
          const qb = deltaFor(f, phi, tb);
          const fromRest = 2 * Math.atan2(Math.hypot(qb[0], qb[1], qb[2]), Math.abs(qb[3]));
          if (fromRest > 172 * DEG) { skipped.push(`${probe.rig.jointNames[j]} ${d * 45}: boundary ${(fromRest / DEG).toFixed(0)}° from rest`); continue; }
          specs.push({ j, dir: d, phi, tt, tb });
        }
      });
      first = false;
    }
    const batch: { spec: Spec; ch: Character; target: Float32Array; clamped: Float32Array }[] = [];
    specs.slice(start, start + BATCH).forEach((spec, k) => {
      const ch = spawnPinned(world, 2.5 * (k % 8), 1.6, 2.5 * Math.floor(k / 8));
      for (let i = 0; i < ch.bodies.length; i++) world.backend.setGravityFactor(ch.bodies[i]!, 0);
      // other joints in a 'clear' pose (arms out, legs apart) so the limb under test does
      // not touch the body; only the tested joint is driven past its limit
      const target = createPose(ch.rig);
      for (const side of ['l', 'r']) {
        setJointAngles(ch.rig, target, `shoulder_${side}`, { abduction: 70 * DEG, flexion: 20 * DEG });
        setJointAngles(ch.rig, target, `elbow_${side}`, { flexion: 25 * DEG });
        setJointAngles(ch.rig, target, `hip_${side}`, { abduction: 15 * DEG });
      }
      target.set(deltaFor(frames[spec.j]!, spec.phi, spec.tt), 4 * spec.j);
      // an arm raised overhead meets the head: tilt the head away from the tested side
      const jn = ch.rig.jointNames[spec.j]!;
      if (/^(shoulder|clavicle)_/.test(jn)) {
        const away = jn.endsWith('_l') ? -1 : 1; // lateralBend + = toward the character's left
        setJointAngles(ch.rig, target, 'neck', { lateralBend: 30 * DEG * away });
        setJointAngles(ch.rig, target, 'head', { lateralBend: 25 * DEG * away });
      }
      const clamped = Float32Array.from(target);
      clampJointToLimits(ch.rig, clamped, spec.j);
      // ramp (slerp, 0.6 s) from the clear pose to the predicted boundary point, hold, then ramp
      // past it to the target (0.3 s from t = 0.75 s): a direct drive from rest to a far
      // target can take a path that ends on the wrong side of a limit
      const start = Float32Array.from(target);
      start.set([0, 0, 0, 1], 4 * spec.j);
      ch.behaviours.start(rampTo(start, clamped, target, spec.j), { tone: 1 }, { fadeIn: 0 });
      batch.push({ spec, ch, target, clamped });
    });
    for (let s = 0; s < 120; s++) world.step();
    for (const { spec, ch, target, clamped } of batch) {
      const st = readStates(world, ch), sim = simDelta(ch.rig, st, spec.j);
      // physical limit violation (deg): a split-spine leader's pair is held by its two halves' own limits
      const pr = spineSplitOf(ch.rig.def)?.pairs.find((x) => x.leader === ch.rig.jointNames[spec.j]);
      const phys = createLimitFrames(ch.rig);
      const viol = pr
        ? Math.max(...[pr.leader, pr.follower].map((n) => { const k = ch.rig.jointIndex(n); return limitViolationDelta(phys[k]!, physDelta(ch.rig, st, k)); })) / DEG
        : limitViolationDelta(frames[spec.j]!, sim) / DEG;
      cases.push({ joint: ch.rig.jointNames[spec.j]!, j: spec.j, dir: spec.dir, frame: frames[spec.j]!, target, clamped, sim, viol });
    }
    world.dispose();
  }
}, 240_000);

describe('clamp vs. physics at the limit boundary (weightless, 8 directions per swing-twist joint)', () => {
  it('physics holds the rig limit and stops where clampJointToLimits predicts', () => {
    report(`\n(c3) limit boundary, ${cases.length} cases: target 12° beyond the boundary, gravity off, tone 1`);
    report(`  skipped (${skipped.length}): ${skipped.join('; ') || 'none'}`);
    report('  joint       dir | sim viol (deg) | sim->clamp (deg) | sim->target | note');
    const free: number[] = [];
    const all: number[] = [];
    let worstViol = 0;
    const byJoint = new Map<string, number>();
    for (const c of cases) {
      const d = c.sim;
      const viol = c.viol;
      const toClamp = quatAngle(d, 0, c.clamped, 4 * c.j) / DEG;
      const toTarget = quatAngle(d, 0, c.target, 4 * c.j) / DEG;
      const clampToTarget = quatAngle(c.clamped, 4 * c.j, c.target, 4 * c.j) / DEG;
      const contact = viol === 0 && toClamp > 1 && toTarget > clampToTarget + 0.5;
      worstViol = Math.max(worstViol, viol);
      all.push(toClamp);
      if (!contact) {
        free.push(toClamp);
        byJoint.set(c.joint, Math.max(byJoint.get(c.joint) ?? 0, toClamp));
      }
      if (process.env.LIMDBG && !contact && toClamp > 0.3) report(`    DBG target ${csCoords(c.frame, Array.from(c.target.subarray(4 * c.j, 4 * c.j + 4)))} clamp ${csCoords(c.frame, Array.from(c.clamped.subarray(4 * c.j, 4 * c.j + 4)))} sim ${csCoords(c.frame, d)} hP ${(c.frame.halfPlane / DEG).toFixed(1)} hN ${(c.frame.halfNormal / DEG).toFixed(1)} tw ${(c.frame.twistMin / DEG).toFixed(1)}..${(c.frame.twistMax / DEG).toFixed(1)}`);
      report(`  ${c.joint.padEnd(11)} ${String(c.dir * 45).padStart(3)} | ${viol.toFixed(3).padStart(14)} | ${toClamp.toFixed(3).padStart(16)} | ${toTarget.toFixed(2).padStart(11)} | ${contact ? 'contact (self-collision stops it short)' : ''}`);
    }
    all.sort((a, b) => a - b);
    free.sort((a, b) => a - b);
    const med = all[Math.floor(all.length / 2)]!;
    report(`  worst sim violation ${worstViol.toFixed(3)}°; sim->clamp median ${med.toFixed(3)}°, worst without contact ${(free[free.length - 1] ?? 0).toFixed(3)}° (${free.length}/${all.length} contact-free)`);
    report(`  worst sim->clamp per joint (contact-free): ${[...byJoint].map(([n, v]) => `${n} ${v.toFixed(2)}`).join(', ')}`);
    expect(worstViol).toBeLessThanOrEqual(0.5);
    expect(med).toBeLessThanOrEqual(0.5);
    expect(free[free.length - 1] ?? 0).toBeLessThanOrEqual(0.5);
  });
});

/** (twist, plane, normal) per-axis angles in degrees of D in the centred constraint frame. */
function csCoords(f: JointLimitFrame, d: readonly number[]): string {
  const q = mul(mul(conj(f.cs1), d), f.cs2);
  const tl = Math.hypot(q[0], q[3]);
  let tx = q[0] / tl, tw = q[3] / tl;
  let sy = q[1] * tw - q[2] * tx, sz = q[1] * tx + q[2] * tw, sw = q[3] * tw + q[0] * tx;
  if (sw < 0) { sy = -sy; sz = -sz; sw = -sw; tx = -tx; tw = -tw; }
  let t = 2 * Math.atan2(tx, tw); if (t > Math.PI) t -= 2 * Math.PI; if (t < -Math.PI) t += 2 * Math.PI;
  return `(${(t / DEG).toFixed(1)}, ${(2 * Math.atan2(sy, sw) / DEG).toFixed(1)}, ${(2 * Math.atan2(sz, sw) / DEG).toFixed(1)})`;
}

function slerpInto(out: Float32Array, o: number, a: Float32Array, b: Float32Array, t: number): void {
  let d = a[o]! * b[o]! + a[o + 1]! * b[o + 1]! + a[o + 2]! * b[o + 2]! + a[o + 3]! * b[o + 3]!;
  const sg = d < 0 ? -1 : 1;
  d = Math.min(1, Math.abs(d));
  const th = Math.acos(d), sn = Math.sin(th);
  const wa = sn < 1e-6 ? 1 - t : Math.sin((1 - t) * th) / sn, wb = (sn < 1e-6 ? t : Math.sin(t * th) / sn) * sg;
  for (let i = 0; i < 4; i++) out[o + i] = wa * a[o + i]! + wb * b[o + i]!;
}

/** Hold `start`, slerping joint j to `mid` over 0–0.6 s and on to `end` over 0.75–1.05 s. */
function rampTo(start: Float32Array, mid: Float32Array, end: Float32Array, j: number) {
  return defineBehaviour({
    id: 'limitRamp', doc: 'test ramp', params: { tone: { default: 1, min: 0, max: 4, doc: 'tone' } },
    create(params) {
      const cur = Float32Array.from(start);
      return {
        update(ctx) {
          const t = ctx.elapsed;
          if (t < 0.75) slerpInto(cur, 4 * j, start, mid, Math.min(1, t / 0.6));
          else slerpInto(cur, 4 * j, mid, end, Math.min(1, (t - 0.75) / 0.3));
          ctx.out.pose.set(cur);
          ctx.out.poseWeight.fill(1);
          ctx.out.tone.fill(params.tone);
          ctx.out.toneWeight.fill(1);
          return 'running';
        },
      };
    },
  });
}
