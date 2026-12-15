/**
 * Baked animation clips (locomotion/animated/clip.ts, clips/ual1.ts) and the clip gait (clipGait.ts): pack round trip,
 * mirroring, retargeted walk feet on the ground with little slip, allocation-free sampling, the gait interface on both
 * rigs. The bake determinism test runs only when the source GLB is present (it is not in the repository).
 */
import v8 from 'node:v8';
import { existsSync, readFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { describe, expect, it } from 'vitest';
import { createHumanoid, createRigInfo, HUMANOID } from '../../src/rig/index.js';
import type { RigInfo } from '../../src/rig/types.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
import {
  ClipSampler, clipDuration, createClipFrame, createClipGait, decodeClipPack, encodeClipPack, mirrorClipFrame, UAL1,
} from '../../src/behaviours/library/locomotion/animated/index.js';

const rig19 = createRigInfo(HUMANOID);
const rig21 = createRigInfo(createHumanoid({ spineSegments: 4 }));
const clips = decodeClipPack(UAL1);
const heap = (): number | undefined => (v8.getHeapStatistics() as unknown as { total_allocated_bytes?: number }).total_allocated_bytes;

/** Lowest foot-box corner of each foot (world, clip root applied) at clip time t; with `fixed`, the corners of the indices
 *  given there instead (the same corner tracked between two samples), else the lowest corner indices are stored in idx. */
function footCorners(rig: RigInfo, smp: ClipSampler, t: number, fr: ReturnType<typeof createClipFrame>, st: Float64Array, out: Float64Array, idx: Int32Array, fixed: boolean): void {
  smp.sample(t, fr);
  forwardKinematics(rig, fr.pose, fr.pelvisPos, fr.pelvisRot, st, 7);
  const c = Math.cos(fr.root[2]!), s = Math.sin(fr.root[2]!);
  for (let k = 0; k < 2; k++) {
    const f = k === 0 ? rig.footL : rig.footR;
    const sh = rig.def.parts[f]!.shape;
    if (sh.kind !== 'box') throw new Error('box feet expected');
    const [hx, hy, hz] = sh.halfExtents;
    const qx = st[7 * f + 3]!, qy = st[7 * f + 4]!, qz = st[7 * f + 5]!, qw = st[7 * f + 6]!;
    let lo = Infinity, lx = 0, lz = 0;
    for (let i = 0; i < 8; i++) {
      const vx = i & 1 ? hx : -hx, vy = i & 2 ? hy : -hy, vz = i & 4 ? hz : -hz;
      // rotate v by q
      const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
      const wx = vx + qw * tx + (qy * tz - qz * ty), wy = vy + qw * ty + (qz * tx - qx * tz), wz = vz + qw * tz + (qx * ty - qy * tx);
      const y = st[7 * f + 1]! + wy;
      if (fixed ? i === idx[k] : y < lo) { if (!fixed) idx[k] = i; lo = y; lx = st[7 * f]! + wx; lz = st[7 * f + 2]! + wz; }
    }
    // heading frame -> world (root x, z, yaw)
    out[3 * k] = fr.root[0]! + c * lx + s * lz; out[3 * k + 1] = lo; out[3 * k + 2] = fr.root[1]! - s * lx + c * lz;
  }
}

describe('clip pack', () => {
  it('holds the six UAL1 loops with the documented natural speeds', () => {
    expect([...clips.keys()]).toEqual(['Idle_Loop', 'Walk_Loop', 'Jog_Fwd_Loop', 'Sprint_Loop', 'Crouch_Idle_Loop', 'Crouch_Fwd_Loop']);
    expect(clips.get('Walk_Loop')!.speed).toBeCloseTo(0.99, 1);
    expect(clips.get('Idle_Loop')!.speed).toBe(0);
    for (const c of clips.values()) expect(c.loop).toBe(true);
  });

  it('decode(encode(decode(pack))) matches decode(pack) within the quantisation step', () => {
    const again = decodeClipPack(encodeClipPack(UAL1.source, [...clips.values()]));
    for (const [name, c] of clips) {
      const d = again.get(name)!;
      expect(d.frames).toBe(c.frames);
      let e = 0;
      for (let i = 0; i < c.pose.length; i++) e = Math.max(e, Math.abs(c.pose[i]! - d.pose[i]!));
      for (let i = 0; i < c.pelvisPos.length; i++) e = Math.max(e, Math.abs(c.pelvisPos[i]! - d.pelvisPos[i]!));
      expect(e).toBeLessThan(3e-4);
      expect(Array.from(d.contact)).toEqual(Array.from(c.contact));
    }
  });
});

describe('clip sampler', () => {
  it('sample(t, mirror) equals the mirror of sample(t), both rigs', () => {
    for (const rig of [rig19, rig21]) {
      for (const name of ['Walk_Loop', 'Jog_Fwd_Loop', 'Idle_Loop']) {
        const smp = new ClipSampler(rig, clips.get(name)!);
        const a = createClipFrame(rig), b = createClipFrame(rig), m = createClipFrame(rig);
        for (const t of [0, 0.137, 0.5, 1.91]) {
          smp.sample(t, a, true);
          smp.sample(t, b, false);
          mirrorClipFrame(rig, b, m);
          for (let i = 0; i < a.pose.length; i++) expect(a.pose[i]!).toBeCloseTo(m.pose[i]!, 6);
          for (let i = 0; i < 3; i++) { expect(a.pelvisPos[i]!).toBeCloseTo(m.pelvisPos[i]!, 9); expect(a.rootVel[i]!).toBeCloseTo(m.rootVel[i]!, 9); }
          for (let i = 0; i < 4; i++) expect(a.pelvisRot[i]!).toBeCloseTo(m.pelvisRot[i]!, 9);
          expect(a.contact[0]).toBe(m.contact[0]);
          expect(a.contact[1]).toBe(m.contact[1]);
          expect(a.yawRate).toBeCloseTo(m.yawRate, 9);
          // twice mirrored = original
          mirrorClipFrame(rig, m, a);
          for (let i = 0; i < a.pose.length; i++) expect(a.pose[i]!).toBeCloseTo(b.pose[i]!, 6);
        }
      }
    }
  });

  it('retargeted walk (root motion applied): stance feet on the ground (within 3 cm) and slip under 0.05 m/s mean', () => {
    const clip = clips.get('Walk_Loop')!;
    const smp = new ClipSampler(rig19, clip);
    const fr = createClipFrame(rig19), st = new Float64Array(7 * rig19.partCount);
    const a = new Float64Array(6), b = new Float64Array(6), idx = new Int32Array(2);
    const T = clipDuration(clip), dt = 1 / 120;
    let slip = 0, n = 0, maxH = 0, minH = Infinity;
    for (let t = 0; t < 2 * T; t += dt) {
      footCorners(rig19, smp, t, fr, st, a, idx, false);
      const c0 = fr.contact[0]!, c1 = fr.contact[1]!;
      footCorners(rig19, smp, t + dt, fr, st, b, idx, true);
      for (let k = 0; k < 2; k++) {
        if (!(k === 0 ? c0 : c1) || !(fr.contact[k])) continue;
        maxH = Math.max(maxH, Math.abs(a[3 * k + 1]!));
        minH = Math.min(minH, a[3 * k + 1]!); // stance: lowest corner not below the ground
        slip += Math.hypot(b[3 * k]! - a[3 * k]!, b[3 * k + 2]! - a[3 * k + 2]!) / dt;
        n++;
      }
    }
    expect(n).toBeGreaterThan(100);
    expect(maxH).toBeLessThan(0.03);
    expect(minH).toBeGreaterThan(-0.005);
    expect(slip / n).toBeLessThan(0.05);
  });

  // Measured under plain node (esbuild bundle, scripts/dev/clip-alloc.ts): samplePhase ~5 B, sample(time) ~34 B per call
  // (boxed double arguments where V8 does not inline); vitest's transform measures ~33 B per sample + samplePhase pair.
  // The bound catches a real per-call array or closure (an extra Float64Array(4) alone is ~100 B).
  it('sampling allocates (almost) nothing per call', () => {
    if (heap() === undefined) return;
    const smp = new ClipSampler(rig21, clips.get('Walk_Loop')!);
    const fr = createClipFrame(rig21);
    const run = (n: number): void => { for (let i = 0; i < n; i++) { smp.sample(i * 0.0167, fr, (i & 1) === 1); smp.samplePhase((i * 0.01) % 1, fr); } };
    run(5000);
    let per = Infinity;
    for (let r = 0; r < 3; r++) { const h = heap()!; run(20000); per = Math.min(per, (heap()! - h) / 20000); }
    expect(per).toBeLessThan(64);
  });
});

describe('clip gait (GaitPoseSource)', () => {
  for (const [name, rig] of [['19 parts', rig19], ['21 parts', rig21]] as const) {
    it(`${name}: idle at speed 0, walks at the commanded speed, contacts alternate, finite pose, bounded allocation`, () => {
      const g = createClipGait(rig);
      const s = createGaitSample(rig);
      g.reset(0, 0);
      g.setCommand(0, 0);
      g.sample(0, s);
      expect(s.rootVelocity[2]).toBe(0);
      expect(s.contact[0]).toBe(1);
      expect(s.contact[1]).toBe(1);
      let t = 0, lTouch = 0, prevL = 1;
      g.setCommand(1.4, 0);
      for (let i = 0; i < 600; i++) {
        t += 1 / 60;
        g.sample(t, s);
        if (s.contact[0] && !prevL) lTouch++;
        prevL = s.contact[0]!;
        for (let k = 0; k < s.pose.length; k++) expect(Number.isFinite(s.pose[k]!)).toBe(true);
      }
      expect(s.rootVelocity[2]).toBeCloseTo(1.4, 6);
      expect(lTouch).toBeGreaterThanOrEqual(6); // ~1 cycle/s at 1.4 m/s
      // stop: back to double support and speed 0
      g.setCommand(0, 0);
      for (let i = 0; i < 180; i++) { t += 1 / 60; g.sample(t, s); }
      expect(s.rootVelocity[2]).toBe(0);
      expect(s.contact[0] && s.contact[1]).toBeTruthy();
      expect(g.info[2]).toBe(0);
      if (heap() === undefined) return;
      g.setCommand(2.4, 0.5);
      const run = (n: number): void => { for (let i = 0; i < n; i++) { t += 1 / 60; g.sample(t, s); } };
      run(2000);
      let per = Infinity;
      for (let r = 0; r < 3; r++) { const h = heap()!; run(5000); per = Math.min(per, (heap()! - h) / 5000); }
      // NOT zero: ~155-375 B per sample under plain node, ~340-375 B under vitest (boxed double arguments across the leg
      // IK, layer blends and clip samples; the procedural gait measures ~300 B). Bound against regressions.
      expect(per).toBeLessThan(1024);
    });
  }

  it('runs like a human jog at 2.5-3 m/s: step rate, stance duty, legs reachable within their limits', () => {
    // human references (rounded): ~2.6 steps/s and duty ~0.35-0.4 at 2.5-3 m/s (the UAL1 jog clip alone: 2.1 steps/s,
    // duty 0.16 when stride-scaled down to these speeds)
    for (const v of [2.5, 3]) {
      const g = createClipGait(rig19), s = createGaitSample(rig19);
      g.setCommand(v, 0);
      g.reset(0, v);
      let t = 0, steps = 0, down = 0, n = 0, prev = 1, worstClamp = 0, short = 0;
      for (let i = 0; i < 600; i++) {
        t += 1 / 120;
        g.sample(t, s);
        if (i < 120) { prev = s.contact[0]!; continue; }
        if (s.contact[0] && !prev) steps += 2;
        prev = s.contact[0]!;
        down += s.contact[0]!; n++;
        for (const k of [0, 1, 3, 4]) worstClamp = Math.max(worstClamp, g.clamp[k]!);
        short = Math.max(short, g.clamp[7]!, g.clamp[8]!);
      }
      expect(g.info[4]).toBe(1); // running (jog weight 1)
      const rate = steps / (n / 120);
      expect(rate).toBeGreaterThan(2.4);
      expect(rate).toBeLessThan(2.9);
      expect(down / n).toBeGreaterThan(0.3);
      expect(down / n).toBeLessThan(0.45);
      expect(worstClamp).toBeLessThan((2 * Math.PI) / 180); // hip / knee IK corrections under 2 degrees
      expect(short).toBeLessThan(0.002);
    }
  });

  it('walk <-> run: hysteresis, the switch made at a touchdown', () => {
    const g = createClipGait(rig19), s = createGaitSample(rig19);
    let t = 0, prevW = 0, switchPhase = Number.NaN;
    const go = (v: number, sec: number): void => {
      g.setCommand(v, 0);
      for (let i = 0; i < sec * 120; i++) {
        t += 1 / 120;
        g.sample(t, s);
        const w = g.info[4]!;
        if (prevW === 0 && w > 0 && !(switchPhase === switchPhase)) switchPhase = s.phase;
        prevW = w;
      }
    };
    go(1.4, 3);
    expect(g.info[4]).toBe(0);
    go(2.4, 4);
    expect(g.info[4]).toBe(1);
    // the walk -> run blend starts right after a touchdown (phase just past 0 or 0.5)
    const ph = switchPhase % 0.5;
    expect(ph).toBeLessThan(0.05);
    go(2.0, 3); // between the thresholds (1.85, 2.15): stays running
    expect(g.info[4]).toBe(1);
    go(1.6, 3);
    expect(g.info[4]).toBe(0);
  });
});

describe('bake (needs the source GLB, skipped without it)', () => {
  const root = resolve(dirname(fileURLToPath(import.meta.url)), '../..');
  const rel = 'reports/models/quaternius-animation-library/Universal Animation Library[Standard]/Unreal-Godot/UAL1_Standard_RM.glb';
  const glb = [process.env.RAGDOM_UAL1_GLB, resolve(root, rel), resolve(root, '../../..', rel)].find((p): p is string => !!p && existsSync(p));
  it.skipIf(!glb)('is deterministic and reproduces the committed clips/ual1.ts', async () => {
    const { bakeUal1, packModule, PACK_FILE } = await import('../../scripts/anim-bake.js');
    const ip = glb!.replace(/_RM\.glb$/i, '.glb');
    const inplace = existsSync(ip) ? ip : undefined;
    const a = packModule(bakeUal1(glb!, inplace).pack);
    const b = packModule(bakeUal1(glb!, inplace).pack);
    expect(a).toBe(b);
    expect(a).toBe(readFileSync(PACK_FILE, 'utf8'));
  }, 120_000);
});
