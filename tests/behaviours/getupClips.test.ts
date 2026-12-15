/**
 * Get-up clips as data (getup/clip.ts, author.ts, clips.ts) and their use (select.ts, player.ts), on both bodies (19 parts;
 * 21 parts with the four-segment spine): every built-in clip bakes with the stated physical checks (no part through the
 * ground, planted hands do not slide, joint limits respected after clamping, a believable duration), the mirror image is
 * exact, the selector picks the clip of the class and aligns it, varies among the clips that fit (seeded, avoiding a
 * repeat, gated by the condition, forced / excluded by name), the player starts where the body lies and stays
 * allocation-free per step.
 */
import v8 from 'node:v8';
import { describe, expect, it } from 'vitest';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { createHumanoid } from '../../src/rig/variants.js';
import type { RigInfo } from '../../src/rig/types.js';
import { buildClip } from '../../src/behaviours/library/getup/author.js';
import { BUILTIN_CLIPS } from '../../src/behaviours/library/getup/clips.js';
import { createGetUpSample, CONTACT_FOOT_L, CONTACT_FOOT_R, CONTACT_HAND_L, CONTACT_HAND_R, mirrorGetUpSource } from '../../src/behaviours/library/getup/clip.js';
import { baseClipName, builtinLibrary, GetUpSelector, varyOrder } from '../../src/behaviours/library/getup/select.js';
import { rigDims } from '../../src/behaviours/library/getup/author.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { partLowestY } from '../../src/behaviours/library/getup/geom.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import type { QueryHit } from '../../src/backend/types.js';

/** Bound on the median bytes per step of a whole get-up playback (see the allocation test). */
const ALLOC_BOUND = 1024;

const RIGS: [string, RigInfo][] = [['19 parts', createRigInfo(HUMANOID)], ['21 parts', createRigInfo(createHumanoid({ spineSegments: 4 }))]];

/** A flat ground at y = 0 for the player's rays. */
const FLAT = {
  raycast(o: readonly number[], d: readonly number[], max: number, out: QueryHit): boolean {
    if (d[1]! >= 0) return false;
    const t = o[1]! / -d[1]!;
    if (t > max) return false;
    out.point[0] = o[0]! + t * d[0]!; out.point[1] = 0; out.point[2] = o[2]! + t * d[2]!;
    out.normal[0] = 0; out.normal[1] = 1; out.normal[2] = 0; out.distance = t;
    return true;
  },
};

/** Part states (STATE_STRIDE) of a clip's sample at t, placed at the origin. */
function statesOf(rig: RigInfo, src: ReturnType<typeof builtinLibrary>[number], t: number, yaw = 0, ox = 0, oz = 0): Float32Array {
  const smp = createGetUpSample(rig);
  src.sample(t, smp);
  const q = Float64Array.of(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));
  const r = smp.rootRotation;
  const rot = Float64Array.of(
    q[3]! * r[0]! + q[0]! * r[3]! + q[1]! * r[2]! - q[2]! * r[1]!, q[3]! * r[1]! - q[0]! * r[2]! + q[1]! * r[3]! + q[2]! * r[0]!,
    q[3]! * r[2]! + q[0]! * r[1]! - q[1]! * r[0]! + q[2]! * r[3]!, q[3]! * r[3]! - q[0]! * r[0]! - q[1]! * r[1]! - q[2]! * r[2]!,
  );
  const p = smp.rootPosition, c = Math.cos(yaw), s = Math.sin(yaw);
  const pos = Float64Array.of(ox + c * p[0]! + s * p[2]!, p[1]!, oz - s * p[0]! + c * p[2]!);
  const st7 = new Float64Array(7 * rig.partCount);
  forwardKinematics(rig, smp.pose, pos, rot, st7, 7);
  const st = new Float32Array(STATE_STRIDE * rig.partCount);
  for (let i = 0; i < rig.partCount; i++) for (let k = 0; k < 7; k++) st[STATE_STRIDE * i + k] = st7[7 * i + k]!;
  return st;
}

for (const [label, rig] of RIGS) {
  describe(`get-up clips (${label})`, () => {
    it('every built-in clip bakes: 2-5.5 s, no part through the ground, planted hands still, joints near the limits, small IK error', () => {
      for (const spec of BUILTIN_CLIPS) {
        const { clip, stats } = buildClip(rig, spec);
        expect(clip.duration, spec.name).toBeGreaterThan(2);
        expect(clip.duration, spec.name).toBeLessThan(5.5);
        // the bake lifts the pelvis when a part would go below the ground: measured 0.04-0.10 m (the forearm under the trunk in
        // the rolls); every key and every frame then has no part below y = 0
        expect(stats.maxRaise, spec.name).toBeLessThan(0.11);
        expect(stats.maxSlipHand, spec.name).toBeLessThan(0.002);
        expect(stats.maxSlipFoot, spec.name).toBeLessThan(0.07);
        expect(stats.maxClamp, spec.name).toBeLessThan(6);
        const smp = createGetUpSample(rig), st = new Float64Array(7 * rig.partCount);
        for (let t = 0; t <= clip.duration; t += 0.1) {
          clip.sample(t, smp);
          forwardKinematics(rig, smp.pose, smp.rootPosition, smp.rootRotation, st, 7);
          let low = Infinity;
          for (let i = 0; i < rig.partCount; i++) low = Math.min(low, partLowestY(rig, st, 7, i));
          // the raw clip, not what is shown: the free-limb smoothing lets a swinging hand graze up to 1.8 cm into the floor
          // (prone, 0.4-0.5 s) and a planted foot rolling onto its toe dips a box corner 3.8 mm (kneeling); the player lifts
          // free hands and feet and guards the whole body (next test: < 2 mm on every clip). Measured 2026-12-14.
          expect(low, `${spec.name} t=${t.toFixed(1)}`).toBeGreaterThan(-0.025);
        }
        // ends standing on both feet
        clip.sample(clip.duration, smp);
        expect(smp.contact[CONTACT_FOOT_L]! + smp.contact[CONTACT_FOOT_R]!, spec.name).toBe(2);
        expect(smp.rootPosition[1]!, spec.name).toBeGreaterThan(0.9);
      }
    });

    it('the mirror image is exact: x negated, left and right contacts swapped', () => {
      const src = buildClip(rig, BUILTIN_CLIPS[0]!).clip, m = mirrorGetUpSource(rig, src);
      const a = createGetUpSample(rig), b = createGetUpSample(rig);
      for (const t of [0, 0.7, 1.9, 3.3]) {
        src.sample(t, a); m.sample(t, b);
        expect(b.rootPosition[0]).toBeCloseTo(-a.rootPosition[0]!, 9);
        expect(b.rootPosition[1]).toBeCloseTo(a.rootPosition[1]!, 9);
        expect(b.contact[CONTACT_HAND_L]).toBe(a.contact[CONTACT_HAND_R]);
        expect(b.contact[CONTACT_FOOT_R]).toBe(a.contact[CONTACT_FOOT_L]);
      }
      expect(m.stepLeg).toBe('r');
    });

    it('selection: the start pose of each clip ranks that clip (or its class) first, aligned to its heading and place', () => {
      const lib = builtinLibrary(rig), sel = new GetUpSelector(rig);
      for (const src of lib.filter((s) => !s.mirrored && s.startPose !== 'allFours')) {
        const st = statesOf(rig, src, 0, 0.8, 1.5, -2);
        const best = sel.rank(st, undefined, 0, lib, { disabledLeg: -1, disabledArm: -1 })[0]!;
        expect(best.source.startPose, src.name).toBe(src.startPose);
        expect(best.rootErr, src.name).toBeLessThan(0.05);
        if (best.source === src) {
          expect(Math.abs(Math.atan2(Math.sin(best.yaw - 0.8), Math.cos(best.yaw - 0.8))), src.name).toBeLessThan(0.02);
          expect(best.ox, src.name).toBeCloseTo(1.5, 2);
          expect(best.oz, src.name).toBeCloseTo(-2, 2);
        }
      }
      // a disabled left leg never gets a clip that steps with it
      const prone = lib.find((s) => s.name === 'prone')!;
      const r = sel.rank(statesOf(rig, prone, 0), undefined, 0, lib, { disabledLeg: 0, disabledArm: -1 });
      expect(r[0]!.source.stepLeg).toBe('r');
    });

    it('variety: the clips that fit are drawn by seed (deterministic), a repeat is avoided, the condition gates them, the host forces and excludes', () => {
      const lib = builtinLibrary(rig), sel = new GetUpSelector(rig);
      const drawn = (src: string, seeds: number, opt: { last?: string; vigour?: number; disabledLeg?: number; disabledArm?: number; force?: string[]; exclude?: string[] } = {}): Map<string, number> => {
        const st = statesOf(rig, lib.find((s) => s.name === src)!, 0, 0.5, 0.2, 0.1);
        const ranked = sel.rank(st, undefined, 0, lib, { disabledLeg: opt.disabledLeg ?? -1, disabledArm: opt.disabledArm ?? -1, vigour: opt.vigour ?? 1 });
        const m = new Map<string, number>();
        for (let seed = 1; seed <= seeds; seed++) {
          const first = varyOrder(ranked, { seed, last: opt.last ?? '', vigour: opt.vigour ?? 1, force: opt.force, exclude: opt.exclude })[0]!;
          const k = baseClipName(first.cand.source.name);
          m.set(k, (m.get(k) ?? 0) + 1);
        }
        return m;
      };
      // lying on the back: the three supine routes all come up; same seed, same order
      const sup = drawn('supine', 200);
      for (const k of ['supine', 'supineSit', 'supineKnee']) expect(sup.get(k) ?? 0, `${k}: ${[...sup]}`).toBeGreaterThan(20);
      const st = statesOf(rig, lib.find((s) => s.name === 'supine')!, 0);
      const ranked = sel.rank(st, undefined, 0, lib, { disabledLeg: -1, disabledArm: -1 });
      const a = varyOrder(ranked, { seed: 7, last: '', vigour: 1 }).map((e) => e.cand.source.name).join();
      expect(varyOrder(ranked, { seed: 7, last: '', vigour: 1 }).map((e) => e.cand.source.name).join()).toBe(a);
      // the clip played last time is drawn less often
      expect(drawn('supine', 200, { last: 'supineSit~m' }).get('supineSit') ?? 0).toBeLessThan((sup.get('supineSit') ?? 0) * 0.6);
      // face down: the quick clip only for a healthy character; the tired one more often for a weakened one
      const fit = drawn('prone', 200), weak = drawn('prone', 200, { vigour: 0.7 });
      expect(fit.get('proneQuick') ?? 0).toBeGreaterThan(20);
      expect(weak.get('proneQuick') ?? 0).toBe(0);
      expect(weak.get('proneSideSit') ?? 0).toBeGreaterThan(fit.get('proneSideSit') ?? 0);
      // a disabled leg: nothing that rises on both legs or steps with it; a disabled right arm: nothing that leans on it
      for (const [k] of drawn('supine', 100, { disabledLeg: 0 })) expect(lib.find((s) => s.name === k)!.stepLeg, k).not.toBeNull();
      const arm = sel.rank(st, undefined, 0, lib, { disabledLeg: -1, disabledArm: 1 })[0]!;
      expect(arm.source.supportArm, arm.source.name).toBe('l');
      // forced: plays when it fits, ignored when it does not (supineSit forced while face down); excluded: never
      expect(drawn('supine', 50, { force: ['supineKnee'] }).get('supineKnee')).toBe(50);
      expect(drawn('prone', 50, { force: ['supineSit'] }).get('supineSit') ?? 0).toBe(0);
      expect(drawn('supine', 100, { exclude: ['supine', 'supineSit'] }).get('supineKnee')).toBe(100);
    });

    it('rig-relative targets: rigDims reads the rig (shoulder and hip joints, limb lengths, standing height)', () => {
      const d = rigDims(rig);
      expect(d.shoulderX).toBeGreaterThan(0.15);
      expect(d.shoulderX).toBeLessThan(0.3);
      expect(d.thigh + d.shin).toBeGreaterThan(0.8);
      expect(d.standY).toBeGreaterThan(0.9);
      // every clip ends standing over its feet at the rig's own standing height (within the stance dip and the toe rise)
      for (const spec of BUILTIN_CLIPS) {
        const smp = createGetUpSample(rig);
        const c = buildClip(rig, spec).clip;
        c.sample(c.duration, smp);
        expect(Math.abs(smp.rootPosition[1]! - d.standY), spec.name).toBeLessThan(0.03);
      }
    });

    it('player, every clip from its own start pose on flat ground: nothing through the ground, no kick, planted hands still', () => {
      for (const src of builtinLibrary(rig)) {
        const player = new GetUpPlayer(rig, FLAT);
        const st = statesOf(rig, src, 0, -0.4, 0, 0);
        const pl = player.placement;
        pl.source = src; pl.yaw = -0.4; pl.ox = 0; pl.oz = 0; pl.groundY = 0;
        player.begin(st);
        while (player.step(1 / 60));
        expect(player.stats.playPenetration, src.name).toBeLessThan(0.002);
        expect(player.stats.blendPenetration, src.name).toBeLessThan(0.002);
        expect(Math.max(player.stats.playMaxSpeed, player.stats.blendMaxSpeed), src.name).toBeLessThan(4.5);
        expect(player.stats.slipHand, src.name).toBeLessThan(0.002);
      }
    });

    it('player: starts exactly where the body lies, ends at the clip, bounded allocation per step', () => {
      const lib = builtinLibrary(rig), src = lib.find((s) => s.name === 'prone')!;
      const player = new GetUpPlayer(rig, FLAT);
      const st = statesOf(rig, src, 0, 0.3, 0.5, 0.5);
      const pl = player.placement;
      pl.source = src; pl.yaw = 0.3; pl.ox = 0.5; pl.oz = 0.5; pl.groundY = 0;
      player.begin(st);
      let steps = 0;
      while (player.step(1 / 60)) steps++;
      expect(player.stats.firstStepJump).toBeLessThan(0.01);
      expect(player.stats.playPenetration).toBeLessThan(0.002);
      expect(player.stats.slipHand).toBeLessThan(0.002);
      expect(steps / 60).toBeGreaterThan(src.duration);
      // allocation per step. V8's total_allocated_bytes moves in chunks (one play of ~230 steps reads anywhere from 160 to
      // 1800 B per step for the same code), so: warm up until the player is optimised (20 plays), then take the MEDIAN of 5
      // windows of 8 plays (~1800 steps each). Measured 2026-12-14 with phase3 jobs running alongside: median of the windows
      // 0.19-0.30 kB (19 parts) and 0.16-0.18 kB (21 parts) over 7 runs, worst single window 0.57 kB; the code before the
      // allocation work (a returned double per part and clearance call, Math.hypot, one slerp call per joint) read 2.3 kB.
      // The bound is > 3x the worst median seen and under half of the old figure, so a per-part array / closure / boxed
      // helper in the step (kB) fails it.
      const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
      for (let round = 0; round < 20; round++) { player.begin(st); while (player.step(1 / 60)); }
      const windows: number[] = [];
      for (let w = 0; w < 5; w++) {
        let n = 0;
        const a = heap();
        for (let round = 0; round < 8; round++) { player.begin(st); while (player.step(1 / 60)) n++; }
        windows.push((heap() - a) / n);
      }
      windows.sort((x, y) => x - y);
      const median = windows[2]!;
      expect(median, `${windows.map((x) => x.toFixed(0)).join(' ')} B per step`).toBeLessThan(ALLOC_BOUND);
    }, 60000);
  });
}
