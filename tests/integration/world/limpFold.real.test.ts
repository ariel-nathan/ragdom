/**
 * A limp body (tone 0: dead) must fold under gravity from any posture, not only from the rest-pose
 * stand that relax.real.test.ts covers: passive joint friction has to be small against gravity.
 * With the old friction floor (2 % of peak torque) a limp character stayed standing after a
 * balancer hand-off and sat upright on the ground forever; see DEFAULT_PASSIVE_FRICTION.
 */
import { describe, expect, it } from 'vitest';
import { POSE_STRIDE, STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createHoldPose, definePose, holdPose, limp, type HumanoidPoseSpec } from '../../../src/behaviours/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/index.js';
import type { Character, World } from '../../../src/world/types.js';

interface Case {
  readonly name: string;
  /** Seconds of the posture before going limp (free-standing cases). */
  readonly settle?: number;
  /** Placed cases: spawned `lift` m up with the pelvis pinned, posed, lowered to pelvis height `y`, released as it goes limp. */
  readonly place?: { readonly lift: number; readonly y: number; readonly seat?: boolean };
  /** Head height (m) range of the posture just before going limp (checks the setup). */
  readonly head: readonly [number, number];
  start(c: Character): { stop(fadeOut?: number): void } | null;
}

const posed = (id: string, spec: HumanoidPoseSpec, tone: number) => (c: Character) =>
  c.behaviours.start(createHoldPose({ id, pose: (rig) => definePose(rig, spec, { limits: 'clamp' }) }), { tone }, { fadeIn: 0.5 });

const CASES: readonly Case[] = [
  { name: 'standing under bodyBalanceB, balancer removed', settle: 3, head: [1.6, 1.75], start: (c) => c.behaviours.start(bodyBalanceB as never) },
  { name: 'crouch', settle: 2, head: [1.5, 1.7], start: (c) => c.behaviours.start(holdPose, { pose: 'crouch', tone: 1.5 }, { fadeIn: 0.5 }) },
  { name: 'trunk leaning forward 30°', settle: 2, head: [1.5, 1.7], start: posed('fold.lean', { lumbar: { flexion: 20 }, thoracic: { flexion: 10 } }, 1.5) },
  { name: 'kneeling', place: { lift: 0.6, y: 0.53 }, head: [1.1, 1.35], start: posed('fold.kneel', { hip: { flexion: 0 }, knee: { flexion: 90 }, ankle: { dorsiflexion: -40 } }, 2) },
  { name: 'sitting on a chair', place: { lift: 0.7, y: 0.52, seat: true }, head: [1.1, 1.35], start: posed('fold.chair', { hip: { flexion: 90 }, knee: { flexion: 90 } }, 2) },
  { name: 'sitting on the ground', place: { lift: 0.3, y: 0.14 }, head: [0.75, 0.95], start: posed('fold.sit', { hip: { flexion: 88 }, knee: { flexion: 0 } }, 2) },
];

function heights(w: World, c: Character, st: Float32Array): { pelvis: number; head: number; maxSpeed: number } {
  w.backend.readStates(c.bodies, st);
  let m = 0;
  for (let i = 0; i < c.rig.partCount; i++) m = Math.max(m, Math.hypot(st[STATE_STRIDE * i + 7]!, st[STATE_STRIDE * i + 8]!, st[STATE_STRIDE * i + 9]!));
  return { pelvis: st[STATE_STRIDE * c.rig.partIndex('pelvis') + 1]!, head: st[STATE_STRIDE * c.rig.partIndex('head') + 1]!, maxSpeed: m };
}

describe('a limp body folds from any posture (real physics)', () => {
  for (const k of CASES) {
    it(k.name, async () => {
      const w = await createWorld({ seed: 5 });
      w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [60, 0.5, 60] }, position: [0, -0.5, 0] });
      const c = w.spawnCharacter({ position: [0, k.place?.lift ?? 0, 0] });
      const st = new Float32Array(c.rig.partCount * STATE_STRIDE);
      const pel = c.rig.partIndex('pelvis');
      if (k.place) c.setPinned('pelvis', true);
      const handle = k.start(c);
      for (let i = 0; i < Math.round((k.settle ?? 0) * 60); i++) w.step();
      if (k.place) {
        for (let i = 0; i < 60; i++) w.step(); // reach the pose in the air
        if (k.place.seat) w.addStatic({ name: 'seat', shape: { kind: 'box', halfExtents: [0.25, 0.2, 0.2] }, position: [0, 0.2, 0.12] });
        const pp = new Float32Array(c.rig.partCount * POSE_STRIDE);
        w.backend.readPoses(c.bodies, pp);
        const p = pel * POSE_STRIDE, y0 = pp[p + 1]!;
        const q: [number, number, number, number] = [pp[p + 3]!, pp[p + 4]!, pp[p + 5]!, pp[p + 6]!];
        for (let i = 1; i <= 120; i++) { // lower the pinned pelvis over 1.5 s, hold 0.5 s
          w.backend.moveKinematic(c.bodies[pel]!, [pp[p]!, y0 + (k.place.y - y0) * Math.min(1, i / 90), pp[p + 2]!], q, 1 / 60);
          w.step();
        }
      }
      const before = heights(w, c, st);
      expect(before.head, 'posture before going limp').toBeGreaterThan(k.head[0]);
      expect(before.head, 'posture before going limp').toBeLessThan(k.head[1]);
      if (k.place) c.setPinned('pelvis', false);
      if (k.name.startsWith('standing')) handle!.stop(0);
      c.behaviours.start(limp, { rampTime: 0.3 });
      let foldT = -1;
      for (let i = 0; i < 360; i++) {
        w.step();
        if (foldT < 0 && heights(w, c, st).head < before.head - 0.3) foldT = (i + 1) / 60;
      }
      const after = heights(w, c, st);
      expect(c.diagnostics().hasNaN).toBe(false);
      expect(foldT, 'head 0.3 m lower within 3 s of going limp').toBeGreaterThan(0);
      expect(foldT).toBeLessThan(3);
      expect(after.head, 'lying: head near the ground after 6 s').toBeLessThan(0.3);
      expect(after.maxSpeed, 'at rest after 6 s').toBeLessThan(0.15);
      expect(Math.max(...c.control.tone)).toBeLessThan(1e-6);
      w.dispose();
    }, 60_000);
  }
});
