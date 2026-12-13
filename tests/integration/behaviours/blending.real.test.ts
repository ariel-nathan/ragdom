/**
 * (d) Blending on real physics: two masked layers (arms vs. legs) each drive
 * their own region; fades give smooth joint trajectories (bounded angular
 * acceleration, no pop at start or stop) compared with instant switches.
 */
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import { FIXED_DT } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import type { Character, World } from '../../../src/world/types.js';
import type { LayerHandle } from '../../../src/behaviours/index.js';
import { createHoldPose, definePose, getJointAngles } from '../../../src/behaviours/index.js';
import { DEG, readStates, report, simDelta, spawnPinned } from './helpers.js';

const FADE = 0.5;
const STOP_AT = 150; // steps
const TOTAL = 240;

interface Run {
  ch: Character;
  layers: LayerHandle[];
  fade: number;
  shoulder: number[]; // shoulder_l abduction (rad) per step
  hip: number[]; // hip_r flexion (rad) per step
  lumbar: number[]; // lumbar rotation angle from rest (rad)
}

let world: World;
const runs: Run[] = [];

beforeAll(async () => {
  world = await createWorld({ seed: 3 });
  for (const fade of [FADE, 0]) {
    const ch = spawnPinned(world, runs.length * 3);
    const rig = ch.rig;
    const arms = createHoldPose({ id: 'arms', pose: definePose(rig, { shoulder: { abduction: 90 }, elbow: { flexion: 30 } }) });
    const legs = createHoldPose({ id: 'legs', pose: definePose(rig, { hip: { flexion: 45 }, knee: { flexion: 60 } }) });
    const layers = [
      ch.behaviours.start(arms, { tone: 1 }, { regions: ['arm_l', 'arm_r'], fadeIn: fade }),
      ch.behaviours.start(legs, { tone: 1 }, { regions: ['leg_l', 'leg_r'], fadeIn: fade }),
    ];
    runs.push({ ch, layers, fade, shoulder: [], hip: [], lumbar: [] });
  }
  const pose = new Float32Array(runs[0]!.ch.rig.jointCount * 4);
  for (let k = 0; k < TOTAL; k++) {
    if (k === STOP_AT) for (const r of runs) for (const l of r.layers) l.stop(r.fade);
    world.step();
    for (const r of runs) {
      const rig = r.ch.rig;
      const s = readStates(world, r.ch);
      for (const name of ['shoulder_l', 'hip_r', 'lumbar']) {
        const j = rig.jointIndex(name);
        pose.set(simDelta(rig, s, j), 4 * j);
      }
      r.shoulder.push(getJointAngles(rig, pose, 'shoulder_l').abduction);
      r.hip.push(getJointAngles(rig, pose, 'hip_r').flexion);
      const lj = 4 * rig.jointIndex('lumbar');
      r.lumbar.push(2 * Math.atan2(Math.hypot(pose[lj]!, pose[lj + 1]!, pose[lj + 2]!), Math.abs(pose[lj + 3]!)));
    }
  }
}, 60_000);

afterAll(() => world?.dispose());

/** Peak |second difference| / dt² over [from, to). */
function peakAccel(x: readonly number[], from: number, to: number): number {
  let m = 0;
  for (let k = Math.max(1, from); k < Math.min(to, x.length - 1); k++) {
    m = Math.max(m, Math.abs(x[k + 1]! - 2 * x[k]! + x[k - 1]!) / (FIXED_DT * FIXED_DT));
  }
  return m;
}

describe('(d) blending on real physics', () => {
  it('each masked layer drives only its region', () => {
    for (const r of runs) {
      const k = STOP_AT - 1;
      expect(r.shoulder[k]! / DEG, `fade ${r.fade}`).toBeGreaterThan(85);
      expect(Math.abs(r.hip[k]! / DEG - 45), `fade ${r.fade}`).toBeLessThan(3);
      expect(Math.max(...r.lumbar) / DEG, `fade ${r.fade}`).toBeLessThan(2.5); // spine untouched (only reaction sway)
      // after the stop (and its fade) everything returns to rest
      expect(Math.abs(r.shoulder[TOTAL - 1]!) / DEG).toBeLessThan(3);
      expect(Math.abs(r.hip[TOTAL - 1]!) / DEG).toBeLessThan(3);
    }
  });

  it('fades give smooth trajectories: bounded acceleration, no pop at start or stop', () => {
    const [faded, instant] = runs as [Run, Run];
    const W = Math.round(0.8 / FIXED_DT);
    const rows = [
      ['shoulder start', peakAccel(faded.shoulder, 0, W), peakAccel(instant.shoulder, 0, W)],
      ['shoulder stop', peakAccel(faded.shoulder, STOP_AT, STOP_AT + W), peakAccel(instant.shoulder, STOP_AT, STOP_AT + W)],
      ['hip start', peakAccel(faded.hip, 0, W), peakAccel(instant.hip, 0, W)],
      ['hip stop', peakAccel(faded.hip, STOP_AT, STOP_AT + W), peakAccel(instant.hip, STOP_AT, STOP_AT + W)],
    ] as const;
    report(`\n(d) peak joint angular acceleration (rad/s^2), fade ${FADE} s vs instant`);
    for (const [name, a, b] of rows) report(`  ${name.padEnd(15)} faded ${a.toFixed(1).padStart(7)}   instant ${b.toFixed(1).padStart(7)}   ratio ${(a / b).toFixed(2)}`);
    for (const [name, a, b] of rows) {
      expect(a, name).toBeLessThan(0.5 * b);
      // smoothstep over 0.5 s of a ~1.5 rad move needs 6·Δ/T² ≈ 36 rad/s²; measured ~11-27
      expect(a, name).toBeLessThan(60);
    }
  });
});
