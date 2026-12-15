/**
 * Arm-to-body clearance of the rig (signed surface distance, m; negative = the collision shapes overlap).
 *   npx tsx scripts/dev/arm-clearance.ts [--spine 4] [--speeds 1.4,3]
 * Pairs: upper arm vs spine_upper / spine_lower / pelvis (and the spine4 bodies), forearm and hand vs pelvis / thigh,
 * on both sides. Rows: the rest pose (FK), then the clip gait (createClipGait, FK, steady state, one cycle) per speed:
 * minimum over the cycle.
 */
import { parseArgs } from 'node:util';
import { createHumanoid, createRigInfo } from '../../src/rig/index.js';
import type { RigInfo } from '../../src/rig/types.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { createClipGait } from '../../src/behaviours/library/locomotion/animated/index.js';
import { createGaitSample } from '../../src/behaviours/library/locomotion/gaitSource.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { createWorld } from '../../src/world/index.js';
import { STATE_STRIDE } from '../../src/core/types.js';

const { values } = parseArgs({ options: { spine: { type: 'string', default: '2' }, speeds: { type: 'string', default: '1.4,3' }, sim: { type: 'boolean', default: false } }, strict: true });
const rig = createRigInfo(createHumanoid({ spineSegments: values.spine === '4' ? 4 : 2 }));

type V = [number, number, number];
const qrot = (q: ArrayLike<number>, o: number, v: V): V => {
  const x = q[o]!, y = q[o + 1]!, z = q[o + 2]!, w = q[o + 3]!;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx];
};
const qrotInv = (q: ArrayLike<number>, o: number, v: V): V => {
  const c = [-q[o]!, -q[o + 1]!, -q[o + 2]!, q[o + 3]!];
  return qrot(c, 0, v);
};

/** Signed distance from world point p to part i's shape. */
function sdf(rig: RigInfo, st: Float64Array, i: number, p: V): number {
  const s = rig.def.parts[i]!.shape, o = 7 * i;
  const l = qrotInv(st, o + 3, [p[0] - st[o]!, p[1] - st[o + 1]!, p[2] - st[o + 2]!]);
  if (s.kind === 'box') {
    const q = [Math.abs(l[0]) - s.halfExtents[0], Math.abs(l[1]) - s.halfExtents[1], Math.abs(l[2]) - s.halfExtents[2]];
    const out = Math.hypot(Math.max(q[0]!, 0), Math.max(q[1]!, 0), Math.max(q[2]!, 0));
    return out + Math.min(Math.max(q[0]!, q[1]!, q[2]!), 0);
  }
  if (s.kind === 'capsule') {
    const y = Math.max(-s.halfHeight, Math.min(s.halfHeight, l[1]));
    return Math.hypot(l[0], l[1] - y, l[2]) - s.radius;
  }
  if (s.kind === 'sphere') return Math.hypot(l[0], l[1], l[2]) - s.radius;
  return Infinity;
}

/** Min signed distance between capsule part a (sampled along its axis) and part b. */
function dist(rig: RigInfo, st: Float64Array, a: number, b: number): number {
  const s = rig.def.parts[a]!.shape;
  if (s.kind !== 'capsule') throw new Error('a must be a capsule');
  let m = Infinity;
  const N = 60;
  for (let k = 0; k <= N; k++) {
    const y = -s.halfHeight + (2 * s.halfHeight * k) / N;
    const w = qrot(st, 7 * a + 3, [0, y, 0]);
    const p: V = [st[7 * a]! + w[0], st[7 * a + 1]! + w[1], st[7 * a + 2]! + w[2]];
    m = Math.min(m, sdf(rig, st, b, p) - s.radius);
  }
  return m;
}

const trunk = rig.def.parts.filter((p) => p.region === 'spine' || p.region === 'pelvis').map((p) => p.name);
const pairs: [string, string][] = [];
for (const side of ['l', 'r']) {
  for (const t of trunk) pairs.push([`upperarm_${side}`, t]);
  for (const t of ['pelvis', `thigh_${side}`, ...trunk.filter((n) => n !== 'pelvis')]) pairs.push([`forearm_${side}`, t]);
  for (const t of ['pelvis', `thigh_${side}`]) pairs.push([`hand_${side}`, t]);
}
const idx = pairs.map(([a, b]) => [rig.partIndex(a), rig.partIndex(b)] as const);

const st = new Float64Array(7 * rig.partCount);
function measure(): number[] { return idx.map(([a, b]) => dist(rig, st, a, b)); }

const rows: { label: string; d: number[] }[] = [];
{
  const pose = new Float32Array(4 * rig.jointCount);
  for (let j = 0; j < rig.jointCount; j++) pose[4 * j + 3] = 1;
  const rp = rig.partRestPosition, pl = rig.pelvis;
  forwardKinematics(rig, pose, [rp[3 * pl]!, rp[3 * pl + 1]!, rp[3 * pl + 2]!], [0, 0, 0, 1], st, 7);
  rows.push({ label: 'rest', d: measure() });
}
for (const v of values.speeds!.split(',').map(Number)) {
  const g = createClipGait(rig), s = createGaitSample(rig);
  g.setCommand(v, 0); g.reset(0, v);
  const dt = 1 / 120;
  let t = 0;
  for (let i = 0; i < 480; i++) { t += dt; g.sample(t, s); }
  const m = pairs.map(() => Infinity);
  for (let i = 0; i < 240; i++) {
    t += dt; g.sample(t, s);
    forwardKinematics(rig, s.pose, s.pelvisPosition!, s.pelvisRotation, st, 7);
    measure().forEach((x, k) => { m[k] = Math.min(m[k]!, x); });
  }
  rows.push({ label: `gait ${v} m/s (min)`, d: m });
}
// ---- simulated: spawn (first step), stand on bodyBalanceB, then the animated walk / run (procedural and clip gait) ----
if (values.sim) {
  for (const source of ['procedural', 'clip'] as const) {
    const world = await createWorld({ seed: 1 });
    world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [100, 1, 100] }, position: [0, -1, 0], friction: 1 });
    const c = world.spawnCharacter({ position: [0, 0, 0], heading: 0, definition: rig.def });
    c.behaviours.start(bodyBalanceB);
    const anim = new AnimatedLocomotion(world, c, source === 'clip' ? { source: createClipGait(c.rig) } : {});
    const sst = new Float32Array(rig.partCount * STATE_STRIDE);
    const phases: [string, number, number][] = [['stand 0-3 s', 0, 3], ['walk 1.4', 1.4, 6], ['run 3', 3, 6]];
    const read = (): number[] => {
      world.backend.readStates(c.bodies, sst);
      for (let p = 0; p < rig.partCount; p++) for (let k = 0; k < 7; k++) st[7 * p + k] = sst[STATE_STRIDE * p + k]!;
      return measure();
    };
    if (source === 'procedural') rows.push({ label: 'sim spawn', d: read() });
    for (const [label, v, dur] of phases) {
      if (v > 0 && anim.mode === 'off') anim.enable();
      const m = pairs.map(() => Infinity);
      for (let i = 0; i < Math.round(dur * 60); i++) {
        anim.setCommand(v, 0);
        world.step(); anim.update();
        if (v > 0 && i < 120) continue; // settle into the gait
        read().forEach((x, k) => { m[k] = Math.min(m[k]!, x); });
      }
      rows.push({ label: `${source.slice(0, 4)} ${label}`, d: m });
    }
    world.dispose();
  }
}

const w = Math.max(...pairs.map(([a, b]) => a.length + b.length + 4));
console.log(`${''.padEnd(w)} ${rows.map((r) => r.label.padStart(18)).join(' ')}`);
pairs.forEach(([a, b], k) => {
  console.log(`${`${a} / ${b}`.padEnd(w)} ${rows.map((r) => (1000 * r.d[k]!).toFixed(1).padStart(15) + ' mm').join(' ')}`);
});
