/** Dev: bytes per call of the get-up player's parts. */
import v8 from 'node:v8';
import { HUMANOID } from '../../src/rig/humanoid.js';
import { createRigInfo } from '../../src/rig/rigInfo.js';
import { builtinLibrary } from '../../src/behaviours/library/getup/select.js';
import { createGetUpSample } from '../../src/behaviours/library/getup/clip.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { partClearance } from '../../src/behaviours/library/getup/geom.js';
import { ArmSolver, ARM_DOFS } from '../../src/behaviours/ik/armSolver.js';
const rig = createRigInfo(HUMANOID);
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const per = (name: string, n: number, f: (i: number) => void): void => {
  for (let i = 0; i < 2000; i++) f(i);
  const a = heap(); for (let i = 0; i < n; i++) f(i); console.log(name, ((heap() - a) / n).toFixed(1), 'B/call');
};
const lib = builtinLibrary(rig), src = lib[0]!, m = lib[1]!, smp = createGetUpSample(rig);
per('sample', 20000, (i) => src.sample((i % 200) / 60, smp));
per('sample mirror', 20000, (i) => m.sample((i % 200) / 60, smp));
const st = new Float64Array(7 * rig.partCount), pos = Float64Array.of(0, 0.3, 0), rot = Float64Array.of(0, 0, 0, 1);
per('fk', 20000, () => forwardKinematics(rig, smp.pose, pos, rot, st, 7));
per('clearance', 20000, (i) => partClearance(rig, st, 7, i % rig.partCount, 0, 0, 0, 0, 1, 0));
const arm = new ArmSolver(rig, 'left'); const q = new Float64Array(ARM_DOFS), r = new Float64Array(ARM_DOFS), w = new Float64Array(ARM_DOFS).fill(0.03);
const tgt = Float64Array.of(0.3, 0.1, 0.3), palm = Float64Array.of(0, -1, 0);
arm.readPose(smp.pose, q);
per('arm setTarget', 5000, () => arm.setTarget(st, tgt, palm, 7));
per('arm solve', 2000, () => { r.set(q); arm.solve(q, r, w, 6); });
per('arm write', 5000, () => arm.writePose(q, smp.pose));
per('arm read', 5000, () => arm.readPose(smp.pose, q));
import { createLegIk } from '../../src/behaviours/ik/leg.js';
import { GetUpPlayer } from '../../src/behaviours/library/getup/player.js';
import { slerpInto, rotateInto } from '../../src/behaviours/quat.js';
const leg = createLegIk(rig, 'l');
const sole = Float64Array.of(0.1, 0.0, 0.2), fq = Float64Array.of(0, 0, 0, 1), kd = Float64Array.of(0, 0, 1);
forwardKinematics(rig, smp.pose, Float64Array.of(0, 0.9, 0), rot, st, 7);
per('leg solve', 5000, () => leg.solve(st, 0, st, 3, sole, 0, fq, 0, kd, 0, smp.pose, true, 0.999));
const a4 = new Float64Array(8);
per('slerp f64', 20000, () => slerpInto(a4, 0, a4, 0, fq, 0, 0.3));
per('slerp f32', 20000, () => slerpInto(smp.pose, 0, smp.pose, 4, smp.pose, 8, 0.3));
per('rotate', 20000, () => rotateInto(a4, 0, fq, 0, kd, 0));
const flat = { raycast: () => false };
const pl = new GetUpPlayer(rig, flat as never);
const st32 = new Float32Array(13 * rig.partCount);
for (let i = 0; i < rig.partCount; i++) for (let k = 0; k < 7; k++) st32[13 * i + k] = st[7 * i + k]!;
pl.placement.source = src;
for (let r = 0; r < 8; r++) { pl.begin(st32); while (pl.step(1 / 60)); }
for (const tt of [0.2, 0.9, 1.5, 2.5, 3.5]) {
  pl.begin(st32); while (pl.t < tt) pl.step(1 / 60);
  const a = heap(); for (let i = 0; i < 20; i++) pl.step(1 / 60); console.log('player at', tt, ((heap() - a) / 20).toFixed(0), 'B/step');
}
