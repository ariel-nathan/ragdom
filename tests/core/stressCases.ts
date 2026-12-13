/**
 * Joint-limit stress set (used by scripts/core-report.ts section N and by experiments):
 * relaxed / low-tone bodies landing on their head and shoulders and folded under their own
 * weight, plus a 75 kg box resting on a lying body's head / upper back. Measures the peak limit
 * violation per joint (the same metric as Character.diagnostics().maxLimitViolationDeg).
 *
 * Stub sensors + stub behaviour stack holding the rest pose at the given tone (as core:report).
 */
import { POSE_STRIDE, STATE_STRIDE, type Vec3 } from '../../src/core/types.js';
import { DEG, qAxisAngle, qMul, qRotate, vScale } from '../../src/core/math.js';
import { createWorldWith } from '../../src/world/createWorld.js';
import { createStubBehaviourStack, createStubRng, createStubSensorSystem, type StubBehaviourStack } from '../../src/world/stubs.js';
import { createLimitFrames, limitViolation } from '../../src/rig/limits.js';
import type { RigDefinition } from '../../src/rig/types.js';
import type { CreateBackend } from '../../src/backend/types.js';
import type { Character, World } from '../../src/world/types.js';

export interface StressCase {
  readonly name: string;
  readonly group: 'Q' | 'drop' | 'box';
  run(env: StressEnv): Promise<StressResult>;
}
export interface StressEnv {
  readonly definition?: RigDefinition;
  readonly createBackend?: CreateBackend;
  /** Experiments: called once per character; the returned function runs before every world step. */
  readonly perStep?: (w: World, c: Character) => () => void;
}
export interface StressResult {
  name: string;
  /** Peak violation (deg) over all joints, and which joint. */
  worst: number;
  worstJoint: string;
  /** Peak violation (deg) of the cervical joints (neck, head). */
  neck: number;
  head: number;
  peakSepMm: number;
  exploded: boolean;
  msPerStep: number;
}

const DT = 1 / 60;

async function world(env: StressEnv, allowSleep: boolean): Promise<World> {
  const createWorld = createWorldWith({
    createSensorSystem: createStubSensorSystem,
    createBehaviourStack: createStubBehaviourStack,
    createRng: createStubRng,
    ...(env.createBackend ? { createBackend: env.createBackend } : {}),
  });
  const w = await createWorld({ allowSleep });
  w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [100, 1, 100] }, position: [0, -1, 0], friction: 1 });
  return w;
}

function setTone(c: Character, tone: number): void {
  const s = c.behaviours as StubBehaviourStack;
  s.frame.tone.fill(tone);
  s.frame.torqueScale.fill(tone);
}

/** Rigidly re-place a freshly spawned character: rotate its rest pose by q, lowest point at `lowY`. */
function place(w: World, c: Character, q: readonly number[], lowY: number): void {
  const rig = c.rig;
  const pos: number[][] = [];
  const rot: number[][] = [];
  let minY = Infinity;
  for (let i = 0; i < rig.partCount; i++) {
    const p = qRotate(q, [rig.partRestPosition[3 * i]!, rig.partRestPosition[3 * i + 1]! - 1, rig.partRestPosition[3 * i + 2]!]);
    pos.push(p);
    rot.push(qMul(q, Array.from(rig.partRestRotation.subarray(4 * i, 4 * i + 4))));
    // conservative extent (bounding-sphere radius): the lowest point starts at or slightly above lowY
    const s = rig.def.parts[i]!.shape;
    const r = s.kind === 'sphere' ? s.radius : s.kind === 'capsule' ? s.halfHeight + s.radius : s.kind === 'box' ? Math.hypot(...s.halfExtents) : 0.1;
    minY = Math.min(minY, p[1]! - r);
  }
  const dy = lowY - minY;
  for (let i = 0; i < rig.partCount; i++) {
    const p = pos[i]!;
    w.backend.setBodyPose(c.bodies[i]!, [p[0]!, p[1]! + dy, p[2]!], rot[i] as [number, number, number, number]);
    w.backend.setBodyVelocity(c.bodies[i]!, [0, 0, 0], [0, 0, 0]);
  }
}

/** Run `steps` world steps tracking per-joint peak limit violation. */
function measure(w: World, c: Character, steps: number, name: string, onStep?: (i: number) => void, env?: StressEnv): StressResult {
  const hook = env?.perStep?.(w, c);
  const rig = c.rig;
  const frames = createLimitFrames(rig);
  const rot = new Float32Array(rig.jointCount * 4);
  const peak = new Float64Array(rig.jointCount);
  const st = new Float32Array(rig.partCount * STATE_STRIDE);
  let sep = 0, exploded = false, ms = 0;
  const q = [0, 0, 0, 1];
  for (let i = 0; i < steps; i++) {
    onStep?.(i);
    hook?.();
    w.step();
    ms += w.timings.total;
    w.backend.readJointRotations(c.joints, rot);
    for (let j = 0; j < rig.jointCount; j++) {
      q[0] = rot[4 * j]!; q[1] = rot[4 * j + 1]!; q[2] = rot[4 * j + 2]!; q[3] = rot[4 * j + 3]!;
      const v = limitViolation(frames[j]!, q) / DEG;
      if (v > peak[j]!) peak[j] = v;
    }
    const d = c.diagnostics();
    sep = Math.max(sep, d.maxJointSeparation);
    w.backend.readStates(c.bodies, st);
    for (let k = 0; k < rig.partCount; k++) {
      const v = Math.hypot(st[k * STATE_STRIDE + 7]!, st[k * STATE_STRIDE + 8]!, st[k * STATE_STRIDE + 9]!);
      if (!Number.isFinite(v) || v > 50) exploded = true;
    }
  }
  if (sep > 0.15) exploded = true;
  let worst = 0, wj = 0;
  for (let j = 0; j < rig.jointCount; j++) if (peak[j]! > worst) { worst = peak[j]!; wj = j; }
  return {
    name, worst, worstJoint: rig.jointNames[wj]!, neck: peak[rig.jointIndex('neck')] ?? 0,
    head: rig.jointIndex('head') >= 0 ? peak[rig.jointIndex('head')]! : 0,
    peakSepMm: sep * 1000, exploded, msPerStep: ms / steps,
  };
}

function impulseCase(body: string, tone: number, at: number, dir: Vec3): StressCase {
  const name = `Q ${body} 60Ns tone${tone} t${at} dir(${dir.join(',')})`;
  return {
    name, group: 'Q',
    async run(env) {
      const w = await world(env, true);
      const c = w.spawnCharacter(env.definition ? { definition: env.definition } : {});
      setTone(c, tone);
      const r = measure(w, c, 360, name, (i) => { if (i === Math.round(at / DT)) c.applyImpulse(body, vScale(dir, 60) as Vec3); }, env);
      w.dispose();
      return r;
    },
  };
}

const ORIENT: Record<string, readonly number[]> = {
  'head-first': qAxisAngle([1, 0, 0], Math.PI), // upside down
  'head-first 30deg': qMul(qAxisAngle([0, 0, 1], 30 * DEG), qAxisAngle([1, 0, 0], Math.PI)),
  'shoulder-first': qAxisAngle([0, 0, 1], 115 * DEG), // tipped over the left side, head low
  'back-first': qAxisAngle([1, 0, 0], -90 * DEG), // horizontal, face up
  'face-first': qAxisAngle([1, 0, 0], 90 * DEG), // horizontal, face down
  'head-first twisted': qMul(qAxisAngle([0, 1, 0], 60 * DEG), qMul(qAxisAngle([0, 0, 1], 20 * DEG), qAxisAngle([1, 0, 0], Math.PI))), // loads neck rotation
  side: qAxisAngle([0, 0, 1], -90 * DEG), // horizontal, lying on the left side
};

function dropCase(orient: string, height: number, tone: number): StressCase {
  const name = `drop ${orient} ${height} m tone${tone}`;
  return {
    name, group: 'drop',
    async run(env) {
      const w = await world(env, true);
      const c = w.spawnCharacter(env.definition ? { definition: env.definition } : {});
      setTone(c, tone);
      place(w, c, ORIENT[orient]!, height);
      const r = measure(w, c, 240, name, undefined, env);
      w.dispose();
      return r;
    },
  };
}

function boxCase(lying: 'prone' | 'supine' | 'side', on: 'head' | 'spine_upper', tone: number): StressCase {
  const name = `75 kg box on ${on === 'head' ? 'head' : 'upper back'} (${lying}) tone${tone}`;
  return {
    name, group: 'box',
    async run(env) {
      const w = await world(env, true);
      const c = w.spawnCharacter(env.definition ? { definition: env.definition } : {});
      setTone(c, tone);
      place(w, c, ORIENT[lying === 'prone' ? 'face-first' : lying === 'supine' ? 'back-first' : 'side']!, 0.005);
      // let it settle, then lower the box onto the part
      let r: StressResult | undefined;
      const part = c.rig.partIndex(on);
      const poses = new Float32Array(POSE_STRIDE * c.rig.partCount);
      for (let i = 0; i < 60; i++) w.step();
      w.backend.readPoses(c.bodies, poses);
      const x = poses[part * POSE_STRIDE]!, y = poses[part * POSE_STRIDE + 1]!, z = poses[part * POSE_STRIDE + 2]!;
      const hy = 0.1;
      w.addProp({ name: 'load', shape: { kind: 'box', halfExtents: [0.2, hy, 0.15] }, position: [x, y + 0.13 + hy + 0.02, z], mass: 75, friction: 0.8 });
      r = measure(w, c, 240, name, undefined, env);
      w.dispose();
      return r;
    },
  };
}

export function stressCases(): StressCase[] {
  const out: StressCase[] = [];
  for (const body of ['head', 'hand_l']) for (const m of [0.3, 1]) for (const at of [0.2, 0.25]) for (const dir of [[0, 0, 1], [0.6, 0, 0.8]] as Vec3[]) out.push(impulseCase(body, m, at, dir));
  for (const orient of Object.keys(ORIENT).filter((o) => o !== 'side')) for (const h of [0.5, 1.0, 1.5]) for (const tone of [0, 0.3]) out.push(dropCase(orient, h, tone));
  for (const lying of ['prone', 'supine', 'side'] as const) for (const on of ['head', 'spine_upper'] as const) for (const tone of [0, 0.3]) out.push(boxCase(lying, on, tone));
  return out;
}

export async function runStress(env: StressEnv = {}, filter?: (c: StressCase) => boolean): Promise<StressResult[]> {
  const res: StressResult[] = [];
  for (const c of stressCases()) if (!filter || filter(c)) res.push(await c.run(env));
  return res;
}
