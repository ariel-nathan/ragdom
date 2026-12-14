/**
 * Direct measurements of the muscle-layer options (gravity compensation, ...), default vs options:
 *   npx tsx scripts/muscle-probe.ts [--modes default,gc] [--only sag,step,stability,reach,hold,cost,det] [--json out.json]
 * Modes are named MuscleOptions presets (MODES below) or inline JSON ('{"gravityCompensation":{"scale":1}}').
 * Sections:
 *   sag       standing statue (holdPose rest on the ground) and bodyBalanceB, 10 s at tone 1 / 0.5 / 0.3 (holdPose
 *             tone, or a toneScale layer over bodyBalanceB): pelvis / chest drop, falls, per-joint PD error; plus
 *             horizontal arms (tPose, pelvis pinned): shoulder sag
 *   step      single-joint step response, pelvis pinned in the air, tone 1: overshoot %, 5 % settle time, steady error
 *   pstep     the same step from two poses of the rest of the chain (elbow straight / bent for a shoulder step, arms
 *             down / forward for a lumbar step, knee straight / bent for a hip step): how much the response depends
 *             on the pose (what inertia-scaled gains are meant to remove)
 *   stability highest stiffness multiple that stays bounded, at 60 Hz and 30 Hz: the Jolt implicit motor spring (what
 *             the muscles use) vs an explicit PD torque computed from the state (the textbook alternative)
 *   reach     bodyBalanceB + armReach to chest_l / abdomen: time to 'reached', hand-to-site distance at 3 s
 *   hold      hunch (trunk 35° flexed, pelvis pinned) and half-squat statue (crouch pose) for 5 s: drift, torque vs limit
 *   cost      ms per world step (muscles phase and total), 1 and 6 bodyBalanceB characters; allocated bytes per step
 *   det       same seed twice: pose hash equal
 */
import v8 from 'node:v8';
import { writeFileSync } from 'node:fs';
import { parseArgs } from 'node:util';
import { STATE_STRIDE, type Vec3 } from '../src/core/types.js';
import { createWorld } from '../src/world/index.js';
import type { Character, World } from '../src/world/types.js';
import type { MuscleOptions } from '../src/muscles/types.js';
import { armReach, createHoldPose, defineBehaviour, holdPose } from '../src/behaviours/index.js';
import { bodyBalanceB } from '../src/behaviours/library/index.js';
import { BODY_SITES, projectToSurface } from '../src/behaviours/bodySurface.js';
import { createJoltBackend } from '../src/backend/jolt/index.js';
import { HUMANOID } from '../src/rig/humanoid.js';
import { createRigInfo } from '../src/rig/rigInfo.js';
import { buildRig } from '../src/rig/build.js';
import { createMuscleSystem } from '../src/muscles/muscles.js';
import { createControlFrame } from '../src/muscles/controlFrame.js';
import type { RigDefinition, RigInfo } from '../src/rig/types.js';

const MODES: Record<string, MuscleOptions> = {
  default: {},
  gc: { gravityCompensation: { scale: 1 } },
  arms: { gravityCompensation: { scale: 1, regions: ['arm'] } },
  ig: { inertiaGains: {} },
  igR: { inertiaGains: { reroot: true } },
  'arms+ig': { gravityCompensation: { scale: 1, regions: ['arm'] }, inertiaGains: {} },
};

const { values } = parseArgs({
  options: { modes: { type: 'string', default: 'default,gc' }, only: { type: 'string' }, json: { type: 'string' } },
  strict: true,
});
const modeNames = values.modes!.split(',').map((s) => s.trim()).filter(Boolean);
const modeOf = (n: string): MuscleOptions => MODES[n] ?? (JSON.parse(n) as MuscleOptions);
const only = values.only ? new Set(values.only.split(',')) : null;
const want = (s: string): boolean => only === null || only.has(s);
const out: Record<string, unknown> = {};
const S = STATE_STRIDE;
const DEG = Math.PI / 180;
const f = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : String(x));

// ---------------------------------------------------------------- helpers
const ground = (w: World): void => { w.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [50, 0.5, 50] }, position: [0, -0.5, 0], friction: 0.8 }); };
const states = (w: World, ch: Character, o: Float32Array<ArrayBuffer> = new Float32Array(ch.rig.partCount * S)): Float32Array<ArrayBuffer> => { w.backend.readStates(ch.bodies, o); return o; };

const toneScaler = defineBehaviour({
  id: 'probe.toneScale', doc: 'constant toneScale (probe)', params: { s: { default: 1, min: 0, max: 4, doc: 'toneScale' } },
  create(p) { return { update(ctx) { ctx.out.toneScale.fill(p.s); return 'running'; } }; },
});

/** Joint delta D = Rp0 · Rp⁻¹ · Rc · Rc0⁻¹ (pose convention) of joint j, into o (xyzw). */
function jointDelta(rig: RigInfo, st: Float32Array, j: number, o: Float64Array): void {
  const c = rig.jointChild[j]!, p = rig.partParent[c]!;
  const R = rig.partRestRotation;
  const qp = [st[p * S + 3]!, st[p * S + 4]!, st[p * S + 5]!, st[p * S + 6]!];
  const qc = [st[c * S + 3]!, st[c * S + 4]!, st[c * S + 5]!, st[c * S + 6]!];
  const rp0 = [R[4 * p]!, R[4 * p + 1]!, R[4 * p + 2]!, R[4 * p + 3]!];
  const rc0i = [-R[4 * c]!, -R[4 * c + 1]!, -R[4 * c + 2]!, R[4 * c + 3]!];
  let q = qmul(rp0, [-qp[0]!, -qp[1]!, -qp[2]!, qp[3]!]);
  q = qmul(q, qc);
  q = qmul(q, rc0i);
  if (q[3]! < 0) q = q.map((x) => -x);
  o.set(q);
}
function qmul(a: number[], b: number[]): number[] {
  const [ax, ay, az, aw] = a as [number, number, number, number], [bx, by, bz, bw] = b as [number, number, number, number];
  return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
}
function qangle(a: ArrayLike<number>, b: ArrayLike<number>): number {
  const d = Math.abs(a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]! + a[3]! * b[3]!);
  return 2 * Math.acos(Math.min(1, d));
}
/** Per joint PD error: angle between the commanded target (muscles.targets, q = parent⁻¹·child) and the actual joint rotation (deg). */
function pdErrors(w: World, ch: Character, outDeg: Float64Array): void {
  const J = ch.rig.jointCount, rot = new Float32Array(J * 4);
  w.backend.readJointRotations(ch.joints, rot);
  const t = muscles(ch).targets;
  for (let j = 0; j < J; j++) outDeg[j] = qangle(rot.subarray(4 * j, 4 * j + 4), t.subarray(4 * j, 4 * j + 4)) / DEG;
}
const muscles = (ch: Character): { targets: Float32Array; gravityTorque?: Float64Array } =>
  (ch as unknown as { muscles: { targets: Float32Array; gravityTorque?: Float64Array } }).muscles;

async function makeWorld(mode: MuscleOptions, seed = 1): Promise<World> {
  const w = await createWorld({ seed, muscles: mode });
  ground(w);
  return w;
}

// ---------------------------------------------------------------- sag
async function sag(): Promise<void> {
  const rows: unknown[] = [];
  console.log('\n== sag: 10 s standing; pelvis / chest drop = start minus mean of the last 1 s (cm); PD error = mean of the last 5 s (deg)');
  console.log('mode       scenario         tone  fell  pelvis  chest   rmsPD  knee   hip    ankle  lumbar shoulder elbow  arms-sag');
  const JN = ['knee_l', 'hip_l', 'ankle_l', 'lumbar', 'shoulder_l', 'elbow_l'];
  for (const mn of modeNames) {
    for (const scen of ['statue', 'balanceB', 'tPosePinned'] as const) {
      for (const tone of [1, 0.5, 0.3]) {
        const w = await makeWorld(modeOf(mn), 1);
        let ch: Character;
        if (scen === 'tPosePinned') {
          ch = w.spawnCharacter({ position: [0, 0.4, 0] });
          ch.setPinned('pelvis', true);
          ch.behaviours.start(holdPose, { pose: 'tPose', tone }, { fadeIn: 0 });
        } else {
          ch = w.spawnCharacter({ position: [0, 0, 0] });
          if (scen === 'statue') ch.behaviours.start(holdPose, { tone }, { fadeIn: 0 });
          else {
            ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
            if (tone !== 1) ch.behaviours.start(toneScaler, { s: tone }, { fadeIn: 0 });
          }
        }
        const rig = ch.rig, J = rig.jointCount;
        const st = states(w, ch);
        const p0 = st[rig.pelvis * S + 1]!, c0 = st[rig.chest * S + 1]!;
        let pAcc = 0, cAcc = 0, n1 = 0, n5 = 0, minP = Infinity;
        const err = new Float64Array(J), errAcc = new Float64Array(J);
        let shSag = 0, nSh = 0;
        for (let k = 0; k < 600; k++) {
          w.step();
          states(w, ch, st);
          minP = Math.min(minP, st[rig.pelvis * S + 1]!);
          if (k >= 540) { pAcc += st[rig.pelvis * S + 1]!; cAcc += st[rig.chest * S + 1]!; n1++; }
          if (k >= 300) {
            pdErrors(w, ch, err);
            for (let j = 0; j < J; j++) errAcc[j] = errAcc[j]! + err[j]!;
            n5++;
            if (scen === 'tPosePinned') {
              // hand height below shoulder height relative to arm length → sag angle
              for (const [sh, hd] of [['upperarm_l', 'hand_l'], ['upperarm_r', 'hand_r']] as const) {
                const a = rig.def.parts[rig.partIndex(sh)]!.joint!.anchor;
                const jsh = rig.jointIndex(sh === 'upperarm_l' ? 'shoulder_l' : 'shoulder_r');
                void jsh;
                const h = rig.partIndex(hd), u = rig.partIndex(sh);
                // shoulder centre ≈ upper-arm COM displaced along the segment: use the two COMs
                const dx = st[h * S]! - st[u * S]!, dy = st[h * S + 1]! - st[u * S + 1]!, dz = st[h * S + 2]! - st[u * S + 2]!;
                shSag += Math.atan2(-dy, Math.hypot(dx, dz)) / DEG;
                nSh++;
                void a;
              }
            }
          }
        }
        let rms = 0;
        for (let j = 0; j < J; j++) { errAcc[j] = errAcc[j]! / n5; rms += errAcc[j]! ** 2; }
        rms = Math.sqrt(rms / J);
        const fell = minP < 0.6 && scen !== 'tPosePinned';
        const pDrop = (p0 - pAcc / n1) * 100, cDrop = (c0 - cAcc / n1) * 100;
        const per = JN.map((n) => errAcc[rig.jointIndex(n)]!);
        const armSag = nSh ? shSag / nSh : NaN;
        rows.push({ mode: mn, scen, tone, fell, pelvisDropCm: pDrop, chestDropCm: cDrop, rmsPD: rms, perJoint: Object.fromEntries(JN.map((n, i) => [n, per[i]])), armSagDeg: armSag });
        console.log(`${mn.padEnd(10)} ${scen.padEnd(16)} ${f(tone, 1).padStart(4)}  ${fell ? 'YES ' : 'no  '}  ${f(pDrop, 1).padStart(6)}  ${f(cDrop, 1).padStart(6)}  ${f(rms).padStart(5)}  ${per.map((x) => f(x).padStart(5)).join('  ')}  ${f(armSag).padStart(6)}`);
        w.dispose();
      }
    }
  }
  out.sag = rows;
}

// ---------------------------------------------------------------- step response
async function step(): Promise<void> {
  const cases: { joint: string; axis: Vec3; deg: number }[] = [
    { joint: 'wrist_l', axis: [1, 0, 0], deg: 30 },
    { joint: 'elbow_l', axis: [-1, 0, 0], deg: 45 },
    { joint: 'shoulder_l', axis: [1, 0, 0], deg: -45 },
    { joint: 'knee_l', axis: [1, 0, 0], deg: 45 },
    { joint: 'hip_l', axis: [1, 0, 0], deg: -45 },
  ];
  const rows: unknown[] = [];
  console.log('\n== step response: pelvis pinned in the air, tone 1, step at t = 1 s, measured 2 s (overshoot vs the final value; settle = last exit from a 5 % band)');
  console.log('mode       joint        cmd   final  steadyErr  overshoot%  settle(s)  rise90(s)');
  for (const mn of modeNames) {
    for (const c of cases) {
      const w = await makeWorld(modeOf(mn), 1);
      const ch = w.spawnCharacter({ position: [0, 1.0, 0] });
      ch.setPinned('pelvis', true);
      const rig = ch.rig, j = rig.jointIndex(c.joint);
      const half = (c.deg * DEG) / 2, sn = Math.sin(half);
      let on = false;
      const stepper = defineBehaviour({
        id: 'probe.step.' + c.joint, doc: 'step one joint (probe)', params: {},
        create() {
          return {
            update(ctx) {
              ctx.out.poseWeight.fill(1); ctx.out.toneWeight.fill(1); ctx.out.tone.fill(1);
              if (on) { const o = 4 * j; ctx.out.pose[o] = c.axis[0] * sn; ctx.out.pose[o + 1] = c.axis[1] * sn; ctx.out.pose[o + 2] = c.axis[2] * sn; ctx.out.pose[o + 3] = Math.cos(half); }
              return 'running';
            },
          };
        },
      });
      ch.behaviours.start(stepper, {}, { fadeIn: 0 });
      const st = states(w, ch), d = new Float64Array(4);
      const ang = (): number => { states(w, ch, st); jointDelta(rig, st, j, d); return (2 * Math.atan2(d[0]! * c.axis[0] + d[1]! * c.axis[1] + d[2]! * c.axis[2], d[3]!)) / DEG; };
      for (let k = 0; k < 60; k++) w.step();
      const a0 = ang();
      on = true;
      const trace: number[] = [];
      for (let k = 0; k < 120; k++) { w.step(); trace.push(ang()); }
      const af = trace.slice(-12).reduce((s, x) => s + x, 0) / 12;
      const span = af - a0, sg = Math.sign(span) || 1;
      let peak = -Infinity;
      for (const x of trace) peak = Math.max(peak, sg * (x - a0));
      const over = Math.max(0, (peak - Math.abs(span)) / Math.abs(span)) * 100;
      let settle = 0, rise = NaN;
      for (let k = 0; k < trace.length; k++) {
        if (Math.abs(trace[k]! - af) > 0.05 * Math.abs(span)) settle = (k + 1) / 60;
        if (!(rise === rise) && sg * (trace[k]! - a0) >= 0.9 * Math.abs(span)) rise = (k + 1) / 60;
      }
      const steady = c.deg - span;
      rows.push({ mode: mn, joint: c.joint, cmdDeg: c.deg, finalDeg: span, steadyErrDeg: steady, overshootPct: over, settleS: settle, rise90S: rise });
      console.log(`${mn.padEnd(10)} ${c.joint.padEnd(11)} ${f(c.deg, 0).padStart(4)}  ${f(span, 1).padStart(6)}  ${f(steady, 2).padStart(8)}  ${f(over, 1).padStart(9)}  ${f(settle, 3).padStart(8)}  ${f(rise, 3).padStart(8)}`);
      w.dispose();
    }
  }
  out.step = rows;
}

// ---------------------------------------------------------------- pose-dependent step response
async function pstep(): Promise<void> {
  const { definePose } = await import('../src/behaviours/pose.js');
  const cases: { label: string; joint: string; base: Record<string, unknown>; step: Record<string, unknown> }[] = [
    { label: 'shoulder, elbow straight', joint: 'shoulder_l', base: {}, step: { shoulder_l: { flexion: 45 } } },
    { label: 'shoulder, elbow bent 120', joint: 'shoulder_l', base: { elbow_l: { flexion: 120 } }, step: { shoulder_l: { flexion: 45 } } },
    { label: 'lumbar, arms down', joint: 'lumbar', base: {}, step: { lumbar: { flexion: 25 } } },
    { label: 'lumbar, arms forward', joint: 'lumbar', base: { shoulder: { flexion: 90 } }, step: { lumbar: { flexion: 25 } } },
    { label: 'hip, knee straight', joint: 'hip_l', base: {}, step: { hip_l: { flexion: 45 } } },
    { label: 'hip, knee bent 100', joint: 'hip_l', base: { knee_l: { flexion: 100 } }, step: { hip_l: { flexion: 45 } } },
  ];
  const rows: unknown[] = [];
  console.log('\n== pose-dependent step: pelvis pinned, tone 1, the joint stepped from two poses of the rest of its chain; angle = rotation from the pre-step joint rotation');
  console.log('mode       case                         final  overshoot%  settle(s)  rise90(s)');
  for (const mn of modeNames) {
    for (const c of cases) {
      const w = await makeWorld(modeOf(mn), 1);
      const ch = w.spawnCharacter({ position: [0, 1.0, 0] });
      ch.setPinned('pelvis', true);
      const rig = ch.rig, j = rig.jointIndex(c.joint);
      const B = definePose(rig, c.base as never), T = definePose(rig, { ...c.base, ...c.step } as never);
      let on = false;
      const b = defineBehaviour({
        id: 'probe.pstep', doc: 'pose step (probe)', params: {},
        create() { return { update(ctx) { ctx.out.poseWeight.fill(1); ctx.out.toneWeight.fill(1); ctx.out.tone.fill(1); ctx.out.pose.set(on ? T : B); return 'running'; } }; },
      });
      ch.behaviours.start(b, {}, { fadeIn: 0 });
      const st = states(w, ch), d = new Float64Array(4), d0 = new Float64Array(4);
      for (let k = 0; k < 90; k++) w.step();
      states(w, ch, st); jointDelta(rig, st, j, d0);
      on = true;
      const trace: number[] = [];
      for (let k = 0; k < 120; k++) { w.step(); states(w, ch, st); jointDelta(rig, st, j, d); trace.push(qangle(d, d0) / DEG); }
      const af = trace.slice(-12).reduce((s2, x) => s2 + x, 0) / 12;
      const peak = Math.max(...trace);
      const over = Math.max(0, (peak - af) / af) * 100;
      let settle = 0, rise = NaN;
      for (let k = 0; k < trace.length; k++) {
        if (Math.abs(trace[k]! - af) > 0.05 * af) settle = (k + 1) / 60;
        if (!(rise === rise) && trace[k]! >= 0.9 * af) rise = (k + 1) / 60;
      }
      rows.push({ mode: mn, case: c.label, finalDeg: af, overshootPct: over, settleS: settle, rise90S: rise });
      console.log(`${mn.padEnd(10)} ${c.label.padEnd(27)} ${f(af, 1).padStart(6)}  ${f(over, 1).padStart(9)}  ${f(settle, 3).padStart(8)}  ${f(rise, 3).padStart(8)}`);
      w.dispose();
    }
  }
  out.pstep = rows;
}

// ---------------------------------------------------------------- stability (backend level)
function scaledRig(mult: number): RigInfo {
  const def: RigDefinition = {
    ...HUMANOID,
    parts: HUMANOID.parts.map((p) => (p.joint ? { ...p, joint: { ...p.joint, stiffness: p.joint.stiffness * mult, maxTorque: 1e6 } } : p)),
  };
  return createRigInfo(def);
}
const MULTS = process.env.PROBE_MULTS ? process.env.PROBE_MULTS.split(',').map(Number) : [1, 3, 10, 30, 100, 300, 1000, 3000, 10000];
async function stability(): Promise<void> {
  const rows: unknown[] = [];
  console.log('\n== stability: pelvis pinned 1 m up, all joints driven to a crouch+armsForward pose from rest, 5 s; stiffness = rig stiffness × m (torque limits lifted to 1e6 for this probe only),');
  console.log('   damping ratio 1 on the rest chain inertia. Blow-up = NaN, a part spinning > 40 rad/s, or RMS joint error > 20° at the end.');
  console.log('dt     drive             ' + MULTS.map((m) => ('x' + m).padStart(7)).join(''));
  for (const dt of [1 / 60, 1 / 30]) {
    for (const drive of ['jolt-implicit', 'explicit-PD'] as const) {
      const cells: string[] = [];
      let highest = 0;
      for (const m of MULTS) {
        const r = await stabilityRun(dt, drive, m);
        cells.push((r.ok ? 'ok' : 'BLOW').padStart(7));
        if (r.ok) highest = m;
        rows.push({ dt, drive, mult: m, ...r });
      }
      console.log(`${(dt === 1 / 60 ? '1/60' : '1/30').padEnd(6)} ${drive.padEnd(17)}${cells.join('')}   highest ok x${highest}`);
    }
  }
  out.stability = rows;
}
async function stabilityRun(dt: number, drive: 'jolt-implicit' | 'explicit-PD', mult: number): Promise<{ ok: boolean; maxSpin: number; rmsErrDeg: number }> {
  const be = await createJoltBackend({ substeps: 2 });
  const rig = scaledRig(mult);
  be.createBody({ name: 'g', motion: 'static', layer: 'world', shape: { kind: 'box', halfExtents: [20, 0.5, 20] }, position: [0, -0.5, 0], rotation: [0, 0, 0, 1] });
  const built = buildRig(be, rig, { position: [0, 1.0, 0], heading: 0, group: 0, namePrefix: 'c.', allowSleep: false });
  be.setMotionType(built.bodies[rig.pelvis]!, 'kinematic');
  const ms = createMuscleSystem(be, rig, built.bodies, built.joints, {});
  const frame = createControlFrame(rig.jointCount);
  const { definePose } = await import('../src/behaviours/pose.js');
  const pose = definePose(rig, { hip: { flexion: 60 }, knee: { flexion: 70 }, lumbar: { flexion: 20 }, shoulder: { flexion: 80 }, elbow: { flexion: 60 } } as never);
  frame.pose.set(pose);
  const P = rig.partCount, J = rig.jointCount;
  const st = new Float32Array(P * S), rot = new Float32Array(J * 4);
  let maxSpin = 0, ok = true;
  // explicit PD: motors off (tone 0 → drives 0), torques from the state
  const kS = new Float64Array(J), cD = new Float64Array(J);
  for (let j = 0; j < J; j++) { kS[j] = rig.jointStiffness[j]!; cD[j] = 2 * Math.sqrt(kS[j]! * rig.jointChainInertia[j]!); }
  if (drive === 'explicit-PD') frame.tone.fill(0);
  const vec: [number, number, number] = [0, 0, 0];
  const steps = Math.round(5 / dt);
  for (let k = 0; k < steps; k++) {
    be.readStates(built.bodies, st);
    ms.apply(frame, st, undefined, dt);
    if (drive === 'explicit-PD') {
      be.readJointRotations(built.joints, rot);
      const tgt = ms.targets;
      for (let j = 0; j < J; j++) {
        const c = rig.jointChild[j]!, p = rig.partParent[c]!;
        // error rotation e = q_target · q_actual⁻¹ (parent body frame) → rotation vector → world via the parent's rotation
        const qa = [rot[4 * j]!, rot[4 * j + 1]!, rot[4 * j + 2]!, rot[4 * j + 3]!];
        const qt = [tgt[4 * j]!, tgt[4 * j + 1]!, tgt[4 * j + 2]!, tgt[4 * j + 3]!];
        let e = qmul(qt, [-qa[0]!, -qa[1]!, -qa[2]!, qa[3]!]);
        if (e[3]! < 0) e = e.map((x) => -x);
        const sv = Math.hypot(e[0]!, e[1]!, e[2]!), an = 2 * Math.atan2(sv, e[3]!), sc = sv > 1e-12 ? an / sv : 2;
        const qp = [st[p * S + 3]!, st[p * S + 4]!, st[p * S + 5]!, st[p * S + 6]!];
        const ev = qmul(qmul(qp, [e[0]! * sc, e[1]! * sc, e[2]! * sc, 0]), [-qp[0]!, -qp[1]!, -qp[2]!, qp[3]!]);
        const wx = st[c * S + 10]! - st[p * S + 10]!, wy = st[c * S + 11]! - st[p * S + 11]!, wz = st[c * S + 12]! - st[p * S + 12]!;
        vec[0] = kS[j]! * ev[0]! - cD[j]! * wx; vec[1] = kS[j]! * ev[1]! - cD[j]! * wy; vec[2] = kS[j]! * ev[2]! - cD[j]! * wz;
        be.addTorque(built.bodies[c]!, vec);
        vec[0] = -vec[0]; vec[1] = -vec[1]; vec[2] = -vec[2];
        be.addTorque(built.bodies[p]!, vec);
      }
    }
    be.step(dt);
    be.readStates(built.bodies, st);
    for (let i = 0; i < P; i++) {
      const sp = Math.hypot(st[i * S + 10]!, st[i * S + 11]!, st[i * S + 12]!);
      if (!(sp === sp)) { ok = false; maxSpin = NaN; break; }
      if (sp > maxSpin) maxSpin = sp;
    }
    if (!ok) break;
  }
  let rms = NaN;
  if (ok) {
    be.readJointRotations(built.joints, rot);
    let s2 = 0;
    for (let j = 0; j < J; j++) { const e = qangle(rot.subarray(4 * j, 4 * j + 4), ms.targets.subarray(4 * j, 4 * j + 4)) / DEG; s2 += e * e; }
    rms = Math.sqrt(s2 / J);
    if (maxSpin > 40 || !(rms < 20)) ok = false;
  }
  be.dispose();
  return { ok, maxSpin, rmsErrDeg: rms };
}

// ---------------------------------------------------------------- reach
async function reach(): Promise<void> {
  const rows: unknown[] = [];
  console.log('\n== reach: bodyBalanceB + armReach (right hand) to a site, from rest; reached = armReach "reached" event (tolerance 4 cm); dist@3s = hand centre to the site surface point');
  console.log('mode       site       tone  reached(s)  dist@3s(cm)  events');
  for (const mn of modeNames) {
    for (const site of ['chest_l', 'abdomen'] as const) {
      for (const tone of [1.5, 0.5]) {
        const w = await makeWorld(modeOf(mn), 2);
        const ch = w.spawnCharacter({ position: [0, 0, 0] });
        ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
        for (let k = 0; k < 30; k++) w.step();
        ch.behaviours.start(armReach, { site, hand: 'right', tone }, { fadeIn: 0.1 });
        let reached = NaN;
        const evs = new Set<string>();
        for (let k = 0; k < 180; k++) {
          w.step();
          for (const e of ch.behaviours.events) {
            if (e.behaviour !== 'armReach') continue;
            evs.add(e.type);
            if (e.type === 'reached' && !(reached === reached)) reached = (k + 1) / 60;
          }
        }
        const st = states(w, ch);
        const s = BODY_SITES[site]!, part = ch.rig.partIndex(s.part);
        const lp = new Float64Array(3), ln = new Float64Array(3);
        projectToSurface(ch.rig, part, s.offset, lp, ln);
        // part-local (rest axes) → world
        const q = [st[part * S + 3]!, st[part * S + 4]!, st[part * S + 5]!, st[part * S + 6]!];
        const R = ch.rig.partRestRotation;
        const r0 = [R[4 * part]!, R[4 * part + 1]!, R[4 * part + 2]!, R[4 * part + 3]!];
        // projectToSurface works in rest-aligned part axes; the body frame is rest frame · r0⁻¹ … use the body rotation times r0⁻¹
        const qb = qmul(q, [-r0[0]!, -r0[1]!, -r0[2]!, r0[3]!]);
        const wv = qmul(qmul(qb, [lp[0]!, lp[1]!, lp[2]!, 0]), [-qb[0]!, -qb[1]!, -qb[2]!, qb[3]!]);
        const tx = wv[0]! + st[part * S]!, ty = wv[1]! + st[part * S + 1]!, tz = wv[2]! + st[part * S + 2]!;
        const h = ch.rig.handR;
        const dist = Math.hypot(st[h * S]! - tx, st[h * S + 1]! - ty, st[h * S + 2]! - tz) * 100;
        rows.push({ mode: mn, site, tone, reachedS: reached, distAt3sCm: dist, events: [...evs] });
        console.log(`${mn.padEnd(10)} ${site.padEnd(9)} ${f(tone, 1).padStart(4)}  ${f(reached, 3).padStart(9)}  ${f(dist, 1).padStart(10)}  ${[...evs].join(',')}`);
        w.dispose();
      }
    }
  }
  out.reach = rows;
}

// ---------------------------------------------------------------- hold
async function hold(): Promise<void> {
  const rows: unknown[] = [];
  const hunch = createHoldPose({ id: 'probe.hunch', pose: { lumbar: { flexion: 20 }, thoracic: { flexion: 15 }, neck: { flexion: 10 } } as never });
  console.log('\n== hold 5 s (after 0.5 s settle): drift = chest drop (cm) over the hold; |τ|/limit = mean motor torque over the joint limit; ff = mean gravity-compensation torque (N·m)');
  console.log('mode       case         tone  fell  drift(cm) lumbarErr kneeErr  |τ|/lim lumbar  knee   hip    ankle   ff lumbar knee');
  for (const mn of modeNames) {
    for (const cs of ['hunch-pinned', 'halfSquat-statue'] as const) {
      for (const tone of [1, 0.5]) {
        const w = await makeWorld(modeOf(mn), 3);
        let ch: Character;
        if (cs === 'hunch-pinned') {
          ch = w.spawnCharacter({ position: [0, 0.4, 0] });
          ch.setPinned('pelvis', true);
          ch.behaviours.start(hunch, { tone }, { fadeIn: 0 });
        } else {
          ch = w.spawnCharacter({ position: [0, 0, 0] });
          ch.behaviours.start(holdPose, { pose: 'crouch', tone }, { fadeIn: 0 });
        }
        const rig = ch.rig, J = rig.jointCount;
        const st = states(w, ch);
        const JT = ['lumbar', 'knee_l', 'hip_l', 'ankle_l'].map((n) => rig.jointIndex(n));
        const tq = new Float32Array(J * 4), err = new Float64Array(J);
        for (let k = 0; k < 30; k++) w.step();
        states(w, ch, st);
        const c0 = st[rig.chest * S + 1]!;
        let minP = Infinity, n = 0;
        const tAcc = new Float64Array(4), eAcc = new Float64Array(2), ffAcc = new Float64Array(2);
        for (let k = 0; k < 300; k++) {
          w.step();
          states(w, ch, st);
          minP = Math.min(minP, st[rig.pelvis * S + 1]!);
          ch.readJointTorques!(tq);
          pdErrors(w, ch, err);
          JT.forEach((j, i) => { tAcc[i] = tAcc[i]! + Math.hypot(tq[4 * j]!, tq[4 * j + 1]!, tq[4 * j + 2]!) / rig.jointMaxTorque[j]!; });
          eAcc[0] = eAcc[0]! + err[JT[0]!]!; eAcc[1] = eAcc[1]! + err[JT[1]!]!;
          const g = muscles(ch).gravityTorque;
          if (g) { ffAcc[0] = ffAcc[0]! + g[JT[0]!]!; ffAcc[1] = ffAcc[1]! + g[JT[1]!]!; }
          n++;
        }
        const drift = (c0 - st[rig.chest * S + 1]!) * 100;
        const fell = cs !== 'hunch-pinned' && minP < 0.5;
        const tm = Array.from(tAcc, (x) => x / n);
        rows.push({ mode: mn, case: cs, tone, fell, driftCm: drift, lumbarErrDeg: eAcc[0]! / n, kneeErrDeg: eAcc[1]! / n, torqueOverLimit: { lumbar: tm[0], knee: tm[1], hip: tm[2], ankle: tm[3] }, ffNm: { lumbar: ffAcc[0]! / n, knee: ffAcc[1]! / n } });
        console.log(`${mn.padEnd(10)} ${cs.padEnd(16)} ${f(tone, 1)}  ${fell ? 'YES' : 'no '}  ${f(drift, 2).padStart(7)}  ${f(eAcc[0]! / n).padStart(7)}  ${f(eAcc[1]! / n).padStart(7)}        ${tm.map((x) => f(x, 3).padStart(6)).join(' ')}  ${f(ffAcc[0]! / n, 1).padStart(6)} ${f(ffAcc[1]! / n, 1).padStart(6)}`);
        w.dispose();
      }
    }
  }
  out.hold = rows;
}

// ---------------------------------------------------------------- cost
async function cost(): Promise<void> {
  const rows: unknown[] = [];
  const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
  console.log('\n== cost: bodyBalanceB standing, the first character also reaching to chest_l (armReach), 600 steps after 60 warm-up; median ms per step; allocated bytes per step over 300 steps');
  console.log('mode       chars  muscles(ms)  total(ms)  alloc B/step');
  for (const mn of modeNames) {
    for (const nC of [1, 6]) {
      const w = await makeWorld(modeOf(mn), 4);
      const chars: Character[] = [];
      for (let i = 0; i < nC; i++) {
        const ch = w.spawnCharacter({ position: [3 * i, 0, 0] });
        ch.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
        if (i === 0) ch.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.1 });
        chars.push(ch);
      }
      for (let k = 0; k < 60; k++) w.step();
      const mus: number[] = [], tot: number[] = [];
      for (let k = 0; k < 600; k++) { w.step(); mus.push(w.timings.muscles); tot.push(w.timings.total); }
      const med = (a: number[]): number => { const b = [...a].sort((x, y) => x - y); return b[b.length >> 1]!; };
      const h0 = heap();
      for (let k = 0; k < 300; k++) w.step();
      const alloc = (heap() - h0) / 300;
      rows.push({ mode: mn, chars: nC, musclesMs: med(mus), totalMs: med(tot), allocBytesPerStep: alloc });
      console.log(`${mn.padEnd(10)} ${String(nC).padStart(5)}  ${f(med(mus), 4).padStart(10)}  ${f(med(tot), 3).padStart(9)}  ${f(alloc, 1).padStart(10)}`);
      w.dispose();
    }
  }
  out.cost = rows;
}

// ---------------------------------------------------------------- determinism
async function det(): Promise<void> {
  const rows: unknown[] = [];
  console.log('\n== determinism: bodyBalanceB + armReach chest_l + a 60 N·s push at 1 s, and a statue at tone 0.5; 3 s; FNV-1a hash of all poses, twice per mode');
  const run = async (mode: MuscleOptions): Promise<string> => {
    const w = await makeWorld(mode, 9);
    const a = w.spawnCharacter({ position: [0, 0, 0] });
    a.behaviours.start(bodyBalanceB, {}, { fadeIn: 0 });
    a.behaviours.start(armReach, { site: 'chest_l', hand: 'right' }, { fadeIn: 0.2 });
    const b = w.spawnCharacter({ position: [3, 0, 0] });
    b.behaviours.start(holdPose, { tone: 0.5 }, { fadeIn: 0 });
    let h = 0x811c9dc5;
    for (let k = 0; k < 180; k++) {
      if (k === 60) a.applyImpulse('spine_upper', [60, 0, 0]);
      w.step();
      const p = w.readPoses();
      const u = new Uint8Array(p.buffer, p.byteOffset, p.byteLength);
      for (let i = 0; i < u.length; i++) { h ^= u[i]!; h = Math.imul(h, 0x01000193) >>> 0; }
    }
    w.dispose();
    return h.toString(16);
  };
  for (const mn of modeNames) {
    const h1 = await run(modeOf(mn)), h2 = await run(modeOf(mn));
    rows.push({ mode: mn, h1, h2, same: h1 === h2 });
    console.log(`${mn.padEnd(10)} ${h1} ${h2} ${h1 === h2 ? 'same' : 'DIFFERENT'}`);
  }
  out.det = rows;
}

console.log(`modes: ${modeNames.map((n) => `${n}=${JSON.stringify(modeOf(n))}`).join('  ')}`);
if (want('sag')) await sag();
if (want('step')) await step();
if (want('pstep')) await pstep();
if (want('stability')) await stability();
if (want('reach')) await reach();
if (want('hold')) await hold();
if (want('cost')) await cost();
if (want('det')) await det();
if (values.json) writeFileSync(values.json, JSON.stringify(out, null, 1));
