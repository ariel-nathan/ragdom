import './tune.js';
/**
 * Stance loop vs physics substeps (dev tool). Quiet standing, then a J N·s push on the pelvis at t = 1 s, at a
 * fixed substep count (boosts counted). Per frame (with --trace): stance ankle / knee drive torque and the
 * feed-forward pair, foot pitch rate, lowest / highest sole corner, CoP margin, pelvis velocity. Summary: RMS
 * foot angular velocity and pelvis speed in quiet standing (0.5-1 s) and late after the push (2.5-4 s), dominant
 * oscillation frequency of the right foot's pitch rate (zero crossings), recovered or not.
 *   npx tsx tests/integration/balance2/substeps.ts [--sub 2] [--J 10] [--dir 0] [--seed 1] [--trace] [--until 3]
 */
import { FIXED_DT, STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createJoltBackend } from '../../../src/backend/jolt/index.js';
import type { BehaviourDef } from '../../../src/behaviours/types.js';
import { bodyBalanceB, MODE_STAND, type BalanceBController } from '../../../src/behaviours/library/balance2/index.js';

const args = process.argv.slice(2);
const opt = (k: string, d: string): string => { const i = args.indexOf(`--${k}`); return i >= 0 && args[i + 1] ? args[i + 1]! : d; };
const sub = Number(opt('sub', '2')), J = Number(opt('J', '10')), dir = Number(opt('dir', '0')), seed = Number(opt('seed', '1'));
const until = Number(opt('until', '3')), trace = args.includes('--trace');

// optional solver iteration counts (--vel / --pos): a backend made with them is handed to the world
const vel = opt('vel', ''), pos = opt('pos', '');
const backend = vel || pos ? await createJoltBackend({ substeps: sub, ...(vel ? { velocityIterations: Number(vel) } : {}), ...(pos ? { positionIterations: Number(pos) } : {}) } as never) : undefined;
const world = await createWorld({ seed, substeps: sub, ...(backend ? { backend } : {}) });
world.addStatic({ name: 'ground', shape: { kind: 'box', halfExtents: [30, 0.5, 30] }, position: [0, -0.5, 0], friction: 0.9 });
const ch = world.spawnCharacter({ position: [0, 0, 0] });
let ctrl: BalanceBController | null = null;
const def = { ...bodyBalanceB, create(p: never, rig: never) { ctrl = bodyBalanceB.create(p, rig) as BalanceBController; return ctrl; } } as unknown as BehaviourDef<object>;
ch.behaviours.start(def, process.env.B2PARAMS ? JSON.parse(process.env.B2PARAMS) : {});
let boosts = 0;
const be = world.backend as unknown as { boostSubsteps: (n: number, f: number) => void };
const ob = be.boostSubsteps.bind(be);
be.boostSubsteps = (n: number, f: number) => { boosts++; ob(n, f); };

const rig = ch.rig, s = ch.sensors;
const st = new Float32Array(rig.partCount * STATE_STRIDE);
const jt = new Float32Array(rig.jointCount * 4);
const jA = rig.jointIndex('ankle_r'), jK = rig.jointIndex('knee_r'), jH = rig.jointIndex('hip_r');
const fR = rig.footR, pel = rig.pelvis;
const win = { q: [0, 0, 0], p: [0, 0, 0] }; // sum w², sum v², n
const gap: number[][] = []; // [copDes x, measured cop x] per frame, 2.5-4 s
let prevSign = 0, crossings = 0, crossN = 0, maxPelV = 0, physMs = 0;
const n = Math.round(until / FIXED_DT);
const f2 = (x: number, d = 2): string => (Number.isFinite(x) ? x.toFixed(d) : 'nan');
for (let i = 1; i <= n; i++) {
  const t = i * FIXED_DT;
  if (Math.abs(t - 1) < FIXED_DT / 2 && J > 0) {
    const a = (dir * Math.PI) / 180;
    ch.applyImpulse('pelvis', [Math.sin(a) * J, 0, Math.cos(a) * J]);
  }
  world.step();
  physMs += world.timings.physics;
  world.backend.readStates(ch.bodies, st);
  const o = fR * STATE_STRIDE, po = pel * STATE_STRIDE;
  const wx = st[o + 10]!, wy = st[o + 11]!, wz = st[o + 12]!;
  const w2 = wx * wx + wy * wy + wz * wz;
  const pv = Math.hypot(st[po + 7]!, st[po + 9]!);
  const bucket = t >= 0.5 && t < 1 ? win.q : t >= 2.5 && t < 4 ? win.p : null;
  if (bucket) { bucket[0]! += w2; bucket[1]! += pv * pv; bucket[2]!++; }
  if (t >= 0.5 && t < 1) {
    const sg = Math.sign(wx);
    if (sg !== 0 && prevSign !== 0 && sg !== prevSign) crossings++;
    if (sg !== 0) prevSign = sg;
    crossN++;
  }
  if (t > 1) maxPelV = Math.max(maxPelV, pv);
  if (t >= Number(process.env.GAP0 ?? 2.5) && t < Number(process.env.GAP1 ?? 4) && s.cop && Number.isFinite(s.cop[0]!)) gap.push(process.env.CEST ? [ctrl!.debug.copDes[0]!, ctrl!.debug.copEst[0]!, ctrl!.debug.copDes[1]!, ctrl!.debug.copEst[1]!] : [ctrl!.debug.copDes[0]!, s.cop[0]!, ctrl!.debug.copDes[1]!, s.cop[2]!]);
  if (trace && ch.readJointTorques) {
    ch.readJointTorques(jt);
    const d = ctrl!.debug;
    const cc = s.footR.cornerClearance;
    let lo = Infinity, hi = -Infinity;
    if (cc) for (let k = 0; k < 4; k++) { lo = Math.min(lo, cc[k]!); hi = Math.max(hi, cc[k]!); }
    const mag = (a: ArrayLike<number>, k: number): number => Math.hypot(a[k]!, a[k + 1]!, a[k + 2]!);
    console.log(`${f2(t, 3)} m${d.mode} ankD ${f2(jt[4 * jA]!, 0)},${f2(jt[4 * jA + 2]!, 0)}${jt[4 * jA + 3]! > 0.5 ? '*' : ' '} ankFF ${f2(d.ffJoint[3 * jA]!, 0)},${f2(d.ffJoint[3 * jA + 2]!, 0)} kneD ${f2(mag(jt, 4 * jK), 0)} kneFF ${f2(mag(d.ffJoint, 3 * jK), 0)} hipD ${f2(mag(jt, 4 * jH), 0)} hipFF ${f2(mag(d.ffJoint, 3 * jH), 0)} wR ${f2(wx)},${f2(wy)},${f2(wz)} cR ${f2(lo * 1000, 1)}/${f2(hi * 1000, 1)}mm cm ${f2((s.footR.copMargin ?? NaN) * 100, 1)} ld ${f2(s.footR.load)} pv ${f2(st[po + 7]!, 3)},${f2(st[po + 9]!, 3)}`);
  }
}
const rms = (b: number[], k: number): number => Math.sqrt(b[k]! / Math.max(1, b[2]!));
const d = ctrl!.debug;
const ok = d.mode === MODE_STAND && d.totalSteps === 0;
console.log(`sub ${sub} J ${J} dir ${dir} seed ${seed}: quiet |w_foot| rms ${f2(rms(win.q, 0))} rad/s, pelvis v rms ${f2(rms(win.q, 1), 3)}; after push |w_foot| ${f2(rms(win.p, 0))}, pelvis v rms ${f2(rms(win.p, 1), 3)} max ${f2(maxPelV, 3)}; foot pitch-rate zero crossings ${crossings} in ${f2(crossN * FIXED_DT)} s (~${f2(crossings / 2 / (crossN * FIXED_DT), 1)} Hz at 60 Hz sampling); steps ${d.totalSteps} mode ${d.mode} upright ${f2(s.uprightness)} ${ok ? 'HELD' : ''} boosts ${boosts} phys ${f2(physMs / n, 2)} ms`);
if (gap.length > 10) {
  // commanded vs realised CoP: mean offset, RMS of the difference, and the lag (frames) of best correlation
  for (const [ax, name] of [[0, 'x'], [2, 'z']] as const) {
    const a = gap.map((g) => g[ax]!), b = gap.map((g) => g[ax + 1]!);
    const ma = a.reduce((p, c) => p + c, 0) / a.length, mb = b.reduce((p, c) => p + c, 0) / b.length;
    let best = -Infinity, lag = 0;
    for (let L = 0; L <= 12; L++) {
      let c = 0;
      for (let i = L; i < a.length; i++) c += (a[i - L]! - ma) * (b[i]! - mb);
      if (c > best) { best = c; lag = L; }
    }
    const rd = Math.sqrt(a.reduce((p, c, i) => p + (c - b[i]!) ** 2, 0) / a.length);
    const sa = Math.sqrt(a.reduce((p, c) => p + (c - ma) ** 2, 0) / a.length), sb = Math.sqrt(b.reduce((p, c) => p + (c - mb) ** 2, 0) / b.length);
    console.log(`  CoP ${name}: commanded - measured mean ${f2((ma - mb) * 1000, 1)} mm, rms diff ${f2(rd * 1000, 1)} mm, std cmd ${f2(sa * 1000, 1)} / meas ${f2(sb * 1000, 1)} mm, measured lags by ${lag} frames`);
  }
}
