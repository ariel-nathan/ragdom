/** Dev: what the hips do while walking. Per leg role (single support: stance early = foot ahead of the COM, stance
 *  late = foot behind it, swing; double support: leading, trailing), from 3 s to 0.5 s before a fall:
 *  hip pitch target vs actual (deg, flexion +, D_j about world X; heading 0), the hip feed-forward pitch torque by source
 *  (stance support force / trunk attitude / gravity+swing; N·m, sign: + flexes the thigh), the applied hip PD torque
 *  (magnitude, N·m) and its saturation fraction, and the trunk pitch error (deg).
 *    tsx scripts/dev/loco-hip-trace.ts <v> [seed] [params JSON] [--series t0 t1 | --end (the last 0.7 s before a fall)]
 */
import { createWorld } from '../../src/world/index.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { CharacterController } from '../../src/behaviours/library/locomotion/index.js';

const V = +(process.argv[2] ?? '1'), seed = +(process.argv[3] ?? '1'), extra = JSON.parse(process.argv[4] ?? '{}');
const si = process.argv.indexOf('--series'), auto = process.argv.includes('--end');
let s0 = si > 0 ? +process.argv[si + 1]! : -1, s1 = si > 0 ? +process.argv[si + 2]! : -1;
const world = await createWorld({ seed });
const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
const cc = new CharacterController(c, { params: { recoverHandOver: 0, ...extra } as never });
const rig = c.rig, st = c.sensors.states, J = rig.jointCount;
const hipJ = [rig.jointIndex('hip_l'), rig.jointIndex('hip_r')];
const jt = new Float32Array(J * 4);

// q helpers (xyzw)
function qmul(a: number[], b: number[]): number[] {
  return [a[3]! * b[0]! + a[0]! * b[3]! + a[1]! * b[2]! - a[2]! * b[1]!, a[3]! * b[1]! - a[0]! * b[2]! + a[1]! * b[3]! + a[2]! * b[0]!,
    a[3]! * b[2]! + a[0]! * b[1]! - a[1]! * b[0]! + a[2]! * b[3]!, a[3]! * b[3]! - a[0]! * b[0]! - a[1]! * b[1]! - a[2]! * b[2]!];
}
const conj = (a: number[]): number[] => [-a[0]!, -a[1]!, -a[2]!, a[3]!];
const partQ = (p: number): number[] => [st[p * 13 + 3]!, st[p * 13 + 4]!, st[p * 13 + 5]!, st[p * 13 + 6]!];
const restQ = (p: number): number[] => [rig.partRestRotation[4 * p]!, rig.partRestRotation[4 * p + 1]!, rig.partRestRotation[4 * p + 2]!, rig.partRestRotation[4 * p + 3]!];
/** flexion angle (deg) of a D quaternion: −(rotation about +X), swing-twist about X */
const flex = (q: number[]): number => { const s = q[3]! < 0 ? -1 : 1; return -2 * Math.atan2(s * q[0]!, s * q[3]!) * 180 / Math.PI; };

type Acc = { n: number; err: number; errAbs: number[]; tgt: number; act: number; ff: number[]; ffPk: number[]; pd: number; pdPk: number; sat: number; trunk: number };
const roles = ['SS stance early', 'SS stance late', 'SS swing', 'DS leading', 'DS trailing'];
const acc: Acc[] = roles.map(() => ({ n: 0, err: 0, errAbs: [], tgt: 0, act: 0, ff: [0, 0, 0, 0], ffPk: [0, 0, 0, 0], pd: 0, pdPk: 0, sat: 0, trunk: 0 }));
const rows: { t: number; r: Float64Array }[] = [];
const T = 15;
let fell = -1;
for (let i = 0; i < 60 * T; i++) {
  const t = i / 60; cc.setVelocity(0, t > 1 ? V : 0);
  world.step(); cc.update();
  if (cc.state.mode === 'fallen' || c.sensors.com[1]! < 0.6) { fell = t; break; }
  const d = cc.loco?.debug;
  if (!d || t < 3) continue;
  const haveT = !!c.readJointTorques && c.readJointTorques(jt);
  const comZ = c.sensors.com[2]!;
  // trunk pitch error: pelvis forward axis pitch (deg); the commanded lean is small, report the absolute pitch
  const pq = partQ(rig.pelvis), fz = 1 - 2 * (pq[0]! * pq[0]! + pq[1]! * pq[1]!), fy = 2 * (pq[1]! * pq[2]! - pq[3]! * pq[0]!);
  const trunkPitch = Math.atan2(-fy, fz) * 180 / Math.PI; // + = leaning forward
  const row = new Float64Array(2 * 8);
  for (let k = 0; k < 2; k++) {
    const j = hipJ[k]!, child = rig.jointChild[j]!, parent = rig.partParent[child]!;
    const Dact = qmul(qmul(qmul(restQ(parent), conj(partQ(parent))), partQ(child)), conj(restQ(child)));
    const Dt = [d.hipPose[4 * k]!, d.hipPose[4 * k + 1]!, d.hipPose[4 * k + 2]!, d.hipPose[4 * k + 3]!];
    const a = flex(Dact), g = flex(Dt);
    const foot = k === 0 ? c.sensors.footL : c.sensors.footR, other = k === 0 ? c.sensors.footR : c.sensors.footL;
    let role: number;
    if (d.phase === 1) role = d.swingSide === k ? 2 : (foot.position[2]! > comZ ? 0 : 1);
    else role = foot.position[2]! > other.position[2]! ? 3 : 4;
    const q = acc[role]!;
    q.n++; q.err += g - a; q.errAbs.push(Math.abs(g - a)); q.tgt += g; q.act += a; q.trunk += trunkPitch;
    // feed-forward on the thigh about world X: flexion is −X, so + flexes = −x
    for (let s = 0; s < 3; s++) { const x = -d.hipFF[9 * k + 3 * s]!; q.ff[s]! += x; q.ffPk[s] = Math.max(q.ffPk[s]!, Math.abs(x)); }
    const tot = -(d.hipFF[9 * k]! + d.hipFF[9 * k + 3]! + d.hipFF[9 * k + 6]!);
    q.ff[3]! += tot; q.ffPk[3] = Math.max(q.ffPk[3]!, Math.abs(tot));
    if (haveT) {
      const m = Math.hypot(jt[4 * j]!, jt[4 * j + 1]!, jt[4 * j + 2]!);
      q.pd += m; q.pdPk = Math.max(q.pdPk, m); q.sat += jt[4 * j + 3]! > 0 ? 1 : 0;
      row[8 * k + 5] = m; row[8 * k + 6] = jt[4 * j + 3]!;
    }
    row[8 * k] = role; row[8 * k + 1] = g; row[8 * k + 2] = a;
    row[8 * k + 3] = -d.hipFF[9 * k + 3]!; row[8 * k + 4] = tot; row[8 * k + 7] = trunkPitch;
  }
  rows.push({ t, r: row });
}
// drop the last 0.5 s before a fall from the means? keep it simple: the series shows the end; means use everything
console.log(`v ${V} seed ${seed} ${JSON.stringify(extra)}: ${fell < 0 ? `held ${T} s` : `fell at ${fell.toFixed(2)} s`}`);
console.log('role               n    tgt   act  err |err|p50 p90  | ff pitch mean (stance trunk rest total)  peak(|.|)          | PD mean peak sat | trunk');
for (let r = 0; r < roles.length; r++) {
  const q = acc[r]!; if (!q.n) continue;
  const e = q.errAbs.sort((x, y) => x - y), p = (f: number) => e[Math.min(e.length - 1, Math.floor(f * e.length))]!;
  const m = (x: number) => (x / q.n).toFixed(0).padStart(5);
  console.log(`${roles[r]!.padEnd(16)} ${String(q.n).padStart(4)} ${m(q.tgt)} ${m(q.act)} ${m(q.err)} ${p(0.5).toFixed(0).padStart(4)} ${p(0.9).toFixed(0).padStart(4)}  | ${q.ff.map(m).join('')}  ${q.ffPk.map((x) => x.toFixed(0).padStart(5)).join('')} | ${m(q.pd)} ${q.pdPk.toFixed(0).padStart(5)} ${(q.sat / q.n).toFixed(2)} | ${m(q.trunk)}`);
}
if (auto && fell > 0) { s0 = fell - 0.7; s1 = fell; }
if (s0 >= 0) {
  console.log('t      | L role tgt act trunkFF ffTot PD sat | R role tgt act trunkFF ffTot PD sat | trunk pitch');
  for (const { t, r } of rows) {
    if (t < s0 || t > s1) continue;
    const f = (k: number) => `${roles[r[8 * k]!]!.slice(0, 11).padEnd(11)} ${r[8 * k + 1]!.toFixed(0).padStart(4)} ${r[8 * k + 2]!.toFixed(0).padStart(4)} ${r[8 * k + 3]!.toFixed(0).padStart(5)} ${r[8 * k + 4]!.toFixed(0).padStart(5)} ${r[8 * k + 5]!.toFixed(0).padStart(4)} ${r[8 * k + 6]!.toFixed(0)}`;
    console.log(`${t.toFixed(2)} | ${f(0)} | ${f(1)} | ${r[7]!.toFixed(1)}`);
  }
}
