// @ts-nocheck
/**
 * Dev: re-solve of armReach's presentation poses (the other arm brought forward to meet the reaching hand) for a rig.
 * FK of the left arm at shoulder flexion / abduction / rotation + elbow flexion (definePose anatomy, pelvis fixed), signed
 * clearance (mm, negative = overlap) of the upper arm, forearm and hand to the trunk, neck, head and thighs.
 *   npx tsx scripts/dev/present-solve.ts '[60,-20,40,100]' ...        clearance of the given presentations
 *   npx tsx scripts/dev/present-solve.ts near '[60,-20,40,100]' <minM>   nearest grid poses with clearance >= minM (m)
 *   npx tsx scripts/dev/present-solve.ts grid                           the clearest poses of a coarse grid
 *   npx tsx scripts/dev/present-solve.ts rest                           the falls REST_VARIANTS arm poses (joint DOFs)
 *   npx tsx scripts/dev/present-solve.ts dofs '{"shoulder_r":[80,-15,20],"elbow_r":[30]}'   right arm, joint DOFs
 *   npx tsx scripts/dev/present-solve.ts match '[x,y,z]' '[60,-20,40,100]'   poses near the given one whose hand_l centre (pelvis-fixed
 *                                                                     rest frame) lies within 2.5 cm of x, y, z, with their clearance
 * RAGDOM_SPINE=4 for the 21-part body. The 0.38 m shoulder re-solve matched the clearance the 0.46 m poses had (an arm that
 * rested on the chest rests on it again), then ran the candidates on the real-physics reach table of the arm sites
 * (tests/integration/behaviours/reachTable.ts runReachTable with the sites shoulder/elbow/upperarm/forearm/hand _l/_r, both
 * bodies, also at 20 velocity iterations) with the constants overridden in a scratch copy of armReach.ts.
 */
import { createHumanoid, createRigInfo } from '../../src/rig/index.js';
import { forwardKinematics } from '../../src/behaviours/kinematics.js';
import { definePose } from '../../src/behaviours/index.js';
const rig = createRigInfo(createHumanoid(process.env.RAGDOM_SPINE === '4' ? { spineSegments: 4 } : {}));
const qrot = (q, o, v, inv = false) => { const x = inv ? -q[o] : q[o], y = inv ? -q[o+1] : q[o+1], z = inv ? -q[o+2] : q[o+2], w = q[o+3];
  const tx = 2*(y*v[2]-z*v[1]), ty = 2*(z*v[0]-x*v[2]), tz = 2*(x*v[1]-y*v[0]); return [v[0]+w*tx+y*tz-z*ty, v[1]+w*ty+z*tx-x*tz, v[2]+w*tz+x*ty-y*tx]; };
export function clearance(spec, arms = ['upperarm_l', 'forearm_l', 'hand_l'], poseIn = null) {
  const pose = poseIn ?? definePose(rig, spec); const st = new Float64Array(7 * rig.partCount); const rp = rig.partRestPosition, pl = rig.pelvis;
  forwardKinematics(rig, pose, [rp[3*pl], rp[3*pl+1], rp[3*pl+2]], [0,0,0,1], st, 7);
  const sdf = (i, p) => { const s = rig.def.parts[i].shape, o = 7*i; const l = qrot(st, o+3, [p[0]-st[o], p[1]-st[o+1], p[2]-st[o+2]], true);
    if (s.kind === 'box') { const q = [Math.abs(l[0])-s.halfExtents[0], Math.abs(l[1])-s.halfExtents[1], Math.abs(l[2])-s.halfExtents[2]]; return Math.hypot(Math.max(q[0],0),Math.max(q[1],0),Math.max(q[2],0)) + Math.min(Math.max(...q),0); }
    if (s.kind === 'capsule') { const y = Math.max(-s.halfHeight, Math.min(s.halfHeight, l[1])); return Math.hypot(l[0], l[1]-y, l[2]) - s.radius; }
    if (s.kind === 'sphere') return Math.hypot(...l) - s.radius; return Infinity; };
  let m = Infinity, w = '';
  for (const an of arms) { const a = rig.partIndex(an), s = rig.def.parts[a].shape;
    for (let b = 0; b < rig.partCount; b++) { const bn = rig.partNames[b]; if (!/spine|pelvis|neck|head|thigh/.test(bn)) continue;
      let d = Infinity; for (let k = 0; k <= 40; k++) { const v = qrot(st, 7*a+3, [0, -s.halfHeight + 2*s.halfHeight*k/40, 0]); d = Math.min(d, sdf(b, [st[7*a]+v[0], st[7*a+1]+v[1], st[7*a+2]+v[2]]) - s.radius); }
      if (d < m) { m = d; w = `${an}/${bn}`; } } }
  return [m, w];
}
if (process.argv[2] === 'grid') {
  const out = [];
  for (let f = 40; f <= 90; f += 10) for (let a = -20; a <= 20; a += 10) for (let r = 0; r <= 80; r += 20) for (let e = 80; e <= 130; e += 10) {
    const [m, w] = clearance({ shoulder: { flexion: f, abduction: a, rotation: r }, elbow: { flexion: e } }); out.push([f, a, r, e, m, w]); }
  out.sort((x, y) => y[4] - x[4]);
  for (const o of out.filter((o) => o[4] > 0.005).slice(0, 400)) console.log(o.slice(0, 4).join(','), (1000*o[4]).toFixed(1), o[5]);
} else if (!["near","rest","match"].includes(process.argv[2]) && process.argv[2] !== "dofs") for (const s of process.argv.slice(2)) { const p = JSON.parse(s); const [m, w] = clearance({ shoulder: { flexion: p[0], abduction: p[1], rotation: p[2] }, elbow: { flexion: p[3] } }); console.log(s, (1000*m).toFixed(1), w); }
if (process.argv[2] === 'match') {
  // (PRESENT_LOW: the hand where it was on 0.46 m shoulders, run there with 'fk'; the forearm as far into the belly)
  const handAt = (p) => { const pose = definePose(rig, { shoulder: { flexion: p[0], abduction: p[1], rotation: p[2] }, elbow: { flexion: p[3] } });
    const st = new Float64Array(7 * rig.partCount); const rp = rig.partRestPosition, pl = rig.pelvis;
    forwardKinematics(rig, pose, [rp[3*pl], rp[3*pl+1], rp[3*pl+2]], [0,0,0,1], st, 7); const h = rig.partIndex('hand_l'); return [st[7*h], st[7*h+1], st[7*h+2]]; };
  const [tx, ty, tz] = JSON.parse(process.argv[3]), P = JSON.parse(process.argv[4]); const out = [];
  if (process.argv[5] === 'fk') console.log(handAt(P).map((v) => v.toFixed(3)).join(','));
  else {
    for (let f = P[0] - 15; f <= P[0] + 15; f += 5) for (let a = P[1] - 10; a <= P[1] + 20; a += 5) for (let r = P[2] - 40; r <= P[2] + 10; r += 5) for (let e = P[3] - 15; e <= P[3] + 15; e += 5) {
      const h = handAt([f, a, r, e]), d = Math.hypot(h[0] - tx, h[1] - ty, h[2] - tz);
      if (d < 0.025) { const [m, w] = clearance({ shoulder: { flexion: f, abduction: a, rotation: r }, elbow: { flexion: e } }); out.push([f, a, r, e, d, m, w, Math.hypot(f - P[0], a - P[1], r - P[2], e - P[3])]); } }
    out.sort((x, y) => (x[4] + 0.002 * x[7]) - (y[4] + 0.002 * y[7]));
    for (const o of out.slice(0, 20)) console.log(JSON.stringify(o.slice(0, 4)), `hand ${(1000 * o[4]).toFixed(0)} mm off, clearance ${(1000 * o[5]).toFixed(1)} mm`, o[6]);
  }
}
if (process.argv[2] === 'near') {
  const [F, A, R, E] = JSON.parse(process.argv[3]), min = Number(process.argv[4]); const out = [];
  for (let f = F - 20; f <= F + 20; f += 5) for (let a = A - 10; a <= A + 30; a += 5) for (let r = R - 30; r <= R + 30; r += 10) for (let e = E - 20; e <= E + 20; e += 10) {
    const [m, w] = clearance({ shoulder: { flexion: f, abduction: a, rotation: r }, elbow: { flexion: e } });
    if (m >= min) out.push([f, a, r, e, m, Math.hypot(f - F, a - A, r - R, e - E)]); }
  out.sort((x, y) => x[5] - y[5]); for (const o of out.slice(0, 25)) console.log(JSON.stringify(o.slice(0, 4)), (1000*o[4]).toFixed(1), o[5].toFixed(1));
}

if (process.argv[2] === 'rest') {
  const { REST_VARIANTS } = await import('../../src/behaviours/library/falls/poses.js');
  const { setJointDofs } = await import('../../src/behaviours/anatomy.js');
  const cls = ['prone', 'supine', 'side_l', 'side_r'];
  REST_VARIANTS.forEach((v, ci) => { for (const g of ['armL', 'armR']) v[g].forEach((spec, k) => {
    const pose = definePose(rig, {}); for (const [jn, d] of Object.entries(spec)) { const j = rig.jointIndex(jn); setJointDofs(rig, pose, j, d.map((x) => x * Math.PI / 180), false); }
    const s = g === 'armL' ? 'l' : 'r'; const [m, w] = clearance(null, [`upperarm_${s}`, `forearm_${s}`, `hand_${s}`], pose);
    console.log(cls[ci], g, k, JSON.stringify(spec), (1000 * m).toFixed(1), w); }); });
}
if (process.argv[2] === 'dofs') {
  const { setJointDofs } = await import('../../src/behaviours/anatomy.js');
  for (const s of process.argv.slice(3)) { const spec = JSON.parse(s); const pose = definePose(rig, {});
    for (const [jn, d] of Object.entries(spec)) setJointDofs(rig, pose, rig.jointIndex(jn), d.map((x) => x * Math.PI / 180), false);
    const [m, w] = clearance(null, ['upperarm_r', 'forearm_r', 'hand_r'], pose); console.log(s, (1000 * m).toFixed(1), w); }
}
