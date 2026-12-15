// @ts-nocheck
// limits (c2) hip_l flexion 135 alone: per-part contact force and the hip's sim->clamp angle. [RAGDOM_SPINE=4] npx tsx scripts/dev/s4-hip.ts [deg]
import { createWorld } from '../../src/world/index.js';
import { createPose, setJointAngles, clampJointToLimits, createHoldPose } from '../../src/behaviours/index.js';
import { DEG, quatAngle, readStates, simDelta, spawnPinned } from '../../tests/integration/behaviours/helpers.js';
const deg = Number(process.argv[2] ?? 135);
const world = await createWorld({ seed: 2 });
for (let e = 0; e < Number(process.env.EXTRA ?? 0); e++) spawnPinned(world, -3 * (e + 1), 1.3, 0);
if (process.env.VI) world.backend.setVelocityIterations(Number(process.env.VI));
const ch = spawnPinned(world, 0, 1.3, 6), rig = ch.rig, j = rig.jointIndex('hip_l');
if (process.env.PINSPINE) for (const n of rig.partNames) if (n.startsWith('spine_')) ch.setPinned(n, true);
const req = createPose(rig); const A = process.env.ANG ? Object.fromEntries(Object.entries(JSON.parse(process.env.ANG)).map(([k, v]) => [k, v * DEG])) : { flexion: deg * DEG }; setJointAngles(rig, req, 'hip_l', A, false);
const cl = Float32Array.from(req); clampJointToLimits(rig, cl, j);
const be = world.backend, jid = ch.joints[j]; let drv = '', tgt = '';
const oD = be.setJointDrives.bind(be), oT = be.setJointTargets.bind(be);
be.setJointDrives = (js, p) => { for (let i = 0; i < js.length; i++) if (js[i] === jid) drv += ' | ' + [p[3 * i], p[3 * i + 1], p[3 * i + 2]].map((v) => v.toFixed(2)).join(' '); oD(js, p); };
be.setJointTargets = (js, q) => { for (let i = 0; i < js.length; i++) if (js[i] === jid) tgt += ' | ' + [0, 1, 2, 3].map((k) => q[4 * i + k].toFixed(4)).join(' '); oT(js, q); };
const legB = new Set(['thigh_l', 'shin_l', 'foot_l'].map((n) => ch.bodies[rig.partIndex(n)])); let ext = '';
const oAT = be.addTorque.bind(be), oAF = be.addForce.bind(be);
be.addTorque = (b, t) => { if (legB.has(b)) ext += ` T${b}:${t.map((v) => v.toFixed(2)).join(',')}`; oAT(b, t); };
be.addForce = (b, f, p) => { if (legB.has(b)) ext += ` F${b}:${f.map((v) => v.toFixed(2)).join(',')}`; oAF(b, f, p); };
const calls = {};
const thighId = ch.bodies[rig.partIndex('thigh_l')];
for (const k of Object.getOwnPropertyNames(Object.getPrototypeOf(be)).concat(Object.keys(be))) {
  const f = be[k]; if (typeof f !== 'function' || k === 'constructor' || /^(get|read|last|step)/.test(k)) continue;
  const o = f.bind(be);
  be[k] = (...a) => { const a0 = a[0]; let hit = a0 === jid || a0 === thighId; if (a0 instanceof Int32Array) hit = a0.includes(jid); if (hit) calls[k] = (calls[k] ?? 0) + 1; return o(...a); };
}
globalThis.__calls = calls;
ch.behaviours.start(createHoldPose({ id: 'o', pose: req }), { tone: 1 });
for (let k = 0; k < 120; k++) {
  ext = ''; drv = ''; tgt = ''; world.step();
  if (k % 30 === 29 || k === 119) {
    const D = simDelta(rig, readStates(world, ch), j), f = ch.sensors.partForce;
    const fs = rig.partNames.map((n, i) => [n, f[i]]).filter(([, v]) => v > 0.5).map(([n, v]) => `${n} ${v.toFixed(1)}`);
    { const cc = ch.contacts, other = []; for (let i = 0; i < cc.count; i++) other.push(rig.partNames[cc.part[i]] + (cc.self[i] ? '*' : '') + '>' + cc.other[i] + ' sep ' + cc.separation[i].toFixed(4)); console.log('  contacts', other.join('; ')); }
    console.log(k + 1, 'gap', (quatAngle(req, 4 * j, cl, 4 * j) / DEG).toFixed(2), JSON.stringify({ s: world.timings.substeps, v: world.timings.velocityIterations }), 'toClamp', (quatAngle(D, 0, cl, 4 * j) / DEG).toFixed(2), 'forces', fs.join(', '), 'drive', drv, 'target', tgt, 'ext', ext.slice(0, 300)); { const S = readStates(world, ch); for (const n of ['pelvis', 'thigh_l', 'shin_l']) { const i = rig.partIndex(n) * 13; console.log('  ', n, Array.from(S.slice(i, i + 7)).map((v) => v.toFixed(4)).join(' '), 'w', Array.from(S.slice(i + 10, i + 13)).map((v) => v.toFixed(3)).join(' ')); } } ext = '';
  }
}

console.log(JSON.stringify(globalThis.__calls));
