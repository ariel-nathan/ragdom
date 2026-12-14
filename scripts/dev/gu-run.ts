// @ts-nocheck
// Dev driver for bodyGetUp: push from DIR deg (J N·s) at 1 s, startFall on balanceLost, GetUpHost (auto), print events and a
// trace every 0.5 s. Usage: npx tsx scripts/dev/gu-run.ts [dir=0] [seed=1] [seconds=30] [paramsJson]
import { createWorld } from '../../src/world/index.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';
import { GetUpHost, getUpImpl } from '../../src/behaviours/library/getup/index.js';
import { PRONE_PLAN, ROLL_PLAN, SEATED_PLAN } from '../../src/behaviours/library/getup/plans.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';

const dir = Number(process.argv[2] ?? 0), seed = Number(process.argv[3] ?? 1), secs = Number(process.argv[4] ?? 30), J = Number(process.env.J ?? 150);
const params = JSON.parse(process.argv[5] ?? '{}');
const DEG = Math.PI / 180;
// GU_PATCH='{"push":{"pose":{"hip_l":[90]}, "minTime":2}}' merges into the named stages (pose merged joint-wise)
const patch = JSON.parse(process.env.GU_PATCH ?? '{}');
for (const st of [...PRONE_PLAN, ...ROLL_PLAN, ...SEATED_PLAN]) {
  const p = patch[st.name]; if (!p) continue;
  for (const [k, v] of Object.entries(p)) { if (k === 'pose') st.pose = { ...st.pose, ...v }; else st[k] = v; }
}
const w = await createWorld({ seed });
const c = spawnOnTerrain(w, flatTerrain(w), {});
c.behaviours.start(bodyBalanceB);
holdSpawnPose(c);
const rig = c.rig, pi = (n) => rig.partNames.indexOf(n);
const host = new GetUpHost(c, { params });
let fell = false, maxIdx = -1, maxName = '', maxAcc = 0;
for (let i = 0; i < secs * 60; i++) {
  if (i === 60) { const a = dir * DEG; c.applyImpulse('spine_upper', [Math.sin(a) * J, 0, Math.cos(a) * J]); }
  w.step();
  if (!fell && c.behaviours.events.some((e) => e.type === 'balanceLost')) { fell = true; startFall(c); }
  { const g = getUpImpl(host.getUp); if (g) maxAcc = Math.max(maxAcc, g.debug.maxAccel); }
  host.update();
  for (const e of c.behaviours.events) if (e.type === 'getUp' && e.data.plan === 'prone' && e.data.index > maxIdx) { maxIdx = e.data.index; maxName = e.data.stage; }
  for (const e of c.behaviours.events) if (!process.env.QUIET && /getUp|atRest|balanceLost|fallStart/.test(e.type)) console.log((i / 60).toFixed(2), e.type, JSON.stringify(e.data ?? {}));
  if (i % 15 === 0 && process.env.GEOM && i / 60 >= Number(process.env.GEOM)) {
    const st = c.sensors.states, P = pi('pelvis') * 13, f = (n) => { const k = pi(n) * 13; return `${n}(${(st[k] - st[P]).toFixed(2)},${st[k + 1].toFixed(2)},${(st[k + 2] - st[P + 2]).toFixed(2)})`; };
    console.log('  G', (i / 60).toFixed(2), 'pelvis', st[P].toFixed(2), st[P + 1].toFixed(2), st[P + 2].toFixed(2), 'com', (c.sensors.com[0] - st[P]).toFixed(2), (c.sensors.com[2] - st[P + 2]).toFixed(2), ['spine_upper', 'head', 'hand_l', 'hand_r', 'shin_l', 'shin_r', 'foot_l', 'foot_r'].map(f).join(' '));
  }
  if (i % 30 === 0 && process.env.TRACE) {
    const s = c.sensors, st = s.states, F = (n) => (s.partForce?.[pi(n)] ?? 0), y = (n) => st[pi(n) * 13 + 1].toFixed(2);
    const g = getUpImpl(host.getUp); const A = (j, d = 0) => { const a = c.sensors.states; return ''; };
    console.log('   ', (i / 60).toFixed(2), host.state, g ? g.debug.stageName : '-', 'pel', y('pelvis'), 'ch', y('spine_upper'), 'up', s.chestUp[1].toFixed(2), 'pl', s.pelvisLeft[1].toFixed(2), 'cl', s.chestLeft[1].toFixed(2), s.posture,
      'H', (F('hand_l') + F('forearm_l') + F('hand_r') + F('forearm_r')).toFixed(0), 'K', F('shin_l').toFixed(0), F('shin_r').toFixed(0), 'Ft', F('foot_l').toFixed(0), F('foot_r').toFixed(0),
      'v', s.maxPartSpeed.toFixed(2), g ? `e ${g.debug.fbErr.toFixed(3)} ${g.debug.fbLat.toFixed(3)}` : '');
  }
}
console.log('RESULT dir', dir, 'seed', seed, 'furthest', maxIdx, maxName, 'maxAcc', maxAcc.toFixed(1), 'counts', JSON.stringify(host.counts), 'state', host.state, 'pelvis', c.sensors.states[pi('pelvis') * 13 + 1].toFixed(2), c.sensors.posture);
