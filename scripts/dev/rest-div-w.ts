// @ts-nocheck
// Worker of scripts/dev/rest-div.ts (scenario-pool protocol): runs one fall (a phase 3 protective scenario, or a fall out of
// animated walking `walk-<v>-<dir>-<J>`) for DUR s and returns the final rest: class (getup classify), the fall's own rest
// class, a pose descriptor (anatomical joint angles, deg) and every part's world position (for the pose sheet).
// Fall params from P3_FALL (JSON) apply to both kinds.
import { parentPort } from 'node:worker_threads';
import { runScenario } from '../../src/harness/runner.js';
import { PHASE3_SCENARIOS, phase3HeightAt } from '../../src/harness/scenarios/phase3/index.js';
import { createWorld } from '../../src/world/index.js';
import { measurePose } from '../../src/behaviours/library/falls/fall.js';
import { getJointAngles } from '../../src/behaviours/anatomy.js';
import { classifyFeatures, classifyParts, makeFeatures, measureFeatures } from '../../src/behaviours/library/getup/classify.js';
import { STATE_STRIDE } from '../../src/core/types.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain, holdSpawnPose } from '../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion } from '../../src/behaviours/library/locomotion/animated/index.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';

const byName = new Map(PHASE3_SCENARIOS.map((s) => [s.name, s]));
const DUR_EXTRA = Number(process.env.RD_EXTRA ?? 3);
const OVR = process.env.P3_FALL ? JSON.parse(process.env.P3_FALL) : {};
const D = 180 / Math.PI;

function describe(c, heightAt, fallImpl) {
  const rig = c.rig, st = c.sensors.states, J = rig.jointCount;
  const P = new Float32Array(4 * J);
  measurePose(rig, st, P);
  const ang = {}, o = {};
  for (let j = 0; j < J; j++) {
    const n = rig.jointNames[j];
    if (!/^(hip|knee|shoulder|elbow|lumbar|thoracic|neck|head|spine)/.test(n)) continue;
    const a = getJointAngles(rig, P, j, o);
    ang[n] = Object.fromEntries(Object.entries(a).map(([k, v]) => [k, +(v * D).toFixed(1)]));
  }
  const parts = classifyParts(rig), f = makeFeatures();
  const pel = rig.pelvis * STATE_STRIDE;
  const gy = heightAt(st[pel], st[pel + 2]);
  measureFeatures(parts, rig.partRestRotation, st, c.sensors.partForce, gy, f);
  const cls = classifyFeatures(f);
  const pos = [];
  for (let i = 0; i < rig.partCount; i++) { const q = i * STATE_STRIDE; pos.push(+st[q].toFixed(3), +(st[q + 1] - gy).toFixed(3), +st[q + 2].toFixed(3)); }
  let maxSpeed = 0;
  for (let i = 0; i < rig.partCount; i++) { const q = i * STATE_STRIDE + 7; maxSpeed = Math.max(maxSpeed, Math.hypot(st[q], st[q + 1], st[q + 2])); }
  let lowest = Infinity;
  for (let i = 0; i < rig.partCount; i++) { const q = i * STATE_STRIDE; lowest = Math.min(lowest, st[q + 1] - heightAt(st[q], st[q + 2])); }
  return {
    cls, posture: c.sensors.posture, fallRest: fallImpl ? ['prone', 'supine', 'side_l', 'side_r'][fallImpl.debug.restClass] ?? 'none' : 'none',
    fallPhase: fallImpl ? fallImpl.debug.phase : -1, chestUpY: +c.sensors.chestUp[1].toFixed(2), ang, pos, parts: rig.partNames, maxSpeed: +maxSpeed.toFixed(3), lowest: +lowest.toFixed(3),
  };
}

async function runPhase3(name, seed) {
  const base = byName.get(name);
  if (!base) throw new Error('unknown scenario ' + name);
  const heightAt = phase3HeightAt(name);
  let impl = null, out = null, step = 0, settling = '', impact = '', rollDone = '', fallStep = -1, lastFast = -1;
  const dur = base.duration + DUR_EXTRA, N = Math.round(dur * 60), N0 = Math.round(base.duration * 60);
  const sc = { ...base, duration: dur, onAfterStep(ctx) {
    base.onAfterStep?.(ctx); step++;
    const l = ctx.character.behaviours.layers.find((x) => x.behaviour === 'bodyFall' && x.status === 'running');
    if (l) { impl = l.impl; if (fallStep < 0) fallStep = step; }
    if (fallStep >= 0 && step < N0 && ctx.character.sensors.maxPartSpeed > 0.1) lastFast = step;
    for (const e of ctx.character.behaviours.events) {
      if (e.type === 'settling' && !settling) settling = e.data.posture;
      if (e.type === 'impact' && !impact) impact = e.data.part;
      if (e.type === 'rollDone' && !rollDone) rollDone = e.data.posture;
    }
    if (step === N) { out = describe(ctx.character, heightAt, impl); out.settling = settling; out.impact = impact; out.rollDone = rollDone; out.ttr = fallStep < 0 ? -1 : (lastFast - fallStep + 1) / 60; out.pick = impl ? Array.from(impl.debug.restPick) : []; }
  } };
  await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [seed] });
  return out;
}

/** walk-<v>-<dirDeg>-<J>: animated walking at v m/s, pelvis push J N·s at T0+3 (+ seed gait-phase offset) toward dirDeg in the walker's frame. */
async function runWalk(name, seed) {
  const [, vs, ds, js] = name.split('-');
  const v = Number(vs), deg = Number(ds), J = Number(js);
  const world = await createWorld({ seed });
  const terrain = flatTerrain(world);
  const c = spawnOnTerrain(world, terrain, { heading: 0 });
  c.behaviours.start(bodyBalanceB);
  holdSpawnPose(c);
  const anim = new AnimatedLocomotion(world, c, {});
  const T0 = 0.5;
  let rs = (seed * 2654435761) >>> 0;
  const rnd = () => { rs = (Math.imul(rs, 1664525) + 1013904223) >>> 0; return rs / 4294967296; };
  const tPush = T0 + 3 + 0.7 * rnd();
  const n = Math.round((tPush + 7 + DUR_EXTRA) / (1 / 60));
  let impl = null, passed = false, settling = '';
  for (let i = 0; i < n; i++) {
    const t = i / 60;
    if (i === Math.round(T0 * 60)) anim.enable();
    anim.setCommand(t > T0 + 0.2 ? v : 0, 0);
    if (i === Math.round(tPush * 60)) {
      const a = deg * Math.PI / 180, hd = anim.heading, ch = Math.cos(hd), sh = Math.sin(hd), lx = Math.sin(a), lz = Math.cos(a);
      c.applyImpulse('pelvis', [(ch * lx + sh * lz) * J, 0, (-sh * lx + ch * lz) * J]);
    }
    world.step();
    anim.update();
    const l = c.behaviours.layers.find((x) => x.behaviour === 'bodyFall' && x.status === 'running');
    for (const e of c.behaviours.events) if (e.type === 'settling' && !settling) settling = e.data.posture;
    if (l) { impl = l.impl; if (!passed) { passed = true; if (Object.keys(OVR).length) startFall(c, OVR); } }
  }
  const out = describe(c, () => 0, impl);
  out.animMode = anim.mode; out.settling = settling;
  anim.dispose?.();
  world.dispose();
  return out;
}

parentPort.on('message', (t) => {
  if (t === 'exit') process.exit(0);
  const p = t.scenario.startsWith('walk-') ? runWalk(t.scenario, t.seed) : runPhase3(t.scenario, t.seed);
  p.then(
    (a) => parentPort.postMessage({ id: t.id, scenario: t.scenario, seed: t.seed, pass: true, wallMs: 0, steps: 0, checks: [], analysis: a }),
    (err) => parentPort.postMessage({ id: t.id, scenario: t.scenario, seed: t.seed, pass: false, wallMs: 0, steps: 0, checks: [{ name: String(err?.stack ?? err).slice(0, 400), pass: false }] }),
  );
});
parentPort.postMessage('ready');
