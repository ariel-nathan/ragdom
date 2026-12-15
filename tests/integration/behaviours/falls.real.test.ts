/**
 * bodyFall on the real world: the hand-over entry points (startFall idempotent, startDescent from a running balance
 * with consciousness below 1 does not stand up first).
 */
import { describe, expect, it } from 'vitest';
import { createWorld } from '../../../src/world/index.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { startDescent, startFall } from '../../../src/behaviours/library/falls/index.js';
import { armsCounterbalance } from '../../../src/behaviours/library/armsCounterbalance.js';
import { breathe } from '../../../src/behaviours/library/breathe.js';
import { flinch } from '../../../src/behaviours/library/flinch.js';
import { relax } from '../../../src/behaviours/library/relax.js';
import { InjuryDirector } from '../../../src/behaviours/library/injury/index.js';
import { PRIORITY } from '../../../src/behaviours/types.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { runScenario, type AfterStepScenario } from '../../../src/harness/runner.js';
import type { ScenarioContext } from '../../../src/harness/types.js';
import { PHASE3_SCENARIOS } from '../../../src/harness/scenarios/phase3/index.js';
import { measureJoint, measurePose } from '../../../src/behaviours/library/falls/fall.js';
import { easeModes, easePose } from '../../../src/behaviours/library/falls/ease.js';
import { defaultHumanoid, spineSplitOf } from '../../../src/rig/variants.js';

// The rest-ease and rest-unload tests need a phase 3 run that ends in the state they act on (joints at their limits /
// seated on locked straight arms). Which run does that depends on the body: today's 19-part rig and the four-segment
// spine variant (RAGDOM_SPINE=4) end those runs differently, so each body has its own case. The checks are the same.
const SPLIT = spineSplitOf(defaultHumanoid()) !== undefined;
const EASE_CASE = SPLIT ? { name: 'p3-push100-315@protective', seed: 1 } : { name: 'p3-push100-315@protective', seed: 9 };
const PROP_CASE = SPLIT ? { name: 'p3-ledge-backward@protective', seed: 1 } : { name: 'p3-slope-up-backward@protective', seed: 2 };

describe('bodyFall entry points (real world)', () => {
  it('a second startFall on a falling character returns the running layer and only updates live params', async () => {
    const w = await createWorld({ seed: 2 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 30; i++) w.step();
    const a = startFall(c, { start: 'direct' });
    for (let i = 0; i < 3; i++) w.step();
    const b = startFall(c, { strength: 0.5 });
    expect(b).toBe(a);
    expect(c.behaviours.layers.filter((l) => l.behaviour === 'bodyFall' && l.status === 'running').length).toBe(1);
    w.dispose();
  });

  it('startDescent from a sinking balance at consciousness 0.6: the pelvis never rises above its height at the call', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    const bal = c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    const P = c.rig.pelvis * 13 + 1;
    let y0 = 0, maxY = -Infinity;
    for (let i = 0; i < 360; i++) {
      if (i === 30) bal.setParams?.({ sink: 1 } as never);
      if (i === 180) { y0 = c.sensors.states[P]!; startDescent(c, { strength: 0.6, consciousness: 0.6 }); }
      w.step();
      if (i >= 180) maxY = Math.max(maxY, c.sensors.states[P]!);
    }
    // measured before the fix: 0.826 m at the call, 0.891 m 0.25 s later (blended against the standing rest pose)
    expect(maxY - y0).toBeLessThan(0.01);
    w.dispose();
  });

  it('a capability arriving after the start cuts the remaining fade-in: full weight on the next step', async () => {
    const w = await createWorld({ seed: 3 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 30; i++) w.step();
    const a = startFall(c, {}); // unimpaired: FALL_FADE_IN 0.05 (3 steps)
    w.step();
    expect(a.weight).toBeLessThan(0.5);
    startFall(c, { injuredLegL: true, capLegL: 0 });
    w.step();
    expect(a.weight).toBe(1);
    w.dispose();
  });

  it('the fall handle sets one joint capability (by index or name), cuts the fade-in, and rejects unknown joints', async () => {
    const w = await createWorld({ seed: 3 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 30; i++) w.step();
    const h = startFall(c, {});
    w.step();
    expect(h.weight).toBeLessThan(0.5);
    const knee = c.rig.jointNames.indexOf('knee_l'), hip = c.rig.jointNames.indexOf('hip_l');
    h.setJointCapability('knee_l', 0);
    w.step();
    expect(h.weight).toBe(1);
    const impl = (h as unknown as { impl: { jointCap(j: number): number } }).impl;
    expect(impl.jointCap(knee)).toBe(0);
    expect(impl.jointCap(hip)).toBe(1);
    h.setJointCapability(knee, -1);
    expect(impl.jointCap(knee)).toBe(1);
    expect(startFall(c, {}).setJointCapability).toBe(h.setJointCapability);
    expect(() => h.setJointCapability('nope', 0)).toThrow(RangeError);
    w.dispose();
  });

  it('startFall stops every body-owning layer below it by priority band and keeps condition and reaction layers', async () => {
    const w = await createWorld({ seed: 4 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    const bal = c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    const idle = c.behaviours.start(breathe, {}, { priority: PRIORITY.idle });
    const arms = c.behaviours.start(armsCounterbalance, {}, { priority: PRIORITY.upperBody });
    const cond = c.behaviours.start(relax, {}, { priority: PRIORITY.condition }); // stands in for a tone-scaling condition layer
    const react = c.behaviours.start(flinch, {}, { priority: PRIORITY.reaction });
    for (let i = 0; i < 10; i++) w.step();
    startFall(c, { start: 'direct' });
    expect([bal.status, idle.status, arms.status]).toEqual(['stopped', 'stopped', 'stopped']);
    expect(cond.status).not.toBe('stopped');
    expect(react.status).not.toBe('stopped');
    w.dispose();
  });

  it('koRelease: knocked out standing, every motor off and the body falls asleep (all part speeds exactly 0) within 6 s', async () => {
    const w = await createWorld({ seed: 3 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 30; i++) w.step();
    startFall(c, { start: 'direct', consciousness: 0, koRelease: true });
    let maxTone = 0;
    for (let i = 0; i < 360; i++) {
      w.step();
      if (i >= 6) for (let j = 0; j < c.rig.jointCount; j++) maxTone = Math.max(maxTone, c.control.tone[j]! * c.control.toneScale[j]!);
    }
    expect(maxTone).toBe(0);
    let v = 0;
    for (let p = 0; p < c.rig.partCount; p++) for (let k = 7; k < 13; k++) v = Math.max(v, Math.abs(c.sensors.states[p * 13 + k]!));
    expect(v).toBe(0);
    w.dispose();
  });

  it('koRelease: a knockout during the staged descent wait releases the balance at once and abandons the descent', async () => {
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), {});
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    for (let i = 0; i < 60; i++) w.step();
    startDescent(c, { descendFeedback: 1, descendRoute: 'sit', descendWait: 5, descendBeginTime: 5, koRelease: true });
    for (let i = 0; i < 10; i++) w.step();
    // still waiting: the balance holds the body
    expect(c.behaviours.layers.some((l) => l.behaviour === 'bodyBalanceB' && l.status === 'running')).toBe(true);
    startFall(c, { consciousness: 0 });
    const types: string[] = [];
    for (let i = 0; i < 3; i++) { w.step(); for (const e of c.behaviours.events) types.push(e.type + ':' + String((e.data as { reason?: string } | undefined)?.reason ?? '')); }
    expect(c.behaviours.layers.some((l) => l.behaviour === 'bodyBalanceB' && l.status === 'running')).toBe(false);
    expect(types).toContain('descentAbandoned:unconscious');
    for (let i = 0; i < 12; i++) w.step();
    expect(c.control.assists.count).toBe(0);
    for (let j = 0; j < c.rig.jointCount; j++) expect(c.control.tone[j]! * c.control.toneScale[j]!).toBe(0);
    w.dispose();
  });

  it('bleed-out through the injury director to unconscious: the fall releases (no tone) and the body sleeps within 6 s, through death', async () => {
    // the phase 4 bleed-thigh case (femoral, damage 0.5, timeScale 16, pressure off): unconscious at ~22 s, dead at ~27 s
    const w = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0 });
    c.behaviours.start(bodyBalanceB);
    holdSpawnPose(c);
    const d = new InjuryDirector(c, { config: { timeScale: 16, pressureFactor: 0 } });
    let kU = -1, maxTone = 0, dead = false;
    for (let k = 0; k < 60 * 32; k++) {
      if (k === 60) d.applyHit({ part: 'thigh_l', direction: [0, 0, -1], impulse: 12, kind: 'bullet', damage: 0.5 });
      w.step(); d.update();
      if (kU < 0 && (d.stage === 'unconscious' || d.stage === 'dead')) kU = k;
      if (kU >= 0 && k >= kU + 6) for (let j = 0; j < c.rig.jointCount; j++) maxTone = Math.max(maxTone, c.control.tone[j]! * c.control.toneScale[j]!);
      if (d.stage === 'dead') dead = true;
    }
    expect(kU).toBeGreaterThan(0);
    expect(kU).toBeLessThan(60 * 25);
    expect(dead).toBe(true);
    expect(maxTone).toBe(0);
    let v = 0;
    for (let p = 0; p < c.rig.partCount; p++) for (let q = 7; q < 13; q++) v = Math.max(v, Math.abs(c.sensors.states[p * 13 + q]!));
    expect(v).toBe(0);
    d.dispose();
  }, 120_000);

  it('rest ease: a fall that ends with joints at their limits eases them off (restEase default) and the body still comes to rest', async () => {
    // phase 3 push100-315 seed 9 (spine4: seed 1): without the ease both wrists (spine4: the lumbar) end at their limits
    // (strain probe). (Seeds 6 / 2 on the 0.46 m shoulders; with the joints 0.38 m apart seed 6 ended with no joint at a
    // limit and spine4 seed 2 with the right elbow and wrist still at limits with the ease on; seeds 4 / 7 then stopped
    // reaching a limit once the fall reach lead went 0.15 -> 0.2 m, and seed 5 once the side-fall head bend grew.
    // Seeds 1, 2, 6-10 qualify now.)
    const base = PHASE3_SCENARIOS.find((s) => s.name === EASE_CASE.name) as AfterStepScenario;
    const atLimit = async (fall: string): Promise<{ joints: string[]; endSpeed: number; restPhase: boolean }> => {
      // the template rest (restPose 'template'): the case was found with it (the relaxed rest ends this fall elsewhere)
      process.env.P3_FALL = JSON.stringify({ restPose: 'template', ...JSON.parse(fall) });
      let step = 0, endSpeed = 0, joints: string[] = [], restPhase = false;
      const N = Math.round(base.duration * 60);
      try {
        const sc: AfterStepScenario = { ...base, onAfterStep(ctx: ScenarioContext) {
          base.onAfterStep?.(ctx); step++;
          const c = ctx.character, rig = c.rig;
          if (step > N - 60) endSpeed = Math.max(endSpeed, c.sensors.maxPartSpeed);
          if (step !== N) return;
          const fl = c.behaviours.layers.find((l: { behaviour: string }) => l.behaviour === 'bodyFall') as { impl?: unknown } | undefined;
          restPhase = (fl?.impl as { debug: { phase: number } } | undefined)?.debug.phase === 4;
          const P = new Float32Array(4 * rig.jointCount), E = new Float32Array(P.length), mv = new Uint8Array(rig.jointCount);
          measurePose(rig, c.sensors.states, P);
          easePose(rig, easeModes(rig), Math.PI / 180, P, E, mv);
          joints = rig.jointNames.filter((_n: string, j: number) => mv[j] === 1);
        } };
        await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [EASE_CASE.seed] });
      } finally { delete process.env.P3_FALL; }
      return { joints, endSpeed, restPhase };
    };
    const off = await atLimit('{"restEase":0}'), on = await atLimit('{}');
    expect(off.joints.length, off.joints.join(',')).toBeGreaterThan(0);
    expect(on.joints, on.joints.join(',')).toEqual([]);
    expect(on.restPhase).toBe(true);
    expect(on.endSpeed).toBeLessThan(0.1); // the phase 3 residual-motion limit (max part speed over the last 1 s)
  }, 120_000);

  // SKIPPED on the narrow-shoulder body (0.38 m shoulder joints): no run here ends seated on locked straight arms. Not
  // the phase 3 PROP_CASE (it lies down with restUnload off: load 0), and not a constructed propped pose either: seated
  // and leaning back 30-45 deg with the hands on the ground behind (shoulder extension 55-65 deg, elbows straight, the
  // fall started directly in it, template rest), the trunk lies back past the hands within 1 s, so the loaded elbows flex
  // (25-30 deg) instead of locking, and the arms carry nothing by 2 s. Locking needs the hands further behind the shoulders
  // than the shoulder's extension range reaches; starting the fall in its rest stage would need a hook inside the fall
  // behaviour, which this change does not make. Restore when a propped case exists on this body.
  it.skip('rest unload: a body left seated and propped on locked straight arms lets the prop go and lies down, at rest in time', async () => {
    // phase 3 slope-up-backward seed 2 (spine4: ledge-backward seed 1): without restUnload it ends seated, both elbows
    // straight carrying ~80-100 N each
    const base = PHASE3_SCENARIOS.find((s) => s.name === PROP_CASE.name) as AfterStepScenario;
    const run = async (fall: string): Promise<{ load: number; elbowMin: number; chestY: number; endSpeed: number; unloads: number }> => {
      // the template rest (restPose 'template'): the case was found with it (the relaxed rest does not end it propped)
      process.env.P3_FALL = JSON.stringify({ restPose: 'template', ...JSON.parse(fall) });
      let step = 0, load = 0, elbowMin = 0, chestY = 0, endSpeed = 0, unloads = 0;
      const N = Math.round(base.duration * 60), q = new Float64Array(4);
      try {
        const sc: AfterStepScenario = { ...base, onAfterStep(ctx: ScenarioContext) {
          base.onAfterStep?.(ctx); step++;
          const c = ctx.character, rig = c.rig, st = c.sensors.states, f = c.sensors.partForce!;
          for (const e of c.behaviours.events) if (e.type === 'restUnload' && (e.data as { phase?: string } | undefined)?.phase === 'start') unloads++;
          if (step > N - 60) endSpeed = Math.max(endSpeed, c.sensors.maxPartSpeed);
          if (step !== N) return;
          elbowMin = Infinity;
          for (const sd of ['l', 'r']) {
            load = Math.max(load, f[rig.partIndex('hand_' + sd)]! + f[rig.partIndex('forearm_' + sd)]!);
            measureJoint(rig, st, rig.jointIndex('elbow_' + sd), q, 0);
            elbowMin = Math.min(elbowMin, (2 * Math.atan2(Math.hypot(q[0]!, q[1]!, q[2]!), Math.abs(q[3]!)) * 180) / Math.PI);
          }
          chestY = st[rig.partIndex('spine_upper') * 13 + 1]!;
        } };
        await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [PROP_CASE.seed] });
      } finally { delete process.env.P3_FALL; }
      return { load, elbowMin, chestY, endSpeed, unloads };
    };
    const off = await run('{"restUnload":false}'), on = await run('{}');
    expect(off.unloads).toBe(0);
    expect(off.load).toBeGreaterThan(60);
    expect(off.elbowMin).toBeLessThan(10);
    expect(on.unloads).toBe(2);
    expect(on.load).toBeLessThan(20);
    expect(on.chestY).toBeLessThan(off.chestY - 0.15); // lying back, not sitting up
    expect(on.endSpeed).toBeLessThan(0.1);
  }, 120_000);

  // SKIPPED with the test above (same propped case; see there).
  it.skip('rest unload: an impaired arm (capability < 0.5) and a knocked-out body are not unloaded', async () => {
    // the same propped seated case (PROP_CASE): both arms are unloaded at the defaults
    const base = PHASE3_SCENARIOS.find((s) => s.name === PROP_CASE.name) as AfterStepScenario;
    const arms = async (fall: string): Promise<string[]> => {
      process.env.P3_FALL = JSON.stringify({ restPose: 'template', ...JSON.parse(fall) });
      const out: string[] = [];
      try {
        const sc: AfterStepScenario = { ...base, onAfterStep(ctx: ScenarioContext) {
          base.onAfterStep?.(ctx);
          for (const e of ctx.character.behaviours.events) {
            const d = e.data as { arm?: string; phase?: string } | undefined;
            if (e.type === 'restUnload' && d?.phase === 'start') out.push(d.arm!);
          }
        } };
        await runScenario(sc, (s) => createWorld({ seed: s }), { seeds: [PROP_CASE.seed] });
      } finally { delete process.env.P3_FALL; }
      return out.sort();
    };
    expect(await arms('{}')).toEqual(['left', 'right']);
    // left arm at capability 0.4: only the right arm is unloaded
    expect(await arms('{"capArmL":0.4}')).not.toContain('left');
    // knocked out (consciousness 0, koRelease): nothing is unloaded
    expect(await arms('{"consciousness":0}')).toEqual([]);
  }, 180_000);
});
