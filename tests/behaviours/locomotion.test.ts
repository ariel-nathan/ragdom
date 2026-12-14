import { describe, expect, it } from 'vitest';
import { createGaitParams, gaitAt, selectGait, GAIT_RUN, GAIT_WALK, WALK_TO_RUN, RUN_TO_WALK, froude } from '../../src/behaviours/library/locomotion/gait.js';
import { createLocomotionController, createProceduralReference, createReferenceOutput, LOCOMOTION_PARAMS } from '../../src/behaviours/library/locomotion/index.js';
import { judgeLocomotion, runLocomotion, COLS, type LocoRun, type LocoSpec } from '../../src/harness/scenarios/locomotion/index.js';
import { buildRig } from './fixtures.js';
import { createWorld } from '../../src/world/index.js';
import type { Character, World } from '../../src/world/types.js';
import { flatTerrain } from '../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../src/harness/scenarios/terrainSpawn.js';
import { CharacterController, LOCOMOTION_LAYER_ID } from '../../src/behaviours/library/locomotion/characterController.js';
import { bodyBalanceB } from '../../src/behaviours/library/balance2/index.js';
import { armsCounterbalance } from '../../src/behaviours/library/armsCounterbalance.js';
import { startFall } from '../../src/behaviours/library/falls/index.js';
import { PRIORITY } from '../../src/behaviours/types.js';

describe('locomotion gait model', () => {
  it('walk at 1.4 m/s matches human cadence, step length and double support', () => {
    const g = gaitAt(GAIT_WALK, 1.4, createGaitParams());
    expect(g.cadence * 60).toBeGreaterThan(105); // steps/min (Grieve & Gear: ~110 at 1.4 m/s)
    expect(g.cadence * 60).toBeLessThan(120);
    expect(g.stepLength).toBeGreaterThan(0.7);
    expect(g.stepLength).toBeLessThan(0.8);
    expect(g.stepLength).toBeCloseTo(1.4 / g.cadence, 6); // L = v / f
    expect(g.doubleSupport).toBeGreaterThan(0.08);
    expect(g.doubleSupport).toBeLessThan(0.2);
    expect(g.flight).toBe(0);
  });

  it('run has flight, a higher cadence and shorter contact as speed rises', () => {
    const a = gaitAt(GAIT_RUN, 3, createGaitParams()), b = gaitAt(GAIT_RUN, 5.5, createGaitParams());
    expect(a.flight).toBeGreaterThan(0);
    expect(b.cadence).toBeGreaterThan(a.cadence);
    expect(b.contactTime).toBeLessThan(a.contactTime);
    expect(a.cadence * 60).toBeGreaterThan(150);
    expect(b.cadence * 60).toBeLessThan(200);
  });

  it('walk/run selection has hysteresis around Froude ~0.5', () => {
    expect(WALK_TO_RUN).toBeGreaterThan(RUN_TO_WALK);
    expect(froude(WALK_TO_RUN, 0.93)).toBeGreaterThan(0.4);
    expect(froude(WALK_TO_RUN, 0.93)).toBeLessThan(0.6);
    expect(selectGait(GAIT_WALK, 2.0)).toBe(GAIT_WALK);
    expect(selectGait(GAIT_WALK, 2.2)).toBe(GAIT_RUN);
    expect(selectGait(GAIT_RUN, 2.0)).toBe(GAIT_RUN);
    expect(selectGait(GAIT_RUN, 1.8)).toBe(GAIT_WALK);
  });
});

describe('locomotion controller and reference', () => {
  const rig = buildRig();
  it('creates with default params and an idle command', () => {
    const c = createLocomotionController(LOCOMOTION_PARAMS as never, rig);
    expect(c.command.length).toBeGreaterThanOrEqual(4);
    expect(c.command[0]).toBe(0);
    expect(c.command[1]).toBe(0);
  });

  it('procedural reference writes finite poses and swings the arms opposite to the legs', () => {
    const ref = createProceduralReference(rig, { armSwing: () => 1 });
    const o1 = createReferenceOutput(rig), o2 = createReferenceOutput(rig);
    const base = { speed: 1.4, commandSpeed: 1.4, gait: GAIT_WALK, heading: 0, turnRate: 0, lean: 0, bank: 0, stance: 0, time: 0, dt: 1 / 60 };
    ref.sample({ ...base, phase: 0, footSplit: 1 } as never, o1);
    ref.sample({ ...base, phase: 0.5, footSplit: -1 } as never, o2);
    for (const v of o1.pose) expect(Number.isFinite(v)).toBe(true);
    let diff = 0;
    for (let i = 0; i < o1.pose.length; i++) diff += Math.abs(o1.pose[i]! - o2.pose[i]!);
    expect(diff).toBeGreaterThan(0.01);
  });
});

describe('locomotion judge', () => {
  /** Synthetic ideal walk: COM at 1.4 m/s, alternating steps of 0.76 m every 0.543 s, upright, feet planted. */
  function synthetic(fall = false): { run: LocoRun; spec: LocoSpec } {
    const dt = 1 / 60, n = 600, data = new Float64Array(n * COLS);
    const footsteps: LocoRun['footsteps'] = [];
    for (let i = 0; i < n; i++) {
      const t = i * dt, o = i * COLS;
      data[o] = t; data[o + 2] = 1.4; data[o + 4] = 1.4 * t; data[o + 6] = 1.4;
      data[o + 7] = fall && t > 5 ? 0.3 : 0.95; data[o + 10] = 1; data[o + 11] = 1; data[o + 16] = 1;
    }
    for (let k = 0; k * 0.543 < 10; k++) footsteps.push({ t: k * 0.543, foot: k % 2 ? 'r' : 'l', x: k % 2 ? -0.08 : 0.08, z: 0.76 * k, predErr: 0, tdVh: 0, tdVy: 0, sw80p: 0, sw80v: 0, sw90p: 0, sw90v: 0, sw100p: 0, sw100v: 0, swHipSat: 0, latMargin: 0, reach: 0 });
    const spec: LocoSpec = { name: 'syn', stage: 1, duration: 10, speed: 1.4, command: () => undefined, steady: [[1, 9]] };
    return { run: { scenario: 'syn', seed: 1, dt, n, data, footsteps, modes: [], gaits: [], hash: '0', msPerStep: 0.5, peakTorque: { ffReq: { hip: 0, knee: 0, ankle: 0 }, applied: { hip: 0, knee: 0, ankle: 0 } }, torqueLimits: { hip: 220, knee: 220, ankle: 120 } }, spec };
  }
  it('passes an ideal human-like walk', () => {
    const { run, spec } = synthetic();
    const checks = judgeLocomotion(run, spec);
    expect(checks.filter((c) => !c.pass).map((c) => c.name)).toEqual([]);
  });
  it('fails a fall', () => {
    const { run, spec } = synthetic(true);
    expect(judgeLocomotion(run, spec).find((c) => c.name === 'no fall')!.pass).toBe(false);
  });
});

describe('locomotion in the world (director + layer)', () => {
  const idle: LocoSpec = { name: 'idle', stage: 1, duration: 2, speed: 0, command: (_t, o) => { o.vx = 0; o.vz = 0; o.gait = -1; }, steady: [] };
  const go: LocoSpec = { name: 'go', stage: 1, duration: 2.5, speed: 1.4, command: (t, o) => { o.vx = 0; o.vz = t > 0.5 ? 1.4 : 0; o.gait = -1; }, steady: [] };
  it('with no command the director stays idle on balance and does not fall', async () => {
    const r = await runLocomotion(idle, 1);
    expect(r.modes.length).toBe(0);
    for (let i = 0; i < r.n; i++) { expect(r.data[i * COLS + 16]).toBe(0); expect(r.data[i * COLS + 7]).toBeGreaterThan(0.85); }
  }, 30000);
  it('a command starts the locomotion layer, steps, and the run is deterministic', async () => {
    const a = await runLocomotion(go, 2), b = await runLocomotion(go, 2);
    expect(a.modes[0]?.mode).toBe('moving');
    expect(a.footsteps.length).toBeGreaterThanOrEqual(1);
    expect(a.hash).toBe(b.hash);
  }, 30000);
});

describe('locomotion stepping in place (stage-1 first rung)', () => {
  for (const firstFoot of [0, 1]) {
    it(`steps in place for 8 s without falling, ${firstFoot ? 'right' : 'left'} foot first, tracking the capture point`, async () => {
      const spec: LocoSpec = { name: 'inplace', stage: 1, duration: 8, speed: 0, params: { stepInPlace: 1, firstFoot, recoverHandOver: 0 }, command: (_t, o) => { o.vx = 0; o.vz = 0; o.gait = -1; }, steady: [] };
      const r = await runLocomotion(spec, 1);
      expect(r.footsteps[0]?.foot).toBe(firstFoot ? 'r' : 'l');
      expect(r.footsteps.length).toBeGreaterThanOrEqual(8);
      let xr = 0, xn = 0;
      for (let i = 0; i < r.n; i++) {
        expect(r.data[i * COLS + 7]).toBeGreaterThan(0.8);
        const e = r.data[i * COLS + 24]!; if (e === e) { xr += e * e; xn++; }
      }
      expect(Math.sqrt(xr / xn)).toBeLessThan(0.04);
    }, 60000);
  }
});

describe('locomotion layer ownership (CharacterController)', () => {
  async function setup(hostStack: boolean): Promise<{ c: Character; cc: CharacterController; world: World }> {
    const world = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
    if (hostStack) { // the viewer's order: the host starts balance and the arms, then the controller adopts balance
      c.behaviours.start(bodyBalanceB, {}, { priority: PRIORITY.balance, fadeIn: 0 });
      c.behaviours.start(armsCounterbalance as never, { style: 'natural' } as never, { priority: PRIORITY.upperBody, fadeIn: 0 });
    }
    const cc = new CharacterController(c, { handleFalls: false });
    return { c, cc, world };
  }
  const running = (c: Character, id: string): boolean => c.behaviours.layers.some((l) => l.behaviour === id && l.status === 'running');
  function run(world: World, cc: CharacterController, s: number, each?: () => void): void {
    for (let i = 0; i < Math.round(s * 60); i++) { world.step(); cc.update(); each?.(); }
  }

  it('hand-over to walking stops bodyBalanceB, not the arms layer (armsCounterbalance matches /balance/i)', async () => {
    const { c, cc, world } = await setup(true);
    run(world, cc, 0.5);
    cc.setVelocity(0, 0.4);
    run(world, cc, 2);
    expect(cc.state.mode).toBe('moving');
    expect(running(c, LOCOMOTION_LAYER_ID)).toBe(true);
    expect(running(c, 'armsCounterbalance')).toBe(true);
    expect(running(c, 'bodyBalanceB')).toBe(false);
  }, 30000);

  it('back on balance after a walk: the host-tuned bodyBalanceB params are reused (plus favour)', async () => {
    const world = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
    c.behaviours.start(bodyBalanceB, { stanceWidth: 0.3 }, { priority: PRIORITY.balance, fadeIn: 0 });
    const cc = new CharacterController(c, { handleFalls: false, startBalance: false });
    cc.setVelocity(0, 0.4);
    run(world, cc, 2.5);
    expect(running(c, 'bodyBalanceB')).toBe(false);
    cc.setCondition({ favourLeft: 0.2 });
    cc.setVelocity(0, 0);
    let t = 0;
    while (cc.state.mode !== 'idle' && t < 8) { world.step(); cc.update(); t += 1 / 60; }
    expect(cc.state.mode).toBe('idle');
    const bal = c.behaviours.layers.find((l) => l.behaviour === 'bodyBalanceB' && l.status === 'running') as unknown as { params: Record<string, unknown> };
    expect(bal.params.stanceWidth).toBeCloseTo(0.3, 6);
    expect(bal.params.favourLeft).toBeCloseTo(0.2, 6);
    expect(bal.params.warmStart).toBe(false);
  }, 30000);

  it('a fall started by someone else: fallen at once, and nothing restarted under it', async () => {
    const { c, cc, world } = await setup(false);
    run(world, cc, 0.5);
    cc.setVelocity(0, 0.4);
    run(world, cc, 1.5);
    expect(cc.state.mode).toBe('moving');
    startFall(c);
    world.step(); cc.update();
    expect(cc.state.mode).toBe('fallen');
    run(world, cc, 1, () => {
      expect(running(c, LOCOMOTION_LAYER_ID)).toBe(false);
      expect(running(c, 'bodyBalanceB')).toBe(false);
    });
    expect(cc.state.mode).toBe('fallen');
  }, 30000);

  it('stop() yields until resume(); a weak condition caps the speed and stops the walk', async () => {
    const { c, cc, world } = await setup(false);
    cc.setVelocity(0, 0.4);
    run(world, cc, 1.5);
    cc.stop();
    expect(cc.state.mode).toBe('yielded');
    run(world, cc, 0.3, () => { expect(running(c, LOCOMOTION_LAYER_ID)).toBe(false); expect(cc.state.mode).toBe('yielded'); });
    cc.resume();
    expect(cc.state.mode).toBe('idle');
    expect(running(c, 'bodyBalanceB')).toBe(true);
    cc.setVelocity(0, 0); // the condition checks standing (walking with favour is the probe's job)
    cc.setCondition({ strength: 1, favourRight: 1 });
    // favour is ramped (default 0.6 /s), not stepped: half a second in it is at 0.3, after two seconds at 1
    run(world, cc, 0.5);
    expect(cc.favourApplied[1]).toBeGreaterThan(0.25);
    expect(cc.favourApplied[1]).toBeLessThan(0.35);
    run(world, cc, 1.5);
    expect(cc.favourApplied[1]).toBe(1);
    expect(cc.speedCap).toBeCloseTo(0.2, 5);
    cc.setCondition({ favourRight: 0, strength: 0.2 });
    expect(cc.speedCap).toBe(0);
    cc.setVelocity(0, 0.4);
    run(world, cc, 1);
    expect(cc.state.mode).toBe('idle'); // too weak: the command does not start walking
  }, 30000);
});

describe('locomotion assists', () => {
  async function walk(params: Record<string, number>, each: (cc: CharacterController, i: number) => void, s = 4): Promise<CharacterController> {
    const world = await createWorld({ seed: 1 });
    const c = spawnOnTerrain(world, flatTerrain(world), { heading: 0 });
    const cc = new CharacterController(c, { handleFalls: false, params: { recoverHandOver: 0, ...params } as never });
    cc.setVelocity(0, 0.4);
    for (let i = 0; i < s * 60; i++) { world.step(); cc.update(); each(cc, i); }
    return cc;
  }
  it('off by default: no assist force at all', async () => {
    await walk({}, (cc) => { expect(cc.state.assist).toBe(0); expect(cc.loco ? cc.loco.debug.assistFrac : 0).toBe(0); });
  }, 30000);
  it('on: bounded by assistMax (fraction of body weight), exposed in state, and gone after stop()', async () => {
    let peak = 0;
    const cc = await walk({ assistForward: 0.05, assistLateral: 0.05, assistUpright: 0.05, assistMax: 0.04 }, (k) => { peak = Math.max(peak, k.state.assist); expect(k.state.assist).toBeLessThanOrEqual(0.04 + 1e-9); });
    expect(peak).toBeGreaterThan(0);
    cc.stop();
    expect(cc.state.assist).toBe(0);
  }, 30000);
});
