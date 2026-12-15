/**
 * Fit judge: how size-robust the library is. The same reduced set runs on the stock body and on fitted bodies (uniform
 * scales and non-uniform builds, src/rig/fit.ts). Every test reads its sizes from the body it runs on:
 *
 *   stand       10 s under bodyBalanceB: no balanceLost, pelvis never below 0.8 x its rest height.
 *   push/J/dir  J = 40 or 60 N·s x (M / M_stock) on the chest (the base's upper spine) at 1 s, 4 directions (0 forward, 90
 *               toward the left, 180, 270), 6 s: recovered = no balanceLost and pelvis >= 0.8 x rest height at the end.
 *               Scaling by mass keeps the velocity change Δv = J / M of the stock test (not the Froude-similar push, which
 *               would also scale Δv by sqrt(L / L_stock): taller bodies get the easier test, shorter ones the harder).
 *   getup       150 N·s x (M / M_stock) forward at 1 s: the balance is lost, bodyFall brings the body to rest, the
 *               animated get-up stands it up; pass = hand-over to the balancer and 3 s held (no balanceLost), within 40 s.
 *   walk        AnimatedLocomotion (the host-animated walk, built-in clip gait) at 1.4 m/s x sqrt(L / L_stock) (L =
 *               hip-to-sole leg length; the same Froude number v² / gL as 1.4 m/s on the stock leg), 10 s: pass = no
 *               take-over, not fallen, mean forward speed in the last 5 s within 25 % of the command.
 *   walkPhys    the same command to the physical CharacterController (tracked gait as shipped): pass = never fallen and
 *               the speed as above. (On the stock body this one already fails at 1.4 m/s: recovering cycles.)
 *   chest       bodyBalanceB + InjuryDirector, a 25 N·s x (M / M_stock) bullet into the front of the chest at 1 s, 4 s:
 *               (severity given as the stock body's, 25 / 30: the injury model maps impulse to severity in absolute N·s)
 *               pass = a hand reached the wound within 1.8 s, held it (hand within 0.07 x H / H_stock of the wound) for
 *               80 % of the frames after, and no balanceLost.
 */
import { bodyBalanceB } from '../../../behaviours/library/balance2/index.js';
import { startFall } from '../../../behaviours/library/falls/index.js';
import { AnimatedGetUp } from '../../../behaviours/library/getup/animatedGetUp.js';
import { CharacterController, GAIT_AUTO } from '../../../behaviours/library/locomotion/index.js';
import { AnimatedLocomotion } from '../../../behaviours/library/locomotion/animated/animatedLocomotion.js';
import { InjuryDirector } from '../../../behaviours/library/injury/index.js';
import { handContactPoint } from '../../../behaviours/ik/arm.js';
import { STATE_STRIDE, type Vec3 } from '../../../core/types.js';
import { HUMANOID } from '../../../rig/humanoid.js';
import { createRigInfo } from '../../../rig/rigInfo.js';
import { scaleHumanoid, type ScaleOptions } from '../../../rig/fit.js';
import { applyTrunkImpulse } from '../../../rig/variants.js';
import type { RigDefinition } from '../../../rig/types.js';
import { createWorld } from '../../../world/index.js';
import type { Character } from '../../../world/types.js';
import { flatTerrain } from '../terrain.js';
import { holdSpawnPose, spawnOnTerrain } from '../terrainSpawn.js';

export interface FitBuild {
  readonly name: string;
  readonly description: string;
  /** undefined = HUMANOID itself (no fitting). */
  readonly scale?: ScaleOptions;
}

export const FIT_BUILDS: readonly FitBuild[] = [
  { name: 'stock', description: 'HUMANOID itself (no fitting)' },
  { name: 's0.85', description: 'uniform 0.85 x height', scale: { height: 0.85 } },
  { name: 's0.95', description: 'uniform 0.95 x height', scale: { height: 0.95 } },
  { name: 's1.00', description: 'scaleHumanoid at 1.0 (round trip of the fitter)', scale: { height: 1 } },
  { name: 's1.10', description: 'uniform 1.1 x height', scale: { height: 1.1 } },
  { name: 's1.20', description: 'uniform 1.2 x height', scale: { height: 1.2 } },
  { name: 'shortTrunk', description: 'trunk 0.85 x, legs 1.08 x (stature 0.99 x)', scale: { segments: { trunk: 0.85, leg: 1.08 } } },
  { name: 'wideShoulders', description: 'shoulder half-width 1.2 x', scale: { segments: { shoulderWidth: 1.2 } } },
  { name: 'narrowShort', description: 'shoulder half-width 0.82 x, arms 0.88 x', scale: { segments: { shoulderWidth: 0.82, arm: 0.88 } } },
];

export const FIT_TESTS: readonly string[] = [
  'stand',
  ...[40, 60].flatMap((j) => [0, 90, 180, 270].map((d) => `push/${j}/${d}`)),
  'getup', 'walk', 'walkPhys', 'chest',
];
export const FIT_SEEDS = [1, 2, 3, 4, 5] as const;

const defs = new Map<string, RigDefinition>();
export function buildDefinition(name: string): RigDefinition {
  let d = defs.get(name);
  if (!d) {
    const b = FIT_BUILDS.find((x) => x.name === name);
    if (!b) throw new Error(`unknown build ${name}`);
    const sc = b.scale;
    d = sc ? scaleHumanoid(HUMANOID, { ...sc, height: (sc.height ?? 1) * HUMANOID.stature, name: `fit-${name}` }) : HUMANOID;
    defs.set(name, d);
  }
  return d;
}

export interface FitResult {
  readonly build: string;
  readonly test: string;
  readonly seed: number;
  readonly pass: boolean;
  readonly detail: string;
  readonly hash: string;
}

const STOCK = createRigInfo(HUMANOID);
/** Severity of the 25 N·s bullet on the stock body (injury KIND_SPECS bullet refImpulse 30 N·s): given explicitly, because
 *  the impulse-derived severity is absolute (a mass-scaled 33 N·s on the 1.1 x body is severity 1, an instant kill). */
const STOCK_SEVERITY = 25 / 30;
const DEG = Math.PI / 180;
const dirVec = (deg: number): Vec3 => [Math.sin(deg * DEG), 0, Math.cos(deg * DEG)];

function fnvState(c: Character): string {
  let h = 2166136261;
  const b = new Float32Array(1), u = new Uint8Array(b.buffer), st = c.sensors.states;
  for (let k = 0; k < st.length; k++) { b[0] = st[k]!; for (let i = 0; i < 4; i++) { h ^= u[i]!; h = Math.imul(h, 16777619) >>> 0; } }
  return h.toString(16);
}

export async function runFit(build: string, test: string, seed: number): Promise<FitResult> {
  const def = buildDefinition(build);
  const world = await createWorld({ seed });
  try {
    const terrain = flatTerrain(world);
    const c = spawnOnTerrain(world, terrain, { heading: 0, definition: def });
    const rig = c.rig;
    const kM = rig.totalMass / STOCK.totalMass;
    const kL = rig.legLength! / STOCK.legLength!;
    const kH = rig.stature! / STOCK.stature!;
    const pelvisRest = rig.partRestPosition[3 * rig.pelvis + 1]!;
    const pelY = (): number => c.sensors.states[STATE_STRIDE * rig.pelvis + 1]!;
    const lostIn = (): boolean => c.behaviours.events.some((e) => e.type === 'balanceLost');
    const res = (pass: boolean, detail: string): FitResult => ({ build, test, seed, pass, detail, hash: fnvState(c) });

    if (test === 'stand' || test.startsWith('push/')) {
      c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      const push = test.startsWith('push/') ? test.split('/').map(Number) : undefined;
      const dur = push ? 6 : 10;
      let lost = false, minPel = Infinity;
      for (let i = 0; i < dur * 60; i++) {
        if (push && i === 60) { const d = dirVec(push[2]!), J = push[1]! * kM; applyTrunkImpulse(c, 'spine_upper', [d[0] * J, 0, d[2] * J]); }
        world.step();
        if (lostIn()) lost = true;
        if (i > 30) minPel = Math.min(minPel, pelY());
      }
      const endOk = pelY() >= 0.8 * pelvisRest;
      if (!push) return res(!lost && minPel >= 0.8 * pelvisRest, `lost=${lost} minPelvis=${(minPel / pelvisRest).toFixed(2)}`);
      return res(!lost && endOk, `lost=${lost} endPelvis=${(pelY() / pelvisRest).toFixed(2)}`);
    }

    if (test === 'getup') {
      c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      const gu = new AnimatedGetUp(world, c, {});
      let fell = false, handover = Number.NaN, lostAfter = false, clip = '';
      for (let i = 0; i < 45 * 60; i++) {
        const t = i / 60;
        if (i === 60) { const J = 150 * kM; applyTrunkImpulse(c, 'spine_upper', [0, 0, J]); }
        world.step();
        for (const e of c.behaviours.events) {
          if (e.type === 'balanceLost' && !fell) { fell = true; startFall(c, {}); }
          if (e.type === 'balanceLost' && Number.isFinite(handover)) lostAfter = true;
        }
        gu.update();
        for (const e of gu.events) {
          if (e.type === 'getUpStart' && !clip) clip = String(e.clip);
          if (e.type === 'getUpHandover' && Number.isNaN(handover)) handover = t;
        }
        if (Number.isFinite(handover) && t >= handover + 3) break;
      }
      gu.dispose();
      const stood = fell && Number.isFinite(handover) && !lostAfter && pelY() >= 0.8 * pelvisRest;
      return res(stood, `fell=${fell} clip=${clip || '-'} handover=${Number.isFinite(handover) ? handover.toFixed(1) : '-'} lostAfter=${lostAfter}`);
    }

    if (test === 'walk') {
      // the host-animated walk (AnimatedLocomotion with its built-in clip gait): no take-over expected on flat ground
      const anim = new AnimatedLocomotion(world, c);
      const v = 1.4 * Math.sqrt(kL);
      let takeovers = 0, fallen = false, sum = 0, n = 0, pel = 0;
      for (let i = 0; i < 11 * 60; i++) {
        const t = i / 60;
        if (i === 2) anim.enable();
        if (i === 60) anim.setVelocity(0, v);
        world.step();
        anim.update();
        for (const e of anim.events) { if (e.type === 'takeover') takeovers++; if (e.type === 'fallen') fallen = true; }
        if (t >= 6) { sum += c.sensors.comVel[2]!; pel += pelY(); n++; }
      }
      anim.dispose();
      const mean = sum / n;
      return res(takeovers === 0 && !fallen && Math.abs(mean - v) <= 0.25 * v, `cmd=${v.toFixed(2)} mean=${mean.toFixed(2)} takeovers=${takeovers} fallen=${fallen} pelvis/rest=${(pel / n / pelvisRest).toFixed(3)}`);
    }

    if (test === 'walkPhys') {
      const cc = new CharacterController(c, {});
      const v = 1.4 * Math.sqrt(kL);
      let fallen = false, sum = 0, n = 0;
      for (let i = 0; i < 11 * 60; i++) {
        const t = i / 60;
        cc.setVelocity(0, t >= 1 ? v : 0);
        cc.setGait(GAIT_AUTO);
        world.step();
        cc.update();
        if (cc.state.mode === 'fallen') fallen = true;
        if (t >= 6) { sum += c.sensors.comVel[2]!; n++; }
      }
      const mean = sum / n;
      return res(!fallen && Math.abs(mean - v) <= 0.25 * v, `cmd=${v.toFixed(2)} mean=${mean.toFixed(2)} fallen=${fallen}`);
    }

    if (test === 'chest') {
      c.behaviours.start(bodyBalanceB);
      holdSpawnPose(c);
      const dir = new InjuryDirector(c, {});
      let lost = false, reached = Number.NaN, on = 0, k = 0;
      const HW = new Float64Array(3), HP = new Float64Array(3);
      const holdDist = 0.07 * kH;
      for (let i = 0; i < 5 * 60; i++) {
        const t = i / 60;
        if (i === 60) {
          const ch = rig.chest, st = c.sensors.states, o = STATE_STRIDE * ch;
          const sh = rig.def.parts[ch]!.shape;
          const hz = sh.kind === 'box' ? sh.halfExtents[2] : 0.1;
          const point: Vec3 = [st[o]!, st[o + 1]!, st[o + 2]! + hz];
          dir.applyHit({ part: rig.partNames[ch]!, point, direction: [0, 0, -1], impulse: 25 * kM, kind: 'bullet', damage: STOCK_SEVERITY });
        }
        world.step();
        if (lostIn()) lost = true;
        dir.update(1 / 60);
        for (const e of dir.events) if (e.type === 'hand' && e.state === 'reached' && Number.isNaN(reached)) reached = t;
        if (Number.isFinite(reached) && t > reached) {
          const w = dir.wounds.find((x) => x.id === dir.heldWound);
          if (w && dir.heldHand !== '') {
            dir.woundWorldPoint(w, HW);
            let d = Infinity;
            for (const side of ['left', 'right'] as const) { handContactPoint(rig, side, c.sensors.states, 0, HP); d = Math.min(d, Math.hypot(HP[0]! - HW[0]!, HP[1]! - HW[1]!, HP[2]! - HW[2]!)); }
            k++; if (d <= holdDist) on++;
          } else k++;
        }
      }
      const tReach = reached - 1;
      const share = k ? on / k : 0;
      return res(Number.isFinite(reached) && tReach <= 1.8 && share >= 0.8 && !lost, `reach=${Number.isFinite(reached) ? tReach.toFixed(2) : '-'} hold=${share.toFixed(2)} lost=${lost}`);
    }
    throw new Error(`unknown test ${test}`);
  } finally {
    world.dispose();
  }
}
