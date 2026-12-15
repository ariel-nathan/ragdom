/**
 * A host game loop driving AnimatedLocomotion through the external pose source with the synthetic host animation of
 * tests/behaviours/externalHost.ts: the host renders at `hz`; per rendered frame it first steps the physics up to the
 * frame's time (60 Hz, each step followed by anim.update()), then animates its skeleton for the frame and pushes it
 * (the usual game-loop order; `commitFirst` pushes before stepping instead). After every step in 'animated' mode the
 * shadow's part positions are compared with the host's true pose at the step's end time.
 * Used by externalPose.real.test.ts and scripts/dev/external-pose-table.ts.
 */
import { FIXED_DT, STATE_STRIDE } from '../../../src/core/types.js';
import { createWorld } from '../../../src/world/index.js';
import { createHumanoid } from '../../../src/rig/index.js';
import { flatTerrain } from '../../../src/harness/scenarios/terrain.js';
import { spawnOnTerrain } from '../../../src/harness/scenarios/terrainSpawn.js';
import { bodyBalanceB } from '../../../src/behaviours/library/balance2/index.js';
import { AnimatedLocomotion, createExternalPoseSource, type AnimEvent } from '../../../src/behaviours/library/locomotion/animated/index.js';
import type { Character, World } from '../../../src/world/types.js';
import { maxPartError, recordHost } from '../../behaviours/externalHost.js';

export interface HostRunOptions {
  readonly hz: number;
  readonly spine?: 2 | 4;
  readonly plantFeet?: boolean;
  readonly commitFirst?: boolean;
  readonly duration: number;
  readonly command: (t: number) => readonly [number, number];
  /** Called before each physics step (hits). */
  readonly beforeStep?: (t: number, c: Character, anim: AnimatedLocomotion, w: World) => void;
  /** Error windows [t0, t1) (s) to collect. */
  readonly windows: readonly (readonly [number, number])[];
}

export interface WindowStats { n: number; mean: number; p95: number; max: number }
export interface HostRunResult { readonly windows: WindowStats[]; readonly events: { t: number; e: AnimEvent }[]; readonly finalMode: string }

export async function runHost(o: HostRunOptions): Promise<HostRunResult> {
  const w = await createWorld({ seed: 1 });
  const definition = o.spine === 4 ? createHumanoid({ spineSegments: 4 }) : undefined;
  const c = spawnOnTerrain(w, flatTerrain(w), { heading: 0, ...(definition ? { definition } : {}) });
  c.behaviours.start(bodyBalanceB);
  const rig = c.rig, P = rig.partCount;
  const track = recordHost(rig, o.duration + 0.2, o.command);
  const src = createExternalPoseSource(rig, { clock: w, boneRest: 'rig', pelvisAnchor: 'com', plantFeet: o.plantFeet ?? false });
  const anim = new AnimatedLocomotion(w, c, { source: src });
  const st = new Float32Array(STATE_STRIDE * P);
  const errs: number[][] = o.windows.map(() => []);
  const events: { t: number; e: AnimEvent }[] = [];
  const push = (r: number): void => {
    const s = track.at(r);
    for (let i = 0; i < P; i++) src.setRotation(i, s, 7 * i + 3);
    src.setPelvisPosition(s[7 * rig.pelvis]!, s[7 * rig.pelvis + 1]!, s[7 * rig.pelvis + 2]!);
    src.commit(r);
  };
  const stepTo = (r: number): void => {
    while (w.time + FIXED_DT <= r + 1e-9) {
      if (!anim.mode || anim.mode === 'off') { if (w.time >= 0.3) anim.enable(); }
      o.beforeStep?.(w.time, c, anim, w);
      w.step();
      anim.update();
      for (const e of anim.events) events.push({ t: w.time, e });
      if (anim.mode !== 'animated') continue;
      w.backend.readStates(c.bodies, st);
      const err = maxPartError(P, track.at(w.time), st, STATE_STRIDE);
      o.windows.forEach(([a, b], k) => { if (w.time >= a && w.time < b) errs[k]!.push(err); });
    }
  };
  for (let k = 0; k <= o.duration * o.hz; k++) {
    const r = k / o.hz;
    if (o.commitFirst || k === 0) { push(r); stepTo(r); } else { stepTo(r); push(r); }
  }
  const finalMode = anim.mode;
  anim.dispose();
  w.dispose();
  return {
    windows: errs.map((e) => {
      const s = [...e].sort((a, b) => a - b);
      return { n: s.length, mean: s.reduce((a, b) => a + b, 0) / Math.max(1, s.length), p95: s[Math.floor(0.95 * (s.length - 1))] ?? Number.NaN, max: s[s.length - 1] ?? Number.NaN };
    }),
    events, finalMode,
  };
}
