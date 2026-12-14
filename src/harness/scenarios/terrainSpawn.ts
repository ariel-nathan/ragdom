/**
 * Spawning on uneven ground: each foot rests on its OWN local ground with the pelvis level.
 *
 * The world spawns the rest pose (straight legs, both soles at one height). On terrain whose height differs under the two feet
 * (a box under one foot, a ledge, bumps, a slope seen across) that leaves the low foot floating and the character drops onto it.
 * `spawnOnTerrain` instead keeps the leg on the LOWER ground straight (the rest pose, the pelvis at its rest height above that
 * ground) and folds the leg on the HIGHER ground with a two-bone IK in the leg's sagittal plane (hip flexion, knee flexion, ankle
 * unrotated so the sole stays flat): the thigh swings forward, the shin back, and the ankle ends directly below the hip, so the pelvis
 * stays level and over the feet. Each sole is at its local ground height (the highest terrain point under the sole rectangle) plus
 * the world's 2 mm spawn clearance. The COM shifts forward by about a centimetre for a 10 cm step (the bent thigh); it stays over the soles.
 */
import type { Vec3 } from '../../core/types.js';
import { headingQuat } from '../../rig/build.js';
import type { RigInfo } from '../../rig/types.js';
import type { BehaviourDef } from '../../behaviours/types.js';
import type { Character, SpawnOptions, World } from '../../world/types.js';
import { spawnStanding } from './kit.js';
import type { Terrain } from './terrain.js';

/** The world's spawn clearance between sole and ground (m). */
export const SPAWN_CLEARANCE = 0.002;
/**
 * Feet whose ground heights differ by less than this are spawned in the plain rest pose at the highest ground (the low foot floats a few
 * cm and lands). Measured over ten seeds: folding a 3 cm difference (slope across) or the bumps of rough ground was WORSE than the level
 * spawn (the balancer copes with a drop of a few cm; the folded pose it has to take over from is not better), while a 10 cm box needs the fold.
 */
export const FOLD_MIN = 0.05;

export interface SpawnPose {
  /** 3 floats per part (world), 4 per part (x, y, z, w quaternion). */
  readonly pos: Float64Array;
  readonly rot: Float64Array;
  /** Ground height (m) under each sole rectangle and the height of the sole (m) after spawning. */
  readonly ground: { readonly l: number; readonly r: number };
  readonly sole: { readonly l: number; readonly r: number };
  /** False when the feet are level and the plain rest pose was used. */
  readonly bent: boolean;
  /** The folded leg (higher ground): side and the hip (-alpha), knee (alpha + beta) and ankle (-beta) flexion about +X, radians. */
  readonly leg?: { readonly side: 'l' | 'r'; readonly alpha: number; readonly beta: number };
}

function qMul(a: ArrayLike<number>, ao: number, b: readonly number[]): [number, number, number, number] {
  const ax = a[ao]!, ay = a[ao + 1]!, az = a[ao + 2]!, aw = a[ao + 3]!;
  const [bx, by, bz, bw] = b as [number, number, number, number];
  return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz];
}

/** The standing pose for a character at (x, z) with `heading`, each foot on `heightAt` under its sole. Pure geometry: no world needed. */
export function spawnPoseOnTerrain(rig: RigInfo, heightAt: (x: number, z: number) => number, x: number, z: number, heading: number): SpawnPose {
  const P = rig.partCount;
  const c = Math.cos(heading), s = Math.sin(heading);
  const footI = { l: rig.footL, r: rig.footR };
  const patchMax = (fi: number): number => {
    const fx = rig.partRestPosition[fi * 3]!, fz = rig.partRestPosition[fi * 3 + 2]!;
    const sh = rig.def.parts[fi]!.shape;
    const [hx, hz] = sh.kind === 'box' ? [sh.halfExtents[0], sh.halfExtents[2]] : [0.045, 0.13];
    let m = -Infinity, sum = 0, n = 0;
    for (const ux of [-1, 0, 1]) {
      for (const uz of [-1, -0.5, 0, 0.5, 1]) {
        const px = fx + ux * hx, pz = fz + uz * hz;
        const h = heightAt(x + c * px + s * pz, z - s * px + c * pz);
        m = Math.max(m, h);
        sum += h;
        n++;
      }
    }
    return sum / n; // the MEAN ground under the footprint: resting on the highest bump (point support) made rough ground worse than a level spawn
    void m;
  };
  const ground = { l: patchMax(footI.l), r: patchMax(footI.r) };
  const gLow = Math.min(ground.l, ground.r);
  const T = gLow + SPAWN_CLEARANCE;
  const pos = new Float64Array(P * 3);
  const rot = new Float64Array(P * 4);
  // character frame (heading 0, origin at the spawn point): rest pose lifted to the lower ground
  const lp = new Float64Array(P * 3);
  const lr = new Float64Array(P * 4);
  for (let i = 0; i < P; i++) {
    lp[i * 3] = rig.partRestPosition[i * 3]!;
    lp[i * 3 + 1] = rig.partRestPosition[i * 3 + 1]! + T;
    lp[i * 3 + 2] = rig.partRestPosition[i * 3 + 2]!;
    for (let k = 0; k < 4; k++) lr[i * 4 + k] = rig.partRestRotation[i * 4 + k]!;
  }
  const bent = Math.abs(ground.l - ground.r) >= FOLD_MIN;
  let leg: SpawnPose['leg'];
  const sole = { l: ground.l + SPAWN_CLEARANCE, r: ground.r + SPAWN_CLEARANCE };
  if (bent) {
    const high = ground.l > ground.r ? 'l' : 'r';
    const d = Math.abs(ground.l - ground.r);
    const idx = (n: string): number => rig.partIndex(`${n}_${high}`);
    const [ti, si, fi] = [idx('thigh'), idx('shin'), idx('foot')] as const;
    const anchor = (i: number): readonly [number, number, number] => rig.def.parts[i]!.joint!.anchor as unknown as [number, number, number];
    const H0 = anchor(ti), K0 = anchor(si), A0 = anchor(fi);
    const L1 = Math.hypot(K0[1] - H0[1], K0[2] - H0[2]);
    const L2 = Math.hypot(A0[1] - K0[1], A0[2] - K0[2]);
    // ankle straight below the hip, d lower than the straight leg reaches
    const D = Math.max(Math.abs(L1 - L2) + 0.02, L1 + L2 - d);
    const cosA = Math.min(1, Math.max(-1, (L1 * L1 + D * D - L2 * L2) / (2 * L1 * D)));
    const alpha = Math.acos(cosA);
    const beta = Math.atan2(L1 * Math.sin(alpha), D - L1 * cosA);
    const H: Vec3 = [H0[0], H0[1] + T, H0[2]];
    const K: Vec3 = [K0[0], H[1] - L1 * cosA, H[2] + L1 * Math.sin(alpha)];
    const A: Vec3 = [A0[0], H[1] - D, H[2]];
    const place = (i: number, pivot0: readonly number[], pivot: Vec3, theta: number): void => {
      // rotation about +X by theta through the pivot: (y, z) -> (y cos - z sin, y sin + z cos)
      const cy = Math.cos(theta), sy = Math.sin(theta);
      const dy = rig.partRestPosition[i * 3 + 1]! - pivot0[1]!, dz = rig.partRestPosition[i * 3 + 2]! - pivot0[2]!;
      lp[i * 3] = rig.partRestPosition[i * 3]!;
      lp[i * 3 + 1] = pivot[1] + dy * cy - dz * sy;
      lp[i * 3 + 2] = pivot[2] + dy * sy + dz * cy;
      const q = qMul([Math.sin(theta / 2), 0, 0, Math.cos(theta / 2)], 0, Array.from(rig.partRestRotation.subarray(i * 4, i * 4 + 4)));
      for (let k = 0; k < 4; k++) lr[i * 4 + k] = q[k]!;
    };
    leg = { side: high, alpha, beta };
    place(ti, H0, H, -alpha);
    place(si, K0, K, beta);
    place(fi, A0, A, 0);
  }
  // heading and spawn position
  const hq = headingQuat(heading);
  for (let i = 0; i < P; i++) {
    const px = lp[i * 3]!, py = lp[i * 3 + 1]!, pz = lp[i * 3 + 2]!;
    pos[i * 3] = x + c * px + s * pz;
    pos[i * 3 + 1] = py;
    pos[i * 3 + 2] = z - s * px + c * pz;
    const q = qMul(hq, 0, Array.from(lr.subarray(i * 4, i * 4 + 4)));
    for (let k = 0; k < 4; k++) rot[i * 4 + k] = q[k]!;
  }
  return { pos, rot, ground, sole, bent, ...(leg ? { leg } : {}) };
}

/**
 * Spawn a character at (x, z) with each foot on its own local ground (`definition`: the rig, default the world's default humanoid). Level feet use the plain `spawnStanding` (identical to before);
 * otherwise the bodies are teleported into the folded-leg pose (`world.backend.setBodyPose`, zero velocity). Worlds whose backend cannot
 * place bodies (the harness fakes) keep the rest pose.
 */
export function spawnOnTerrain(world: World, terrain: Terrain, options: { readonly x?: number; readonly z?: number; readonly heading?: number; readonly definition?: SpawnOptions['definition'] } = {}): Character {
  const x = options.x ?? 0, z = options.z ?? 0, heading = options.heading ?? 0;
  const spawn: SpawnOptions = { position: terrain.spawnAt(x, z), heading, ...(options.definition ? { definition: options.definition } : {}) };
  const c = spawnStanding(world, spawn);
  if (process.env.PHASE2_SPAWN === 'level') return c; // A/B: the old level spawn
  const pose = spawnPoseOnTerrain(c.rig, terrain.heightAt, x, z, heading);
  const be = world.backend as Partial<{ setBodyPose: (b: number, p: Vec3, q: [number, number, number, number]) => void; setBodyVelocity: (b: number, l: Vec3, a: Vec3) => void; wake: (b: number) => void }>;
  if (!pose.bent || typeof be.setBodyPose !== 'function') return c;
  if (pose.leg) holds.set(c, pose.leg);
  for (let i = 0; i < c.rig.partCount; i++) {
    const b = c.bodies[i]!;
    be.setBodyPose(b, [pose.pos[i * 3]!, pose.pos[i * 3 + 1]!, pose.pos[i * 3 + 2]!], [pose.rot[i * 4]!, pose.rot[i * 4 + 1]!, pose.rot[i * 4 + 2]!, pose.rot[i * 4 + 3]!]);
    be.setBodyVelocity?.(b, [0, 0, 0], [0, 0, 0]);
    be.wake?.(b);
  }
  return c;
}

const holds = new WeakMap<Character, NonNullable<SpawnPose['leg']>>();

/** Seconds the folded leg's joint targets are held fully, then faded out to the behaviours below. */
export const SPAWN_HOLD = { hold: 0.3, fade: 0.7 } as const;

/**
 * Hold the folded leg's joint TARGETS at the spawn pose for `SPAWN_HOLD.hold` s, then hand them over to the layers below over
 * `SPAWN_HOLD.fade` s. The muscles drive every joint to the controller's targets; without this the freshly folded leg would be
 * driven toward the straight rest pose at once and the body would launch. Call AFTER the balance behaviour is started (it must sit on
 * top of it). No-op for a character that was not folded by `spawnOnTerrain`.
 */
export function holdSpawnPose(character: Character): void {
  const leg = holds.get(character);
  if (!leg) return;
  holds.delete(character);
  const rig = character.rig;
  const hip = rig.jointIndex(`hip_${leg.side}`), knee = rig.jointIndex(`knee_${leg.side}`), ankle = rig.jointIndex(`ankle_${leg.side}`);
  const rx = (a: number): [number, number, number, number] => [Math.sin(a / 2), 0, 0, Math.cos(a / 2)];
  const def: BehaviourDef = {
    id: 'harness.spawnPose',
    doc: 'Scenario helper: holds the folded-leg spawn pose targets, then fades out.',
    params: {},
    create: () => ({
      update(ctx) {
        const w = ctx.elapsed <= SPAWN_HOLD.hold ? 1 : Math.max(0, 1 - (ctx.elapsed - SPAWN_HOLD.hold) / SPAWN_HOLD.fade);
        const set = (j: number, q: [number, number, number, number]): void => {
          ctx.out.pose.set(q, j * 4);
          ctx.out.poseWeight[j] = w;
        };
        set(hip, rx(-leg.alpha));
        set(knee, rx(leg.alpha + leg.beta));
        set(ankle, rx(-leg.beta));
        return w > 0 ? 'running' : 'succeeded';
      },
    }),
  };
  character.behaviours.start(def, {}, { fadeIn: 0 });
}
