/**
 * breathe: subtle breathing / idle motion on the chest, clavicles and head.
 *
 * Region: spine (lumbar, thoracic), clavicles, neck, head. Everything is
 * additive on the layers below, so it rides on top of bodyBalance or a held
 * pose. Absolute layers above it (headLook, flinch) override it on their joints.
 * Recommended priority: PRIORITY.idle (5).
 *
 * Cycle: `rate` breaths per minute (default 14), with an inhale taking 40 % of the
 * cycle and a slower exhale (smooth asymmetric profile b ∈ [0, 1]). At `depth` = 1:
 * thoracic extension 3°, lumbar extension 0.8°, clavicle elevation 4° (and
 * slight retraction), and a 1.2° head counter-nod that keeps the gaze level. The
 * rate and depth of each breath vary by about ±8 % (seeded smooth noise), and
 * `sway` adds a very small slow head/neck drift (degrees).
 * Events: 'inhale' at the start of each breath ({rate} in breaths per minute).
 */
import type { RigInfo } from '../../rig/types.js';
import { defineBehaviour } from '../params.js';
import { SmoothNoise } from '../signals.js';
import { addJointDofs, spineD, clavicleD, shoulderD, wristD, hingeD, clavicleAngles, spineAngles, upperJoints } from './upperBody.js';

/** Local (not imported): under module runners that wrap imports in getters (vitest), every read
 *  of an imported number is a getter call whose double result is boxed (16 B) on hot paths. */
const DEG = Math.PI / 180;

export const breathe = defineBehaviour({
  id: 'breathe',
  doc: 'Subtle breathing / idle on chest, clavicles and a tiny head motion (additive); rate and depth params.',
  params: {
    rate: { default: 14, min: 4, max: 60, unit: '1/min', doc: 'Breaths per minute.' },
    depth: { default: 0.5, min: 0, max: 2, doc: 'Breath depth (1 = deep relaxed breath; 2 = heavy panting).' },
    sway: { default: 0.6, min: 0, max: 5, unit: 'deg', doc: 'Idle head/neck drift amplitude.' },
  },
  create(params, rig: RigInfo) {
    const J = upperJoints(rig);
    const scratch = new Float32Array(rig.jointCount * 4);
    const sp = spineAngles();
    const cl = clavicleAngles();
    const evInhale = { rate: 0 };
    let nRate: SmoothNoise | null = null, nDepth: SmoothNoise | null = null, nSwayA: SmoothNoise | null = null, nSwayB: SmoothNoise | null = null;
    // phase, depth and rate of the current breath (Float64Array: closure doubles re-box on write)
    const B = new Float64Array(3);
    return {
      onStart(ctx) {
        nRate = new SmoothNoise(ctx.rng.fork(21), 0.1, 1);
        nDepth = new SmoothNoise(ctx.rng.fork(22), 0.15, 1);
        nSwayA = new SmoothNoise(ctx.rng.fork(23), 0.2, 1);
        nSwayB = new SmoothNoise(ctx.rng.fork(24), 0.17, 1);
        B[0] = ctx.rng.range(0, 0.3);
        B[2] = params.rate;
        B[1] = 1;
      },
      update(ctx) {
        const dt = ctx.dt, out = ctx.out;
        nRate!.step(dt); nDepth!.step(dt);
        const nr = nRate!.value, nd = nDepth!.value;
        B[0] = B[0]! + (dt * B[2]! / 60);
        if (B[0]! >= 1) {
          B[0] = B[0]! - (1);
          B[2] = params.rate * (1 + 0.08 * nr);
          B[1] = 1 + 0.08 * nd;
          evInhale.rate = B[2]!;
          ctx.emit('inhale', evInhale);
        }
        // asymmetric profile: inhale over 40 % (rising half-cosine), exhale over 60 %
        const b = B[0]! < 0.4 ? 0.5 - 0.5 * Math.cos(Math.PI * B[0]! / 0.4) : 0.5 + 0.5 * Math.cos(Math.PI * (B[0]! - 0.4) / 0.6);
        const a = params.depth * B[1]! * b;
        if (J.thoracic >= 0) {
          sp.flexion = -3 * DEG * a; sp.lateralBend = 0; sp.rotation = 0;
          addJointDofs(rig, ctx.below, out, scratch, J.thoracic, spineD(sp));
        }
        if (J.lumbar >= 0) {
          sp.flexion = -0.8 * DEG * a; sp.lateralBend = 0; sp.rotation = 0;
          addJointDofs(rig, ctx.below, out, scratch, J.lumbar, spineD(sp));
        }
        for (let k = 0; k < 2; k++) {
          const j = J.clavicle[k]!;
          if (j < 0) continue;
          cl.elevation = 4 * DEG * a; cl.protraction = -1 * DEG * a; cl.rotation = 0;
          addJointDofs(rig, ctx.below, out, scratch, j, clavicleD(cl));
        }
        nSwayA!.step(dt); nSwayB!.step(dt);
        const swA = nSwayA!.value * params.sway * DEG, swB = nSwayB!.value * params.sway * DEG;
        if (J.neck >= 0) {
          sp.flexion = 0.5 * swB; sp.lateralBend = 0.4 * swA; sp.rotation = 0.6 * swA;
          addJointDofs(rig, ctx.below, out, scratch, J.neck, spineD(sp));
        }
        if (J.head >= 0) {
          // counter-nod keeps the gaze level while the chest extends
          sp.flexion = 1.2 * DEG * a + 0.5 * swB; sp.lateralBend = 0; sp.rotation = 0.4 * swA;
          addJointDofs(rig, ctx.below, out, scratch, J.head, spineD(sp));
        }
        return 'running';
      },
    };
  },
});
