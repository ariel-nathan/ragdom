/**
 * relax — ramp muscle tone down toward a target relaxation (like a classic
 * "bodyRelax"). Reference behaviour showing a timed, terminating behaviour that
 * MODIFIES what is below it instead of replacing it.
 *
 * Timing: for every joint the tone goes from the tone below at start (t0,
 * captured in onStart) to t0 · (1 − relaxation), over `upperPeriod` seconds for
 * the upper body (spine, neck, head, arms) and `lowerPeriod` for the lower body
 * (pelvis, legs). Ramp progress is p = min(1, elapsed / period), shaped by
 * `curve`. With the stack's elapsed convention (dt on the first update), the
 * tone reaches its target exactly on the update where elapsed reaches the
 * period. The behaviour returns 'succeeded' on the update where elapsed reaches
 * max(upperPeriod, lowerPeriod) — after which the stack fades the layer out
 * (tone returns to whatever is below). Set `persist: true` to keep the body
 * relaxed instead: the layer then keeps running and emits a single 'relaxed'
 * event at that moment.
 *
 * `holdPose: true` also freezes the pose that was below at start (pose weight 1),
 * so lower layers changing their targets will not move the relaxing body.
 */
import type { Region } from '../../rig/types.js';
import { defineBehaviour } from '../params.js';

const UPPER: ReadonlySet<Region> = new Set<Region>(['spine', 'neck', 'head', 'arm_l', 'arm_r']);
const RELAXED_EVENT = Object.freeze({ persist: true });

export const relax = defineBehaviour({
  id: 'relax',
  doc: 'Ramp muscle tone down to a fraction of its starting value, upper and lower body on separate schedules; succeeds when done (or persists).',
  params: {
    relaxation: { default: 0.9, min: 0, max: 1, doc: 'Fraction of the starting tone removed (1 = completely limp).' },
    upperPeriod: { default: 1, min: 0, max: 30, unit: 's', doc: 'Ramp time for spine, neck, head and arms.' },
    lowerPeriod: { default: 1.5, min: 0, max: 30, unit: 's', doc: 'Ramp time for pelvis and legs.' },
    curve: { default: 'linear', options: ['linear', 'smooth'], doc: 'Ramp shape: linear, or smoothstep (eases in and out).' },
    holdPose: { default: false, doc: 'Freeze the pose that was below at start (pose weight 1).' },
    persist: { default: false, doc: 'Keep running at the target (emit "relaxed") instead of succeeding.' },
  },
  create(params, rig) {
    const J = rig.jointCount;
    const startTone = new Float32Array(J);
    const period = new Float64Array(J);
    for (let j = 0; j < J; j++) period[j] = UPPER.has(rig.jointRegion[j]!) ? params.upperPeriod : params.lowerPeriod;
    const total = Math.max(params.upperPeriod, params.lowerPeriod);
    const heldPose = new Float32Array(J * 4);
    const smooth = params.curve === 'smooth';
    let announced = false;

    return {
      onStart(ctx) {
        startTone.set(ctx.below.tone);
        heldPose.set(ctx.below.pose);
        announced = false;
      },
      update(ctx) {
        const out = ctx.out;
        const t = ctx.elapsed;
        for (let j = 0; j < J; j++) {
          const T = period[j]!;
          let p = T <= 0 || t >= T - 1e-9 ? 1 : t / T;
          if (smooth) p = p * p * (3 - 2 * p);
          out.tone[j] = startTone[j]! * (1 - params.relaxation * p);
          out.toneWeight[j] = 1;
        }
        if (params.holdPose) {
          out.pose.set(heldPose);
          out.poseWeight.fill(1);
        }
        if (t >= total - 1e-9) {
          if (!params.persist) return 'succeeded';
          if (!announced) {
            announced = true;
            ctx.emit('relaxed', RELAXED_EVENT);
          }
        }
        return 'running';
      },
    };
  },
});
