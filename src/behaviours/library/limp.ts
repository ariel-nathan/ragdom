/**
 * limp — take the muscle tone of a region to zero, immediately or over a ramp,
 * and keep it there until stopped (the standard "go limp" / ragdoll switch).
 *
 *   stack.start(limp, {}, { regions: ['arm_l'], fadeIn: 0 });        // left arm limp now
 *   stack.start(limp, { rampTime: 0.5 });                             // whole body over 0.5 s
 *
 * The region mask is the layer option `regions` (default: whole body). The layer
 * writes tone 0 with toneWeight p (ramp progress 0 → 1 over `rampTime`), so the
 * blended tone is tone_below · (1 − p): it follows whatever the layers below do
 * and reaches exactly 0 at the end of the ramp. Below the muscle threshold the
 * motors switch off (passive joint friction only). The pose is not touched
 * (poseWeight 0). Note the layer's own fadeIn (default 0.15 s) multiplies the
 * ramp: use `{ fadeIn: 0 }` with rampTime 0 for an instant switch. Emits a single
 * 'limp' event when fully limp; never finishes on its own (stop the layer to
 * restore tone over its fadeOut).
 *
 * Difference from `relax`: relax removes a FRACTION of the tone captured at its
 * start and (by default) succeeds and fades back; limp goes to zero, tracks the
 * layers below and persists.
 */
import { defineBehaviour } from '../params.js';

const LIMP_EVENT = Object.freeze({ tone: 0 });

export const limp = defineBehaviour({
  id: 'limp',
  doc: 'Muscle tone to zero on the layer\'s regions, instantly or over a ramp; persists until stopped.',
  params: {
    rampTime: { default: 0, min: 0, max: 30, unit: 's', doc: 'Seconds from the tone below to zero (0 = immediately).' },
    curve: { default: 'linear', options: ['linear', 'smooth'], doc: 'Ramp shape: linear, or smoothstep.' },
  },
  create(params, rig) {
    const J = rig.jointCount;
    const T = params.rampTime;
    const smooth = params.curve === 'smooth';
    let announced = false;
    return {
      onStart() {
        announced = false;
      },
      update(ctx) {
        const t = ctx.elapsed;
        let p = T <= 0 || t >= T - 1e-9 ? 1 : t / T;
        if (smooth) p = p * p * (3 - 2 * p);
        const out = ctx.out;
        for (let j = 0; j < J; j++) {
          out.tone[j] = 0;
          out.toneWeight[j] = p;
        }
        if (p >= 1 && !announced) {
          announced = true;
          ctx.emit('limp', LIMP_EVENT);
        }
        return 'running';
      },
    };
  },
});
