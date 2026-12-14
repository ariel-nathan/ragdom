/**
 * Falls (phase 3): `bodyFall`, the protective fall, and `startFall`, the hand-over from balance.
 *
 * Hand-over (arbitration rule): from the frame the host sees `balanceLost` (or decides to knock the character down), the fall
 * layer owns EVERY joint (legs, spine, neck, head, arms; pose and tone at weight 1) at FALL_PRIORITY. `startFall` stops the
 * balance layer(s) at once with a short fade (BALANCE_FADE, 0.1 s) so their give-up pose, tone ramp and gravity-support
 * assists do not act against the fall; upper-body layers (headLook, armReach, armsCounterbalance, flinch) keep running below
 * and are simply overridden; a limp / death override (priority 100) still wins over the fall.
 *
 *   character.behaviours.start(bodyBalanceB);
 *   // each step, after world.step():
 *   if (character.behaviours.events.some((e) => e.type === 'balanceLost')) startFall(character);
 *   // thrown or shot: startFall(character, { start: 'direct' }); knocked out: startFall(character, { consciousness: 0 })
 *
 * Research notes (what was taken from where; from memory, not re-read for this phase):
 *  - NaturalMotion Euphoria's public behaviour descriptions (bodyFall, catchFall, rollDownStairs, "yanked"/"shot" relax): a
 *    fall is a continuously updated reaction (catch with the arms toward the predicted ground contact, then relax into the
 *    impact, then a rest state other behaviours can take over from) rather than an animation; stiffness tuned per phase.
 *  - Fall biomechanics: unexpected falls from standing reach the ground in about 0.7-1 s; people reliably put out their hands
 *    in forward and sideways falls and arrest with the elbows flexing under load (DeGoede & Ashton-Miller 2002; Hsiao &
 *    Robinovitch 1998); in backward falls the chin is tucked and the hips/knees flex to land on the buttocks first.
 *  - Martial-arts break falls (ukemi; Groen, Weerdesteyn et al. 2007-2008): rounded back and tucked chin backward, lower arm
 *    slaps out sideways while the hip lands first, then the shoulder; reported to lower hip impact force versus untrained falls.
 */
import { defineBehaviour } from '../../params.js';
import type { LayerHandle } from '../../types.js';
import type { Character } from '../../../world/types.js';
import { createBodyFall, type FallParams } from './fall.js';
import { FALL_PARAMS } from './params.js';

/** Priority of the fall layer: above reactions (30-40), below overrides (limp / death, 100). */
export const FALL_PRIORITY = 45;
/** Fade-out given to the balance layer when the fall takes over (s). */
export const BALANCE_FADE = 0.1;
/** Fade-in of the fall layer (s): quick, the fall has already begun. Measured: 0 instead of 0.05 cost push200 54 -> 48/80
 * and ledge 20 -> 13/20. Traced (push200-045): the balance contributes only to the first 2 fall frames (stack weights
 * 0.26 / 0.74, gone by 0.1 s); at 0.1 s COM velocity differs by < 0.1 m/s and trunk rate by 0.3-0.6 rad/s, and these
 * diagonal / ledge falls sit near a bifurcation (side_l vs supine with head contact), so the outcome flips: sensitivity,
 * not the balance driving the fall afterwards. With an impaired limb the fade is 0 (IMPAIRED_FADE_IN): during a fade the
 * fading balance layer still drives the joints for a few frames (a buckled wounded knee was pushed straight at up to 56 N·m). */
export const FALL_FADE_IN = 0.05;
export const IMPAIRED_FADE_IN = 0;

export const bodyFall = defineBehaviour({
  id: 'bodyFall',
  doc: 'Protective fall: classifies the fall continuously, braces / tucks / rolls by direction, yields at impact, settles into a lying rest pose and reports atRest.',
  params: FALL_PARAMS,
  create(params, rig) {
    return createBodyFall(params as unknown as FallParams, rig);
  },
});

/**
 * Hand a character over to `bodyFall`: stops every layer whose behaviour id matches /balance/i (fade BALANCE_FADE) and
 * starts the fall at FALL_PRIORITY. Returns the fall layer.
 * Idempotent: on a character that already has a running bodyFall layer (e.g. `balanceLost` arriving just after a direct
 * start) nothing is restarted; the existing handle is returned, and the given params other than `start` are applied to it
 * live (consciousness, strength, capabilities can only be updated, the fall in progress is not reset).
 */
export function startFall(character: Character, params: Partial<FallParams> = {}): LayerHandle {
  for (const l of character.behaviours.layers) {
    if (l.behaviour !== 'bodyFall' || l.status !== 'running') continue;
    const { start: _ignored, ...live } = params;
    if (Object.keys(live).length > 0) l.setParams?.(live as never);
    return l;
  }
  for (const l of character.behaviours.layers) if (/balance/i.test(l.behaviour) && l.status === 'running') l.stop(BALANCE_FADE);
  const impaired = !!(params.injuredArmL || params.injuredArmR || params.injuredLegL || params.injuredLegR)
    || [params.capArmL, params.capArmR, params.capLegL, params.capLegR].some((v) => v !== undefined && v < 1);
  return character.behaviours.start(bodyFall, params as never, { priority: FALL_PRIORITY, fadeIn: impaired ? IMPAIRED_FADE_IN : FALL_FADE_IN });
}

/**
 * Voluntary, controlled going-down from standing (injury director: stage sinking -> downed). Same arbitration as startFall
 * (balance stopped with BALANCE_FADE, the fall layer owns every joint at FALL_PRIORITY), started with start='descend':
 * the collapse pose (knees, hips and trunk flexed, hands forward) is blended in over `descendTime` with legs and trunk at
 * `descendTone`; at the first non-foot contact it continues like any fall (yield, settle, lying rest, atRest event).
 * `strength` and `consciousness` (0..1) scale the active tones; update them live with layer.setParams.
 */
export function startDescent(character: Character, params: Partial<FallParams> = {}): LayerHandle {
  return startFall(character, { ...params, start: 'descend' });
}

export { FALL_PARAMS } from './params.js';
export { BodyFall, createBodyFall, measurePose, FALL_CLASSES, PHASE_IMPACT, PHASE_PROTECT, PHASE_REST, PHASE_ROLL, PHASE_SETTLE, type FallClass, type FallDebug, type FallParams } from './fall.js';
export { describeRest, type RestDescription } from './rest.js';
export * as fallPoses from './poses.js';
