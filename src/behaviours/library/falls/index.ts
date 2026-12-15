/**
 * Falls (phase 3): `bodyFall`, the protective fall, and `startFall`, the hand-over from balance.
 *
 * Hand-over (arbitration rule): from the frame the host sees `balanceLost` (or decides to knock the character down), the fall
 * layer owns EVERY joint (legs, spine, neck, head, arms; pose and tone at weight 1) at FALL_PRIORITY. `startFall` stops every
 * body-owning layer below it at once with a short fade (BALANCE_FADE, 0.1 s; rule in stopBodyLayers: priority bands
 * PRIORITY.locomotion .. below PRIORITY.reaction, i.e. balance, locomotion, idle, headLook, armReach, armsCounterbalance) so
 * their poses, tone ramps and gravity-support assists do not act against the fall; condition layers (injury tone / torque
 * scaling) and reactions stay; a limp / death override (priority 100) still wins over the fall.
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
import { PRIORITY, type LayerHandle } from '../../types.js';
import type { Character } from '../../../world/types.js';
import { createBodyFall, type BodyFall, type FallParams } from './fall.js';
import { FALL_PARAMS } from './params.js';
import { bodyBalanceB } from '../balance2/index.js';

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
 * Hand a character over to `bodyFall`: stops every body-owning layer below it (stopBodyLayers: balance, locomotion, upper-body controllers; fade BALANCE_FADE) and
 * starts the fall at FALL_PRIORITY. Returns the fall layer.
 * Idempotent: on a character that already has a running bodyFall layer (e.g. `balanceLost` arriving just after a direct
 * start) nothing is restarted; the existing handle is returned, and the given params other than `start` are applied to it
 * live (consciousness, strength, capabilities can only be updated, the fall in progress is not reset). If those params
 * impair a limb (injuredX, or capX < 1) while the layer is still fading in, the rest of the fade is cut (full weight
 * from the next step): a late capability must never leave a buckled joint driven by the fading balance below. A host
 * that updates capabilities with layer.setParams directly should do the same (layer.completeFadeIn()) or call startFall.
 */
/**
 * The bodyFall layer handle with per-joint capability: setJointCapability(joint, cap) (joint index or name; cap 0 limp ..
 * 1 full, negative clears it; the joint then uses min(limb cap, joint cap)). A value below 1 also cuts the rest of the
 * fade-in (as a capability passed to startFall does).
 */
export type FallLayerHandle = LayerHandle & { setJointCapability(joint: number | string, cap: number): void };

function withJointCapability(character: Character, h: LayerHandle): FallLayerHandle {
  const fh = h as FallLayerHandle;
  if (typeof fh.setJointCapability === 'function') return fh;
  Object.defineProperty(fh, 'setJointCapability', {
    value(joint: number | string, cap: number): void {
      const j = typeof joint === 'string' ? character.rig.jointNames.indexOf(joint) : joint;
      if (!(j >= 0 && j < character.rig.jointCount)) throw new RangeError(`setJointCapability: unknown joint ${String(joint)}`);
      const impl = (h as unknown as { impl?: BodyFall }).impl;
      impl?.setJointCapability(j, cap);
      if (cap >= 0 && cap < 1) h.completeFadeIn?.();
    },
  });
  return fh;
}

/**
 * Descent route preset (descendPreset 'auto'; default 'none' until it is 10/10 on the judged sink descent): a descent at strength >= descendSideSitStrength (default 1) with no route or
 * feedback chosen by the caller goes down by the braked side-sit (staged, balance feedback, sit route, onto descendSide or,
 * for 'none', the side the body leans toward: 'auto'); weaker descents keep the open-loop descent (it passes the judge there,
 * the side-sit does not: strength 0.9 8/10, 0.8 4/10, 0.7 and below 0/10 on collapse-descend). Explicit params win.
 */
function descentPreset(params: Partial<FallParams>): Partial<FallParams> {
  if (params.start !== 'descend' || (params.descendPreset ?? FALL_PARAMS.descendPreset.default) !== 'auto') return params;
  if (params.descendRoute !== undefined || params.descendFeedback !== undefined) return params;
  const minStr = params.descendSideSitStrength ?? (FALL_PARAMS.descendSideSitStrength.default as number);
  if ((params.strength ?? 1) < minStr) return params;
  const side = params.descendSide === 'left' || params.descendSide === 'right' ? params.descendSide : 'auto';
  return { descendLead: 0, descendTolerance: 0.1, ...params, descendFeedback: 1, descendRoute: 'sit', descendSide: side };
}

export function startFall(character: Character, params: Partial<FallParams> = {}): FallLayerHandle {
  const impaired = impairs(params);
  for (const l of character.behaviours.layers) {
    if (l.behaviour !== 'bodyFall' || l.status !== 'running') continue;
    const { start: _ignored, ...live } = params;
    if (Object.keys(live).length > 0) l.setParams?.(live as never);
    if (impaired) l.completeFadeIn?.();
    return withJointCapability(character, l);
  }
  params = descentPreset(params);
  // the body-owning layers below are stopped when the fall takes the body: at once, or for a staged descent at the end of
  // its wait (the balance keeps the body until it is at rest over both feet; the hook is set on the instance by a per-call
  // def with bodyFall's id and params).
  const staged = params.start === 'descend' && (params.descendFeedback ?? (FALL_PARAMS.descendFeedback.default as number)) > 0;
  if (!staged) {
    stopBodyLayers(character);
    return withJointCapability(character, character.behaviours.start(bodyFall, params as never, { priority: FALL_PRIORITY, fadeIn: impaired ? IMPAIRED_FADE_IN : FALL_FADE_IN }));
  }
  const def = defineBehaviour({
    id: bodyFall.id, doc: bodyFall.doc, params: FALL_PARAMS,
    create(p, rig) {
      const b = createBodyFall(p as unknown as FallParams, rig);
      b.hostRelease = () => stopBodyLayers(character);
      return b;
    },
  });
  return withJointCapability(character, character.behaviours.start(def, params as never, { priority: FALL_PRIORITY, fadeIn: impaired ? IMPAIRED_FADE_IN : FALL_FADE_IN }));
}

/**
 * Hand-over rule: from the fall's first frame nothing else may drive the body. Every running layer that owns the body below
 * the fall is stopped (fade BALANCE_FADE): those started in the priority bands PRIORITY.locomotion .. below PRIORITY.reaction
 * (0 <= priority < 30: balance, locomotion, idle, upper-body controllers such as armsCounterbalance / headLook / armReach).
 * Left running: condition layers (priority < 0: injury / health tone and torque scaling, read by the fall through ctx.below),
 * reactions (30..44, e.g. the injury hitReaction; the fall at weight 1 replaces their pose anyway) and anything above the
 * fall (overrides such as limp / death). A layer handle without a priority (hand-made fakes) falls back to its id:
 * /balance|locomotion/i.
 */
export function stopBodyLayers(character: Character): void {
  for (const l of character.behaviours.layers) {
    if (l.status !== 'running' || l.behaviour === 'bodyFall') continue;
    const pr = l.priority;
    const body = pr === undefined ? /balance|locomotion/i.test(l.behaviour) : pr >= PRIORITY.locomotion && pr < PRIORITY.reaction;
    if (body) l.stop(BALANCE_FADE);
  }
}

/** True when the params make a limb impaired (injuredX set, or a capability below 1). */
function impairs(params: Partial<FallParams>): boolean {
  return !!(params.injuredArmL || params.injuredArmR || params.injuredLegL || params.injuredLegR)
    || [params.capArmL, params.capArmR, params.capLegL, params.capLegR].some((v) => v !== undefined && v < 1);
}

/**
 * Voluntary, controlled going-down from standing (injury director: stage sinking -> downed). Same arbitration as startFall
 * (balance stopped with BALANCE_FADE, the fall layer owns every joint at FALL_PRIORITY), started with start='descend':
 * the collapse pose (knees, hips and trunk flexed, hands forward) is blended in over `descendTime` with legs and trunk at
 * `descendTone`; at the first non-foot contact it continues like any fall (yield, settle, lying rest, atRest event).
 * `strength` and `consciousness` (0..1) scale the active tones; update them live with layer.setParams.
 */
export function startDescent(character: Character, params: Partial<FallParams> = {}): FallLayerHandle {
  return startFall(character, { ...params, start: 'descend' });
}

/** Fade of the fall layer and fade-in of the balance at an air recovery (s). */
export const RECOVER_FADE = 0.1;

/**
 * Air recovery hand-back (airRecover): call after each step. When a running bodyFall layer emitted 'airRecovered' this step
 * (a small feet-first landing that stood back up), it is stopped (RECOVER_FADE) and bodyBalanceB is started at
 * PRIORITY.balance with warmStart (the body is moving: no settling window, a foot in the air is stepped down at once) plus the
 * given balance params (default: the library defaults). Returns the new balance layer, or null when there was nothing to do.
 * A host that starts falls with airRecover must call this (or do the same); later balanceLost events from the new balance
 * layer are ordinary: hand them to startFall again.
 */
export function recoverFromAir(character: Character, balanceParams: Record<string, unknown> = {}): LayerHandle | null {
  if (!character.behaviours.events.some((e) => e.type === 'airRecovered')) return null;
  let found = false;
  for (const l of character.behaviours.layers) {
    if (l.behaviour !== 'bodyFall' || l.status !== 'running') continue;
    l.stop(RECOVER_FADE);
    found = true;
  }
  if (!found) return null;
  return character.behaviours.start(bodyBalanceB, { ...balanceParams, warmStart: true } as never, { priority: PRIORITY.balance, fadeIn: RECOVER_FADE });
}

export { AirborneStage, AIR_FLIGHT, AIR_LAND } from './airborne.js';
export { FALL_PARAMS } from './params.js';
export { BodyFall, createBodyFall, measurePose, FALL_CLASSES, PHASE_IMPACT, PHASE_PROTECT, PHASE_REST, PHASE_ROLL, PHASE_SETTLE, type FallClass, type FallDebug, type FallParams } from './fall.js';
export { describeRest, type RestDescription } from './rest.js';
export * as fallPoses from './poses.js';
