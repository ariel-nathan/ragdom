/**
 * Injury: hit reactions, wounds and bleed-out (Phase 4).
 *
 *  - zones.ts     body zones, kinds, per-zone physiology table, hit point → zone
 *  - model.ts     InjuryModel: deterministic, serialisable physiology and the stage machine; events
 *  - layers.ts    injuryCondition (torque / tone scales) and hitReaction (additive responses) layers
 *  - director.ts  InjuryDirector: the host-facing object per character
 *
 * Design notes and sources (original code; ideas only):
 *  - Behaviour split (reaction burst, then reach-for-wound, stagger, then injured-on-ground) follows the public
 *    descriptions of NaturalMotion Euphoria's shot behaviours (shot, reachForWound, staggerFall, injuredOnGround
 *    in their behaviour lists / GDC talks): a short physically driven reaction layered over balance, then a
 *    sustained hand-on-wound and a weakening that ends on the ground. Nothing of their implementation is known
 *    or used here.
 *  - Stage thresholds follow the ATLS haemorrhage classes (I < 15 %, II 15–30 %, III 30–40 %, IV > 40 % of
 *    blood volume lost; class IV: lethargic / unconscious, death around 50 %), blood volume ≈ 70 ml/kg.
 *  - Bleed rates: a major arterial (femoral, carotid) bleed loses a fatal volume in minutes without pressure;
 *    distal limb wounds clot. The table in zones.ts is orders of magnitude, scaled by `timeScale` for games.
 */
export * from './zones.js';
export * from './model.js';
export { InjuryBodyState, createInjuryConditionDef, createHitReactionDef, SLOTS as INJURY_REACTION_SLOTS } from './layers.js';
export { InjuryDirector, type HitInput, type InjuryDirectorOptions, type InjuryLocomotionHandle } from './director.js';
