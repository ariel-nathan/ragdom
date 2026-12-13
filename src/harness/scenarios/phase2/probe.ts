/**
 * Per-step probe for the phase 2 suite: extra scalar tracks the judge needs and the standard
 * recording does not carry (foot contacts, clearance, facing, behaviour cost, net assist wrench).
 * Cheap: it reads the sensor frame, `world.timings` and `character.diagnostics()`.
 *
 *  - footContactL/R : the sensor's `contact` (SUPPORTING; has a proximity rule and a hold time) - used for stability
 *  - footTouchL/R   : raw `touching` (any real contact this step), falling back to `contact` - used for lift-off/touchdown
 *  - footLoadL/R    : share of the foot normal impulse carried by each foot (0..1)
 *  - footClearL/R   : sole-centre height above the ground below (m)
 *  - assistNetForce / assistNetTorque : net external force (N) and net torque about the COM (N·m) of all assists, NaN
 *    when the diagnostics do not provide them (older worlds)
 */
import type { ScenarioContext } from '../../types.js';

export const PROBE_TRACKS = ['footContactL', 'footContactR', 'facingX', 'facingZ', 'behavioursMs'] as const;

/** Call it AFTER `world.step()` (Scenario `onAfterStep`, see runner.ts) so the values lag the poses by the same one frame as the standard tracks. */
export function phase2Probe(ctx: ScenarioContext): void {
  const s = ctx.character.sensors;
  ctx.track('footContactL', s.footL.contact ? 1 : 0);
  ctx.track('footContactR', s.footR.contact ? 1 : 0);
  ctx.track('footTouchL', (s.footL.touching ?? s.footL.contact) ? 1 : 0);
  ctx.track('footTouchR', (s.footR.touching ?? s.footR.contact) ? 1 : 0);
  ctx.track('footLoadL', s.footL.load);
  ctx.track('footLoadR', s.footR.load);
  ctx.track('footClearL', s.footL.clearance);
  ctx.track('footClearR', s.footR.clearance);
  ctx.track('facingX', s.facing[0] ?? 0);
  ctx.track('facingZ', s.facing[2] ?? 1);
  ctx.track('behavioursMs', ctx.world.timings.behaviours / Math.max(1, ctx.world.characters.length));
  const d = ctx.character.diagnostics() as unknown as { assistNetForce?: number; assistNetTorque?: number };
  ctx.track('assistNetForce', typeof d.assistNetForce === 'number' ? d.assistNetForce : Number.NaN);
  ctx.track('assistNetTorque', typeof d.assistNetTorque === 'number' ? d.assistNetTorque : Number.NaN);
}
