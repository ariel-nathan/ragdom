/**
 * Per-step probe of the free-fall suite: the phase 3 probe tracks (head, trunk, hand, knee, pelvis loads, elbows) plus
 *  - footForce   : max over the feet (N)
 *  - anyContact  : 1 when any part touches the world
 *  - netAssist   : |Σ F| of the assist buffer applied in the last step (N; the world's assistStats.netForce)
 *  - fallLayer   : 1 while a bodyFall layer runs
 *  - uprightness : chest up · world up
 * and one `firstContact` marker after the release: the first part to touch anything {part, group, speed}.
 * Call it after `world.step()` (runner onAfterStep).
 */
import type { ScenarioContext } from '../../types.js';
import { phase3Probe } from '../phase3/probe.js';

const STRIDE = 13;
const first = new WeakMap<object, boolean>();

/** Body group of a part name, for the first-contact report. */
export function partGroup(name: string): string {
  if (/foot|toe/.test(name)) return 'foot';
  if (/shin|thigh/.test(name)) return 'leg';
  if (/hand|forearm/.test(name)) return 'hand';
  if (/upperarm/.test(name)) return 'arm';
  if (/pelvis/.test(name)) return 'pelvis';
  if (/head|neck/.test(name)) return 'head';
  return 'trunk';
}

export function freefallProbe(ctx: ScenarioContext, releaseStep: number): void {
  phase3Probe(ctx);
  const c = ctx.character, s = c.sensors, rig = c.rig, f = s.partForce;
  ctx.track('footForce', f ? Math.max(f[rig.footL]!, f[rig.footR]!) : 0);
  let any = 0;
  for (let i = 0; i < rig.partCount; i++) if (s.partContact[i] === 1) { any = 1; break; }
  ctx.track('anyContact', any);
  ctx.track('netAssist', c.assistStats?.netForce ?? 0);
  ctx.track('fallLayer', c.behaviours.layers.some((l) => l.behaviour === 'bodyFall' && l.status === 'running') ? 1 : 0);
  ctx.track('uprightness', s.uprightness);
  if (ctx.step > releaseStep && any && !first.get(ctx.world)) {
    // the first contact after the release: the part with the largest approach speed among those touching
    let k = -1, v = -1;
    for (let i = 0; i < rig.partCount; i++) if (s.partContact[i] === 1 && s.partImpactSpeed[i]! > v) { v = s.partImpactSpeed[i]!; k = i; }
    if (k >= 0) {
      first.set(ctx.world, true);
      const o = k * STRIDE;
      ctx.mark('firstContact', { part: rig.partNames[k]!, group: partGroup(rig.partNames[k]!), speed: v, vy: s.states[o + 8]! });
    }
  }
}
