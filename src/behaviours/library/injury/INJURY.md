# Injury: hits, wounds, bleed-out (host guide)

One `InjuryDirector` per character. It owns the physiology (`InjuryModel`, pure and serialisable) and drives the
body through layers on the character's behaviour stack. The host applies hits, calls `update()` after every physics
step, reads state and events, and draws blood. Measured behaviour: `npm run phase4:report`.

## Use

```ts
import { InjuryDirector } from './src/behaviours/library/index.js';

const injury = new InjuryDirector(character, { config: { timeScale: 10 } });   // after bodyBalanceB is running

// a hit: part (name or index), world point (optional), travel direction, impulse in N·s, kind
const wound = injury.applyHit({ part: 'thigh_l', point, direction, impulse: 12, kind: 'bullet' });

// every fixed step
world.step();
injury.update();
for (const e of injury.events) { /* blood, sounds, UI */ }
```

`applyHit` options: `damage` (severity 0..1, overrides the impulse-derived one), `lethal` (force / forbid an instant
kill), `applyImpulse: false` (the host's physics already applied it). Without `point`, the hit lands on the surface
point facing it. The impulse goes into the physics; the part, the surface point and the zone come from it.

Readable state: `stage`, `consciousness` (0..1), `strength` (0..1), `bloodLoss` (fraction), `wounds` (records
below), `heldWound` / `heldHand` (the hand on a wound), `woundWorldPoint(wound, out)` (where to draw it now).

Host controls: `bandage(woundId?)`, `heal({ blood, closeWounds, revive, pain })` (stages go back; reach failures are
forgotten), `setFrozen(true)` (no bleeding, no recovery), `snapshot()` / `InjuryModel.restore()` (JSON-safe),
`dispose()`.

Director options (defaults): `reach` true, `reachDelay` 0.3 s, `reachMinSeverity` 0.1, `reachTimeout` 3 s, `guard`
true, `legFavour` true (`favourMax` 0.6, `favourGain` 1.5), `limpWhenUnconscious` true, `sinkCrouch` true (`baseKneeBend` 8°, `sinkKneeBend` 30°), `reachParams`,
`reactionParams`, `conditionParams`, `onEvent`.

## Wound record

`{ id, time, part, partIndex, zone, side (+1 left, −1 right, 0 midline), kind, local, normal (part rest axes),
impulse, severity, bleedRate0, bleedRate (L/s now), bloodLost, pressure, bandaged, limb, impair, bleeding }`

Zones: head, neck, chest, upperBack, abdomen, lowerBack, pelvis, buttock, shoulder, upperArm, forearm, hand, thigh,
knee, shin, foot. Kinds: bullet, blunt, blade, blast (`KIND_SPECS`: reference impulse for severity 1, bleed factor,
stun factor, penetrating, reaction scale). Per-zone bleed, clotting, pain, stun, lethal and knockout thresholds and
limb impairment: `ZONE_SPECS` in `zones.ts`.

## Events

Each has `type` and `time` (model seconds). `update()` drains them into `injury.events`; the hits applied since
the previous update come with it.

On a hit, in this order (each only when it applies):

1. `hit` {woundId, part, zone, side, kind, impulse, severity, point, direction}
2. `wound` {wound}
3. `limbImpaired` {limb: armL | armR | legL | legR, capability, woundId}
4. `bleedStart` {woundId, part, zone, rate}
5. `stun` {level, woundId}
6. `knockout` {duration, woundId}
7. `dead` {cause: 'instant', woundId}
8. `stageChanged` {from, to, bloodLoss}

Later: `bleedStop` {woundId, reason: clotted | bandaged | healed}, `bleedStart` again (a stopped bleed picks up, e.g. pressure released),
`pressure` {woundId, on}, `unconscious` {cause: knockout | bloodLoss}, `conscious`, `stageChanged`,
`dead` {cause: 'bloodLoss'} (once).

From the director, the hand on a wound: `hand` {woundId, hand, state}. A `start` always comes first. After it:
`reached` (pressing: the bleed drops by `pressureFactor`), `lost` (knocked off, e.g. by a step: it goes back and
reports `reached` again), `unreachable` (that hand cannot get there: the other hand takes over if it is usable),
`timeout` (no `reached` / `unreachable` within `reachTimeout`: treated as lost, the other hand tries), `released`
(unconscious, no usable hand left, the reach stopped). `hand` is `auto` while the reach picks the nearer free hand;
`reached` / `lost` / `unreachable` name the hand that did.

## Stages

`healthy → wounded → weakening → sinking → downed → unconscious → dead`

The stage is a function of the state: stages are skipped (instant kill, knockout) and go back (heal, bandage plus
time, waking from a knockout), with one `stageChanged` per change.

| stage | condition (default) |
|---|---|
| wounded | any open wound |
| weakening | blood loss ≥ `weakLoss` 0.15 |
| sinking | blood loss ≥ `sinkLoss` 0.25 |
| downed | blood loss ≥ `downedLoss` 0.32 |
| unconscious | consciousness ≤ `unconsciousAt` 0.1 |
| dead | blood loss ≥ `deathLoss` 0.5, or an instant kill |

Consciousness = hypoperfusion × (1 − stun). Hypoperfusion is 1 up to `hypoFull` (0.25) blood loss and 0 at `hypoZero`
(0.42). Strength = √consciousness × weakness from blood loss × (1 − 0.25 × pain). The layers scale the joints'
torque and tone by strength and by each limb's capability.

## Timing: how to tune

The bleed rate of a wound is: zone rate × kind bleed factor × severity × `timeScale`. It decays with the zone's
clotting time (thigh, neck, chest, abdomen do not clot), × (1 − `pressureFactor`) while a hand presses, × (1 −
`bandageFactor`) when bandaged. The time to a stage is about `loss × bloodVolume / rate`.

Example: a bullet with damage 0.8 in the thigh bleeds 0.012 × 1 × 0.8 = 9.6 ml/s. With `timeScale` 10 that is
0.096 L/s. Weakening comes at 0.15 × 5 / 0.096 = 7.8 s, sinking at 13.0 s, downed at 16.7 s, death at 26 s. These
are the times the phase 4 judge checks.

- Faster or slower bleed-outs: `timeScale` (5–20 suits games). Earlier or later stages: the `*Loss` fractions.
- No instant kills: `instantKill: false`, or `lethal: false` per hit.
- Knockouts: `knockoutTime` and `stunTau` (and the zone `knockout` thresholds).
- Pain: `painTau`, `painFloor`.

Reaction look (`reactionParams`, layer `hitReaction`): `latency` 0.04 s, `rise` 0.15 s, `hold` 0.2 s, `release`
0.8 s, `gain` 1, `legLatency` 0.12 s, `guard` 1 and `guardRate` 0.6 (sustained hunch / arm held in).
Limp: director options `legFavour` (true), `favourMax` 0.6, `favourGain` 1.5 → bodyBalanceB `favourLeft` /
`favourRight` = min(favourMax, favourGain × lost capability of that leg), set on change (the balance glides to it
at 0.5 / s, so it comes in over ~1 s). Condition (`conditionParams`, layer `injuryCondition`):
`buckleTau` 0.3 s, `buckleDepth` 0.95, `trunkTau` 0.15 s, `neckTau` 0.4 s.

## Layers

| layer | priority | does |
|---|---|---|
| injuryCondition | condition (−100) | torque / tone scales: strength, limb capability, leg buckle, trunk give, neck yield; exactly 1 when unhurt |
| hitReaction | reactionHigh (40) | additive reactions per hit (up to 4 combine), sustained guarding |
| armReach | upperBody + 5 | the hand to the worst bleeding wound, pressing |
| limp | override | unconscious / dead (placeholder until the falls behaviour takes over the descent) |

An unwounded character with a director moves bit-identically to one without (test
`tests/integration/behaviours/injury.real.test.ts`). The steady-state update does not allocate
(`tests/behaviours/injury.test.ts`).
