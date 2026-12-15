# Injury: hits, wounds, bleed-out (host guide)

One `InjuryDirector` per character. It owns the physiology (`InjuryModel`, pure and serialisable) and drives the
body through layers on the character's behaviour stack. The host applies hits, calls `update()` after every physics
step, reads state and events, and draws blood. Measured behaviour: `npm run phase4:report`.

## Severity scale (read this first)

Every wound has a severity 0..1. It is the host's `damage` when given, else `impulse / refImpulse` of the kind (clamped):

| kind | refImpulse (N·s) | penetrating | stun factor |
|---|---|---|---|
| bullet | 30 | yes | 0.6 |
| blunt | 80 | no (never an instant kill) | 1.4 |
| blade | 20 | yes | 0.2 |
| blast | 120 | yes | 1.5 |

The impulse is physics (it pushes the body); the severity is the injury. They are often not the same thing in a game:
a sidearm round carrying 18 N·s is a 0.6 bullet by this scale, which kills nowhere. Pass `damage` per weapon, or a
weapon profile (below), when the impulse you want to push with is not the severity you mean. Worked examples (default
tables, `timeScale` 1):

- bullet, 18 N·s, no `damage`: severity 0.6. Chest: no instant kill (threshold 0.9), a heavy bleed of 7.2 ml/s
  (0.012 L/s × 0.6) that does not clot: dead from blood loss after about 5.8 min (2.5 L), slower with the hand on it
  (× 0.4), 1.7 min at `timeScale` 3.5. Head: no kill (0.75), but 0.6 × 0.6 = 0.36 ≥ 0.35: knocked out for 8.2 s.
  The same round with `damage: 0.95` kills on the chest, the upper back, the neck and the head.
- blunt, 40 N·s (a hard punch or a bat swing): severity 0.5. Never an instant kill; no bleeding below 0.6 (48 N·s);
  head: 0.5 × 1.4 = 0.7 ≥ 0.35, knocked out for 16 s (duration capped at 2 × `knockoutTime`).
- blade, 10 N·s (a stab): severity 0.5. Chest bleed 0.012 × 1.4 × 0.5 = 8.4 ml/s; an instant kill needs 18 N·s on the
  chest; a blade never knocks out (0.2 stun factor).
- blast, 60 N·s: severity 0.5. Head knocked out (0.5 × 1.5 = 0.75), an instant kill needs 90 N·s on the head and
  108 N·s on the chest.

Lethality thresholds (zone `lethal` and `knockout` in `ZONE_SPECS`; every other zone never kills outright and never
knocks out; the impulse columns are without `damage`):

| zone | instant kill at severity | bullet / blade / blast impulse | knockout at severity × stun factor | bullet / blunt / blast impulse |
|---|---|---|---|---|
| head | 0.75 | 22.5 / 15 / 90 N·s | 0.35 | 17.5 / 20 / 28 N·s (a blade never) |
| neck | 0.85 | 25.5 / 17 / 102 N·s | never | — |
| chest | 0.9 | 27 / 18 / 108 N·s | never | — |
| upperBack | 0.95 | 28.5 / 19 / 114 N·s | never | — |

`describeHit` (below) answers the same question for any hit without firing it.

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
kill), `arterial`, `damageType`, `applyImpulse: false` (the host's physics already applied it), and (below) `weapon`,
`mortal`, `knockout`, `knockoutDelay`, `stagger`. Without `point`, the hit lands on the surface point facing it. The
impulse goes into the physics; the part, the surface point and the zone come from it.

Readable state: `stage`, `consciousness` (0..1), `strength` (0..1), `bloodLoss` (fraction), `wounds` (records
below), `heldWound` / `heldHand` (the hand on a wound), `woundWorldPoint(wound, out)` (where to draw it now).

Host controls: `bandage(woundId?)`, `heal({ blood, closeWounds, revive, pain })` (stages go back; reach failures are
forgotten; `closeWounds` / `revive` also cancel a scheduled death), `setFrozen(true)` (no bleeding, no recovery, scheduled
deaths and delayed knockouts paused), `kill()`, `scheduleDeath()`, `stabilise()`, `describeHit()`, `serialize()` /
`InjuryDirector.restore()`, `stagger()` (all below), `snapshot()` / `InjuryModel.restore()` (the model alone, JSON-safe),
`dispose()`, `setReachDelay(s)` (live: the delay before the hand sets off toward a new wound; reference systems use
0.1–0.2 s to 0.5 s; a heavy bleed still sets off within 0.3 s and an arterial one within 0.1 s), `setHandsBusy(l, r)`.

Director options (defaults): `reach` true, `reachDelay` 0.3 s, `reachMinSeverity` 0.1, `reachTimeout` 3 s, `reachLostGrace` 1 s,
`reachRetry` 2 s, `timeOrigin` 0, `guard`
true, `legFavour` true (`favourMax` 0.6, `favourGain` 1.5), `collapse` 'falls' (or 'limp', 'none'), `sinkCrouch` true
(`baseKneeBend` 8°, `sinkKneeBend` 30° for a balance without `sink`), `reachParams`,
`reactionParams`, `conditionParams`, `onEvent`, `twoHands` true, `reachVariation` 0, `legGone` true (`legGoneCap` 0.15,
`legGoneDelayMin` 0.5 s, `legGoneDelayMax` 1 s, `legGoneLift` true, `legGoneLiftDelayMin` 1.6 s, `legGoneLiftDelayMax` 2.2 s,
`legGoneLiftLoose` 1, `legGoneLiftQuietSpeed` 0.05 m/s, `legGoneLiftQuietCp` 0.07 m/s, `legGoneLiftQuietTime` 2/60 s,
`legGoneLiftWait` 0 s, `legGoneLiftMaxImpulse` 5 N·s), `looseLegs` true, `zones` / `kinds` (per-director tables, below),
`mortalDelay` [2, 4] s.

## Lethality control

All of this is opt-in: a director without these options and hits without these fields behaves bit-identically to
before (phase 4 run hashes unchanged).

### Host kill and mortal wounds

- `injury.kill()`: dead now, `dead` event with cause `'host'` (once; the body goes down through the collapse as for any
  death). `kill({ woundId })` names the wound in the event. `kill({ reaction: true, woundId?, delay? })`: the hit reaction
  of that wound (default the latest) plays again and death lands `delay` s later (default 0.4: the reaction's latency,
  rise and hold); without any wound it is an immediate kill.
- `injury.scheduleDeath(seconds, { woundId?, cause? })`: death later (cause `'mortal'` by default, or `'host'`). A
  `mortal` event {woundId, delay, cause} now, `dead` when it runs out. A second schedule only brings it closer. Model
  time: paused while frozen. Blood loss may kill first (cause `'bloodLoss'`).
- `applyHit({ ..., mortal })`: a mortal wound. No instant kill (unless `lethal: true`), so the full reaction plays: the
  flinch, the hand to the wound, the stagger; then death after the delay. `mortal: true` draws the delay from the
  director's `mortalDelay` range (default [2, 4] s), `mortal: 3` is 3 s, `mortal: [3, 5]` a range; ranges are seeded
  (config `seed`, wound id): same seed and hits, same delays.
- `injury.stabilise()` cancels a scheduled death (and a delayed knockout) with a `stabilised` event; `heal({ closeWounds
  | revive })` does too. `injury.deathIn` reads the seconds left (−1: none).

### Knockout: opt-out and react first

- `knockout: false` on a hit: it never knocks out. Its stun is still added but the stun it leaves is capped at 0.8
  (consciousness stays at least 0.2 × hypoperfusion, above `unconsciousAt`; a saturated stun would knock out by itself).
- `knockoutDelay: s`: a knockout this hit causes lands `s` seconds later, and the hit's stun comes with it: the character
  stays conscious and reacts meanwhile, then goes down (`knockout` event at the landing, duration as an immediate one).
  A hit under the knockout threshold is unchanged. For a head shot that should react and then die, use `mortal` (with
  `knockout: false` if the shot would knock out first).

### Weapon profiles

```ts
import { createWeaponProfile } from './src/behaviours/library/injury/index.js';

const sidearm = createWeaponProfile({
  kind: 'bullet',
  severity: { head: 0.55, chest: 0.85, upperBack: 0.85, neck: 0.85 },   // zones not listed: impulse / refImpulse
  refImpulse: 18,                                                       // so an 18 N·s round is severity 1 elsewhere
  mortalZones: { head: [1.2, 2], neck: [2, 3], chest: [3, 5], upperBack: [2.5, 4] },
  knockout: false,
  arterial: { abdomen: true },
  stagger: 0.6,
});
injury.applyHit({ part, point, direction, impulse: 18, weapon: sidearm });
```

Fields (all optional but `kind`): `refImpulse` (severity 1 at this impulse), `severity` (a number, a per-zone table, or
`(ctx) => number` with `{ zone, side, part, impulse, kind, local }`), `lethalZones` (a list of zones that kill outright,
or per zone `true` / `false` / a severity threshold; zones not listed: the zone table), `mortalZones` (a list, using
`mortalDelay`, or per zone `true` / seconds / [min, max]), `knockout`, `knockoutDelay`, `arterial` (boolean or per
zone), `stagger` (0..1). The profile is validated (unknown zone or kind, ranges) and frozen. Anything given on the hit
itself (`damage`, `lethal`, `mortal`, `knockout`, ...) wins over the profile.

### Zone and kind tables per director

`new InjuryDirector(character, { zones: { chest: { lethal: 0.6 }, head: { knockout: Infinity } }, kinds: { bullet:
{ refImpulse: 18 } } })`: `ZONE_SPECS` / `KIND_SPECS` deep-merged with these for this director only (validated: unknown
zones, kinds or fields throw; numbers ≥ 0, Infinity only for `clotTau`, `lethal`, `knockout`; `refImpulse` > 0; `limb`
and `reach` are structural and cannot be changed). The exported defaults are frozen and never modified.
`injury.zoneTable` / `injury.kindTable` read the merged tables; `resolveZoneTable` / `resolveKindTable` build one;
`InjuryModel(config, { zones, kinds })` takes the same for a model alone. The overrides are part of the saved state.

### Dry run: describeHit

`injury.describeHit(part, localPoint, options)` returns what `applyHit` with the same options would do now, without
changing anything: `{ part, zone, side, kind, severity, wouldKill, wouldKnockOut, knockoutDuration, knockoutDelay,
mortalDelay (−1: none), bleedRate (L/s), bleedClass, arterial, damageType, stun, pain, limb, impair, lethalAt,
knockoutAt }`. `localPoint` is in the part's rest axes from its centre of mass (as `wound.local`) and is used as given
(not projected onto the surface). Seeded outcomes (an artery in a region's edge band, the damage type, a seeded mortal
delay) depend on the next wound id, so they are exact for the next hit only. `InjuryModel.describe(hit, zone, side)` is
the same for a model alone.

### Stagger and push budget

`staggerImpulse(character, { direction, strength = 0.8, hips = 0.6, budget = 'justHit' })` (also `injury.stagger(...)`
and `applyHit({ ..., stagger: strength })` along the hit): a trunk-snap couple, the chest driven along the push by k
and the pelvis the other way by 0.6 k, k = strength × the measured couple budget for that direction in the character's
frame (the four directions blended by squared cosines). The trunk snaps hard while the centre of mass gets only 0.4 k.
Returns `{ chest, pelvis, net, budget }` (N·s). At the default strength a just-hit standing character travels 0.4–0.6 m
and its chest tilts 11–26° (grid medians at the nearest measured level), and nobody fell in the test (4 directions ×
seeds 1–3).

The budget (`PUSH_BUDGET`) is measured, `npx tsx scripts/injury-push-budget.ts` (phase 2 standing body: flat ground,
bodyBalanceB, held spawn pose, 1 s settle; one horizontal push at t = 1 s; "up" = the pelvis never below 0.6 of its
height within 4 s; seeds 1–10; levels in 5 N·s steps, refined in 2 N·s steps next to the first failure). Per body the
largest level at which it and every lower measured level kept ≥ 9/10 up; 19-part / 21-part body, and the table value
(the smaller):

| condition | push | back | forward | left | right |
|---|---|---|---|---|---|
| standing (unhurt) | net shove on the chest | 70 / 70 → 70 | 90 / 90 → 90 | 64 / 62 → 62 | 64 / 66 → 64 |
| standing (unhurt) | couple (+k chest, −0.6 k pelvis) | 90 / 94 → 90 | 105 / 105 → 105 | 62 / 66 → 62 | 64 / 68 → 64 |
| just hit (18 N·s chest bullet, damage 0.6, same step) | net shove on the chest | 52 / 50 → 50 | 66 / 35 → 35 | 45 / 36 → 36 | 45 / 41 → 41 |
| just hit | couple | 64 / 62 → 62 | 46 / 70 → 46 | 44 / 46 → 44 | 44 / 48 → 44 |

"back" is a push backwards (a shot from the front). The edge is sharp: one level above, typically 0–7 of 10 stay up.
Notes on the measurement: the 21-part body pushed forward just after a hit dips at 40–45 N·s (8/10, 7/10) and holds
again at 50–66 N·s (9–10/10); the table keeps the conservative 35. The couple carries more chest impulse than a plain
shove in every direction after a hit, and on the unhurt body except sideways (equal there). These are this harness's numbers on a standing balance; an
animated walker, another reaction gain or a different hit lowers them (a game integration measured a net shove of about
20 N·s toppling a just-hit walker, on 5–10 hits): re-measure for your setup with the script's `--hit`, `--body`,
`--mode`, `--hips` and `--levels`.

## Saving and restoring

```ts
const state = injury.serialize();                       // plain JSON-safe data, { format: 'ragdom.injury', version: 1, ... }
localStorage.setItem(key, JSON.stringify(state));
// later, on a freshly spawned character (balance running):
const injury2 = InjuryDirector.restore(character, JSON.parse(localStorage.getItem(key)!), { onEvent, locomotion });
```

The state holds the model snapshot (every wound with its bleed and pressure, blood lost, pain, stun, knockout timers,
the stage, a scheduled death, a delayed knockout, the config and the zone / kind overrides) and the director's own state
(the held wound and hand, the second hand, back-offs and retries, clutches, busy hands, whether the body was down and to
which side). Options that are code (`onEvent`, `locomotion`, `reachParams`, ...) are passed again to `restore`; the
config and tables come from the state. `restore(..., { timeOrigin })` moves the model clock to the host's time.

What continues exactly: the physiology. Tested: restored on a character spawned in another world, the model snapshot
equals the uninterrupted run's on every one of 480 steps, bit for bit, with the same events (bleed classes, stages, the
scheduled death on the same step), with the hand off. That holds as long as the inputs after the restore are the same:
the hits, and the pressure, which comes from the hands.

What cannot be bit-identical, and why:
- The body. Physics state (poses, velocities, contacts) and the behaviour layers' internal state (balance, armReach,
  bodyFall, the hit reaction's transients, the leg buckle) are not saved: the character is a fresh spawn, so its motion
  differs from the uninterrupted one and whatever depends on motion can differ.
- The hands. A held wound gets a new reach from the rest pose; its pressure is kept while the hand travels (assumed
  still on). Measured on an abdomen hold (seeds 1–4): back on the wound 0.80 s after the restore, blood loss over the
  next 4 s equal to the uninterrupted run to 0.00 %. If the new reach is knocked off or cannot get there, the pressure
  goes off and the bleed differs. A two-hand hold presses with one hand until both are back.
- A body that was down is put down again (a controlled descent while conscious, a fall when unconscious or dead), not
  teleported to its lying pose.
- Balance commands (the sinking crouch, leg favour, wounded give-ups, a lifted foot) start again from the fresh
  balance: a sinking character's half-squat ramps again, so its descent can come up to ~3.5 s later; a legGone stagger
  in progress starts again (same seeded delay).
- Restoring is silent: no events for what happened before. With `timeOrigin`, wound ages match up to floating-point
  rounding.

## Wound record

`{ id, time, part, partIndex, zone, side (+1 left, −1 right, 0 midline), kind, local, normal (part rest axes),
impulse, severity, bleedRate0, bleedRate (L/s now), bloodLost, pressure, bandaged, limb, impair, bleeding, arterial
(null | 'carotid' | 'femoral' | 'brachial'), bleedClass }`

### Bleed class and arteries

`bleedClass` follows the wound's current rate in ml/s at timeScale 1 (rate / `timeScale`), so it changes as the
wound clots, is pressed or bandaged (a `bleedClass` {woundId, from, to} event each time):

| class | ml/s (default thresholds) | what to draw |
|---|---|---|
| none | not bleeding | — |
| trickle | < `trickleMax` 1.5 | seep |
| steady | < `steadyMax` 6 | flow |
| heavy | < `heavyMax` 15 | pouring |
| arterial | ≥ 15 | spurting |

Examples at severity 0.67 (a 20 N·s bullet): hand 1 ml/s trickle, forearm 2 steady, chest 8 heavy, outer thigh 8
heavy, femoral artery 42 arterial (17 while pressed: still arterial).

Where on the part a penetrating hit lands decides whether it opens an artery (`arteryAt` in zones.ts; rest axes X
left, Y up, Z forward from the part's centre of mass):
- neck: carotid on the side and front-side (|x| ≥ 1.8 cm, z ≥ −1.5 cm); not the back of the neck, not the windpipe at
  the front midline;
- thigh: femoral on the inner side (≥ 2 cm toward the midline), upper part (y ≥ −12 cm);
- upper arm: brachial on the inner side (≥ 1.5 cm toward the body);
- groin (pelvis front): femoral 5–13 cm from the midline, z ≥ 3 cm, y ≤ 2 cm.

In a 1 cm band at a region's edge the answer is a seeded draw (`arterialEdgeChance` 0.35, `seed` in the config: same
seed and hits, same wounds). Blunt hits and severities under `arterialMinSeverity` 0.3 never open one. A host forces
or forbids it with `applyHit({ ..., arterial: true | false })`. An opened artery bleeds at carotid 0.06 / femoral
0.05 / brachial 0.03 L/s × kind factor (at least 0.5) × (0.5 + 0.5 × severity) × timeScale (or the zone rate if
higher) and never clots. (The neck's own rate is 0.010 L/s: the carotid is the dangerous part.)

The reaction follows the class (unpressed rate: the hand's own pressure does not change the decision):
- arterial: an urgent clamp: the reach sets off 0.1 s after the hit (instead of `reachDelay` 0.3 s). The bleed
  brings the stages (weakening, sinking, collapse) correspondingly sooner: a carotid hit at timeScale 5 is downed about
  6 s after the hit even with the hand on it;
- heavy: pressed, first among the wounds (highest rate); its delay stays 0.3 s (shorter delays, inside the hit
  reaction, and a faster hand both held worse in the harness);
- steady: pressed as long as it bleeds;
- trickle, none (bruise, clotted cut): a pain clutch, then let go (below).

Zones: head, neck, chest, upperBack, abdomen, lowerBack, pelvis, buttock, shoulder, upperArm, forearm, hand, thigh,
knee, shin, foot. Kinds: bullet, blunt, blade, blast (`KIND_SPECS`: reference impulse for severity 1, bleed factor,
stun factor, penetrating, reaction scale). Per-zone bleed, clotting, pain, stun, lethal and knockout thresholds and
limb impairment: `ZONE_SPECS` in `zones.ts`.

## Per-joint capability and damage type

Every wound has a `damageType`: `muscle`, `nerve` (nerve / tendon), `bone` or `pain` (a blunt bruise). Seeded by
default (`InjuryModel.damageTypeOf`, config `seed`):
- blunt: `pain`; at severity ≥ 0.8 on a long bone, `bone` with chance 0.5;
- a penetrating hit into the knee joint: `bone` (the joint itself);
- a penetrating hit on a long bone (upper arm, forearm, thigh, shin) at severity ≥ 0.9: `bone` with chance 0.5;
- a blade on the forearm, hand or foot at severity ≥ 0.5: `nerve` with chance 0.5;
- otherwise `muscle`.
Force it with `applyHit({ ..., damageType })`.

Per joint (`injury.jointCapabilities`, `model.joint`, `JOINT_SLOTS`: shoulder, elbow, wrist left then right; hip,
knee, ankle left then right). Each zone names the joint its muscles move, the next one, and its bone's ends
(`ZONE_JOINTS`). A forearm wound moves the wrist only, a shin wound the ankle, a knee wound the knee, a thigh wound
the knee (and a little the hip):
- muscle / pain: that joint loses the wound's impairment (zone impair × severity), the next joint 0.4 of it;
- nerve: that joint is lost (2 × impairment) and loose;
- bone: the joints at both ends of the bone lose 2.5 × severity and are loose.
`model.jointLoose` is the structural part (nerve / bone). Events: `jointImpaired {joint, capability, loose, woundId,
damageType}` per joint that dropped, after `limbImpaired`.

The per-limb capability (`state.limb`, `limbImpaired`) stays as the standing summary: the original rule (1 − Σ zone
impair × severity), lowered further only by a broken long bone (no load through it: a broken shin → leg 0 → legGone).
Hand choice, leg favour, legGone and the walking controller read it.

Who reads the joints:
- the condition layer: a joint with a structural loss is loose (tone and torque × (1 − loose)): a forearm slash
  hangs the wrist, shoulder and elbow keep working. In a leg only the ankle, and only while standing (option
  `looseLegs`, default true): a broken shin's foot flops and the leg gives under load (the knee follows passively).
  Measured (seeds 1-4, 1 N·s poke on the foot during legGone's stagger, largest excursion in 1/3 s): ankle 1.0° →
  20-26°, knee 1.6° → 52°; a thigh muscle wound unchanged. A loose knee or hip while standing folds under the body
  and is then extended by the fall (phase 3 woundedDir 56 → 40/60: head impacts, knee extension past the hand-over
  angle), so they keep the limb-wide scale. Once any bodyFall layer runs (the director's or a host's) the gate closes,
  eased over 0.1 s: scales multiply, and a zero here would take away bodyFall's hold on the joint;
- the fall: the fall layer's handle offers `setJointCapability(joint, cap)` (falls 8474164): the director passes the
  limb its standing summary in `capLegL/R`, `capArmL/R` and each joint its own value (hip partly intact, knee 0; the
  fall takes min(limb, joint)), live in steps of 0.02. A fall layer without it gets the limb's weakest joint instead
  (min of the standing summary and its three joints), so a knee shot through is never driven by the fall.

Host example (display: per-joint markers, the damage type on a wound label):

```ts
import { InjuryDirector, JOINT_SLOTS, JOINT_SLOT_RIG } from './src/behaviours/library/injury/index.js';

const injury = new InjuryDirector(character, { onEvent: (e) => {
  if (e.type === 'jointImpaired') log(`${e.joint} ${Math.round(100 * e.capability)}% (${e.damageType}${e.loose > 0 ? ', loose' : ''})`);
} });
// every frame, after injury.update():
const caps = injury.jointCapabilities;             // Float64Array(12), JOINT_SLOTS order, 0 (lost) .. 1 (full)
const loose = injury.model.jointLoose;             // structural part 0..1 (nerve / bone)
for (let s = 0; s < JOINT_SLOTS.length; s++) {
  if (caps[s] === 1) continue;
  for (const name of JOINT_SLOT_RIG[s]) drawJointMarker(character.rig.jointIndex(name), caps[s], loose[s] > 0);
}
for (const w of injury.wounds) label(w, `${w.zone} · ${w.damageType} · ${w.bleedClass}`);
```

## Walking (locomotion)

`new InjuryDirector(character, { locomotion: controller })` or `injury.setLocomotion(controller)`: any object with
`setCondition({ strength, favourLeft, favourRight })` (locomotion's CharacterController). Called once per step with
the model's strength and the same leg favour the director gives the balance (one reused object, no allocation). The
controller slows with strength, stops below its stopStrength and hands to bodyBalanceB, where the sink and the
descent follow; the favour gives a limp.

## Events

Each has `type` and `time` (model seconds). The model clock starts at `timeOrigin` (default 0) when the director is
made: pass the world time there (`new InjuryDirector(c, { timeOrigin: world.time })`) and every event and
`wound.time` is in world time; `injury.model.time` reads the clock. `update()` drains them into `injury.events`; the hits applied since
the previous update come with it.

On a hit, in this order (each only when it applies):

1. `hit` {woundId, part, zone, side, kind, impulse, severity, point, direction}
2. `wound` {wound}
3. `limbImpaired` {limb: armL | armR | legL | legR, capability, woundId}
4. `bleedStart` {woundId, part, zone, rate}
5. `stun` {level, woundId}
6. `knockout` {duration, woundId}
7. `dead` {cause: 'instant', woundId}, or `mortal` {woundId, delay, cause} for a mortal wound
8. `stageChanged` {from, to, bloodLoss}

Later: `bleedStop` {woundId, reason: clotted | bandaged | healed}, `bleedStart` again (a stopped bleed picks up, e.g. pressure released),
`pressure` {woundId, on}, `unconscious` {cause: knockout | bloodLoss}, `conscious`, `stageChanged`, `knockout` (a
delayed one landing), `mortal` (a death scheduled by `scheduleDeath` / `kill({ reaction })`), `stabilised` {woundId},
`dead` {cause: 'bloodLoss' | 'host' | 'mortal', woundId} (once).

From the director, the hand on a wound: `hand` {woundId, hand, state}. A `start` always comes first. After it:
`reached` (pressing: the bleed drops by `pressureFactor`), `lost` (knocked off, e.g. by a step: it goes back and
reports `reached` again; not back within `reachLostGrace` → `timeout`), `unreachable` (that hand cannot get there:
the other hand takes over if it is usable; a wound out of any person's reach, between the shoulder blades (armReach
`outOfReach`), is not handed over or tried again until `heal()`: the hand stays as near as a person gets to it, no
pressure, for the clutch time (`clutchGain` / `clutchMin` / `clutchMax`), then `letGo`), `timeout` (no `reached` / `unreachable` within `reachTimeout`: treated as
lost, the other hand tries), `released` (unconscious, falling (the falls layer takes every joint), no usable arm, the
reach stopped). When every usable hand has failed on a wound the director waits `reachRetry` s (doubling, up to 4×)
and starts again with both: a conscious, standing body keeps going back to the wound until it goes down. A wound is
given up for good only when no arm is usable (an arm wound on the other arm, capability < 0.3); `heal()` resets it. `hand` is `auto` while the reach picks the nearer free hand;
`reached` / `lost` / `unreachable` name the hand that did.

Which wound gets the hand: the highest unpressed bleed rate (the hand's own pressure does not count against the wound
it holds), and the held wound keeps the hand unless another bleeds 1.5× more. The reach call is armReach with
`{ target: 'part', part, x, y, z (the wound's point in the part's rest axes), hand, press: 0.6, speed: 1.6 }` (no
normal: armReach projects onto the part's surface), overridable with `reachParams`.

Why the hand is there decides how long it stays, and it follows the bleed, not the weapon kind. A bleeding wound is
pressed as long as it bleeds and the character can (until it goes down). A wound that does not bleed (a bruise, or a
cut that has clotted) is clutched from pain: from contact the hand stays clamp(2 + `clutchGain` × severity × (0.5 +
0.5 × pain), `clutchMin`, `clutchMax`) s (16, 3, 20: a light blow ≈ 3–5 s, a 0.5 blow 6–10 s, a heavy one 10–18 s),
then lets go with a `hand` `letGo` event (voluntary, unlike `lost`) and the arm eases back. A new hit, or pain rising
0.15 above its level at the let-go, brings the hand back.

Blunt hits (non-penetrating kinds) bleed only from severity `bluntBleedMin` 0.6 (the skin splits), and that bleed clots
within `bluntClotTau` 20 s whatever the zone. Below it the blow is a bruise: pain, stun and limb impairment only. A
bruise's impairment fades with `bruiseTau` 30 s to `bruiseResidual` 0.25 of its first value, and the hunch over a
wound that no longer bleeds fades on the same clock.

### Two hands

- A heavy or arterial bleed on the neck, chest or abdomen gets both hands (`hand: 'both'`), when both arms are free
  and capable (≥ 0.7) and no other wound bleeds enough for a hand (an arterial one gets both regardless). Two hands
  press harder: the bleed × (1 − `pressureFactor2` 0.8) instead of × (1 − `pressureFactor` 0.6). The `pressure` event
  carries `hands` (1 or 2); `wound.pressureHands` reads it.
- Chest and abdomen: stacked (armReach `stack: true`: one hand on the wound, the other palm on its back, pressing
  through it; measured seed 1: hands 0.1–0.3 cm apart across, 7 cm along the normal). The neck stays side by side: with
  armReach's throat fix (main 30fd75a) a stacked neck hold was measured and is worse (p4-zone-neck-front 10 -> 8/10,
  the hold's share within 7 cm 0.78-0.79 on seeds 6 and 9, reach 0.1-0.3 s later; the arterial-neck scenarios are
  one-hand holds, side and back wounds, and do not change). A stacked hold that loses a hand goes on with the other,
  unstacked.
- Only on the front (the entry within 45° of straight ahead: local z > 0 and z ≥ |x|). A flank, side-of-neck or back
  wound gets one hand: two hands side by side there drift off the wound.
- A thigh (or other limb) wound gets one hand while standing (a second costs balance). The second hand would join
  once seated / down; going down is the falls module's today, so it does not happen yet.
- Two bleeding wounds (steady or worse, severity ≥ 0.3): one hand each, the worse first (`heldWound`), the other
  under the second hand (`secondWound` / `secondHand`). It is not handed back and forth.
- A blunt blow to the gut or groin that does not bleed: no reach; the body doubles over with both forearms across
  the belly (hand events `start` / `letGo` with hand `both`) for the clutch time, then eases off.
- Never for light wounds (steady or worse only), never with an impaired arm (capability < 0.7 for the two-hand hold,
  < 0.3 for any hold; the wounded arm itself is guarded instead).
- `injury.setHandsBusy(left, right)`: a busy hand (holding a weapon) is never sent to a wound. A hold on it moves to
  the other hand; a two-hand hold goes on with the hand already pressing, without lifting it. Falls (balanceLost) take
  both arms at once and the hold ends with `released`.
- Variation: option `reachVariation` (default 0) spreads the contact press per wound, seeded (config `seed`, wound id):
  0.6 ± variation/2. Off by default: armReach has no margin for it on some arm wounds yet (±0.05 costs arm-back 2/10).
- Today `hand: 'both'` in armReach puts the hands side by side, 7 cm each side of the wound. The stacked second hand
  (one hand over the other on the same spot) is the arms owner's; the director's call stays the same.

An arm wound (upper arm, forearm, hand): the other hand goes to it; while the hands back off between tries (or no
hand can be used) the wounded arm is held in against the body (the guard), not left hanging.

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

- Faster or slower bleed-outs: `timeScale` (5–20 suits games). A wound's rate is fixed when it is made, so writing
  `config.timeScale` affects only later wounds; `injury.model.setTimeScale(k)` changes it live (existing wounds'
  rates are rescaled; clotting times are not). Earlier or later stages: the `*Loss` fractions.
- No instant kills: `instantKill: false`, or `lethal: false` per hit. Lethality per weapon and zone: weapon profiles,
  `mortal`, per-director `zones` (Lethality control).
- Knockouts: `knockoutTime` and `stunTau` (and the zone `knockout` thresholds).
- Pain: `painTau`, `painFloor`.

Reaction look (`reactionParams`, layer `hitReaction`): `latency` 0.04 s, `rise` 0.15 s, `hold` 0.2 s, `release`
0.8 s, `gain` 1, `legLatency` 0.12 s, `guard` 1 and `guardRate` 0.6 (sustained hunch / arm held in).
Limp: director options `legFavour` (true), `favourMax` 0.6, `favourGain` 1.5 → bodyBalanceB `favourLeft` /
`favourRight` = min(favourMax, favourGain × lost capability of that leg), set on change (the balance glides to it
at 0.5 / s, so it comes in over ~1 s). Condition (`conditionParams`, layer `injuryCondition`):
`buckleTau` 0.3 s, `buckleDepth` 0.95, `trunkTau` 0.15 s, `neckTau` 0.4 s.

Balance give-ups for a wounded character (bodyBalanceB, director option `woundedBalance` true): while any wound is
open the director sets `staggerFatigue` (`woundedStaggerFatigue` 0.15: leg strength lost per recovery step, so a long
stagger ends: it steadies or the legs give) and `hipsLow` (`woundedHipsLow` 0.8: once the knees buckle and the pelvis
drops below 0.8 of its standing height it stops stepping on from a squat: balanceLost reason hipsLow, then the fall).
`woundedFatigue` 'scaled' (default: fatigue × min(2, 0.5 + pain + 2 × blood loss): gentler for a light wound, up to 0.3
per step when badly hurt) or 'fixed'. Measured on the full phase 4 report: off 840/960, fixed 841, scaled 842 (both
raise the thigh-25 load-share cases by 5 runs and cost 3 on the reach precision of thigh-back / thigh-right-25). A healthy character's
values are the host's: nothing is set before the first wound, and once healed (no wounds) the director sets
`healthyStaggerFatigue` / `healthyHipsLow` (default 0 / 0, the balance's defaults) and stops touching them. A
restarted balance layer (e.g. the walking controller handing back) gets them again. The step budget
(`maxRecoverySteps`, `maxRecoveryTime`) stays the host's.

## Layers

| layer | priority | does |
|---|---|---|
| injuryCondition | condition (−100) | torque / tone scales: strength, limb capability, leg buckle, trunk give, neck yield; exactly 1 when unhurt |
| hitReaction | reactionHigh (40) | additive reactions per hit (up to 4 combine), sustained guarding |
| armReach | upperBody + 5 | the hand to the worst bleeding wound, pressing |
| bodyFall (falls module) | 45 | going down and lying (collapse 'falls', below) |
| limp | override | collapse 'limp' only: unconscious / dead |

## Going down (collapse 'falls')

- weakening: bodyBalanceB `sink` ramps with blood loss to 0.5 at the sinking threshold (a half-squat with balance still
  active). A balance without `sink` gets `kneeBend` instead.
- sinking: `sink` → 1; 0.5 s after it has had time to get there (the balance applies it at ≤ 1/3 per s since balance
  5c2ad60, so sink 1 takes 3 s from 0; the director reads balance2's exported `SINK_RATE`) the director
  calls `startDescent(character, { strength, consciousness, capArmL, capArmR, capLegL, capLegR })`.
- `balanceLost` at any stage: `startFall(character, { strength, consciousness, capArmL, capArmR, capLegL, capLegR })`.
- unconscious or dead while still up: `startFall` with consciousness 0 (fully passive: a knocked-out neck stays loose).
- The limb capabilities (`state.limb`, 0..1) are in the FIRST call: the fall layer fades in over a fraction of a
  second, and without them it drives a shot knee straight during that fade (falls owner: 88–112° at 360–425 N·m on the
  director path; 0–6° and 0 N·m with the caps in the first call).
- A leg that cannot bear weight (capability < `legGoneCap` 0.15: a shattered shin, damage 1, takes it to 0) while
  standing: `legGone` event phase `stagger` with the seeded `delay` (0.5–1 s; config `seed`, the leg's worst wound).
  The body stays up on the other leg meanwhile: all the weight on it (favour `favourMax` on the gone leg) and no hand
  sets off (bending over on one leg loses the stance; a reach under way is released). Then phase `descent` and
  `startDescent` with the caps: it goes down over the good leg. The stagger's motion is the balance's own (its per-step
  leg weakening, `staggerFatigue`, when the host turns it on); the director only times it, so the two compose: if the
  balance gives out first, `balanceLost` → `startFall` as always and the legGone event is `cancelled`. It is also
  cancelled if the leg comes back above the cap (a bruise fading), or the body goes down another way first.
- With the balance's single-support stance (bodyBalanceB `liftLeg`, balance 955fce7) and `legGoneLift` (default true)
  the stagger of a light hit stands on the good leg with the dead foot lifted. The lift waits for the hit's transient:
  both feet down, horizontal COM speed under `legGoneLiftQuietSpeed` (0.05 m/s) and the capture point moving slower
  than `legGoneLiftQuietCp` (0.07 m/s) for `legGoneLiftQuietTime` (2 steps). At the turn of a sway the COM speed passes
  through 0 but the capture point does not, so a COM-speed test alone lifted in the lull and failed. Then `liftLeg`, a
  legGone `lift` event, the seeded hold `legGoneLiftDelayMin`..`Max` (1.6–2.2 s from the command; the foot is off the
  ground ≈ 1.0–1.1 s after it), `liftLeg` 0 (the foot goes down) and the descent over the good leg. The lift may start
  until the seeded stagger delay ends (or `legGoneLiftWait` s after the stagger start, if later; default 0). Not quiet by
  then: no lift, and the descent comes at the seeded delay, exactly as without the lift. Waiting longer is no help: with
  a 3 s wait half of the 12–15 N·s hits gave up (notCapturable, footRoll) while waiting on one and a half legs.
  `legGoneLiftMaxImpulse` (5 N·s): no lift when a wound on that leg came from a harder hit. The limit is the hit, not
  its transient: a low shin hit at 12 N·s moves the COM only 0.04 m/s, is quiet within 0.15 s, and single support still
  fails while the weight goes over, before the foot is up, whether `liftLeg` comes at once or after the quiet.
  Measured (shin bullet, damage 1, seeds 1-10, both legs, 20 runs each):

  | hit | front of the shin | low on the shin (phase 3 point) |
  |---|---|---|
  | 2–5 N·s | lifted 20/20 at 0.10–0.17 s, foot up 0.42–0.58 s, clearance ≥ 4.9 cm, all controlled descents | the same (≥ 5.1 cm) |
  | 6 N·s, no impulse limit | quiet in 10/20, 1 singleSupport | singleSupport 15/20 |
  | 7 N·s, no impulse limit | quiet in 10/20, all descents controlled | singleSupport 20/20 |
  | 8–15 N·s, no impulse limit | never quiet within the stagger, no lift | singleSupport 10/10 at 8 N·s |

  The phase 3 woundedDir hits (12 N·s) and p4-leggone-shin (15 N·s) do not lift: their poses are identical with the lift
  on (phase 3 120/120 hashes, phase 4 960/960). p4-leggone-lift-shin-l/r (4 N·s) judge the lift: the dead foot carries
  no load for 0.62–0.65 s, and the descent follows the hold within 6 ms. While the foot is still down the ankle is held
  (a loose ankle there lets the body roll onto that side and the weight shift fails). Once it is up it keeps
  `legGoneLiftLoose` (default 1) of its looseness and dangles: measured on a 3 N·s hit (damage 0.7, bone), ankle
  dropped 22° against 5° standing.
- Descents go down over the good leg: `startDescent(..., { descendSide })` with the other leg's side for a legGone
  descent, and for a bleed-out descent the clearly stronger leg's side (capability difference ≥ 0.1), else 'none'.
  `injury.descentSide` reads the last one.
- From then on strength, consciousness and the four caps are passed on live, in steps of 0.02, by calling `startFall`
  again with the full set (idempotent on a running fall layer: it passes them on and cuts any remaining fade-in);
  `injury.fall` is the handle. The hand leaves the wound (a `hand` released event).

An unwounded character with a director moves bit-identically to one without (test
`tests/integration/behaviours/injury.real.test.ts`). The steady-state update does not allocate
(`tests/behaviours/injury.test.ts`).
