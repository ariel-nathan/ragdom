# Rig fitting

Fitting the stock humanoid (21 parts; its two-segment base is fitted, then split again) to a character of other proportions, what the
behaviours do on a fitted rig, and how that was measured. Nothing here changes a body that is not fitted: with no fitting
the library is bit for bit what it was (see "Regression").

## API (`src/rig/fit.ts`, `src/rig/fitSkeleton.ts`, exported from the package root)

```ts
humanoidLandmarks(def): FullHumanoidLandmarks            // a rig's own landmarks (heights above the sole, half-widths; m)
inferLandmarks(base, given): FullHumanoidLandmarks        // fill the missing ones in proportion
fitHumanoid(base, landmarks, options?): RigDefinition     // a new definition through the given landmarks
scaleHumanoid(base, { height?, segments?, ...options }): RigDefinition   // the same from ratios
landmarksFromSkeleton(bones, { floorY?, unitScale?, rig?, ...boneMapOptions }): HumanoidLandmarks
restOverlaps(def, tol?): { a, b, depth }[]                 // shape pairs that interpenetrate at rest
```

Landmarks (all optional): `ankle, knee, hip, pelvisCentre, lumbar, thoracic, shoulder, neckBase, headJoint, headCentre,
headTop, elbow, wrist, handTip` (heights above the floor), `hipHalfWidth, shoulderHalfWidth` (joint centre from the
midline), `footLength` (heel to toe). Missing ones are inferred: on the vertical chain (floor, ankle, knee, hip, lumbar,
thoracic, shoulder, neck, head joint, head top) a gap between two given landmarks is filled by the stock proportions of
that gap; past the last given one the chain is extended at the overall scale (the head-top ratio, else the least-squares
ratio of the given heights, else 1). The arm hangs from the shoulder the same way with its own scale. Widths and the foot
follow the overall scale when not given. Landmarks out of order (knee above hip, ...) throw.

`landmarksFromSkeleton` takes bones in the bind pose (`{ name, parent, position }`, world positions, any units with
`unitScale`, floor at `floorY`) and reads the joints through the same bone-name tables as the renderer binding
(`src/three/boneMap.ts`: Mixamo, Unreal, Unity Humanoid, Blender rigify, VRM ...), left and right averaged.

`segments` ratios for `scaleHumanoid`: `leg, thigh, shin, ankle, trunk, neck, head, arm, upperArm, forearm, hand,
shoulderWidth, hipWidth, foot`; `height` scales the rest uniformly.

Options: `name`, `mass` (kg total), `massRule` (`'density'` default, or `'fractions'`), `girth` (a factor, or one per group
`trunk, neck, arm, leg, foot, clavicle`), `strength` (`'scaled'` default, `'stock'`, or a factor).

## Geometry

The rig is warped piecewise-linearly between landmarks, per region: legs (heights through ankle, knee, hip; x by the hip
width ratio), trunk and head (hip through head top), arms (heights through hand tip, wrist, elbow, shoulder; x shifted
by the change in shoulder width), clavicles (x by the shoulder width ratio), foot (z about the ankle by the length ratio).
Every part position and joint anchor is mapped through its region, so the joints land on the landmarks exactly
(tested to 1 mm; in practice to 1e-12 m). Capsule end points are mapped and the radius is scaled by the girth
(default: the overall scale); boxes take their height from the mapped span and their width and depth from the girth;
the head sphere takes half its mapped span. Joint axes, twist and swing limits, damping, region and the spine split are
carried over unchanged.

**No interpenetration at rest.** Stock has none (`restOverlaps(HUMANOID)` is empty; the closest pair is neck and
clavicle at 10.6 mm). After warping, pairs that come closer than `min(their stock clearance, 1 cm) x scale` are pushed
apart by shrinking their lateral size (radius, or box half-width) in proportion: leg against leg, trunk box against the
arm beside it, any two capsules (hands and forearms against the thighs, neck against the clavicles). A body is never
made thinner than a quarter of its stock size x scale; a fit that still overlaps (arms hanging inside the hips) throws
with the pairs named, rather than returning a rig that explodes on the first step.

## Mass, inertia, strength (the rule)

- **Mass, `'density'` (default):** each part keeps the stock part's density: `m = m0 x V / V0`, with V the part's volume
  after the girth and before the clearance clamps (so a clamp does not make the body lighter). With `mass` given, all
  parts are then multiplied by one factor to that total. A uniform scale k gives `M = 75 kg x k^3`.
- **Mass, `'fractions'`:** each part gets the stock share of the total (`mass`, default `75 kg x k^3`).
- **Inertia:** not stored; every rig's inertia is computed from its shapes and masses (`rig/inertia.ts`, the stabilised
  diagonal), so it follows the new shapes and masses consistently. `minInertia` floors are scaled by `kM x kH^2`.
- **Strength (`'scaled'`):** every joint's `maxTorque` and `stiffness` x `kM x kH`, with `kM = M / 75 kg` and
  `kH = stature / 1.78 m`: torque to hold the same pose against gravity scales with weight x lever. Damping is a
  multiplier on the critical value from inertia and stays as it is. A uniform scale k gives torque x k^4.
- **Round trip:** a fit to the stock rig's own landmarks returns the stock definition bit for bit (every value within
  1e-9 of the base value is snapped back to it), for the stock rig and for its two-segment base.

A split-spine base (the stock body) is fitted as its two-segment body and then split again (`splitSpine`), and the fitted two-segment body is
registered as the split rig's reference, so the behaviours that map through the two-segment body (balance, the body
surface, the rig cache) use the fitted one, not the stock one.

## Behaviours on a fitted rig: stock-size assumptions

Fixed (each exactly unchanged on the stock body: a ratio of 1 or an offset of +0, both computed from the live stock
definition, so no number in `humanoid.ts` is copied):

| where | was | now |
|---|---|---|
| `rig/variants.ts` (legacy reference), `behaviours/rigCache.ts:147`, `behaviours/bodySurface.ts:227` | spine4 rigs mapped through the stock two-segment body | through the rig's own two-segment body (`legacyRigInfoOf`) |
| `behaviours/library/armReach.ts:137-148` keep-out (torso box, head, neck, thigh and shin radii) | stock metres | stock value + (rig measure - stock measure), per rig (`keepOutOf`) |
| `getup/classify.ts:116-129` lying / kneeling / seated / standing heights (0.45, 0.4, 0.7, 0.35, 0.7 m) | stock metres | x leg ratio |
| `getup/clips.ts` pelvis heights of 13 keys (`y: 0.63, 0.38, 0.5, 0.88, 0.17, 0.18, 0.27, 0.46, 0.5, 0.47, 0.51, 0.86` ...) | stock metres | x standing pelvis height ratio (`Y(...)`) |
| `falls/fall.ts:52` `OMEGA = 3.3` (sqrt(g / 0.9 m)), used at :421 and :669 | stock leg | `/ sqrt(leg ratio)` |
| `falls/airborne.ts` `PLAN_COM_H 0.7`, `AIR_LEAD_MAX 0.45`, lead `v / 3.3` over `0.85` | stock leg | lengths x leg ratio, omega / sqrt(leg ratio) |

Measured effect: on the judge every get-up, fall and chest test already passed on every build before these fixes, so
pass rates do not show them. The one measured change: the wounded-chest reach on the 0.85 body took 1.60-1.62 s with the
stock keep-out (shorter than stock's 1.77 s because the hand stopped against a too-large torso box it did not have) and
1.72-1.75 s with the fitted keep-out; on 1.1 and 1.2 the change is +-0.02 s. The get-up and fall changes are unmeasured
beyond "still pass".

Not fixed (left as they are, with the reason):

| where | assumption | why not |
|---|---|---|
| `balance2/planner.ts:355-398` reach tables, `controller.ts` widths and step limits (`MIN_WIDTH 0.14`, `PATH_WIDTH 0.15`, `MAX_WIDTH 0.7`, `SINK_DEPTH 0.17`, `stanceWidth 0.2`, `maxStepLength 0.75`), `heightKp 12000 / Kd 1500`, `TORSO_KP 900` | stock leg and 75 kg | balancer parameters (not to be changed). Tried and reverted: reach x leg ratio made push 60 on the 0.85 body worse, 20/20 -> 15/20 (lateral pushes fell), shortTrunk unchanged at 14/20 |
| `balance2/controller.ts:440, :1449` foot box default | stock foot | only used when the foot is not a box (never on these rigs) |
| `balance2/planner.ts:220` `createStepPlanInput(0.05, 0.1)` | stock foot margins | balancer parameter |
| `locomotion/clipGait.ts:264, 330, 399`, `gait.ts:34, 36`, `proceduralGait.ts:32` (pelvis height, stride) | stock leg | locomotion is another work area; the animated walk passes on every build anyway (it reads leg lengths for its IK) |
| `injury/zones.ts:92-107, 135-149`; injury severity from impulse (`refImpulse`), blood volume 5 L | stock body, 75 kg | injury is another work area. Measured: a 25 N·s chest hit scaled to the 1.1 body's mass (33 N·s) gave severity 1, an instant death. The judge passes the stock severity explicitly to get past it |
| `falls/params.ts:30, 36, 38` descend heights | stock leg | tuned with the descend poses; no failure seen |
| `falls/fall.ts:1089-1090` hand lateral offsets 0.22 / 0.17 | stock shoulders | no failure seen |
| `bodySurface.ts` `BODY_SITES` offsets, `hands.ts:425` palm 0.035, sensors `KNEE_DOWN_MAX_HEIGHT 0.12` | stock sizes | small; no failure seen |
| grip 600 N, contact loads `LOADED 40 N`, `IMPACT_N 40` | 75 kg | force thresholds; a 46 kg body loads them at 61 % of stock |
| judge thresholds `phase2/targets.ts:41-44`, `locomotion/walking.ts:245`, `BODY_MASS_KG 75` | stock body | judges, not behaviours |
| mannequin radii | stock | cosmetic |

## Fit judge (`npm run -s fit:report -- --name <x> --jobs 3`)

Builds: stock; uniform 0.85, 0.95, 1.00 (round trip through `scaleHumanoid`), 1.10, 1.20; `shortTrunk` (trunk 0.85, legs
1.08), `wideShoulders` (shoulder width 1.2), `narrowShort` (shoulder width 0.82, arms 0.88). Seeds 1-5. Every test runs the
stock behaviours with their stock parameters.

- **stand**: balance (B) 10 s; pass = no balance loss and the pelvis never below 0.8 x its rest height.
- **push40 / push60**: 40 and 60 N·s at 1 s on the upper spine, forward / left / back / right; the impulse x M / 75 kg,
  so the change of speed of the body is the same as stock's (a heavier body gets a bigger push). Pass = no balance loss
  and the pelvis at 0.8 x rest or higher at the end (6 s run).
- **getup**: 150 N·s x M / 75 kg forward; the fall on balance loss, then the animated get-up; pass = handed back to balance
  and held for 3 s with no further balance loss.
- **walk**: animated locomotion at v = 1.4 m/s x sqrt(leg / stock leg) (equal Froude number v^2 / g L); pass = no takeover,
  not fallen, and mean speed after 6 s within 25 % of the command.
- **walkPhys**: the physical character controller with the same command. It fails on stock at 1.4 m/s too (it is tuned for
  slower walking), so it is reported but not used as a target.
- **chest**: a 25 N·s x M / 75 kg bullet hit to the front of the chest with the stock severity, balance on, the injury
  director's wound hold; pass = the hand reaches the wound within 1.8 s, holds it (within 0.07 m x height ratio) for at least
  80 % of the 5 s run after reaching it, and no balance loss.

Result (`reports/fit-final`, 585 runs, 62 s, 3 jobs):

| build | body | stand | push40 | push60 | getup | walk | walkPhys | chest |
|---|---|---|---|---|---|---|---|---|
| stock | 1.780 m, 75.0 kg, leg 0.943 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| s0.85 | 1.513 m, 46.1 kg, leg 0.802 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| s0.95 | 1.691 m, 64.3 kg, leg 0.896 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| s1.00 | 1.780 m, 75.0 kg, leg 0.943 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| s1.10 | 1.958 m, 99.8 kg, leg 1.038 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| s1.20 | 2.136 m, 129.6 kg, leg 1.132 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| shortTrunk | 1.771 m, 72.6 kg, leg 1.013 m | 5/5 | 20/20 | 14/20 | 5/5 | 5/5 | 0/5 | 4/5 |
| wideShoulders | 1.780 m, 75.3 kg, leg 0.943 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |
| narrowShort | 1.780 m, 73.7 kg, leg 0.943 m | 5/5 | 20/20 | 20/20 | 5/5 | 5/5 | 0/5 | 5/5 |

The s1.00 runs are bit-identical to stock (state hashes equal in 65/65).

Failures and what they show:

- **shortTrunk push60, sideways**: 60 N·s from the left fails on all 5 seeds and from the right on 1 of 5 (stock passes
  all). The legs are 7 % longer than stock and the trunk 15 % shorter, so the COM sits higher on longer legs; the stepping
  planner's reach tables and width limits are in stock metres (not fixed: balancer parameters). Pushes forward and back
  and every 40 N·s push pass.
- **shortTrunk chest, seed 2**: the hand reaches in 1.82 s against the 1.8 s limit (stock 1.77 s). Borderline.
- **walkPhys**: fails on every build including stock (see above); no conclusion about fitting.

Not covered by the judge: the phase 2/3/4/5 suites on fitted rigs (they judge against stock-tuned targets), a
non-uniform build that changes the hip width, very large changes (below 0.85 or above 1.2), terrain, hands and grabbing,
the injury director's limp and bleed-out on a fitted rig.

## Regression (no fitting used)

The default path is unchanged bit for bit: a hash sample of 45 runs (all of phase 5 at seed 1, every 9th phase 4
scenario, three walks), run in this tree and in an export of the base commit, gave identical hashes, both with the
19-part rig and with `RAGDOM_SPINE=4`. The full suites were then run once; see the change's report for the numbers.
