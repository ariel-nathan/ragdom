# Clips: baked animation for the animated mode

Real animation clips (Quaternius Universal Animation Library, Standard tier, CC0) fitted to ragdom's body, and a pose
source that plays them (`createClipGait`), interchangeable with the procedural stand-in (`createAnimatedGait`). The
procedural source stays the library default (see "Default" below); the playground uses the clips.

Files:

- `scripts/anim-glb.ts`: minimal glTF / GLB reader (nodes, skins, animations, LINEAR / STEP / CUBICSPLINE sampling).
  No matrix nodes, no data URIs, no external buffers beyond the GLB binary chunk.
- `scripts/anim-bake.ts`: the offline bake (`npx tsx scripts/anim-bake.ts <UAL1_Standard_RM.glb> [--inplace <glb>]
  [--out <file>] [--check]`). Writes `src/behaviours/library/locomotion/animated/clips/ual1.ts`.
- `src/behaviours/library/locomotion/animated/clip.ts`: the clip format, `ClipSampler`, mirroring, the packed form.
- `src/behaviours/library/locomotion/animated/clipGait.ts`: `createClipGait(rig, options)`, a `GaitPoseSource`.
- `src/behaviours/library/locomotion/animated/clips/ual1.ts` (generated, 140,731 bytes) + `NOTICE.md` (source,
  licence, re-bake command).
- `tests/behaviours/clips.test.ts`.

The raw GLB files are not committed. They live in the git-ignored `reports/models/quaternius-animation-library/` of a
checkout; the bake reads them by path. Everything else (tests, playground, reports) works without them; the bake
determinism test is skipped when the GLB is absent.

## Clip format and sampler API (shared with get-up)

```ts
import { decodeClipPack, ClipSampler, createClipFrame, mirrorClipFrame, UAL1 } from '.../locomotion/animated/index.js';
const clips = decodeClipPack(UAL1);                     // Map<name, ClipData>
const smp = new ClipSampler(rig, clips.get('Walk_Loop')!);  // either body variant
const fr = createClipFrame(rig);                        // reusable output
smp.sample(time, fr, mirror?);   // loops wrap (root motion composed across loops), one-shots clamp
smp.samplePhase(phase, fr, mirror?);
// fr.pose: joint deltas (rig.jointCount × 4, xyzw, ragdom's D convention) — targets for the pose solver
// fr.pelvisPos (heading frame: x left, y up = height above ground, z forward), fr.pelvisRot
// fr.rootVel (heading frame), fr.yawRate, fr.root (x, z, yaw integrated from time 0)
// fr.contact[0|1] (left, right: 1 = planted), fr.phase (0..1; 0 = left touchdown for the loops)
```

- `ClipData` (plain typed arrays, 60 Hz): `name, fps, frames, loop, joints` (19-part joint names), `pose` F×J×4,
  `pelvisPos` F×3, `pelvisRot` F×4, `rootVel` F×3, `yawRate` F, `contact` F×2 (Uint8), `speed`, optional `events`
  `{ lOff, rOn, rOff }` (phases). `createClip({...})` builds one from plain arrays, so a host (or the get-up agent) can
  supply its own clips without the bake.
- 21-part body: clips are stored for the 19-part joints; `spine_lower` / `spine_upper` deltas are written to the
  leaders (lumbar / thoracic); the rig's split pairs (`forwardKinematics`, `clampPoseToLimits`) give each follower half.
- Mirroring: left / right joints swapped, each delta `(x, −y, −z, w)`, pelvis x / root x / x velocity negated, yaw rate
  negated, contacts swapped, loop phase + 0.5. `sample(t, out, true)` equals `mirrorClipFrame(rig, sample(t))` (test).
- Packed form (`ClipPackData`, version 1): per clip one base64 string of Int16 frames: 4J quaternion components / 32767,
  pelvis position / (32767/4) m, pelvis rotation, root velocity / (32767/16) m/s, yaw rate, contact bits. Decoding
  renormalises the quaternions. Quantisation error < 3e-4 (test).
- Allocation: `samplePhase` ~5 B per call, `sample(time)` ~34 B per call (measured under plain node with
  `scripts/dev/clip-alloc.ts` bundled by esbuild; boxed double arguments where V8 does not inline). Not literally zero;
  the test bounds a sample + samplePhase pair at 64 B.

## Bake pipeline (measured facts)

Source: `UAL1_Standard_RM.glb` (root motion) and `UAL1_Standard.glb` (in place, for a root-speed cross-check only).
67 nodes, one skin of 65 joints, keys at 30 fps LINEAR; root node rotated −90° about X (the Z-up to Y-up of the
exporter). Rest pose = T-pose (identical to the `A_TPose` animation).

Conventions, verified from the data (rest FK of the skin):

- Y up: head joint at y 1.569, feet at ~0; the model mesh minimum y is −0.0095 (ground at 0).
- Faces +Z: toe − ankle = (0, −0.088, +0.228) on both feet.
- Left = +X: `thigh_l` at x +0.089, `thigh_r` at −0.089.
- Right-handed, quaternions xyzw (glTF). SI metres.
- So the same axes as ragdom: no axis conversion. Root motion: the RM root bone moves along +Z (walk: 1.30 m in 1.333 s);
  the in-place file's root stays put.

Scale: legs by the leg-length ratio k = ragdom hip height / source hip height = 0.9434 / 0.932 = 1.0121, applied to root
motion, pelvis translation and sole positions.

Bone map (source → ragdom joint, child part):

| ragdom part | source bone(s) | rest offset |
|---|---|---|
| pelvis (root) | pelvis | identity (14.5° rest direction mismatch = anatomy) |
| spine_lower | slerp(spine_01, spine_02, ½) | identity |
| spine_upper | spine_03 | identity |
| neck / head | neck_01 / Head | identity |
| upperarm, forearm, hand (l/r) | upperarm, lowerarm, hand | shortest rotation (T-pose arms vs ragdom's hanging arms: 90°), then the upper arm twisted about its own axis (below) |
| clavicle | not driven (identity) | the 38.5° mismatch would need retraction past the ±25° limit |
| thigh, shin, foot (l/r) | thigh, calf, foot | legs re-solved by IK to the source soles (below) |
| fingers, toes (`ball`), twist bones, IK bones | dropped | ragdom has none |

Steps per clip: sample at 60 Hz; source FK; world deltas Δ per ragdom part; joint delta D = Δparent⁻¹ Δchild; upper arm
twisted about its own axis so that the ragdom elbow hinge axis is perpendicular to the source's upper arm / forearm plane
(read from the rig's elbow axis and rest arm; weighted by how bent the elbow is, full above ~20°): without it the shortest
rest rotation leaves the hinge axis up to 45° off the bend plane in the jog / sprint, the hinge projection then bends
the forearm in the wrong plane (forearm direction error 17.5° mean / 45° max, elbows flared out, forearms not crossing
toward the midline; measured with scripts/dev/gait-strips.ts) — after it 0°; twist added: mean ~17°, max 45° in the
jog / sprint; elbow projected on its hinge axis (what off-axis rotation remains, ≤ 15° in the walk, is moved to the
wrist: the child keeps its world rotation); clamp to the joint limits; legs: soles = source ankle + Δfoot·(sole offset), × k in the heading
frame, solved by `createLegIk` (clamped); contacts from sole height + speed with hysteresis (on below 3 cm and
1.2 m/s, off above 5 cm or 2 m/s; gaps ≤ 5 frames filled, blips ≤ 2 frames dropped); loops rotated so frame 0 = left
touchdown; foot lock (planted edge anchored in world, offset decaying with 80 ms in swing, two passes for loops); ground
correction (stance: lowest corner to 0; swing: never below); root velocity / yaw rate by central differences.

Per clip (bake report, measured):

| clip | frames | natural speed on ragdom (m/s) | src root / in-place stance | duty | clamping | slip before → after lock (mean / max m/s) |
|---|---|---|---|---|---|---|
| Idle_Loop | 150 | 0 | – | 1 | none (elbow off-axis 3°, moved to wrist) | – |
| Walk_Loop | 80 | 0.987 | 0.975 / 0.946 | 0.662 | wrist ≤ 2.5° (mean 0.35°) | 0.153 / 0.81 → 0.0088 / 0.369 |
| Jog_Fwd_Loop | 56 | 5.42 | 5.36 / 5.97 | 0.161 | hip ≤ 11.3° (mean 1.4°, 21 % of frames > 1°), ankle ≤ 3.9°, thoracic ≤ 3.6° | 0.80 / 1.39 → 0.197 / 0.574 |
| Sprint_Loop | 40 | 8.35 | 8.25 / 9.01 | 0.125 | small | 0.77 / 1.08 → 0.004 / 0.01 |
| Crouch_Idle_Loop | 176 | 0 | – | 1 | ankle_r ~11° throughout, thoracic 3.5° | → 0.009 |
| Crouch_Fwd_Loop | 120 | 0.759 | – / 0.602 | 0.775 / 0.70 | **ankle up to 53° (mean 25°)**: ragdom's 25° dorsiflexion limit | 0.25 / 1.5 → 0.16 / 0.70 |

Notes:

- The jog and sprint are fast for their names (5.4 and 8.4 m/s), confirmed by the in-place file's stance foot speed: the
  source is like that, not a scale bug. Their contact duty is short (0.16 / 0.13).
- The source walk's stance foot slides ~4.7 cm forward at the other foot's heel strike and its toe dips 1.2 cm under the
  ground (source artifacts; the lock and ground pass remove them).
- Crouch on ragdom is poor: the feet cannot stay flat at the crouch depth within the ankle limit (stance sole up to 13 cm
  off the ground in the crouch walk). A limit question (ragdom dorsiflexion 25°), not hidden.
- Stance corner height after the bake: walk ≤ 2.9 cm, jog ≤ 3.3 cm (the rigid ragdom foot cannot follow the toe break).

## The clip gait

`createClipGait(rig, { clips?, names?, accel = 2, decel = 3, turnAccel = 6, walkRun = [1.85, 2.15] })`:

- Speed 0: the idle clip's upper body and pelvis tilt (its yaw removed) on a neutral stance (feet under the hips), pelvis
  1.2 cm under the straight-legged height plus the clip's breathing.
- Moving: walk / jog / sprint share one canonical phase (0 = left touchdown, 0.5 = right touchdown; each clip's phase is
  warped so its touchdowns land there). Each clip's stride is scaled about its mean foot position so that, played at
  the cycle frequency, its stance feet move back at exactly the commanded speed (s = v / (L f)). The legs are re-solved
  by IK to the scaled soles every sample.
- Walk: cadence 0.7× the clip's at 0, 1.12× at its natural speed (1.7 steps/s at 1 m/s), 1.5× at 1.6 m/s, 1.72× at
  2.2 m/s (2.47 steps/s, stride 1.62 m at 2 m/s); walking while turning above 1.2 m/s steps up to 15 % quicker per
  rad/s (shorter strides: the outer leg of a 2 m/s turn otherwise over-extends at toe-off and the solver digs the toe
  in, 6–9 cm). Above a stride scale of 1.1 the pelvis is lowered 0.12 m per unit stride scale (≤ 5 cm; ~2 cm at 2 m/s)
  so the trailing leg is not at full stretch at toe-off.
- Walk ↔ run: switched with hysteresis (run from 2.15 m/s, walk again below 1.85; human walk–run transition ~2.0–2.1
  m/s) at a touchdown, then blended over 0.3 s (the walk half of the blend keeps the stride of the switch speed while
  the body still accelerates). One gait at a time otherwise: no steady walk / jog mix.
- Run: the UAL1 jog is a 5.4 m/s leaping run (2.14 steps/s, duty 0.17, 24 cm bounce, 84° arm swing, 129° knee swing,
  24° lean). The old gait played it stride-scaled at 2–3 m/s: the same 2.2 steps/s at every speed (human ~2.6), duty
  0.07–0.14 (human ~0.35–0.4), flight 73–85 % of the cycle, 11–13 cm bounce, full arm pump and lean, swing foot
  thrown far ahead, and the stride scaled only in the swing-foot path gave an ankle clamped by up to 42° (that is the
  "poorly animated run" at 2–3 m/s). Now reshaped by speed toward human running (RUN_KNOTS in clipGait.ts, piecewise
  linear in v, knots 2, 3, 4, 5.42, 8.35 m/s): step rate 2.5 / 2.66 / 2.78 / 2.9 steps/s, the sprint's at its speed;
  stance duty 0.42 / 0.37 / 0.33 / 0.29 (each foot's stance re-timed to it, the body on a smooth C1 warp that puts the
  clip's mid-stance at the new one; the stance sweep at most 1.15× the clip's); bounce 6 / 7.5 / 8.5 / 10 cm; upper
  body excursion about its cycle mean 0.5 / 0.62 / 0.78 / 1; trunk mean (lean) and shoulder mean moved toward the
  walk's at low speed (weights 0.25 / 0.4 / 0.65 / 1 and 0.4 / 0.5 / 0.7 / 1); swing path (heel kick, back swing) 0.55
  / 0.65 / 0.8 / 1 of the clip's departure from the lift-off → touchdown chord; the swing foot's reach past its
  touchdown point eased to 6 / 6 / 10 / 30 cm; feet flattened by the excursion factor; pelvis mean height the walk's
  up to 3 m/s, the clip's at 5.4. A swing foot the leg could only reach straight is drawn in smoothly toward the hip
  (hip–ankle distance past 0.975 of the leg compressed into 0.998), so the knee eases out instead of locking straight
  and snapping bent at touchdown. Above the jog's natural speed it blends to the sprint as before.
- Start / stop: like the procedural source (gait blend 0.3 s in / out; a start begins in double support just before
  the right foot lifts; a stop waits for double support at speed ~0).
- Turning: root yaw rate only (turn-acceleration limited); the animated mode's pose solver yaw-locks and replants the
  feet. No turn clips.
- `setCrouch(true)`: blends to the crouch idle / crouch walk over 0.4 s (works, looks poor: see the crouch numbers).
- `info` (debug Float64Array) and `naturalSpeeds` (walk, jog, sprint on this rig: 0.99, 5.42, 8.35 m/s).
- Allocation per sample: ~155 B (walk) to ~375 B (walk/jog blend) under plain node, not zero (boxed double arguments
  across the IK and blends); the procedural source measures ~300 B. Tests bound it at 1 kB (also on the run path).

Gait per speed (scripts/dev/gait-strips.ts, kinematic, one cycle; reports/gait/{before,after}.html when regenerated):

| v (m/s) | gait | steps/s | stride (m, cycle) | duty | flight | bounce (cm) | lean (°) | arm swing (°) | knee swing (°) | ankle IK clamp max (°) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1.4 | walk | 2.06 | 1.36 | 0.69 | 0 | 5.3 | 9.1 | 34 | 90 | 0 |
| 2.0 | walk (was 74 % jog) | 2.47 (2.20) | 1.62 (1.82) | 0.69 (0.07) | 0 (0.85) | 5.3 (7.9) | 9.1 (20.6) | 34 (66) | 92 (107) | 0 (29) |
| 2.5 | run (was jog) | 2.58 (2.20) | 1.94 (2.27) | 0.35 (0.14) | 0.29 (0.73) | 6.7 (11.1) | 17.0 (24.3) | 40 (84) | 92 (121) | 11 (42) |
| 3.0 | run (was jog) | 2.66 (2.19) | 2.26 (2.74) | 0.34 (0.13) | 0.33 (0.73) | 7.5 (13.4) | 17.8 (24.3) | 45 (84) | 95 (123) | 9.5 (34) |
| 4.0 | run | 2.78 (2.17) | 2.88 (3.68) | 0.29 (0.14) | 0.42 (0.73) | 8.5 (18.0) | 20.2 (24.3) | 61 (84) | 106 (126) | 7.5 (18) |
| 5.4 | run (the clip) | 2.90 (2.14) | 3.73 (5.04) | 0.23 (0.13) | 0.54 (0.73) | 10.0 (24.6) | 23.7 (24.3) | 84 (84) | 118 (129) | 1.0 (0.2) |

(before in brackets; duty and flight from the kinematic foot height, so they differ a little from the contact flags.)
Human references used (rounded, from treadmill / overground gait studies): walking 1.4 m/s ~1.9 steps/s; fast walk 2
m/s ~2.2–2.4 steps/s; walk–run transition ~2.0–2.1 m/s; running step rate ~2.5 steps/s at 2 m/s, ~2.65 at 3, ~2.8 at
4, ~2.9 at 5.4; running duty ~0.4 at 2.5 m/s, ~0.37 at 3, ~0.3 at 5; vertical pelvis excursion 6–10 cm; jogging
swing knee ~90–105°. Hip IK clamp 5.7° at 4 and 5.4 m/s (none before); the rest unclamped.

Slip-free range (`anim:report`, undisturbed, 3 seeds, slip = lowest-corner speed of a supporting foot): mean slip ≤
0.0025 m/s and p95 ≤ 0.006 m/s from 0.5 to 2.0 m/s (walk; 2.0 was 0.107 / 0.70 as a jog blend); turning at 2 m/s
0.006 (was 0.115). At 3.0 m/s (run) mean 0.099 (was 0.101), but p95 0.69 (was 0.53) and max 5.2 m/s (was 1.6): the
animated mode's solver still releases a planted running foot early now and then. The 3 m/s run's slip depends on
history: switching to the run later in an acceleration gave 0.14 until the walk half of the switch blend was held at
the switch speed.

## Measurements: procedural vs clip (`npm run -s anim:report`, `--source procedural|clip`, both bodies)

See the final report; the tables are in `reports/anim-{proc,clip}-s{2,4}.txt` when regenerated:

```sh
npm run -s anim:report -- --jobs 3 --spine 2 --source clip --out reports/anim-clip-s2
```

Summary (measured, seeds 1–3 undisturbed, 10 seeds per take-over trigger):

- Undisturbed, 19 and 21 parts give the same table to 3 decimals. Clip better: turns (turn-1.0: mean slip 0.075 →
  0.004), slopes (±5°: 0.057 / 0.031 → 0.008 / 0.011; ±10°: 0.110 / 0.063 → 0.027 / 0.035), stairs (0.018 / 0.051 →
  0.003 / 0.008), foot penetration (≤ 0.0005 m except turn-in-place), p95 at 2–3 m/s. Clip worse: walk 0.5–1.4 slip
  (0.000–0.001 → 0.0014–0.0022 m/s mean: both negligible), speed error (0.002–0.004 → 0.008–0.011 m/s), **turn in place:
  foot penetration 0.049 m** (procedural 0.0008).
- Take-overs: every trigger still takes over (690/690); **recovered (balance held after the take-over) 199 → 143 (19
  parts), 198 → 148 (21 parts)**; clean falls 486 → 541 / 488 → 540; failed 5 → 6 / 4 → 2, mostly at 2 m/s pushes and shots (the jog-weighted gait at 2 m/s has flight phases
  and a deep knee bend at the moment of the take-over). Switch continuity (position / COM jump) is unchanged.
- After the walk / run reshaping (19 parts, `--source clip`, 10 seeds per trigger): recovered 234 → 297, clean falls
  453 → 392, failed 3 → 1 (690 runs); by speed recovered 135 → 131 (1.0 m/s), 92 → 106 (2.0), 7 → 60 (3.0). Tried and
  dropped: running at 2.0 m/s (switch at 1.9) recovers 14–24 / 230 at 2.0 m/s whatever the slow-run shape (duty,
  height, excursions), the walk 104–106; a walk to 2.15 m/s without the turn cadence digs the outer toe in (6–9 cm)
  in a 2 m/s turn.

## Default

Not changed: `AnimatedLocomotion` still defaults to the procedural source, because the clip gait is not at least as good
on every result (take-over recovery and turn-in-place penetration are worse). Hosts opt in with
`new AnimatedLocomotion(world, c, { source: createClipGait(c.rig) })`. The playground opts in (`?gait=procedural` for
the stand-in).

## What looks wrong / limitations

- Recovery after a take-over at 2 m/s is worse than with the procedural source (above). A walk → jog blend starting later
  helps recovery but slips more (tried [1.8, 2.6], [2.2, 3.0], [2.6, 3.4]: walk-2.0 slip 0.08 / 0.39 / 0.42 m/s mean).
- Turn in place: a foot corner goes 4.9 cm into the ground (stepping in place with the walk's toe-off pitch while the
  solver yaw-locks the planted foot). Flattening the foot pitch with a short stride removed it but tripled the slip of
  the other turns; not kept.
- Run at 3 m/s: slip p95 ~0.7 m/s (as procedural). The UAL1 jog is a 5.4 m/s run; the slow run is synthesised from
  it (above); a real slow-jog clip would bring what the reshaping cannot: a different stance-leg strategy (heel / mid-
  foot contact, the knee flexing 40–45° after touchdown instead of the clip's toe-strike bounce), the arms' own timing
  and carriage at a jog, and a less pronounced high-knee / heel-kick swing.
- Crouch: ankle dorsiflexion limit; feet off the ground in the crouch walk.
- Arms: clavicles are not driven; shoulder shrug / retraction of the source is lost.
- Seen by eye (strips and the playground, 19 parts): 1.4 and 2.0 m/s a plausible walk (2.0 brisk and a little lower);
  2.5–3 m/s an easy run with modest lean and compact arm swing; the running stance knee (55–60° at mid-stance) is still
  deeper than a human jog's 40–45°, the elbows are held at ~88° throughout and the forearms swing in front of the body.
- The Quaternius base character as a drawn skin: the existing skin layer already loads a git-ignored model by URL
  (`?skinModel=/reports/models/...glb`); not tried with the Quaternius model and not changed here.
