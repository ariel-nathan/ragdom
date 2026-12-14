# Clips: baked animation for the animated mode

Real animation clips (Quaternius Universal Animation Library, Standard tier, CC0) fitted to sinew's body, and a pose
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
// fr.pose: joint deltas (rig.jointCount × 4, xyzw, sinew's D convention) — targets for the pose solver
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
- So the same axes as sinew: no axis conversion. Root motion: the RM root bone moves along +Z (walk: 1.30 m in 1.333 s);
  the in-place file's root stays put.

Scale: legs by the leg-length ratio k = sinew hip height / source hip height = 0.9434 / 0.932 = 1.0121, applied to root
motion, pelvis translation and sole positions.

Bone map (source → sinew joint, child part):

| sinew part | source bone(s) | rest offset |
|---|---|---|
| pelvis (root) | pelvis | identity (14.5° rest direction mismatch = anatomy) |
| spine_lower | slerp(spine_01, spine_02, ½) | identity |
| spine_upper | spine_03 | identity |
| neck / head | neck_01 / Head | identity |
| upperarm, forearm, hand (l/r) | upperarm, lowerarm, hand | shortest rotation (T-pose arms vs sinew's hanging arms: 90°) |
| clavicle | not driven (identity) | the 38.5° mismatch would need retraction past the ±25° limit |
| thigh, shin, foot (l/r) | thigh, calf, foot | legs re-solved by IK to the source soles (below) |
| fingers, toes (`ball`), twist bones, IK bones | dropped | sinew has none |

Steps per clip: sample at 60 Hz; source FK; world deltas Δ per sinew part; joint delta D = Δparent⁻¹ Δchild; elbow
projected on its hinge axis (the off-axis forearm twist, up to 26° in the walk, is moved to the wrist: the child keeps
its world rotation); clamp to the joint limits; legs: soles = source ankle + Δfoot·(sole offset), × k in the heading
frame, solved by `createLegIk` (clamped); contacts from sole height + speed with hysteresis (on below 3 cm and
1.2 m/s, off above 5 cm or 2 m/s; gaps ≤ 5 frames filled, blips ≤ 2 frames dropped); loops rotated so frame 0 = left
touchdown; foot lock (planted edge anchored in world, offset decaying with 80 ms in swing, two passes for loops); ground
correction (stance: lowest corner to 0; swing: never below); root velocity / yaw rate by central differences.

Per clip (bake report, measured):

| clip | frames | natural speed on sinew (m/s) | src root / in-place stance | duty | clamping | slip before → after lock (mean / max m/s) |
|---|---|---|---|---|---|---|
| Idle_Loop | 150 | 0 | – | 1 | none (elbow off-axis 3°, moved to wrist) | – |
| Walk_Loop | 80 | 0.987 | 0.975 / 0.946 | 0.662 | wrist ≤ 2.5° (mean 0.35°) | 0.153 / 0.81 → 0.0088 / 0.369 |
| Jog_Fwd_Loop | 56 | 5.42 | 5.36 / 5.97 | 0.161 | hip ≤ 11.3° (mean 1.4°, 21 % of frames > 1°), ankle ≤ 3.9°, thoracic ≤ 3.6° | 0.80 / 1.39 → 0.197 / 0.574 |
| Sprint_Loop | 40 | 8.35 | 8.25 / 9.01 | 0.125 | small | 0.77 / 1.08 → 0.004 / 0.01 |
| Crouch_Idle_Loop | 176 | 0 | – | 1 | ankle_r ~11° throughout, thoracic 3.5° | → 0.009 |
| Crouch_Fwd_Loop | 120 | 0.759 | – / 0.602 | 0.775 / 0.70 | **ankle up to 53° (mean 25°)**: sinew's 25° dorsiflexion limit | 0.25 / 1.5 → 0.16 / 0.70 |

Notes:

- The jog and sprint are fast for their names (5.4 and 8.4 m/s), confirmed by the in-place file's stance foot speed: the
  source is like that, not a scale bug. Their contact duty is short (0.16 / 0.13).
- The source walk's stance foot slides ~4.7 cm forward at the other foot's heel strike and its toe dips 1.2 cm under the
  ground (source artifacts; the lock and ground pass remove them).
- Crouch on sinew is poor: the feet cannot stay flat at the crouch depth within the ankle limit (stance sole up to 13 cm
  off the ground in the crouch walk). A limit question (sinew dorsiflexion 25°), not hidden.
- Stance corner height after the bake: walk ≤ 2.9 cm, jog ≤ 3.3 cm (the rigid sinew foot cannot follow the toe break).

## The clip gait

`createClipGait(rig, { clips?, names?, accel = 2, decel = 3, turnAccel = 6, walkJog = [1.6, 2.2] })`:

- Speed 0: the idle clip's upper body and pelvis tilt (its yaw removed) on a neutral stance (feet under the hips), pelvis
  1.2 cm under the straight-legged height plus the clip's breathing.
- Moving: walk / jog / sprint share one canonical phase (0 = left touchdown, 0.5 = right touchdown; each clip's phase is
  warped so its touchdowns land there). The cycle frequency follows a cadence curve through the clips' natural
  frequencies (0.7× the walk's at 0, 1.12× at the walk's natural speed, 1.45× at 1.6 m/s, then the jog's, the sprint's).
  Each clip's stride is scaled about its mean foot position so that, played at that frequency, its stance feet move
  back at exactly the commanded speed (s = v / (L f)); the pelvis bounce shrinks with a shortened stride. The legs are
  re-solved by IK to the scaled soles every sample. Walk → jog blend over 1.6–2.2 m/s, jog → sprint between their
  natural speeds.
- Start / stop: like the procedural source (gait blend 0.3 s in / out; a start begins in double support just before
  the right foot lifts; a stop waits for double support at speed ~0).
- Turning: root yaw rate only (turn-acceleration limited); the animated mode's pose solver yaw-locks and replants the
  feet. No turn clips.
- `setCrouch(true)`: blends to the crouch idle / crouch walk over 0.4 s (works, looks poor: see the crouch numbers).
- `info` (debug Float64Array) and `naturalSpeeds` (walk, jog, sprint on this rig: 0.99, 5.42, 8.35 m/s).
- Allocation per sample: ~155 B (walk) to ~375 B (walk/jog blend) under plain node, not zero (boxed double arguments
  across the IK and blends); the procedural source measures ~300 B. Tests bound it at 1 kB.

Slip-free range (`anim:report`, undisturbed, 3 seeds, slip = lowest-corner speed of a supporting foot): mean slip ≤
0.002 m/s and p95 ≤ 0.005 m/s from 0.5 to 1.4 m/s (pure walk, stride scale 0.6–1.1). At 2.0 m/s (mostly jog) and
3.0 m/s (jog, stride scale ~0.5 of the 5.4 m/s jog) mean slip ~0.10 m/s, p95 0.5–0.7 m/s: about the procedural
source's numbers. The short-duty jog played at a fraction of its natural speed is a bounding gait with long flight and
short stance, and the planted foot is released early.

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
- Jog / sprint at 2–3 m/s: slip p95 ~0.5–0.7 m/s (as procedural). The UAL1 jog is a 5.4 m/s run; there is no slow jog.
- Crouch: ankle dorsiflexion limit; feet off the ground in the crouch walk.
- Arms: clavicles are not driven; shoulder shrug / retraction of the source is lost.
- Seen by eye only briefly in the playground (19 parts: standing idle, 1.4 m/s walk, 3 m/s jog, stop): plausible walk
  with arm swing and slight forward lean; the 3 m/s gait is a low, bent-knee bounding jog.
- The Quaternius base character as a drawn skin: the existing skin layer already loads a git-ignored model by URL
  (`?skinModel=/reports/models/...glb`); not tried with the Quaternius model and not changed here.
