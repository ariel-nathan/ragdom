# Rest behaviour after a fall: knockout release, rest ease, rest unload, relaxed rest pose

Notes from the Phase 3 rest work on `bodyFall` (fall phases SETTLE and REST). Three options, all on by default. Each one was
added off, measured, and then switched on in its own commit. The numbers below are full phase 3 runs (2080 runs, 10 seeds;
the fall layer runs only in the protective-mode runs), phase 4 runs and the balance decision run (`phase2:decide`). The
strain probe is `scripts/dev/p3strain.ts`: at the end of each run it lists the joints within 1° of a physics limit, using the
`ease.ts` model.

## koRelease (default true)

**What it does.** At consciousness 0 the layer lets go entirely:
- A staged descent is abandoned, including its wait (it emits `descentAbandoned {reason: 'unconscious'}`).
- Every joint gets `passiveTone`.
- At `passiveTone` 0 the command is held constant (the pose at the knockout).
- The fall's extra substeps are turned off.

**Root cause it fixes.** A target that follows the measured pose changes every step. The Jolt backend wakes the joint
constraints on every changed target (`ActivateConstraint`), so a limp body never fell asleep and its light parts kept
chattering.

**Numbers.**
- Knockout family (`p3-ko`, 10 trigger points × 10 seeds): 37/100 → 89/100.
- In 7 of 11 trigger points it settles the same as a pure ragdoll started at the same instant (`scripts/dev/p3ko.ts KOMODE=limp`).
- Every non-ko run in phase 3 was byte-identical. Phase 4 per-scenario results were unchanged.

**Tests.**
- `tests/integration/behaviours/falls.real.test.ts`: a standing knockout falls asleep (all part speeds exactly 0) within 6 s.
- The same file: a knockout during the descent wait releases at once.
- The same file: an injury director bleed-out reaches unconscious at about 22 s; tone is 0 from 6 steps later, and the body
  is asleep at 32 s.

**Still failing.** 11 ko runs fail, and the ragdoll fails them too (passive damping of a free body). That issue was passed to
the muscles side.

## restEase (default 10°)

**What it does.** After the REST hold blend, the held pose eases over `restEaseTime` (3 s) to a target pose:
- Every joint is moved at least `restEase` degrees off its limits (`ease.ts`).
- Knees and elbows move only off the flexion stop (straight is natural). Clavicles are not moved.
- The joints it moves get `restEaseTone` (0.6).
- Once the body is still, the measured pose is held again.
- Impaired joints stay passive, because the capability blend pulls their target to the measured pose.

**Numbers, on main ac6e8bb.**
- Phase 3: 765 → 773 (8 FAIL→PASS, mostly time to rest: a loaded limb that crept at rest tone; 0 lost).
- Phase 4 and decide: identical.
- Strain probe, non-wounded runs: 171 joints at a limit in 97 runs → 93 in 55.

**Settings that were rejected.**
- An ease time of 1.5–2 s moves bodies above the 0.1 m/s rest speed: about 30 runs lost.
- `restEaseTone` 1 eases more joints off their limits (43 left) but pushes one thrown-forward run past the 4 s rest limit.

**What is left.** Of the remaining strain, about 90% is wrists, plus elbows trapped under the body's own weight. In those
cases the limb has to come out from under the body; more joint tone does not free it. See the open problem below.

## restUnload (default true)

**What it does.** A resting body should not stay loaded on a locked arm. From the end of the settle blend (and in REST
after the hold blend), an arm is unloaded once when all of these hold:
- the arm has capability ≥ 0.5;
- its hand and forearm carry at least `unloadLoad` (60 N) for 0.3 s;
- its elbow is straight (≤ `unloadLockDeg`, 10°).

The unload itself:
- The elbow bends toward 90° at `unloadYieldTone` (0.15, overdamped).
- The shoulder and wrist go to the lying rest arm at `unloadArmTone` (0.6).
- After `unloadTime` (0.7 s) the measured pose is held again.
- It emits `restUnload`.
- It is skipped for knocked-out bodies.

**Numbers.**
- Phase 3: 773 → 779. slope-up-backward goes 1/10 → 7/10, where the body used to end seated on two straight arms carrying
  80–270 N. 0 runs lost.
- Phase 4 and decide: identical.
- Runs ending with a loaded, locked elbow: 10 → 3. The 3 left are light one-arm side props on slope-across-side (37–46 N).
  They are below `unloadLoad` on purpose: at 30 N their unload rolled the body and delayed rest past 5 s.

**Settings that were rejected.**
- Bending only the elbow left the body on its forearms.
- Sending the whole arm to the rest pose kept the locked arm as a strut.
- Unloading only in REST came too late for the 4 s rest limit.
- An unload time of 1.5 s gave rest at 4.2–4.4 s; 0.7 s gives 3.9–4.0 s. This margin is thin.

**slope-up-backward seed 4** still fails time to rest (4.13 s; limit 4 s). The right arm carries 272 N and passes the 0.3 s
check at 2.03 s. The left arm carries only 171 N and settles slower, so it passes the check 0.22 s later, at 2.25 s. The body
therefore drops in two steps: the left prop lets go at 2.97 s instead of 2.75 s, and the peak part speed is 2.2 m/s instead
of 1.5 m/s. It lies down (supine), but it is still above 0.1 m/s until 4.13 s.

A likely fix, not tried: when one propped arm starts its unload, start the other propped arm at the same time.

Seed 8 lies down on its own (no prop) and passes with or without the unload.

**Tests.**
- `falls.real.test.ts`, propped seated case: with the unload the body lies back, its arm load is under 20 N and it is at rest.
- The same file: an arm at capability 0.4 is not unloaded, and a knocked-out body is not unloaded.

## Rest pose diversity: restPose 'relaxed' (default) and rollArmTone

**The complaint.** Most falls ended the same way. Pushed backward or from the side, the body came to rest on its back with
the legs straight, the arms a little out and the head straight up.

**Probe.** `scripts/dev/rest-div.ts` runs about 510 falls per body and records the rest class and a pose descriptor for each:
phase 3 pushes 100/150/200 N·s in 8 directions, collapse, knockouts, slopes, trips, throws, directed wounds, and walking falls
at 1 and 2 m/s. Seeds 1–10. Diversity is the mean pairwise RMS distance over 20 joint angles, in degrees. A rest is
"canonical" when it is supine with hips and knees below 25° and elbows below 40°.

**Before** (main at 95d5aaa, 19 parts):
- 221 of 511 rests were canonical.
- Supine diversity was 5.3°. Push 135° and 225° gave 30 identical supine rests each (0.2°).
- Push 90° and 270° ended supine 41 times out of 60.

**Two causes:**
1. **The settle template.** SETTLE blends to one fixed pose per class (REST_*) at restTone 0.2. The joints are stiff (hip
   1500 N·m/rad), so the body reaches that pose almost exactly, and REST then holds it.
2. **The braced arm during the roll.** A side fall landed on its side, then the lower arm stayed braced at yieldTone (0.45)
   through ROLL and levered the body over onto its back. Measured on push 90°/270° (60 runs):
   - yieldTone 0.15: 0 of 60 ended supine (37 at 0.45);
   - trunkYieldTone 0.2: 23 ended supine;
   - an earlier settle: 0–1 ended supine, but phase 3 protective lost 29 runs (joint limits, head impulse).

**The fix:**
- `rollArmTone` 0.15 / `rollArmTime` 0.15 s / `rollArmLower`: in a side fall (side class weight above 0.5 at the impact)
  the lower arm drops to 0.15 tone from the roll on. Push 90°/270° now end supine 20 of 60 times; the rest end on that side.
  - Releasing both arms gave the same split but cost 11 phase 3 protective runs, from the body rocking on its side.
  - Releasing only the lower arm cost nothing (553 against 554 at push scale 1).
- `restPose` 'relaxed' picks the settle target per limb group (arms, legs, neck) from `REST_VARIANTS` in poses.ts.
  - The draw is seeded and weighted toward the variants nearest the measured limb (temperature 1.5 rad). The second limb of a
    pair is pushed away from the first limb's choice.
  - Each limb keeps a seeded share of its live measured pose, up to restKeep 0.3.
  - Variants are picked only once the trunk is on the ground and the COM is slower than restVariantSpeed (0.3 m/s). Until
    then the template applies, so a propped body is let down by the rest unload as before.
  - An arm carrying the body (propped) rests as the template arm. Holding it at its pose from the pick left it pushed up,
    and the get-up's blend out of it swung the hand at 4.7 m/s (phase 5 limit 4.5).
  - On ground steeper than restMaxSlope (10°) under the pelvis, no variants are used: the body rests as the template. On the
    15° phase 5 slope the get-up's blend out of a variant swung a hand or foot at up to 5 m/s; from the template it is 3.7.
  - Phase 5 blocked/side rests as the template. Its wall goes 8 cm beyond the resting body on the side the best clip rolls to.
    With an arm or leg lying out on that side, the wall ends up beyond the clip's roll, so there is nothing to refuse.
  - The trunk keeps the template (`restTrunk` off).
  - An unconscious body is not posed: the variant share scales with consciousness.
- `restPose: 'template'` restores the old rest. Set `rollArmTone` to 0.45 or above for the old arm brace as well.

**After** (19 parts / 21 parts):
- Canonical rests: 25 / 18 (were 221 / 206). Most of the remaining ones are on slopes, which keep the template.
- Supine diversity: 24.9° / 25.5° (was 5.3° / 5.9°). Prone 27.6° / 27.1°. Side 14.5° and 16.5° / 13.7° and 13.4°.
- Overall diversity: 31.7° / 31.6° (was 25.0° / 25.6°).
- No run still moving at the end, no part below the ground, 0–1 crossed legs.

**What did not work** (phase 3 protective, push scale 1, template with lower-arm release = 553):
- Nearest-variant pick with a small random term: both knees up in nearly every supine rest. That variant was inherited from
  the BACKWARD protect pose. The "knee up" variant was removed: it is held up by muscle alone and falls over at a knockout.
- A seeded ±8° jitter on the template alone: 533 (r16) against 552 without it (r17). The time-to-rest count is tuned to the
  exact template. Any change to the rest target costs runs whose rest lands at 3.7–3.9 s, against the 4 s limit.
- Pose share kept frozen at the settle start (the measured pose as a target): worse (509–517). The frozen pose holds the limbs
  where they were while the body was still moving.
- Variants for the trunk (bend, twist): about 5 runs worse.
- Picking the variants at the settle start: 527–533. Most of the loss was bodies still propped (slopes, steps) whose legs and
  arms moved under them. One body dropped onto its back with a 75° limit violation and 9 cm joint separation.
- relaxTime 0.3: higher head impulse. relaxTime 1.2, holdBlend 0.45 / 1.5, holdSpeed 0.4, restDamping 2.5: no gain or worse.

## Open: a body resting on arms folded or trapped under it

This affects about 48 non-wounded runs. In ledge-forward the wrists are jammed under the chest (about 130 N each); in
push100-315 the elbows are folded at 135–145° under the trunk.

**What was tried**, behind `unloadUnder` (off):
1. Arm to the prone rest pose (hands beside the head), with a chest lift. The body ended propped higher on its forearms.
2. Stronger arm tone. The arms pushed the chest up.
3. Arm straightened down along the trunk, with an upward assist on the upper trunk (2 × the arm load, up to 250 N), in 16 s runs:
   - ledge-forward: 4/4 arms come out (load 134 → 12 N);
   - push100-315: 3 of 4 end in a push-up on half-straight arms, carrying about 180 N.
4. Option 3 in full phase 3 (`unloadTime` 2.5 s): 773 → 705, 68 PASS→FAIL. Phase 3 runs end about 3 s after REST, so any
   repositioning longer than that counts as residual motion.

**Why it does not fit here.** The chest lift is an external assist, not muscle. Pulling an arm out from under the chest is a
sequence: roll to one side, slide the arm out, roll back. That belongs with the get-up work, where rolling exists.
