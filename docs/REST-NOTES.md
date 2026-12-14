# Rest behaviour after a fall: knockout release, rest ease, rest unload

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
