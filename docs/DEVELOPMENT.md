# Development guide

Everything a new contributor needs to build, test and measure ragdom. For the shape of the code see
[ARCHITECTURE.md](ARCHITECTURE.md); for contribution rules see [../CONTRIBUTING.md](../CONTRIBUTING.md).

The commands below were run while writing this guide, on Windows 11, Node 26.13.0, npm 11.20, a 16-thread desktop CPU.
Timings are from that machine with the judges' default worker count (8); expect several times longer on a machine with
2-4 cores. The `npm run dev` playground server was not started while writing this guide (it was only built).

## Prerequisites

- **Node.js 22.12 or newer.** Vite 8 needs `^20.19 || >=22.12`, vitest 5 needs `^22.12 || ^24 || >=26`, and
  `@types/node` is 24. Everything here was measured on 26.13.0; CI pins the 26 line.
- npm (comes with Node) and git. No other toolchain: Jolt Physics is a WebAssembly package from npm, there is nothing to
  compile.
- Windows, macOS and Linux should all work. Development so far was on Windows; the tests do not read
  platform-specific paths or depend on line endings.
- A modern browser for the playground.

## Install and check

```sh
npm ci                  # exact lockfile install (use this, not npm install)
npm run typecheck       # tsc --noEmit (TypeScript 7), a couple of seconds
npm test                # vitest run: the whole suite, see below
npm run build:sandbox   # vite build of the playground and sandbox/examples/three-basic.html (output: sandbox/dist, git-ignored)
```

`typecheck` covers `src`, `sandbox`, `scripts` and `tests` with `strict`, `noUncheckedIndexedAccess`,
`noImplicitOverride` and `verbatimModuleSyntax` (use `import type` for types).

## The playground

```sh
npm run dev             # vite sandbox --port 5173  ->  http://localhost:5173
```

A development tool, not part of the library: a Three.js viewer with a live simulation (push, shoot, drop, walk, get up,
behaviour sliders, wound and fall markers, a recorder) and a replay mode for `.rec` recordings (`?replay=<url>`, or
drop a `.rec` file on the page). The record button downloads the live session as a `.rec` you can attach to an issue.
URL parameters include `seed`, `characters`, `terrain`, `walking=1`, `getup=1`, `falls=`, `arms=`, `balance=A|B`, `tone`
and `pin=1` (see `sandbox/src/main.ts`). The live demo is at <https://ragdom.arielnathan.com>.

The dev server also serves the git-ignored `reports/` folder at `/reports/` so a recording a judge wrote can be opened
with `?replay=/reports/<...>.rec`.

## The website

The website (https://ragdom.arielnathan.com) is the `site/` folder. `npm run build:site` records the demo runs and
writes the static pages to `site/dist`. It needs nothing that is not in the repository.

Cloudflare builds and deploys the website on every push to `main`. The settings of the `ragdom` Worker (Settings,
then Builds) are:

| Setting | Value |
|---|---|
| Repository | `ariel-nathan/ragdom` |
| Branch | `main` |
| Root directory | `/` |
| Build command | `npm ci && npm run build:site` |
| Deploy command | `npx wrangler deploy --config site/wrangler.jsonc` |

Use npm in these commands, not another package manager: `package-lock.json` is the only lockfile, and `npm ci`
installs exactly what it lists. The build does not run the tests, so a push with failing tests still goes live.

## Tests

```sh
npm test                                          # everything (vitest run)
npx vitest run tests/behaviours/determinism.test.ts   # one file
npx vitest run -t "name fragment"                 # by test name
```

At this commit: **1238 passed, 9 failed, 2 expected failures, 4 skipped** (the 9 failures are listed in the change that made
the 21-part body the stock body: contact-limited and reach cases measured on that body, to be fixed, not loosened) (the expected failures are `it.fails` known misses in
`tests/integration/balance2/stages.test.ts`, run against the real thresholds and expected to fail; the skips are two
`it.skip` experiments and two rest-unload tests skipped for want of a propped case). The full run took about 6 minutes (380 s) on the 16-thread machine; on a 2-4 core CI runner expect much longer. Anything else is a regression. The count includes the clip re-bake test, which only runs when the
original animation GLB is on disk (see the last bullet). **On a fresh clone without it, one more test is skipped.**

- `tests/<area>` mirrors `src/<area>`: unit tests on stubs and fixtures (`tests/behaviours/fixtures.ts` gives you a
  real `RigInfo`, neutral sensors and a no-op world).
- `tests/integration/**` and `*.real.test.ts` run on the **real Jolt backend** with the real humanoid. They are the ones
  that catch behaviour regressions, and the slow ones.
- `tests/three` covers the binding with a toy Mixamo-named skeleton and no renderer (nothing needs a GPU or a browser).
- Some tests assert allocation budgets (`< 16 B` per behaviour update) and determinism (same seed, same hash). The
  allocation tests are sensitive to machine load: if the suite is run next to something heavy, one can fail
  spuriously; re-run it alone before reporting a failure. (One binding allocation test retries for this reason.)
- `tests/behaviours/clips.test.ts` has one test, skipped without the raw animation GLB (it is not in the repository; see
  [CLIPS-NOTES.md](CLIPS-NOTES.md); `RAGDOM_UAL1_GLB` can point at it), that re-bakes the clips and compares them with the
  committed data. That is why a clone without the GLB shows one more skip.

## The judges

Tests say "this works". The **judges** say "how well": each is a script that runs a family of scripted, seeded
scenarios headless over many seeds (usually 1-10), scores each run with named checks, and prints tables. They are the
project's acceptance criteria. They write under `reports/` (git-ignored; do not commit it) and are not part of
`npm test` or pull request CI.

All are `npm run <name> -- <options>`. Most take `--jobs N` (worker threads), `--seeds 1,2,3`, and a family or filter
option for quick subsets. They run the stock 21-part body. Re-running seed 1 of every scenario and comparing a hash of the poses is part of every judge
(the determinism check, `--no-determinism` skips it).

| Command | What it measures | Time (this machine) | Baseline at this commit |
|---|---|---|---|
| `npm run phase2:decide -- --balance B` | **Balance.** Standing push recovery: pushes of 30-150 N·s from 8 directions, hits, shoves, double pushes, slopes, a box, rough ground, a ledge, weakened strength, random sweeps; seeds 1-10 (1810 runs). Pass = all checks of a run; *recovered* is counted only where recovery is required. Compares with a stored baseline when one exists (`--save-baseline`, per-family two-proportion test). `phase2:report` is the same suite as one run (`--balance A\|B`; B is the current controller). | ~60 s | **PASS 1520/1810, RECOVERED 1002/1020** |
| `npm run phase3:report` | **Falls.** Pushes, trips and collapses in four modes (protective, limp, rigid, today) over families and directions: head impact speed and impulse, protected-first, elbow ok, joint-limit excess, time to rest, lying and stable. The headline is the number of passing runs (the total is not printed; it is the count of `pass: true` in `reports/phase3-<name>/summary.json`). | ~170 s with `--jobs 4` | **765/2080** (protective 543/640), determinism 64/64 |
| `npm run phase4:report` | **Hit reactions, wounds, bleed-out.** Every wound scenario over a hit zone × direction × impulse grid: reaction onset and kind, hand to the wound, stagger, bleeding, collapse and death timing, distinct signatures per zone. Cross-run checks compare scenarios with each other. Use a `--filter` that matches (0 matches hangs). | ~70 s | **950/980**, cross-run **132/132** |
| `npm run phase5:report` | **Get-up.** Knock-downs and collapses on flat and sloped ground, refusals, interruptions, blocked space, forced starts: does the character stand and hold, which clip it chose, blend jumps. | ~60 s | get-up **220/220** stood and held; all **310/310** |
| `npm run anim:report` | **Animated walking and take-over.** Undisturbed walking (flat, turns, start/stop, slopes, stairs; slip, speed error, penetration) and take-overs while walking (pushes, shots, a wall, a ledge) × speed: recovered / clean fall / failed. `--source procedural` (default) or `--source clip`. | ~45 s per source | take-over (of 690) recovered / clean falls / failed: procedural **376 / 310 / 4**, clip **336 / 349 / 5** |
| `npm run freefall:report` | **Free fall.** Drops, drops onto slopes, walk-offs and spins in four modes: feet first, head and torso impact speed, limp, rest time, net assist force in flight. | ~40 s | observed 880 runs, 316 pass over all modes (protective 194/220; the limp / rigid / today modes are comparison controls), determinism 22/22 |
| `npm run grab:report` | **Hands.** Grab, hang, wall brace, ledge catch: attach rate and time, holding under load, release timing. | ~45 s | observed "All runs passed: 1320/1330" (its own summary line), 380/380 attached |
| `npm run locomotion:report` | **Character controller** (physical walker) acceptance by stage: walking, turning, stairs, hand-over, determinism. | ~15 s for `--filter rung`; sequential | `--seeds 1,2,3 --filter rung`: **8/9**, determinism 3/3 (verified here; the stages not built yet are listed in its output) |
| `npm run walking:report` | **Tracked gait** (faster walking, `docs/WALKING-NOTES.md`): speed error, slip, penetration, assist. | ~65 s, sequential | observed **PASS 40/84**, determinism 28/28 (the tracked gait is documented as not yet robust above 0.8 m/s, so this is not expected to be all green) |
| `npm run movehit:report -- --name x` | **Reactions while moving.** Graded hits on a walker by source, speed, zone, grade, seed: grade, take-over, recovery time, hand on the wound, limp, slip, speed jump, determinism. `movehit:calibrate` derives the grade thresholds. | ~4 min (2520 runs + 116 reruns, 3 jobs by default) | observed: light, medium and heavy 360/360 for both sources except procedural heavy 359/360; hand on the wound while walking 520/689 (procedural), 510/688 (clip); determinism 116/116 |
| `npm run scenarios -- ...` | The original scenario CLI over the registry (`--list`, `--tag`, `--name`, `--seeds`, `--save all\|failed`, `--out`): runs any scenario and can save `.rec` recordings for the playground. Exit code 1 if a scenario fails. | seconds | n/a |
| `npm run core:report`, `spike:report` | Physics-layer reports: muscle accuracy, joint separation, impact quality policy, cost (`CORE_ONLY=A,B`, `SPIKE_ONLY=A`). | 30 s / 1 s | n/a |

Not all numbers in the older `docs/*-NOTES.md` match the table above; those notes were written at the time of the work
they describe and record what was measured then. This table is the current baseline. If a number here is out of date
after your change merges, updating it is part of your change.

### Running a judge

```sh
npm run phase4:report                                  # the whole thing, default seeds, default jobs
npm run phase3:report -- --family push150 --modes protective --seeds 1,2 --name quick   # a fast subset
npm run -s anim:report -- --source clip --out reports/anim-clip
npm run scenarios -- --name stand-still --seeds 1 --save all --out reports/scenarios    # then open the .rec in the playground
```

Run `-- --help` where a script has it (`phase2:report`, `phase2:decide`, `phase3:report`, `phase5:report`,
`freefall:report`, `grab:report`) or read the header comment of `scripts/<name>.ts`. A subset is fine while you iterate;
the numbers in a pull request must come from the full default run.

### What "no regression" means

A change is a regression if, compared with the same judge on the base commit and the same seeds, **any** of:

1. a headline total gets worse (fewer passes, fewer *recovered*, more *failed*, fewer cross-run checks);
2. a family or scenario that was passing now fails, or `phase2:decide` marks a family significantly worse;
3. a determinism re-run no longer matches (hash mismatch), or an allocation test fails;
4. `npx vitest run` is not the documented numbers above, or `tsc` is not clean.

Equal is fine. Better is welcome and should be shown. If you trade one number for another on purpose, say so in the pull
request with both numbers and why. **Thresholds are never loosened to make a change pass**: scenario targets
(`src/harness/scenarios/*/targets.ts` and the `judge.ts` files), test tolerances and `it.fails` expectations are the
specification. A threshold may be changed only on its own, with the measurement showing it is wrong, never in the same
change that needs it to be looser.

## Determinism rules

The simulation must be reproducible: the same seed and the same inputs per step give bit-identical results, at any frame
rate. In simulation code (`src/**` except the benchmark timings in `world.timings`):

- All randomness comes from a seeded `Rng` (`createRng(seed)`, `rng.fork(salt)`; behaviours get `ctx.rng`). Never
  `Math.random`.
- Never read the wall clock (`Date.now`, `performance.now`) to decide anything. Time is `stepCount * FIXED_DT`.
- Fixed step only: `FIXED_DT = 1/60`. The render rate is handled outside the simulation by `FixedStepper` interpolation.
- Iterate in a stable order (characters in spawn order; no iteration over unordered keys that affects results). No global
  mutable state shared between instances.
- **No per-step allocation** in sensors, behaviours and muscles: preallocate typed arrays in `create` / `onStart`, reuse
  them, avoid closures, array and object literals, `map`, spreads and string building in `update`. Budget: under 16 B per
  behaviour update in steady state. [AUTHORING.md](../src/behaviours/AUTHORING.md) has the V8 pitfalls (boxed doubles,
  megamorphic call sites) and how the tests measure it.
- Anything that can be non-finite must be handled (no NaN may leave a step; the judges check).

## Conventions

- **SI units** (m, kg, s, rad, N, N·m, N·s) everywhere in code. Degrees only in human-written pose specs and docs, and
  then say so.
- **Y up, right-handed. A character faces +Z, its LEFT side is +X.** Anatomical axes: X = its left, Y = up, Z = forward.
  Quaternions are `(x, y, z, w)`.
- A pose is joint deltas from the rest pose (`D_j`); write anatomical angles (`setJointAngles`) so left and right use the
  same numbers. Joint limits have one source of truth, `src/rig/limits.ts`.
- Read body dimensions from the rig at runtime (`def.stature`, part positions); never hard-code a size.
- TypeScript: strict flags above; relative imports in `src` use the `.js` extension (ESM, `moduleResolution: bundler`);
  `import type` for types. There is no linter or formatter configured: match the surrounding code.
- Comments say *why*, with units and, for tuned numbers, how they were measured. Notes record what was tried and
  dropped.

## Line endings

About 90 tracked files are committed with **CRLF** line endings (three with mixed endings) and must stay that way:
rewriting them turns every line of the file into a diff and conflicts with other work in flight. Nothing in the code or
tests depends on line endings. There is no `.gitattributes` and `core.autocrlf` is expected to be off. Rules:

- Do not normalise, "fix" or reformat the line endings of existing files; edit them in an editor that preserves what the
  file has. Check before committing: `git diff --stat` should show only the lines you changed.
- New files use LF.
- To list the files (as of this commit): `git ls-files --eol | grep -v "i/lf"`. At this commit:

```
README.md
docs/API.md  docs/GETUP-NOTES.md  docs/INTEGRATION.md  docs/MOVING-REACTIONS-NOTES.md
scripts/dev/{gu-check,gu-clips,gu-host,gu-play,gu-trace,loco-probe,rest-div-w,rest-div,rest-trace,s4-ko}.ts
scripts/{locomotion-report,phase5-report,sensors-report,spike-report}.ts
src/behaviours/controlFrame.ts
src/behaviours/library/balance2/{controller,dynamics,geometry,params}.ts
src/behaviours/library/getup/{animatedGetUp,author,classify,clip,clips,select}.ts
src/behaviours/library/injury/{director,layers,model}.ts
src/behaviours/library/injury/INJURY.md
src/behaviours/library/locomotion/{characterController,gait,params,reference}.ts
src/harness/scenarios/locomotion/{judge,scenarios}.ts
src/harness/scenarios/phase4/{judge,report,scenarios,targets}.ts
src/harness/scenarios/phase5/run.ts
src/sensors/{config,index,shapes}.ts
src/spike/{ragdollProbe,sim}.ts
src/three/{boneMap,character,debug,input,sim,skin}.ts
tests/behaviours/{controlFrame,determinism,getupClips,injury,locomotion,params}.test.ts
tests/integration/balance2/{desctrace,gutrace,landmap,ntrace,official,restrace,rolltrace,stages,substeps}.ts
tests/integration/behaviours/injury.real.test.ts
tests/integration/sensors/{grfScenarios,sensors.real.test,terrain.real.test,terrain,terrainScenarios}.ts
tests/sensors/{math,perf,posture,sensors,terrain}.test.ts
tests/three/{helpers,input.test,integration.test,retarget.test}.ts
mixed (leave untouched):
src/behaviours/library/index.ts   src/core/math.ts   tests/integration/sensors/scenarios.ts
```

(That listing is a human summary; the exact list is the `git ls-files --eol` command above. `tests/integration/balance2/stages.ts`
is CRLF while `stages.test.ts`, which holds the `it.fails`, is not in the list.) A `.gitattributes` that pins these
files is proposed in the maintainers' notes but is not added because getting it wrong rewrites them.

## Adding a behaviour

1. Read [AUTHORING.md](../src/behaviours/AUTHORING.md) end to end; it is the contract and the performance rules.
2. Copy the closest template in `src/behaviours/library` (`holdPose.ts` smallest, `relax.ts` modifies what is below,
   `limp.ts`, `flinch.ts` a timed reaction). Define it with `defineBehaviour({ id, doc, params, create })`: every
   parameter has a default, range, unit and a doc line. Allocate in `create`; keep `update` allocation-free; write only
   the joints you care about; modify `ctx.below` rather than replacing it where you can; take a priority from `PRIORITY`.
3. Export it from `src/behaviours/library/index.ts` (and add it to `LIBRARY` if the playground's behaviour panel
   should list it). Mind the line endings of that file (it is one of the mixed ones: do not rewrite it, add your line).
4. Unit-test it with the fixtures (`buildRig()`, `neutralSensors(rig)`, `createBehaviourStack(rig, createRng(1))`): start
   it, call `update` N times, assert on the frame and events. Add a determinism check and an allocation check as the
   neighbouring tests do. If it needs real physics, add `tests/integration/behaviours/<name>.real.test.ts`.
5. Judge it: a behaviour without a measurable acceptance criterion is not finished. Add a scenario family (below) with
   thresholds taken from the behaviour you are modelling (a measured human value, a safety margin) and show that the
   existing judges did not move (they must be equal, "off by default" features should be bit-identical).
6. Write a `docs/<NAME>-NOTES.md`: design, the numbers, what failed.

## Adding a scenario

A scenario is a plain object (`Scenario` in `src/harness/types.ts`): `name`, `description`, `tags`, `duration` (s),
`setup(world)` (ground, characters, behaviours), optional `onStep(ctx)` (scripted pushes, hits, parameter changes at given
times: `stepScript`, `at(...)` in `src/harness/scenarios/kit.ts`) and `evaluate(recording)` returning named `Check`s
(`expectAtMost`, `expectAtLeast`, `expectPosture`, `sanityChecks` and the metrics in `src/harness/metrics.ts`).

1. Start from `src/harness/scenarios/standStill.ts` (smallest) or the family nearest to yours
   (`phase4/`, `phase5/`, `freefall/`, `hands/`, `moveHit/`, `animated/`, `locomotion/`).
2. Put the thresholds in the family's `targets.ts` or at the top of the file, with the reason for each number.
3. Register it: general scenarios go in the `ALL_SCENARIOS` array in `src/harness/scenarios/index.ts` (then
   `npm run scenarios -- --list` shows it and `--name` runs it); a family gets its own judge script in `scripts/` and an
   `npm run` entry (`package.json`), following `scripts/phase5-report.ts` (worker pool from `scripts/scenario-pool.ts`,
   seed-1 re-run for the hash check, a summary under `reports/`).
4. Run it over seeds 1-10 and **look at it** in the playground (`--save all`, then the replay mode) before trusting
   the checks.
5. If it exposes a miss you are not fixing now, record it as a known miss with an `it.fails` or an explicit "known miss"
   in the report, with the real threshold; do not relax it.

## Reports, models and other local files

- `reports/` (judge output, recordings, any model you download for experiments) and `dist/`, `sandbox/dist/` are
  git-ignored. Do not commit them and do not commit third-party models or animation files.
- Re-baking the walking clips needs the original animation pack, which is not in the repository; see
  [CLIPS-NOTES.md](CLIPS-NOTES.md) and `src/behaviours/library/locomotion/animated/clips/NOTICE.md`. Contributors do not
  need it for anything else.
- `scripts/dev/` holds probes written during development (traces, alloc profiles, contact probes). Many are tied to a
  specific investigation; treat them as examples, not as supported tools.
- A headless benchmark of the Three.js binding: `npx tsx scripts/three-bench.ts --frames 600 --counts 1,4,10`.
