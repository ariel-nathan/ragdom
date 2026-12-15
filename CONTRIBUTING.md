# Contributing to ragdom

Thanks for your interest. ragdom is a physics-based character library, and what makes a change good here is that it can
be **measured**: does the character recover from more pushes, fall more safely, get up more reliably, and does
everything stay deterministic? This page says how to make a change that can be reviewed on those terms.

By taking part you agree to the [Code of Conduct](CODE_OF_CONDUCT.md). Security problems go through
[SECURITY.md](SECURITY.md), not public issues.

The project is **pre-1.0**: the API and the behaviours change often. Open an issue before a large change so you do not
build something that cannot be merged.

## Getting started

```sh
git clone <this repository> ragdom && cd ragdom
npm ci                      # exact lockfile install; Node >= 22.12 (developed on 26.13)
npm run typecheck           # tsc --noEmit
npm test                    # vitest
npm run build:sandbox       # the playground still builds
```

Everything else (the playground, the judges, conventions, adding a behaviour or a scenario) is in
[docs/DEVELOPMENT.md](docs/DEVELOPMENT.md). The structure of the code is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md),
and how to write a behaviour is in [src/behaviours/AUTHORING.md](src/behaviours/AUTHORING.md).

## What a good change looks like

1. **One logical change.** A behaviour change, a refactor and a formatting pass are three pull requests.
2. **Tests.** New behaviour gets unit tests; anything that depends on the real physics gets a `*.real.test.ts` under
   `tests/integration`. A bug fix gets a test that fails without the fix.
3. **Judges.** Run every judge your change can affect, on the full default seeds, before and after, and put the numbers in
   the pull request. [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md#the-judges) says which judge covers what and the
   baseline at this commit. **No regression** means: the headline totals are equal or better, no scenario family gets
   significantly worse, and the determinism re-runs still match. If something got worse on purpose, say what, by how
   much, and why it is worth it, in the pull request.
4. **Thresholds are never loosened to make a change pass.** Scenario targets, judge limits, test tolerances and
   `it.fails` expectations describe what the behaviour has to achieve. If your change misses one, fix the behaviour or
   drop the change. If you think a threshold is *wrong* (physically unreasonable, mismeasured), that is a separate
   pull request that changes only the threshold, with the measurement that shows why; it is never bundled with the
   behaviour change that needs it. Reviewers will ask.
5. **Determinism.** Same seed and same inputs must give the same simulation. Use the seeded `ctx.rng`; never
   `Math.random`, `Date.now` or the wall clock; no per-step allocation in behaviour, sensor or muscle code; fixed `dt`.
   The determinism and allocation tests, and the judges' re-run hash check, enforce it.
6. **Conventions.** SI units, Y up, a character faces +Z and its LEFT side is +X, quaternions are `(x, y, z, w)`.
   Behaviours write anatomical angles (flexion, abduction, ...), not raw quaternions.
7. **Docs.** Update the relevant `docs/*-NOTES.md` (what you measured, what you tried and dropped) and `docs/API.md` if
   the public surface changed. This repository documents failures as well as successes; please keep doing that.
8. **Do not commit** anything under `reports/` or `dist/` (they are git-ignored), local settings, model files you do not
   have the right to redistribute, or secrets.

## Line endings: do not "fix" them

About 90 existing files use CRLF line endings on purpose (a few are mixed). Do **not** normalise them, run a formatter
that rewrites line endings, or convert a file you are not otherwise changing: it turns a small diff into a whole-file
diff and breaks merges. When you edit one of those files, keep its existing line endings (check with `git ls-files
--eol`). New files use LF. The list and how to check are in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md#line-endings).

## Commits and pull requests

- Write the commit message in the imperative: a short summary line, then a paragraph saying what changed and why, and
  the numbers if the change affects behaviour. Look at `git log` for the house style: they say what was measured.
- Keep pull requests small enough to review; link the issue; fill in the pull request template (tests, judges
  run, determinism, no threshold changes).
- Rebase on the default branch before you ask for a review. Do not rewrite history on a branch someone has reviewed
  without saying so.
- CI (type check, vitest, sandbox build) must pass. The long judges are not part of pull request CI; you run them and
  report the numbers, and a maintainer may re-run them.
- **AI-assisted contributions are welcome** (this project's own history includes plenty), but you are responsible for
  every line you submit: read it, run it, understand it, and say in the pull request if AI tools wrote substantial
  parts. Do not submit output you cannot explain.

## Licence of contributions

ragdom is [MIT](LICENSE) licensed. By submitting a contribution you agree that it is licensed under the same terms (the
usual inbound = outbound rule); you keep your copyright. Only submit code and data you wrote or that has a licence
compatible with MIT, and list any third-party material in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Do not
contribute code, data or animation taken from commercial games, engines or products, or from material whose licence
you cannot show; this project does not accept it.

## Reporting problems

- A crash, a thrown error, a failing test or judge: the **Bug report** issue form. Give the seed and the command.
- The character looks or moves wrong: the **Behaviour quality** form, with a `.rec` recording from the playground or a
  scenario run, and what you expected and why.
- An idea: the **Feature request** form, including how it could be judged.

## Maintainers

The project is maintained by its owner and contributors. Decisions are made in the open on issues and pull requests;
there is no formal governance yet. If the project grows, this section will point to a `MAINTAINERS` file.
