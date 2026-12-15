## What and why

<!-- What does this change, and why? Link the issue. One logical change per pull request. -->

## Checklist

- [ ] `npx tsc --noEmit` is clean and `npx vitest run` passes (909 pass, 2 expected failures, 2 skipped at the time of writing; say if the numbers changed and why).
- [ ] I added or updated tests for the change (unit test, and a `.real.test.ts` if it needs the real physics).
- [ ] **Judges**: I ran every judge my change can affect (see `docs/DEVELOPMENT.md`) and pasted the before/after numbers below. No judge got worse, or I explain exactly which numbers moved and why.
- [ ] **No thresholds, targets, judge limits or `it.fails` expectations were loosened** to make this pass. (A threshold change belongs in its own pull request with a measured justification.)
- [ ] **Determinism**: same seed, same result. No `Math.random`, `Date.now` or wall-clock reads in simulation code; no per-step allocation in behaviour, sensor or muscle code (the allocation tests pass).
- [ ] Conventions respected: SI units, Y up, characters face +Z with LEFT = +X.
- [ ] I did not change line endings of existing files (see the CRLF note in `docs/DEVELOPMENT.md`) and did not commit anything under `reports/` or `dist/`.
- [ ] Docs updated if behaviour or API changed (the relevant `docs/*-NOTES.md`, `docs/API.md`).
- [ ] If AI tools wrote substantial parts of this change, I have read and understood all of it and say so here.

## Judge numbers

<!-- Command, options, seeds, before -> after. Example:
phase4:report   958/980, cross-run 132/132  ->  958/980, cross-run 132/132
-->

## Notes for the reviewer

<!-- Anything risky, anything you could not test, a screenshot or a .rec for behaviour changes. -->
