# Third-party notices

ragdom itself is MIT licensed (`LICENSE`). This file lists everything in the repository, or needed to build and run it,
that comes from somewhere else, with its licence as recorded **in this repository or in the installed package files**.
Where the repository cannot establish a licence, the entry says **needs owner confirmation**. Nothing here was checked
against the web.

How the audit was done: every tracked file was listed (`git ls-files`: only `.ts`, `.md`, `.json`, `.html`, `.css` and
`.gitignore`; no models, textures, fonts, images, audio or binaries are tracked, in the tree or anywhere in history),
tracked files were searched for copyright / licence / SPDX / "ported from" markers (none found outside the entries
below), `package-lock.json` was read for every package and its declared licence, and the licence files of the two
packages that ship with ragdom's runtime path (`jolt-physics`, `three`) were read in `node_modules`.

## 1. Code and data that reaches users

| Item | Version | Licence | Where used | MIT repo | npm tarball / bundle / site | Status |
|---|---|---|---|---|---|---|
| **jolt-physics** (JoltPhysics.js: Jolt Physics compiled to WebAssembly, with JS bindings), Jorrit Rouwe | 1.1.2 (exact pin in `package.json`) | MIT. `node_modules/jolt-physics/LICENSE`: "Copyright (c) 2022-2024 Jorrit Rouwe"; the dist files carry `SPDX-License-Identifier: MIT`. | The physics backend: `src/backend/jolt/*`, `src/spike/sim.ts`. A `devDependency`: the published `dist/` bundles inline it (`wasm-compat` embeds the WASM as base64; `ragdom-wasm.js` ships `jolt-physics.wasm.wasm` next to it), so the package has no runtime dependencies. | Yes. Not vendored; installed by npm. | Yes, inlined in `dist/`. The MIT copyright and permission notice travels in the tarball: this file, plus `dist/types/vendor/jolt-physics/LICENSE` next to the Jolt type declarations that `npm run build:lib` copies into the package. | Established from the package files. |
| **three** (three.js), the three.js authors | 0.187.0 in the lockfile; `peerDependencies` `>=0.187.0`, optional | MIT. `node_modules/three/LICENSE`: "Copyright 2010-2026 three.js authors". | `src/three/*` (the binding) imports it; the sandbox and `sandbox/examples` import `three` plus `three/examples/jsm/{loaders/GLTFLoader,controls/OrbitControls,geometries/ConvexGeometry}`. Optional peer dependency for users; dev dependency here. | Yes. Not vendored. | A peer dependency is not in the tarball. The playground build and any prebuilt bundle that includes three.js embed it: carry the MIT notice with them (same as above). | Established from the package file. |
| **Baked walking clips** `src/behaviours/library/locomotion/animated/clips/ual1.ts` (generated, 140,731 bytes of base64 Int16 frames; six clips: Idle_Loop, Walk_Loop, Jog_Fwd_Loop, Sprint_Loop, Crouch_Idle_Loop, Crouch_Fwd_Loop). Derived from **Quaternius, "Universal Animation Library", Standard tier**, file `UAL1_Standard_RM.glb`. | Pack version not recorded | **CC0 1.0 Universal**, as recorded in `clips/NOTICE.md` ("from the package's `License.txt`"), in the header and `source` field of `ual1.ts`, in `docs/CLIPS-NOTES.md` and in `docs/INTEGRATION.md`. The pack's own `License.txt`, download page and download date are **not** in the repository (the raw GLBs are git-ignored under `reports/models/`). | Yes, on the recorded terms (CC0 has no attribution or share-alike condition, and covers derived data). | Yes on the same terms: the clips are in `src/`, so they are in a source tarball, and in any bundle that imports `enableWalking` or `createClipGait`. The notice is kept as courtesy and provenance; `clips/NOTICE.md` should travel with the tarball. | **Needs owner confirmation.** The licence is recorded as CC0 but the repository holds no copy of the pack's licence text. Before publishing: confirm from the original download that the Standard tier is CC0, keep a copy of its `License.txt` (and the download URL and date) in a private place or under `docs/`, and fill the pack version in `clips/NOTICE.md`. |
| **Get-up clips** `src/behaviours/library/getup/clips.ts` | n/a | Original. These are procedural key-pose clips written for ragdom ("The built-in procedural get-up clips"); `docs/GETUP-NOTES.md` says no mocap clip is used. | `AnimatedGetUp`. | Yes. | Yes. | Established from the code. Note: `docs/INTEGRATION.md` currently says the get-up clips also come from the Quaternius library; that sentence is wrong (see the audit report). |
| **Bone-name tables** for Mixamo, VRM and Unreal-style skeletons (`src/three/boneMap.ts`, `src/skeleton/humanoidMap.ts`) and Mixamo-named toy skeletons in tests | n/a | Facts (identifier strings written to recognise a model's bones). No Mixamo, VRM or Unreal assets, code or data are included. "Mixamo" and "Unreal" are trademarks of their owners and are used only to name the conventions. | Retargeting. | Yes. | Yes. | Nominative use; no action. |
| **Published research and public descriptions** cited in code headers (human gait and fall studies, haemorrhage classes, and public descriptions of other engines' behaviours) | n/a | Ideas and measured constants only; the headers state the code is original. | Behaviour design and judge targets. | Yes. | Yes. | **Needs owner confirmation** that no code or data was copied from any outside source. The repository gives no sign of it (no copyright, SPDX or "ported from" markers), but the repository cannot prove it. |

Everything else under `src/`, `sandbox/`, `scripts/`, `tests/` and `docs/` is the project's own work and falls under the
project licence. The commit history marks AI-assisted authorship with `Co-Authored-By` trailers (see
`docs/LICENSING-NOTES.md`).

## 2. Development tooling (not redistributed)

These are installed by `npm ci` for building and testing. None of them is copied into the library, the npm tarball or
the playground output as source, so their licences do not bind users of ragdom. Licences below are **as declared in
`package-lock.json`**; their licence files were not read. Redistribution in an MIT repository is not at issue
because none of it is committed.

| Package | Version | Licence | Use |
|---|---|---|---|
| typescript, @typescript/typescript-* (native binaries) | 7.0.2 | Apache-2.0 | `npm run typecheck` |
| vite | 8.4.2 | MIT | build and dev server of the playground |
| rolldown (+ @rolldown/binding-*, @rolldown/pluginutils, @oxc-project/types) | 1.4.0 / 1.1.2 / 0.161.0 | MIT | bundler used by vite |
| lightningcss (+ platform packages) | 1.33.0 | **MPL-2.0** | CSS handling inside vite. Weak, file-level copyleft; applies only to redistributing lightningcss itself, which ragdom does not do. Not in any output. |
| esbuild (+ @esbuild/*) | 0.28.2 | MIT | used by tsx and vite |
| vitest, @vitest/mocker, @vitest/spy | 5.1.2 | MIT | `npm test` |
| tsx | 4.23.15 | MIT | runs the `scripts/*.ts` reports |
| @types/node, @types/three, @types/chai, @types/estree, @types/deep-eql, @types/stats.js, @types/webxr | various | MIT | type definitions |
| @dimforge/rapier3d-compat | 0.12.0 | Apache-2.0 | pulled in by `@types/three` (type definitions only); ragdom does not import it |
| other transitive packages (chai, postcss, picocolors, nanoid, magic-string, source-map-js, tinybench, ...) | see appendix | MIT, ISC, BSD-3-Clause, Apache-2.0 | test and build internals |

Licence counts in the lockfile (122 entries): MIT 84, Apache-2.0 24, MPL-2.0 12 (all lightningcss), ISC 1,
BSD-3-Clause 1. There is no GPL, LGPL or AGPL and no entry without a declared licence.

## 3. Appendix: every package in `package-lock.json`

Platform-specific binary packages are grouped into one row per family. Generated from the lockfile at this commit;
regenerate it when dependencies change.

| Package | Version | Licence (as declared in the lockfile) |
|---|---|---|
| @dimforge/rapier3d-compat | 0.12.0 | Apache-2.0 |
| @jridgewell/resolve-uri | 3.1.3 | MIT |
| @jridgewell/sourcemap-codec | 1.6.0 | MIT |
| @jridgewell/trace-mapping | 0.3.31 | MIT |
| @oxc-project/types | 0.161.0 | MIT |
| @rolldown/pluginutils | 1.1.2 | MIT |
| @tweenjs/tween.js | 23.1.3 | MIT |
| @types/chai | 5.2.3 | MIT |
| @types/deep-eql | 4.0.2 | MIT |
| @types/estree | 1.0.11 | MIT |
| @types/node | 24.19.5 | MIT |
| @types/stats.js | 0.17.4 | MIT |
| @types/three | 0.187.0 | MIT |
| @types/webxr | 0.5.24 | MIT |
| @vitest/mocker | 5.1.2 | MIT |
| @vitest/spy | 5.1.2 | MIT |
| assertion-error | 2.0.1 | MIT |
| chai | 6.3.0 | MIT |
| detect-libc | 2.1.2 | Apache-2.0 |
| es-module-lexer | 2.3.2 | MIT |
| esbuild | 0.28.2 | MIT |
| estree-walker | 3.0.3 | MIT |
| expect-type | 1.4.0 | Apache-2.0 |
| fdir | 6.5.0 | MIT |
| fflate | 0.8.4 | MIT |
| fsevents | 2.3.3 | MIT |
| jolt-physics | 1.1.2 | MIT |
| lightningcss | 1.33.0 | MPL-2.0 |
| magic-string | 1.4.5 | MIT |
| meshoptimizer | 1.1.1 | MIT |
| nanoid | 3.3.20 | MIT |
| napi-windows-process-start-time | 0.1.0 | MIT |
| obug | 3.0.0 | MIT |
| picocolors | 1.1.1 | ISC |
| picomatch | 4.0.7 | MIT |
| postcss | 8.5.35 | MIT |
| rolldown | 1.4.0 | MIT |
| source-map-js | 1.3.0 | BSD-3-Clause |
| std-env | 4.3.0 | MIT |
| three | 0.187.0 | MIT |
| tinybench | 6.2.5 | MIT |
| tinyexec | 1.5.1 | MIT |
| tinyglobby | 0.2.17 | MIT |
| tsx | 4.23.15 | MIT |
| typescript | 7.0.2 | Apache-2.0 |
| undici-types | 7.24.6 | MIT |
| vite | 8.4.2 | MIT |
| vitest | 5.1.2 | MIT |
| why-is-node-running | 3.2.1 | MIT |
| @esbuild/* (platform binaries of esbuild), 26 packages | 0.28.2 | MIT |
| @rolldown/binding-* (platform binaries of rolldown), 16 packages | 1.4.0 | MIT |
| @typescript/typescript-* (platform binaries of typescript), 20 packages | 7.0.2 | Apache-2.0 |
| lightningcss-* (platform binaries of lightningcss), 11 packages | 1.33.0 | MPL-2.0 |
