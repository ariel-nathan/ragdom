# Releasing

How the package is built, what ships, and the exact steps the owner does by hand. Version 0.1.0 was published by hand on
2026-12-15 (one-time steps 1, 3 and 5 below are done). The release workflow does nothing until you turn it on (step 4 below).

## What ships

ESM only, prebuilt by `npm run build:lib` (`scripts/build-lib.mjs`), no runtime dependencies. `prepack` runs it, so every
`npm pack` and `npm publish` builds fresh.

| `package.json` field | points at |
|---|---|
| `exports["."]` (`import`, `default`), `main`, `module`, `unpkg`, `jsdelivr` | `dist/ragdom.js` (core, Jolt WASM inlined, no imports) |
| `exports["./three"]` | `dist/ragdom-three.js` (binding; imports `./ragdom.js` and `three`) |
| `exports["./wasm"]` | `dist/ragdom-wasm.js` (core with the WASM as `dist/jolt-physics.wasm.wasm` next to it) |
| `exports[*].types`, `types` | `dist/types/index.d.ts`, `dist/types/three/index.d.ts` |

Design decisions:

1. **One engine copy.** The core has module-level state (the Jolt module, the kinematic-body set), so `ragdom-three.js` must not
   carry a second copy. The build is one two-entry bundle: every module the core reaches lands in `ragdom.js`, and
   `ragdom-three.js` (31 kB) imports it. `ragdom.js` stays one file with no imports, so buildless use needs no import map for the
   core. `ragdom-wasm.js` is a separate single-file build with its own copy; a page loads either it or `ragdom.js`, not both.
2. **Jolt is inlined, not a dependency.** `jolt-physics`' `wasm-compat` build is one file with the WebAssembly base64-encoded
   in it, so the bundle works from a CDN path and the package has no runtime dependencies. `jolt-physics` is a
   `devDependency`; a `dependency` would install a 40+ MB package (debug and multithread builds) and give the user a second Jolt.
3. **Self-contained declarations.** The build copies Jolt's type declarations to `dist/types/vendor/jolt-physics/` and points the
   two `.d.ts` files that import `jolt-physics` at them (fixing on the way the extensionless import that `node16` rejects and the
   legacy `declare module` spelling TypeScript 6+ rejects). Users need no `jolt-physics` and no `skipLibCheck`. Declarations are
   emitted for the two entry graphs only (`tsconfig.types.json`).
4. **Node-only import hidden.** Jolt's loader does `await import("node:module")` when it detects Node; the build turns the
   specifier into an expression so a consumer's esbuild/Vite/webpack does not try to resolve it.
5. **No package-name self-imports in this repo**, so `exports` points at `dist/` even in a checkout: tests, the sandbox and
   scripts import `src/` by relative path. (`npm run build:lib` before anything that imports the package by name.)

The tarball (`files` in `package.json`): `dist/`, `docs/API.md`, `docs/INTEGRATION.md`, `docs/HOSTS.md`, `CHANGELOG.md`,
`THIRD_PARTY_NOTICES.md`, `LICENSE`, `README.md`, and `package.json`. No sources, tests, sandbox, scripts, reports, models or
design notes.

### How it is consumed

- **Bundlers (Vite, webpack 5, esbuild, Rollup):** `import { createWorld } from 'ragdom'` and
  `import { RagdomSim } from 'ragdom/three'`. Vite and esbuild (browser platform) are checked by `verify:pack`;
  webpack is not (not installed here).
- **Node (tests, SSR):** importing has no side effects (no globals, no WebAssembly instantiated until `createWorld` or
  `RagdomSim.create` is awaited), so it is safe to import on a server. `verify:pack` runs the Node smoke test.
- **Buildless, from a CDN:** `<script type="module">` with `https://cdn.jsdelivr.net/npm/<name>@<version>/dist/ragdom.js`
  (or unpkg). The core entry has no imports. `dist/ragdom-three.js` imports `./ragdom.js` (same folder) and `three`, so the page
  needs an import map for `three`. Not checked in a browser here.
- **Types:** resolve under `moduleResolution` `bundler` and `node16`/`nodenext` (checked by `verify:pack` with
  `skipLibCheck: false`). The package is ESM-only; `require()` works only on Node versions that can `require` ES modules.
  Using the Three.js binding's types needs `@types/three` (an optional peer dependency).

`sideEffects` is `false`: importing a module only declares functions and constants (module-level `Map`/`WeakMap`/`Set`
are private caches); Jolt is created on the first `loadJolt()` call, and nothing registers itself. The smoke test asserts
that importing adds no globals and instantiates no WebAssembly.

## Check a package without publishing

```sh
npm run verify:pack                                   # builds, packs into a temp dir, installs, smoke-tests, bundles, type-checks
npm run verify:pack -- --offline --peers-from .       # no registry: reuse this checkout's three and @types/three
npm pack --dry-run                                    # just the file list
```

`verify:pack` never publishes and writes nothing in the repository (the tarball and the scratch project live in the OS
temp directory and are deleted unless `--keep`).

## One-time steps for the owner

You do these yourself; nothing in the repository does them for you.

1. **Claim the name.** The package is named `ragdom` (ragdoll + DOM), chosen by the owner (the project
   was called sinew before; that name is taken on npm). `ragdom` and `rag-dom` were free when checked (see below).
   Re-check right before publishing: `npm view ragdom` should say 404.
   - **If the name ever changes, the one place to change it:** the `name` field of `package.json`, plus `name` in `package-lock.json` (two
     places in that file; or run `npm install --package-lock-only`). Also update the import examples in `README.md` and
     `docs/` (`ragdom/three` becomes `<name>/three`) and the CDN paths above.
2. **Create the npm account** (with two-factor authentication) and, for a scope, the organisation.
3. **First publish by hand.** A trusted publisher is configured on the package's settings page on npmjs.com, which needs
   the package to exist, so version `0.1.0` is published once by you from a clean checkout of the tag
   (`git checkout v0.1.0 && npm ci && npm publish`, with your 2FA code; it asks for a one-time password). That first
   version has no provenance statement. If you prefer, use a short-lived granular access token in the workflow for the
   first release instead (see "Token instead of OIDC"). Check npm's current documentation for the exact trusted-publisher flow.
4. **Turn the workflow on for later releases** (trusted publishing, no stored token):
   1. npmjs.com, the package, Settings, Trusted Publisher: GitHub Actions, organisation or user `ariel-nathan`,
      repository `ragdom`, workflow file `release.yml` (environment `npm` if you keep that line).
   2. GitHub repository, Settings, Secrets and variables, Actions, Variables: add `NPM_PUBLISH_ENABLED` = `true`.
   3. Optional: Settings, Environments, create `npm` with yourself as required reviewer, so every publish waits for your approval.
   4. Optional, recommended: pin the actions in `.github/workflows/release.yml` to commit SHAs.
5. **Flip `private`:** delete the `"private": true` line from `package.json` (keep the rest). Until you do, `npm publish`
   and the workflow's publish job both refuse.
6. **Licence:** `license` is `MIT` in `package.json`, to match the `LICENSE` file; confirm both say what you want before the
   first publish (a published version cannot be changed).

## Every release

1. Update `CHANGELOG.md`: move the entries under a new `## [x.y.z] - YYYY-MM-DD` heading (the workflow refuses a tag whose
   section still says `Unreleased`), and add the compare link at the bottom.
2. `npm version <x.y.z> --no-git-tag-version` (or edit `version`), run `npm run verify:pack`, commit
   ("Release x.y.z").
3. Tag and push: `git tag vX.Y.Z && git push origin main vX.Y.Z`. The tag must equal `v` + the `package.json` version.
4. The `Release` workflow: verifies (typecheck, full tests, sandbox build, `verify:pack`), publishes with provenance
   (versions with a hyphen, like `0.2.0-rc.1`, go to the `next` dist-tag), then creates the GitHub release from the
   changelog section.
5. Check the npm page shows the provenance badge, and install it into a scratch project.

A published version is permanent: you can only deprecate it (`npm deprecate <name>@<version> "message"`) and publish a newer
one. Unpublishing is limited and breaks users.

## Bun

Bun users install and import the package like anyone else: Bun reads the same `exports` map (`import` / `default`), and
`verify:pack` runs the smoke test under Bun too when `bun` is on the PATH (same pose hash as Node). No `"bun"` export
condition is set: it is for shipping TypeScript sources, and this package ships built JavaScript. The package has no
install scripts, which Bun would not run for a dependency anyway.

Publish with `npm publish`, not `bun publish`: Bun's documentation says `bun publish` cannot generate provenance
statements and treats `--provenance` as an error. `publishConfig` therefore carries no `provenance` key (it would also
make the first by-hand publish fail, since provenance needs a CI identity); the workflow passes `--provenance` itself.

## Token instead of OIDC

Only if you cannot use trusted publishing. Create a granular access token on npmjs.com limited to this package with
publish permission and a short expiry, store it as the repository secret `NPM_TOKEN`, and add to the publish step in
`release.yml`:

```yaml
        env:
          NODE_AUTH_TOKEN: ${{ secrets.NPM_TOKEN }}
```

`--provenance` still works with a token (it needs `id-token: write`, which the job has). Delete the token and the secret
when you move to trusted publishing.

## Name check (read-only `npm view`, when this was prepared)

| name | result |
|---|---|
| `sinew` (the project's earlier name) | taken (another project, version 1.0.2) |
| `ragdom` (chosen), `rag-dom`, `ragdomjs` | not found (404) |
| `active-ragdoll` | not found (404) |

npm also rejects names that differ from an existing one only by punctuation or look too similar, which a 404 from
`npm view` does not tell you; the first publish is the real test.
