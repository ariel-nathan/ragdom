# Releasing

How the package is built, what ships, and the exact steps the owner does by hand. Nothing here publishes by itself:
`package.json` has `"private": true`, and the release workflow does nothing until you turn it on (step 4 below).

## What ships

ESM only, prebuilt, no runtime dependencies.

| `package.json` field | points at | made by |
|---|---|---|
| `exports["."].import` / `default`, `main`, `module`, `unpkg`, `jsdelivr` | `dist/sinew.js` | `npm run build:lib` |
| `exports["./three"].import` / `default` | `dist/sinew-three.js` | `npm run build:lib` |
| `exports[*].types`, `types` | `dist/types/index.d.ts`, `dist/types/three/index.d.ts` | `npm run build:lib` |
| (inside `dist/types`) | `dist/types/vendor/jolt-physics/` | `scripts/release/finish-dist.mjs` |

What the build must give (`build:lib` is not part of this work; these are the requirements the release side relies on, and
`finish-dist.mjs` fails the pack when one is not met):

1. `dist/sinew.js`, `dist/sinew-three.js` and `dist/types/` at exactly these paths. Shared code may sit in chunks
   (`dist/chunks/*.js`): the two entries must **share one copy of the core**, because the core has module-level state
   (for example the set of kinematic bodies, the Jolt module). A `sinew-three` bundle with its own copy of the core would
   split that state in two. Bundlers with code splitting (esbuild `splitting`, rollup) do this by default.
2. `jolt-physics` is **inlined**, not external. Its `wasm-compat` build is one file with the WebAssembly base64-encoded in
   it (about 3.2 MB), so the bundle needs no `.wasm` file next to it, works from a CDN path, and the package has no runtime
   dependencies. That is why `jolt-physics` is a `devDependency`. (A `dependency` would install a 40+ MB package with
   debug and multithread builds, and the user would end up with two copies of Jolt.)
3. `three` stays an import (`import ... from 'three'`) in `sinew-three` only. Nothing else may import it.
4. Declarations emitted with `tsc --declaration --emitDeclarationOnly --outDir dist/types` (relative imports keep their `.js`
   endings, which is what `node16` resolution needs). Only the two entry graphs, not `harness`, `spike`, tests.
5. Consider `charset: 'utf8'` if esbuild builds it: the inlined Jolt shrinks by about 0.5 MB.

`npm run prepack` runs `build:lib` and then `scripts/release/finish-dist.mjs`, which: copies Jolt's type declarations into
`dist/types/vendor/jolt-physics/` and points the two declaration files that import `jolt-physics` at them (otherwise users
without `skipLibCheck` get a missing-module error); hides Jolt's Node-only `import("node:module")` from consumers'
bundlers (esbuild with `platform: 'browser'` fails on it otherwise); and checks `dist/` against `exports` (every target
exists, no bare import other than `three`, no local paths).

The tarball (`files` in `package.json`): `dist/`, `docs/API.md`, `docs/INTEGRATION.md`, `docs/HOSTS.md`, `CHANGELOG.md`,
`THIRD-PARTY-NOTICES.md`, `LICENSE`, `README.md`, and `package.json`. No sources, tests, sandbox, scripts, reports, models or
design notes.

### How it is consumed

- **Bundlers (Vite, webpack 5, esbuild, Rollup):** `import { createWorld } from 'sinew-ragdoll'` and
  `import { SinewSim } from 'sinew-ragdoll/three'`. Vite and esbuild (browser platform) are checked by `verify:pack`;
  webpack is not (not installed here).
- **Node (tests, SSR):** importing has no side effects (no globals, no WebAssembly instantiated until `createWorld` or
  `SinewSim.create` is awaited), so it is safe to import on a server. `verify:pack` runs the Node smoke test.
- **Buildless, from a CDN:** `<script type="module">` with `https://cdn.jsdelivr.net/npm/<name>@<version>/dist/sinew.js`
  (or unpkg). The core entry has no bare imports. `dist/sinew-three.js` imports `three`, so the page needs an import map for
  `three`. Not checked in a browser here.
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

1. **Choose and claim the name.** `sinew` is taken on npm by another project (it cannot be used). The recommended
   unscoped name is `sinew-ragdoll` (free when this was checked, see below). Alternatives that were free:
   `sinew-physics`, `sinew-js`, `sinewjs`, `active-ragdoll`. Scoped names (`@your-scope/sinew`) need a scope you own: your
   npm username or an organisation you create on npmjs.com; whether `@ariel-nathan` exists or is yours was not checked.
   Re-check right before publishing: `npm view <name>` should say 404.
   - **The one place to change the name:** the `name` field of `package.json`, plus `name` in `package-lock.json` (two
     places in that file; or run `npm install --package-lock-only`). Also update the import examples in `README.md` and
     `docs/` (`sinew/three` becomes `<name>/three`) and the CDN paths above.
2. **Create the npm account** (with two-factor authentication) and, for a scope, the organisation.
3. **First publish by hand.** A trusted publisher is configured on the package's settings page on npmjs.com, which needs
   the package to exist, so version `0.1.0` is published once by you from a clean checkout of the tag
   (`git checkout v0.1.0 && npm ci && npm publish`, with your 2FA code; it asks for a one-time password). That first
   version has no provenance statement. If you prefer, use a short-lived granular access token in the workflow for the
   first release instead (see "Token instead of OIDC"). Check npm's current documentation for the exact trusted-publisher flow.
4. **Turn the workflow on for later releases** (trusted publishing, no stored token):
   1. npmjs.com, the package, Settings, Trusted Publisher: GitHub Actions, organisation or user `ariel-nathan`,
      repository `sinew`, workflow file `release.yml` (environment `npm` if you keep that line).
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
| `sinew` | taken (another project, version 1.0.2) |
| `sinew-ragdoll` (recommended), `sinew-physics`, `sinew-js`, `sinewjs`, `sinew.js`, `sinew-sim`, `ragdoll-sinew`, `active-ragdoll` | not found (404) |
| `@sinew/core`, `@sinew/sinew`, `@sinew/ragdoll`, `@arielnathan/sinew`, `@ariel-nathan/sinew` | package not found (404); says nothing about whether the scope is available to you |

npm also rejects names that differ from an existing one only by punctuation or look too similar, which a 404 from
`npm view` does not tell you; the first publish is the real test.
