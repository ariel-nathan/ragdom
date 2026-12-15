# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). While the major version is 0, minor releases may change the
API; the changes are listed here.

## [Unreleased]

### Fixed

- Height fields now support grids as small as 2 × 2. Padding for Jolt no longer creates collision surfaces
  past the positive X and Z edges of a tile.

## [0.1.0] - 2026-12-15

First release. Everything below exists in the code today; see `docs/API.md` for the API and `docs/INTEGRATION.md` for
how to use it in a game.

### Added

- **Core (engine-agnostic TypeScript).** A fixed-step world (`createWorld`, 1/60 s steps, deterministic for a given seed
  and inputs) on a physics backend interface, with the Jolt Physics (WebAssembly) backend as the one implementation.
  Static colliders, props, raycasts, and per-step pose reads without allocation.
- **Rig.** One stock humanoid (`HUMANOID`): 21 parts and 20 joints with a four-segment spine (lumbar and thoracic
  joints each split into two that bend together), joint limits and mass distribution. Custom bodies are fitted from it
  (`fitHumanoid`, `scaleHumanoid`) or given as your own `RigDefinition`; a definition with any other part count, for
  example a two-segment trunk, still works.
- **Muscles.** PD controllers on every joint with gravity compensation and inertia-scaled gains.
- **Sensors.** Per-character sensing that the behaviours read (contacts, posture classification such as prone, supine and side).
- **Behaviours.** A layered behaviour stack and a library: standing balance with recovery steps (`bodyBalanceB`, and the
  older `bodyBalance`), arm counterbalance, arm reach and hold poses with IK, head look, breathing, flinch, relax and limp.
- **Falls.** Protective falls that settle into a resting pose (with seeded variety), and an airborne stage for free-fall
  (flail, orient, brace, landing by impact speed).
- **Hits and wounds.** `InjuryDirector`: bullet, blunt, blade and blast hits become wounds with a bleed rate, arteries,
  bandaging, loss of consciousness, collapse and death, reported as typed events. Graded light, medium and heavy reactions
  also while walking, with wound hold, limp and bleed-out while moving.
- **Animated get-up and walking.** Get-up from the ground with clips fitted to the body and chosen by how the character
  lies; animated walking, jogging and sprinting from baked clips, handing over to physics when the character is pushed,
  hit or blocked. Both are opt-in.
- **Hands and grabbing (opt-in).** A finger pose layer, a grip budget, grab and hang, wall brace and ledge catch, off
  unless the host creates `Hands`.
- **Three.js binding (`/three`).** `RagdomSim` (loads Jolt, owns the world and the fixed-step clock, render
  interpolation), `RagdomCharacter` with events, skeleton retargeting for any `SkinnedMesh` (`RagdomSkin`, bone-name
  tables, a built-in mannequin), a debug view, pointer picking and `shoot`/`push` helpers, colliders from meshes
  (`addGround`, `addBoxCollider`, `addTrimeshCollider`, `addStaticMeshes`), and `enableWalking` / `enableGetUp`.
  `three` (0.187 or newer) is an optional peer dependency.
- **Packaging.** ESM-only. Two entry points: `.` (core) and `./three`. Prebuilt bundles with the Jolt WebAssembly inlined (no
  runtime dependencies, usable from a CDN with `<script type="module">`), TypeScript declarations that resolve under
  `moduleResolution` `bundler` and `node16`, and npm provenance on release.

### Notes

- Pre-1.0: the API is not frozen. Behaviour tuning (gains, thresholds) may change between minor versions.

[0.1.0]: https://github.com/ariel-nathan/ragdom/releases/tag/v0.1.0
