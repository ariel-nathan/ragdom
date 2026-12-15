/**
 * Smoke test of the prebuilt bundles (`npm run build:lib`): builds them into dist/.smoke-<pid>, scans the output for import
 * specifiers (a host with no bundler must not meet a bare import), then loads each in a node process, makes a world,
 * spawns a character and steps it, and compares the result with the source build for the same seed.
 *
 * What this does not prove: that a browser loads the file. Node and a browser differ in how the WASM is fetched and compiled.
 */
import { spawnSync } from 'node:child_process';
import { existsSync, readFileSync, rmSync, statSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { afterAll, beforeAll, describe, expect, it, vi } from 'vitest';
import * as source from '../src/index.js';
import { runScene } from './support/libScenario.mjs';

vi.setConfig({ testTimeout: 180000, hookTimeout: 180000 });

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const out = resolve(root, 'dist', `.smoke-${process.pid}`);
const file = (name: string): string => resolve(out, name);

interface RunResult { hash: string; steps: number; parts: number; bodies: number; pelvisY: number; exports: string[] }

function runInNode(bundle: string): RunResult {
  const r = spawnSync(process.execPath, [resolve(root, 'tests/support/libRun.mjs'), bundle], { cwd: root, encoding: 'utf8', timeout: 150000 });
  expect(r.status, r.stderr).toBe(0);
  const line = r.stdout.split('\n').find((l) => l.startsWith('RESULT '));
  expect(line, r.stdout).toBeDefined();
  return JSON.parse(line!.slice(7)) as RunResult;
}

/** Every module specifier a file imports: static import / export-from, side-effect imports, import("..."), import.meta.resolve. */
function importSpecifiers(code: string): string[] {
  const found = new Set<string>();
  const patterns = [
    /\bimport\s*(?:[\w$*{}\s,]+?)\s*from\s*["']([^"']+)["']/g,
    /\bexport\s*(?:\*|\{[^}]*\})\s*(?:as\s+[\w$]+\s*)?from\s*["']([^"']+)["']/g,
    /\bimport\s*["']([^"']+)["']/g,
    /\bimport\s*\(\s*["'`]([^"'`]+)["'`]\s*\)/g,
    /\bimport\.meta\.resolve\s*\(\s*["'`]([^"'`]+)["'`]/g,
  ];
  for (const re of patterns) for (const m of code.matchAll(re)) found.add(m[1]!);
  return [...found];
}

describe('prebuilt bundles', () => {
  let sourceScene: Awaited<ReturnType<typeof runScene>>;

  beforeAll(async () => {
    const r = spawnSync(process.execPath, [resolve(root, 'scripts/build-lib.mjs'), 'core', 'wasm', 'three', 'types'], {
      cwd: root, encoding: 'utf8', env: { ...process.env, SINEW_LIB_OUT: out }, timeout: 170000,
    });
    expect(r.status, r.stdout + r.stderr).toBe(0);
    sourceScene = await runScene(source);
  });

  afterAll(() => { rmSync(out, { recursive: true, force: true }); });

  it('builds the three files (and the separate WASM)', () => {
    for (const f of ['sinew.js', 'sinew-wasm.js', 'jolt-physics.wasm.wasm', 'sinew-three.js']) {
      expect(existsSync(file(f)), f).toBe(true);
      expect(statSync(file(f)).size, f).toBeGreaterThan(f === 'sinew-three.js' ? 5_000 : 100_000);
    }
  });

  it('sinew.js has no import specifier left: it is one self-contained file', () => {
    expect(importSpecifiers(readFileSync(file('sinew.js'), 'utf8'))).toEqual([]);
  });

  it('sinew-wasm.js has no import specifier either; its WASM is the file next to it', () => {
    const code = readFileSync(file('sinew-wasm.js'), 'utf8');
    expect(importSpecifiers(code)).toEqual([]);
    expect(code).toContain('jolt-physics.wasm.wasm');
    expect(code).not.toContain('data:application/wasm');
  });

  it('sinew-three.js imports only "three" and the core file next to it (one copy of the engine per page)', () => {
    const code = readFileSync(file('sinew-three.js'), 'utf8');
    expect(importSpecifiers(code).sort()).toEqual(['./sinew.js', 'three']);
    expect(statSync(file('sinew-three.js')).size).toBeLessThan(200_000); // the binding only: the engine is not duplicated
    expect(code).not.toContain('data:application/wasm');
  });

  it('the declarations are self-contained: no import of jolt-physics, its types are vendored next to them', () => {
    const dts = readFileSync(file('types/backend/jolt/shapes.d.ts'), 'utf8');
    expect(dts).not.toMatch(/from ['"]jolt-physics['"]/);
    expect(existsSync(file('types/vendor/jolt-physics/types.d.ts'))).toBe(true);
  });

  it('the bundles contain no absolute path of the machine that built them', () => {
    for (const f of ['sinew.js', 'sinew-wasm.js', 'sinew-three.js']) {
      const code = readFileSync(file(f), 'utf8');
      expect(code, f).not.toContain(root.replace(/\\/g, '/'));
      expect(code, f).not.toContain(root.replace(/\//g, '\\'));
    }
  });

  it('source scene: sane numbers (the reference of the comparisons below)', () => {
    expect(sourceScene.steps).toBe(120);
    expect(sourceScene.parts).toBe(19);
    expect(sourceScene.pelvisY).toBeGreaterThan(0.2);
    expect(sourceScene.pelvisY).toBeLessThan(1.5);
  });

  it.each([['sinew.js'], ['sinew-wasm.js']])('%s: world, character, 120 steps, same hash as the source build', (name) => {
    const r = runInNode(file(name));
    expect(r.steps).toBe(120);
    expect(r.parts).toBe(sourceScene.parts);
    expect(r.bodies).toBe(sourceScene.bodies);
    expect(r.hash).toBe(sourceScene.hash);
    expect(r.pelvisY).toBe(sourceScene.pelvisY);
    expect(r.exports.filter((k) => !k.startsWith('__sinew_'))).toEqual(Object.keys(source).sort()); // __sinew_n: shared with sinew-three.js, not API
  });

  it('sinew-three.js loads (three resolved by node) and carries the whole surface plus the binding', () => {
    const r = spawnSync(process.execPath, ['--input-type=module', '-e',
      `const m = await import(${JSON.stringify(new URL(`file:///${file('sinew-three.js').replace(/\\/g, '/')}`).href)});` +
      'process.stdout.write("KEYS " + JSON.stringify(Object.keys(m)) + "\\n");'], { cwd: root, encoding: 'utf8', timeout: 150000 });
    expect(r.status, r.stderr).toBe(0);
    const keys = new Set(JSON.parse(r.stdout.split('\n').find((l) => l.startsWith('KEYS '))!.slice(5)) as string[]);
    for (const k of Object.keys(source)) expect(keys.has(k), k).toBe(true);
    for (const k of ['SinewSkin', 'SinewSkinSource', 'SinewDebugView', 'addGround', 'CharacterPicker', 'shoot']) expect(keys.has(k), k).toBe(true);
  });
});
