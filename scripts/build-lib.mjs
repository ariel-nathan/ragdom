// Prebuilt browser bundles: `npm run build:lib` (uses the installed Vite, no extra dependency).
//
//   dist/sinew.js            core (src/index.ts), minified ES module, Jolt WASM inlined: one file, no imports
//   dist/sinew-wasm.js       the same with Jolt's WASM as a separate file (dist/jolt-physics.wasm.wasm, next to it)
//   dist/sinew-three.js      core + the Three.js binding, WASM inlined; `three` is the only import left
//   dist/types/**            .d.ts for src (tsc, emit declarations only)
//
// A host needs no bundler: <script type="module"> / import('./sinew.js'). See docs/HOSTS.md and docs/INTEGRATION.md.
import { copyFileSync, mkdirSync, readFileSync, rmSync, statSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { spawnSync } from 'node:child_process';
import { build } from 'vite';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
// SINEW_LIB_OUT: build somewhere else (tests/lib-bundle.test.ts builds into dist/.smoke-<pid>).
const dist = process.env.SINEW_LIB_OUT ? resolve(process.env.SINEW_LIB_OUT) : resolve(root, 'dist');
const joltDist = resolve(root, 'node_modules/jolt-physics/dist');
const only = process.argv.slice(2).filter((a) => !a.startsWith('--'));
const want = (name) => only.length === 0 || only.includes(name);

if (only.length === 0 && !process.env.SINEW_LIB_OUT) rmSync(dist, { recursive: true, force: true });
mkdirSync(dist, { recursive: true });

// Jolt's loader runs `await import("node:module")` only when it finds itself in node (never in a browser). Vite would swap
// that specifier for a stub that throws on use, which breaks the bundle in node (servers, tests). Spelling the specifier
// as an expression keeps it a plain runtime import in node and leaves no import specifier in the file for a browser.
const nodeOnlyImport = {
  name: 'node-only-import',
  enforce: 'pre',
  transform(code, id) {
    if (!/jolt-physics[^/\\]*\.js$/.test(id) || !code.includes('import("node:module")')) return null;
    return code.replaceAll('import("node:module")', 'import(sinewNodeModuleSpecifier)');
  },
  // after minification (the minifier would fold the expression back into a literal)
  generateBundle(_options, bundle) {
    for (const chunk of Object.values(bundle)) {
      if (chunk.type === 'chunk') chunk.code = chunk.code.replaceAll('sinewNodeModuleSpecifier', '["node","module"].join(":")');
    }
  },
};

/** One build (single file per entry unless two entries are given: then the second imports the first, see below). */
async function bundle({ entries, alias = {}, external = [], plugins = [] }) {
  const multi = Object.keys(entries).length > 1;
  await build({
    root,
    configFile: false,
    logLevel: 'warn',
    resolve: { alias },
    plugins: [nodeOnlyImport, ...plugins],
    build: {
      target: 'es2022',
      outDir: dist,
      emptyOutDir: false,
      minify: true,
      sourcemap: false,
      reportCompressedSize: false,
      lib: { entry: Object.fromEntries(Object.entries(entries).map(([n, e]) => [n, resolve(root, e)])), formats: ['es'], fileName: (_f, n) => `${n}.js` },
      rollupOptions: {
        external,
        // with two entries whose graphs nest (the three entry re-exports the core), every module the core reaches lands in the
        // core entry's own chunk and the three entry imports it as `./sinew.js`: one copy of the engine per page
        preserveEntrySignatures: 'allow-extension',
        output: { codeSplitting: multi },
      },
    },
  });
}

if (want('core') && want('three')) {
  await bundle({ entries: { sinew: 'src/index.ts', 'sinew-three': 'scripts/lib/entry-three.ts' }, external: ['three'] });
} else if (want('core')) await bundle({ entries: { sinew: 'src/index.ts' } });
else if (want('three')) await bundle({ entries: { 'sinew-three': 'scripts/lib/entry-three.ts' }, external: ['three'] });
if (want('wasm')) {
  // `jolt-physics/wasm` is the build that fetches its own .wasm: new URL('jolt-physics.wasm.wasm', import.meta.url).
  // The bundle keeps that expression, so the file must sit next to the bundle.
  // Vite would inline that URL as a base64 data URL (lib mode inlines every asset); hiding the literal keeps it as written.
  const keepWasmUrl = {
    name: 'keep-wasm-url',
    enforce: 'pre',
    transform(code, id) {
      if (!id.endsWith('jolt-physics.wasm.js')) return null;
      const from = 'new URL("jolt-physics.wasm.wasm",import.meta.url)';
      if (!code.includes(from)) throw new Error('jolt-physics.wasm.js changed: the wasm URL expression was not found');
      return code.replace(from, 'new URL(String("jolt-physics.wasm.wasm"),import.meta.url)');
    },
  };
  await bundle({ entries: { 'sinew-wasm': 'src/index.ts' }, alias: { 'jolt-physics': resolve(joltDist, 'jolt-physics.wasm.js') }, plugins: [keepWasmUrl] });
  copyFileSync(resolve(joltDist, 'jolt-physics.wasm.wasm'), resolve(dist, 'jolt-physics.wasm.wasm'));
}
if (want('types')) {
  const tsc = resolve(root, 'node_modules/typescript/bin/tsc');
  const r = spawnSync(process.execPath, [tsc, '-p', 'tsconfig.types.json'], { cwd: root, stdio: 'inherit' });
  if (r.status !== 0) { console.error('type declarations failed'); process.exit(r.status ?? 1); }
}

const kb = (n) => (n / 1024).toFixed(1).padStart(9) + ' kB';
for (const f of ['sinew.js', 'sinew-wasm.js', 'jolt-physics.wasm.wasm', 'sinew-three.js']) {
  try {
    const p = resolve(dist, f);
    const raw = statSync(p).size;
    const gz = gzipSync(readFileSync(p), { level: 9 }).length;
    console.log(`${f.padEnd(26)} raw ${kb(raw)}   gzip ${kb(gz)}`);
  } catch { /* not built in this run */ }
}
