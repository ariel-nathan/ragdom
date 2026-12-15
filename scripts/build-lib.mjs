// Prebuilt browser bundles: `npm run build:lib` (uses the installed Vite, no extra dependency).
//
//   dist/ragdom.js            core (src/index.ts), minified ES module, Jolt WASM inlined: one file, no imports
//   dist/ragdom-wasm.js       the same with Jolt's WASM as a separate file (dist/jolt-physics.wasm.wasm, next to it)
//   dist/ragdom-three.js      the Three.js binding plus a re-export of the core. It imports `./ragdom.js` (the same copy of the
//                            engine, so a page has one) and `three`: a page that uses it loads both files
//   dist/types/**            .d.ts for the two entry graphs (tsc, emit declarations only), self-contained: Jolt's type
//                            declarations are copied to dist/types/vendor/jolt-physics (see vendorJoltTypes)
//
// A host needs no bundler: <script type="module"> / import('./ragdom.js'). See docs/HOSTS.md and docs/INTEGRATION.md.
import { copyFileSync, mkdirSync, readFileSync, readdirSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { dirname, posix, relative, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { spawnSync } from 'node:child_process';
import { build } from 'vite';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
// RAGDOM_LIB_OUT: build somewhere else (tests/lib-bundle.test.ts builds into dist/.smoke-<pid>).
const dist = process.env.RAGDOM_LIB_OUT ? resolve(process.env.RAGDOM_LIB_OUT) : resolve(root, 'dist');
const joltDist = resolve(root, 'node_modules/jolt-physics/dist');
const only = process.argv.slice(2).filter((a) => !a.startsWith('--'));
const want = (name) => only.length === 0 || only.includes(name);

if (only.length === 0 && !process.env.RAGDOM_LIB_OUT) rmSync(dist, { recursive: true, force: true });
mkdirSync(dist, { recursive: true });

// Jolt's loader runs `await import("node:module")` only when it finds itself in node (never in a browser). Vite would swap
// that specifier for a stub that throws on use, which breaks the bundle in node (servers, tests). Spelling the specifier
// as an expression keeps it a plain runtime import in node and leaves no import specifier in the file for a browser.
const nodeOnlyImport = {
  name: 'node-only-import',
  enforce: 'pre',
  transform(code, id) {
    if (!/jolt-physics[^/\\]*\.js$/.test(id) || !code.includes('import("node:module")')) return null;
    return code.replaceAll('import("node:module")', 'import(ragdomNodeModuleSpecifier)');
  },
  // after minification (the minifier would fold the expression back into a literal)
  generateBundle(_options, bundle) {
    for (const chunk of Object.values(bundle)) {
      if (chunk.type === 'chunk') chunk.code = chunk.code.replaceAll('ragdomNodeModuleSpecifier', '["node","module"].join(":")');
    }
  },
};

/**
 * The two-entry build adds to ragdom.js the exports that ragdom-three.js needs from modules the public surface does not export
 * (rollup 'allow-extension'). They are not API: rename them `__ragdom_<n>` in both files, so `Object.keys(module)` of the
 * core stays what src/index.ts declares apart from names starting with `__`.
 */
function hideExtraExports(legit) {
  return {
    name: 'hide-extra-exports',
    generateBundle(_o, bundle) {
      const core = bundle['ragdom.js'];
      const three = bundle['ragdom-three.js'];
      if (!core || !three || core.type !== 'chunk' || three.type !== 'chunk') return;
      const extras = core.exports.filter((n) => !legit.has(n) && n !== 'default');
      extras.forEach((name, i) => {
        const hidden = `__ragdom_${i}`;
        const exp = new RegExp(`(\\bas\\s+)${name}(?=\\s*[,}])`);
        const imp = new RegExp(`(?<=[{,]\\s*)${name}(?=\\s*(?:as\\s|[,}]))`);
        // export clause: the last `export { ... }` of ragdom.js; import clause: the one from "./ragdom.js" in ragdom-three.js
        const at = core.code.lastIndexOf('export');
        const tail = core.code.slice(at);
        if (!exp.test(tail)) throw new Error(`hide-extra-exports: cannot find export "${name}" in ragdom.js`);
        core.code = core.code.slice(0, at) + tail.replace(exp, `$1${hidden}`);
        const m = /import\s*\{[^}]*\}\s*from\s*["']\.\/ragdom\.js["']/.exec(three.code);
        if (!m || !imp.test(m[0])) throw new Error(`hide-extra-exports: ragdom-three.js does not import "${name}"`);
        three.code = three.code.replace(m[0], m[0].replace(imp, hidden));
      });
      if (extras.length > 0) console.log(`(${extras.length} internal export(s) shared with ragdom-three.js renamed __ragdom_*)`);
    },
  };
}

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
        // core entry's own chunk and the three entry imports it as `./ragdom.js`: one copy of the engine per page
        preserveEntrySignatures: 'allow-extension',
        output: { codeSplitting: multi },
      },
    },
  });
}

if (want('core') && want('three')) {
  // the core alone first: its exports are the public surface
  const alone = await build({ root, configFile: false, logLevel: 'silent', plugins: [nodeOnlyImport], build: { write: false, target: 'es2022', minify: false, lib: { entry: resolve(root, 'src/index.ts'), formats: ['es'], fileName: () => 'x.js' }, rollupOptions: { output: { codeSplitting: false } } } });
  const legit = new Set([alone].flat().flatMap((o) => o.output).filter((c) => c.type === 'chunk' && c.isEntry).flatMap((c) => c.exports));
  await bundle({ plugins: [hideExtraExports(legit)], entries: { ragdom: 'src/index.ts', 'ragdom-three': 'scripts/lib/entry-three.ts' }, external: ['three'] });
} else if (want('core')) await bundle({ entries: { ragdom: 'src/index.ts' } });
else if (want('three')) await bundle({ entries: { 'ragdom-three': 'scripts/lib/entry-three.ts' }, external: ['three'] });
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
  await bundle({ entries: { 'ragdom-wasm': 'src/index.ts' }, alias: { 'jolt-physics': resolve(joltDist, 'jolt-physics.wasm.js') }, plugins: [keepWasmUrl] });
  copyFileSync(resolve(joltDist, 'jolt-physics.wasm.wasm'), resolve(dist, 'jolt-physics.wasm.wasm'));
}
if (want('types')) {
  const tsc = resolve(root, 'node_modules/typescript/bin/tsc');
  const r = spawnSync(process.execPath, [tsc, '-p', 'tsconfig.types.json', '--outDir', resolve(dist, 'types')], { cwd: root, stdio: 'inherit' });
  if (r.status !== 0) { console.error('type declarations failed'); process.exit(r.status ?? 1); }
  vendorJoltTypes();
}

/**
 * Two emitted declaration files say `import ... from 'jolt-physics'`. The package has no `jolt-physics` dependency (it is
 * inlined in the JS), so a user without it would get "cannot find module" unless skipLibCheck hides it. Copy Jolt's declarations
 * into dist/types/vendor/jolt-physics and point those imports at them. Two fixes on the way: Jolt's wrapper imports './types'
 * without an extension (rejected by node16 resolution), and its `declare module Jolt {` is the legacy spelling of `namespace`
 * (an error from TypeScript 6 on).
 */
function vendorJoltTypes() {
  const typesDir = resolve(dist, 'types');
  const vendor = resolve(typesDir, 'vendor', 'jolt-physics');
  const walk = (d) => readdirSync(d, { withFileTypes: true }).flatMap((e) => (e.isDirectory() ? walk(resolve(d, e.name)) : [resolve(d, e.name)]));
  const users = walk(typesDir).filter((f) => f.endsWith('.d.ts') && /from ['"]jolt-physics['"]/.test(readFileSync(f, 'utf8')));
  if (users.length === 0) return;
  mkdirSync(vendor, { recursive: true });
  const types = readFileSync(resolve(joltDist, 'types.d.ts'), 'utf8');
  if (!/^declare module Jolt \{/m.test(types)) throw new Error('jolt-physics types.d.ts changed: `declare module Jolt {` not found');
  writeFileSync(resolve(vendor, 'types.d.ts'), types.replace(/^declare module Jolt \{/m, 'declare namespace Jolt {'));
  writeFileSync(resolve(vendor, 'index.d.ts'), "import Jolt from './types.js';\n\nexport default Jolt;\nexport * from './types.js';\n");
  copyFileSync(resolve(root, 'node_modules/jolt-physics/LICENSE'), resolve(vendor, 'LICENSE'));
  for (const f of users) {
    let rel = relative(dirname(f), resolve(vendor, 'index.js')).split(sep).join(posix.sep);
    if (!rel.startsWith('.')) rel = './' + rel;
    writeFileSync(f, readFileSync(f, 'utf8').replace(/from (['"])jolt-physics\1/g, `from '${rel}'`));
  }
}

const kb = (n) => (n / 1024).toFixed(1).padStart(9) + ' kB';
for (const f of ['ragdom.js', 'ragdom-wasm.js', 'jolt-physics.wasm.wasm', 'ragdom-three.js']) {
  try {
    const p = resolve(dist, f);
    const raw = statSync(p).size;
    const gz = gzipSync(readFileSync(p), { level: 9 }).length;
    console.log(`${f.padEnd(26)} raw ${kb(raw)}   gzip ${kb(gz)}`);
  } catch { /* not built in this run */ }
}
