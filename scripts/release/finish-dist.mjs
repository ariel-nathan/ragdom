/**
 * Release step that runs after `npm run build:lib` (see the `prepack` script): makes dist/ self-contained and checks it.
 *
 *   1. The bundles inline Jolt (its WASM is base64 in jolt-physics' wasm-compat build), so `jolt-physics` is a
 *      devDependency, not a dependency. The emitted .d.ts files still say `import type Jolt from 'jolt-physics'` in two
 *      files; that would make a consumer without `jolt-physics` fail type-checking (unless skipLibCheck). So the Jolt type
 *      declarations are copied into dist/types/vendor/jolt-physics/ and those two specifiers are rewritten to point at them.
 *   2. Jolt's Emscripten loader does `await import("node:module")` when it detects Node. A bundler that targets the browser
 *      (esbuild, webpack) resolves that literal string at build time and fails or warns. The specifier is rewritten into an
 *      expression with bundler-ignore comments, so consumer builds leave it alone; it is only ever evaluated under Node.
 *   3. Checks dist/ against the contract package.json `exports` promises: every target file exists, no bare import other
 *      than `three` is left in the JS, no `jolt-physics` specifier is left in the types, no absolute local paths.
 *
 * Idempotent. Exits non-zero (with the reason) when the build output is not what package.json promises.
 */
import { copyFileSync, existsSync, mkdirSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import { dirname, join, posix, relative, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..');
const dist = join(root, 'dist');
const typesDir = join(dist, 'types');
const failures = [];
const fail = (m) => failures.push(m);

const walk = (dir) => readdirSync(dir).flatMap((n) => {
  const p = join(dir, n);
  return statSync(p).isDirectory() ? walk(p) : [p];
});

if (!existsSync(dist)) {
  console.error('finish-dist: dist/ does not exist; run `npm run build:lib` first.');
  process.exit(1);
}

// 1. vendor the Jolt type declarations and rewrite the specifier
const joltPkg = join(root, 'node_modules', 'jolt-physics');
const vendorDir = join(typesDir, 'vendor', 'jolt-physics');
if (existsSync(typesDir)) {
  const dts = walk(typesDir).filter((f) => f.endsWith('.d.ts') && !f.startsWith(vendorDir));
  const users = dts.filter((f) => /from ['"]jolt-physics['"]/.test(readFileSync(f, 'utf8')));
  if (users.length > 0) {
    mkdirSync(vendorDir, { recursive: true });
    // TypeScript 6+ rejects the legacy `declare module Jolt {` spelling that these declarations use (same thing as `namespace`)
    writeFileSync(join(vendorDir, 'types.d.ts'), readFileSync(join(joltPkg, 'dist', 'types.d.ts'), 'utf8').replace(/^declare module Jolt \{/m, 'declare namespace Jolt {'));
    // jolt-physics' own wrapper imports './types' without an extension, which node16 resolution rejects
    writeFileSync(join(vendorDir, 'index.d.ts'), `import Jolt from './types.js';\n\nexport default Jolt;\nexport * from './types.js';\n`);
    copyFileSync(join(joltPkg, 'LICENSE'), join(vendorDir, 'LICENSE'));
    for (const f of users) {
      let rel = relative(dirname(f), join(vendorDir, 'index.js')).split(sep).join(posix.sep);
      if (!rel.startsWith('.')) rel = './' + rel;
      writeFileSync(f, readFileSync(f, 'utf8').replace(/from (['"])jolt-physics\1/g, `from '${rel}'`));
    }
    console.log(`finish-dist: vendored Jolt types, rewrote ${users.length} declaration file(s)`);
  }
}

// 2. hide Jolt's Node-only dynamic import from consumers' bundlers
let patched = 0;
for (const f of walk(dist).filter((p) => p.endsWith('.js'))) {
  const text = readFileSync(f, 'utf8');
  const out = text.replace(/import\("node:module"\)/g, 'import(/* webpackIgnore: true */ /* @vite-ignore */ ["node","module"].join(":"))');
  if (out !== text) { writeFileSync(f, out); patched++; }
}
if (patched > 0) console.log(`finish-dist: hid the node:module import in ${patched} file(s)`);

// 3. check the output against package.json
const pkg = JSON.parse(readFileSync(join(root, 'package.json'), 'utf8'));
const targets = new Set();
const collect = (v) => {
  if (typeof v === 'string') { if (v.startsWith('./dist/')) targets.add(v); } else if (v && typeof v === 'object') Object.values(v).forEach(collect);
};
collect(pkg.exports); collect(pkg.main); collect(pkg.module); collect(pkg.types); collect(pkg.unpkg); collect(pkg.jsdelivr);
for (const t of targets) if (!existsSync(join(root, t))) fail(`package.json points at ${t} but the build did not produce it`);

const bare = /(?:from|import)\s*\(?\s*["']([^."'/][^"']*)["']/g;
for (const f of walk(dist).filter((p) => p.endsWith('.js') || p.endsWith('.mjs'))) {
  const text = readFileSync(f, 'utf8');
  for (const m of text.matchAll(bare)) {
    const spec = m[1];
    if (spec !== 'three' && !spec.startsWith('node:')) fail(`${relative(root, f)}: unexpected bare import "${spec}" (only "three" may stay external; Jolt must be inlined)`);
  }
  if (f === join(dist, 'sinew.js') && /from\s*["']three["']/.test(text)) fail(`${relative(root, f)}: the core entry must not import "three"`);
  if (/[A-Za-z]:\\Users\\|\/Users\/[a-z]|\/home\/(?!web_user)[a-z]/i.test(text)) fail(`${relative(root, f)}: contains an absolute local path`);
}
if (existsSync(typesDir)) {
  for (const f of walk(typesDir).filter((p) => p.endsWith('.d.ts'))) {
    if (/from ['"]jolt-physics['"]/.test(readFileSync(f, 'utf8'))) fail(`${relative(root, f)}: still imports "jolt-physics"`);
  }
}

if (failures.length > 0) {
  console.error('finish-dist: dist/ is not publishable:\n  - ' + failures.join('\n  - '));
  process.exit(1);
}
console.log(`finish-dist: ok (${targets.size} entry files present)`);
