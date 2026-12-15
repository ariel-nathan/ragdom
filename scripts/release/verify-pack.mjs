/**
 * `npm run verify:pack`: packs the package into a temp directory OUTSIDE the repo and tests the tarball as a consumer.
 * Publishes nothing, touches no registry unless you leave out `--offline`.
 *
 *   node scripts/release/verify-pack.mjs [--offline] [--ignore-scripts] [--peers-from <dir>] [--keep]
 *
 *   --offline         pass --offline to npm (the tarball has no dependencies, so it installs without a registry)
 *   --ignore-scripts  pack without running `prepack` (use when dist/ is already built)
 *   --peers-from DIR  copy `three` and `@types/three` from DIR/node_modules into the consumer instead of installing them
 *   --keep            keep the temp directory and print its path
 *
 * Steps: npm pack; list the tarball and reject files that must not ship; install it into a scratch project; run
 * scripts/release/smoke.mjs there (import each entry, create a world, step a character, hash the poses) and compare the hash
 * with the TypeScript sources run through tsx; type-check a consumer file under moduleResolution bundler and node16
 * with skipLibCheck off.
 */
import { copyFileSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { cpSync, existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..');
const args = process.argv.slice(2);
const flag = (n) => args.includes(n);
const opt = (n) => { const i = args.indexOf(n); return i >= 0 ? args[i + 1] : undefined; };
const pkg = JSON.parse(readFileSync(join(root, 'package.json'), 'utf8'));
// run npm through node when its CLI script is next to the node binary (avoids a shell on Windows)
const npmCli = join(dirname(process.execPath), 'node_modules', 'npm', 'bin', 'npm-cli.js');
const npm = existsSync(npmCli) ? npmCli : process.platform === 'win32' ? 'npm.cmd' : 'npm';
const tmp = mkdtempSync(join(tmpdir(), 'ragdom-pack-'));
const problems = [];

function run(cmd, cmdArgs, cwd, quiet = false) {
  const viaNode = cmd === npmCli;
  const r = viaNode
    ? spawnSync(process.execPath, [cmd, ...cmdArgs], { cwd, encoding: 'utf8' })
    : spawnSync(cmd, cmdArgs, { cwd, encoding: 'utf8', shell: process.platform === 'win32' && cmd.endsWith('.cmd') });
  if (!quiet && r.status !== 0) console.error(r.stdout, r.stderr);
  return r;
}
const section = (t) => console.log(`\n== ${t}`);

// 1. pack
section('npm pack');
const packOut = join(tmp, 'out');
mkdirSync(packOut);
const packArgs = ['pack', '--json', '--pack-destination', packOut];
if (flag('--ignore-scripts')) packArgs.push('--ignore-scripts');
const packed = run(npm, packArgs, root);
if (packed.status !== 0) { console.error('npm pack failed'); process.exit(1); }
const info = JSON.parse(packed.stdout.slice(packed.stdout.indexOf('[')))[0];
const tgz = join(packOut, info.filename);
console.log(`${info.filename}: ${(info.size / 1024).toFixed(0)} kB packed, ${(info.unpackedSize / 1024).toFixed(0)} kB unpacked, ${info.entryCount} files`);
for (const f of [...info.files].sort((a, b) => b.size - a.size).slice(0, 8)) console.log(`  ${String(f.size).padStart(9)}  ${f.path}`);

// 2. what must not ship
section('tarball contents');
const forbidden = [
  /^(src|tests|sandbox|scripts|reports|models|\.github|\.claude)\//, /^node_modules\//, /^docs\/.*-NOTES\.md$/, /\.(log|rec|glb|gltf|fbx|tsbuildinfo)$/,
  /(^|\/)\.env/, /^(tsconfig|vitest\.config|vite\.config)/, /^package-lock\.json$/,
];
for (const f of info.files) if (forbidden.some((re) => re.test(f.path))) problems.push(`must not ship: ${f.path}`);
for (const need of ['package.json', 'README.md', 'LICENSE', 'CHANGELOG.md', 'THIRD_PARTY_NOTICES.md']) {
  if (!info.files.some((f) => f.path === need)) problems.push(`missing from tarball: ${need}`);
}
console.log(problems.length === 0 ? 'no forbidden files; required files present' : problems.join('\n'));

// 3. consumer project
section('consumer install');
const consumer = join(tmp, 'consumer');
mkdirSync(consumer);
writeFileSync(join(consumer, 'package.json'), JSON.stringify({ name: 'consumer', version: '0.0.0', private: true, type: 'module' }));
const net = flag('--offline') ? ['--offline'] : [];
const base = ['--no-audit', '--no-fund', '--ignore-scripts', '--no-package-lock', ...net];
const inst = run(npm, ['install', tgz, ...base], consumer);
if (inst.status !== 0) { problems.push('npm install of the tarball failed'); }
const peersFrom = opt('--peers-from');
if (peersFrom) {
  const nm = join(peersFrom, 'node_modules');
  const typesDeps = Object.keys(JSON.parse(readFileSync(join(nm, '@types', 'three', 'package.json'), 'utf8')).dependencies ?? {});
  for (const p of ['three', '@types/three', ...typesDeps]) cpSync(join(nm, p), join(consumer, 'node_modules', p), { recursive: true });
} else {
  const peer = run(npm, ['install', 'three', '@types/three', ...base], consumer);
  if (peer.status !== 0) problems.push('could not install the peers (three, @types/three); pass --peers-from');
}
const installed = join(consumer, 'node_modules', pkg.name);
console.log(`installed ${pkg.name}@${existsSync(installed) ? JSON.parse(readFileSync(join(installed, 'package.json'), 'utf8')).version : '?'}; runtime dependencies: ${Object.keys(pkg.dependencies ?? {}).length}`);

// local paths in anything that ships
{
  const walk = (d) => readdirSync(d, { withFileTypes: true }).flatMap((e) => (e.isDirectory() ? walk(join(d, e.name)) : [join(d, e.name)]));
  for (const f of walk(installed).filter((p) => /\.(js|ts|mjs|json|md)$/.test(p))) {
    if (/[A-Za-z]:\\Users\\|\/Users\/[a-z]|\/home\/(?!web_user)[a-z]/i.test(readFileSync(f, 'utf8'))) problems.push(`absolute local path in ${f.slice(installed.length + 1)}`);
  }
}

// 4. smoke test: the tarball, then the sources, same hash
section('smoke test (Node, ESM import)');
const smoke = join(root, 'scripts', 'release', 'smoke.mjs');
// run a copy inside the consumer: from its place in this repository the script would resolve the package name to this
// checkout (a package can import itself by name), not to the installed tarball
const smokeIn = join(consumer, 'smoke.mjs');
copyFileSync(smoke, smokeIn);
const fromPkg = run(process.execPath, [smokeIn, pkg.name, `${pkg.name}/three`], consumer);
console.log(fromPkg.stdout.trim());
if (fromPkg.status !== 0) problems.push('smoke test failed on the installed tarball');
const tsx = join(root, 'node_modules', 'tsx', 'dist', 'cli.mjs');
if (existsSync(tsx)) {
  const fromSrc = run(process.execPath, [tsx, smoke, './src/index.ts', './src/three/index.ts'], root);
  console.log('sources: ' + fromSrc.stdout.trim());
  const pick = (o) => { try { const j = JSON.parse(o.trim()); return [j.hash, j.threeHash, j.steps, j.parts].join(); } catch { return o; } };
  if (fromSrc.status !== 0 || pick(fromSrc.stdout) !== pick(fromPkg.stdout)) problems.push('hash from the tarball differs from the hash from src/');
} else console.log('(tsx not found, skipping the comparison with src/)');
// the same smoke test under Bun, when it is installed (Bun reads the same "exports"; the hash must match Node's)
{
  const bun = process.platform === 'win32' ? 'bun.exe' : 'bun';
  if (spawnSync(bun, ['--version'], { encoding: 'utf8' }).status === 0) {
    const fromBun = run(bun, [smokeIn, pkg.name, `${pkg.name}/three`], consumer);
    console.log('bun: ' + fromBun.stdout.trim());
    const pick = (o) => { try { const j = JSON.parse(o.trim()); return [j.hash, j.threeHash, j.steps, j.parts].join(); } catch { return o; } };
    if (fromBun.status !== 0 || pick(fromBun.stdout) !== pick(fromPkg.stdout)) problems.push('smoke test under Bun failed or gave another hash than Node');
  } else console.log('(bun not found, skipping the Bun smoke test)');
}

// 5. bundlers (the ones this repo already has): a browser build of an app that imports both entries
section('bundlers (browser build)');
writeFileSync(join(consumer, 'app.js'), `import { createWorld, HUMANOID } from '${pkg.name}';
import { RagdomSim, addGround } from '${pkg.name}/three';
console.log(typeof createWorld, HUMANOID.stature, typeof RagdomSim, typeof addGround);
`);
writeFileSync(join(consumer, 'index.html'), '<!doctype html><html><body><script type="module" src="./app.js"></script></body></html>\n');
const esbuild = join(root, 'node_modules', 'esbuild', 'bin', 'esbuild');
if (existsSync(esbuild)) {
  const e = run(process.execPath, [esbuild, 'app.js', '--bundle', '--format=esm', '--platform=browser', '--outfile=out-esbuild/app.js', '--log-level=warning'], consumer);
  console.log(`esbuild (platform browser): ${e.status === 0 && !e.stderr.trim() ? 'ok' : 'FAILED ' + e.stderr}`);
  if (e.status !== 0 || e.stderr.trim()) problems.push('esbuild browser bundle failed or warned');
}
const vite = join(root, 'node_modules', 'vite', 'bin', 'vite.js');
if (existsSync(vite)) {
  const v = run(process.execPath, [vite, 'build', '--outDir', 'out-vite', '--logLevel', 'warn'], consumer);
  const noisy = /externalized|Could not resolve|Failed to resolve/i.test(v.stdout + v.stderr);
  console.log(`vite build: ${v.status === 0 && !noisy ? 'ok' : 'FAILED ' + v.stdout + v.stderr}`);
  if (v.status !== 0 || noisy) problems.push('vite build failed or warned about unresolved imports');
}

// 6. type declarations under both resolution modes
section('types (skipLibCheck off)');
writeFileSync(join(consumer, 'check.ts'), `
import { createWorld, HUMANOID, FIXED_DT, type World } from '${pkg.name}';
import { RagdomSim, RagdomSkin, addGround } from '${pkg.name}/three';
const w: Promise<World> = createWorld({ seed: 1 });
const n: number = HUMANOID.parts.length + FIXED_DT;
const s: Promise<RagdomSim> = RagdomSim.create({ seed: 1 });
void [w, n, s, RagdomSkin, addGround];
`);
const tsc = join(root, 'node_modules', 'typescript', 'bin', 'tsc');
for (const [label, moduleResolution, module] of [['bundler', 'bundler', 'esnext'], ['node16', 'node16', 'node16']]) {
  writeFileSync(join(consumer, `tsconfig.${label}.json`), JSON.stringify({
    compilerOptions: { target: 'es2022', module, moduleResolution, strict: true, noEmit: true, skipLibCheck: false, lib: ['es2022', 'dom'], types: [] },
    files: ['check.ts'],
  }));
  const t = run(process.execPath, [tsc, '-p', `tsconfig.${label}.json`], consumer, true);
  console.log(`${label}: ${t.status === 0 ? 'ok' : 'FAILED\n' + t.stdout + t.stderr}`);
  if (t.status !== 0) problems.push(`type check failed under moduleResolution ${label}`);
}

section('result');
if (flag('--keep')) console.log(`kept ${tmp}`); else rmSync(tmp, { recursive: true, force: true });
if (problems.length > 0) { console.error('PROBLEMS:\n  - ' + problems.join('\n  - ')); process.exit(1); }
console.log('verify:pack ok');
