/**
 * Public website (https://ragdom.arielnathan.com). Build: `npm run build:site` (records the clips, then this config),
 * output in site/dist. Preview the built output only: `npx vite preview --config site/vite.config.ts`.
 *
 * - The landing shell (index.html, style, main.ts) never imports three or the library; the live demo
 *   (src/demo/hero.ts) is a dynamic import, split into its own chunks with the WebAssembly file beside them.
 * - jolt-physics is aliased to its `wasm` build: a separate .wasm file (streaming compile, long-cached) instead of the
 *   default build that inlines the binary as base64 in the JavaScript.
 * - The HTML gets the wordmark (drawn from site/scripts/brand.ts), highlighted code blocks and the measured size of
 *   the demo download, all at build time.
 */
import { createRequire } from 'node:module';
import { gzipSync } from 'node:zlib';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import type { Plugin, Rollup } from 'vite';
type OutputBundle = Rollup.OutputBundle;
import { wordStrokes } from './scripts/brand.ts';

const here = dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);

/** Inline SVG of the wordmark (the same stroke font as the OG image). */
function wordmarkSvg(word: string, cls: string): string {
  const { lines, dots, width } = wordStrokes(word);
  const pad = 0.16, top = 1.62, bottom = -0.66; // room for the d's ascender and the g's descender
  const vbW = width + pad * 2, vbH = top - bottom;
  const fmt = (n: number): string => n.toFixed(3);
  const d = lines.map((l) => 'M' + l.map((p) => `${fmt(p[0] + pad)} ${fmt(top - p[1])}`).join('L')).join('');
  const circles = dots.map((p) => `<circle cx="${fmt(p[0] + pad)}" cy="${fmt(top - p[1])}" r="0.13" class="wm-dot"/>`).join('');
  return `<svg class="${cls}" viewBox="0 0 ${fmt(vbW)} ${fmt(vbH)}" aria-hidden="true" focusable="false"><path d="${d}" fill="none" stroke="currentColor" stroke-width="0.17" stroke-linecap="round" stroke-linejoin="round"/>${circles}</svg>`;
}

/** Minimal TypeScript / shell highlighter for the <pre><code class="lang-ts|lang-sh"> blocks of index.html. */
function highlight(code: string, lang: string): string {
  const esc = (s: string): string => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
  const rules: [RegExp, string][] = lang === 'sh'
    ? [[/#[^\n]*/y, 'c'], [/\b(npm|git|cd|npx)\b/y, 'k'], [/'[^'\n]*'/y, 's']]
    : [
      [/\/\/[^\n]*/y, 'c'],
      [/'[^'\n]*'|`[^`]*`/y, 's'],
      [/\b(import|from|const|let|await|async|new|if|else|return|export|function)\b/y, 'k'],
      [/\b\d+(\.\d+)?\b/y, 'n'],
      [/\b[A-Z][A-Za-z0-9]*\b/y, 't'],
      [/\b[a-z][A-Za-z0-9]*(?=\()/y, 'f'],
    ];
  let out = '', i = 0, plain = '';
  outer: while (i < code.length) {
    for (const [re, cls] of rules) {
      re.lastIndex = i;
      const m = re.exec(code);
      if (m && m[0].length) {
        out += esc(plain); plain = '';
        out += `<span class="tk-${cls}">${esc(m[0])}</span>`;
        i += m[0].length;
        continue outer;
      }
    }
    // consume an identifier as a whole so rules do not match inside words
    const w = /[A-Za-z0-9_$]+/y; w.lastIndex = i;
    const m = w.exec(code);
    if (m) { plain += m[0]; i += m[0].length; } else { plain += code[i]; i++; }
  }
  return out + esc(plain);
}

function unescapeHtml(s: string): string {
  return s.replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&amp;/g, '&');
}

/** Sizes (raw and gzip) of everything the dynamic import of the demo pulls in, and of the landing shell. */
function measure(bundle: OutputBundle): { shell: { raw: number; gz: number }; demo: { raw: number; gz: number }; files: string[] } {
  const chunks = Object.values(bundle).filter((c) => c.type === 'chunk');
  const entry = chunks.find((c) => c.type === 'chunk' && c.isEntry);
  const demoEntry = chunks.find((c) => c.type === 'chunk' && c.facadeModuleId?.endsWith('demo/hero.ts'));
  const size = (name: string): { raw: number; gz: number } => {
    const o = bundle[name]!;
    const buf = o.type === 'chunk' ? Buffer.from(o.code) : Buffer.from(o.source as Uint8Array | string);
    return { raw: buf.length, gz: gzipSync(buf, { level: 9 }).length };
  };
  const shellFiles = new Set<string>();
  const walk = (name: string, into: Set<string>): void => {
    if (into.has(name)) return;
    into.add(name);
    const c = bundle[name];
    if (c && c.type === 'chunk') {
      for (const i of c.imports) walk(i, into);
      for (const a of c.viteMetadata?.importedCss ?? []) into.add(a);
      for (const a of c.viteMetadata?.importedAssets ?? []) into.add(a);
    }
  };
  if (entry && entry.type === 'chunk') walk(entry.fileName, shellFiles);
  const demoFiles = new Set<string>();
  if (demoEntry && demoEntry.type === 'chunk') walk(demoEntry.fileName, demoFiles);
  for (const f of shellFiles) demoFiles.delete(f);
  // the wasm is referenced by URL from the jolt chunk (new URL(..., import.meta.url)), not an import
  for (const o of Object.values(bundle)) if (o.type === 'asset' && o.fileName.endsWith('.wasm')) demoFiles.add(o.fileName);
  const sum = (s: Set<string>): { raw: number; gz: number } => [...s].filter((f) => bundle[f]).reduce((a, f) => { const z = size(f); return { raw: a.raw + z.raw, gz: a.gz + z.gz }; }, { raw: 0, gz: 0 });
  return { shell: sum(shellFiles), demo: sum(demoFiles), files: [...demoFiles] };
}

function sitePlugin(): Plugin {
  return {
    name: 'ragdom-site',
    transformIndexHtml: {
      order: 'post',
      handler(html, ctx) {
        html = html.replace(/<!--WORDMARK:([a-z-]+)-->/g, (_, cls: string) => wordmarkSvg('ragdom', cls));
        html = html.replace(/<pre([^>]*)><code class="lang-(ts|sh)">([\s\S]*?)<\/code><\/pre>/g, (_, attrs: string, lang: string, body: string) =>
          `<pre${attrs}><code class="lang-${lang}">${highlight(unescapeHtml(body), lang)}</code></pre>`);
        if (ctx.bundle) {
          const m = measure(ctx.bundle);
          const mb = (m.demo.gz / 1e6).toFixed(1);
          html = html.replaceAll('__DEMO_MB__', mb);
          const kb = (n: number): string => `${(n / 1024).toFixed(1)} kB`;
          const shellHtml = Buffer.byteLength(html);
          this.info?.(`shell: ${kb(m.shell.raw)} (gzip ${kb(m.shell.gz)}) + html ${kb(shellHtml)}; demo: ${kb(m.demo.raw)} (gzip ${kb(m.demo.gz)}) in ${m.files.length} files`);
          console.log(`\n[site] landing shell JS+CSS: ${kb(m.shell.raw)} raw, ${kb(m.shell.gz)} gzip; index.html ${kb(shellHtml)}`);
          console.log(`[site] live demo (lazy): ${kb(m.demo.raw)} raw, ${kb(m.demo.gz)} gzip: ${m.files.join(', ')}`);
        } else {
          html = html.replaceAll('__DEMO_MB__', '~1');
        }
        return html;
      },
    },
  };
}

export default defineConfig({
  root: here,
  publicDir: resolve(here, 'public'),
  base: '/',
  plugins: [sitePlugin()],
  resolve: {
    alias: [{ find: /^jolt-physics$/, replacement: require.resolve('jolt-physics/wasm') }],
  },
  build: {
    outDir: resolve(here, 'dist'),
    emptyOutDir: true,
    target: 'es2022',
    assetsInlineLimit: 0,
    chunkSizeWarningLimit: 1500,
    modulePreload: { polyfill: false },
    reportCompressedSize: true,
  },
  preview: { port: 4174, strictPort: false },
});
