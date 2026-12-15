import { createReadStream, existsSync, statSync } from 'node:fs';
import { dirname, resolve, sep, extname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import type { Plugin } from 'vite';

const here = dirname(fileURLToPath(import.meta.url));
const repoRoot = resolve(here, '..');
const reportsDir = resolve(repoRoot, 'reports');

/** Dev only: serve <repo>/reports/** at /reports/** so `?replay=/reports/scenarios/x.rec` works. */
function serveReports(): Plugin {
  return {
    name: 'serve-reports',
    configureServer(server) {
      server.middlewares.use('/reports', (req, res, next) => {
        const rel = decodeURIComponent((req.url ?? '/').split('?')[0] ?? '/');
        const file = resolve(reportsDir, '.' + rel);
        if ((file !== reportsDir && !file.startsWith(reportsDir + sep)) || !existsSync(file) || !statSync(file).isFile()) {
          next();
          return;
        }
        const types: Record<string, string> = { '.json': 'application/json', '.html': 'text/html; charset=utf-8', '.svg': 'image/svg+xml' };
        res.setHeader('Content-Type', types[extname(file)] ?? 'application/octet-stream');
        createReadStream(file).pipe(res);
      });
    },
  };
}

// The viewer lives in sandbox/ but imports from ../src (contract + optional real sim),
// so the dev server must be allowed to serve files from the repo root.
export default defineConfig({
  plugins: [serveReports()],
  server: { fs: { allow: ['..'] } },
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 2000,
    // the playground and the examples (pages that use only the public Three.js binding)
    rollupOptions: {
      input: {
        main: resolve(here, 'index.html'),
        'three-basic': resolve(here, 'examples/three-basic.html'),
      },
    },
  },
});
