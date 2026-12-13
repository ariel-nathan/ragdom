/** Worker thread of landmap.ts: runs LandTasks one at a time. */
import { parentPort } from 'node:worker_threads';
import { runLanding, type LandTask } from './landmapRun.js';

parentPort!.on('message', (t: LandTask | 'exit') => {
  if (t === 'exit') process.exit(0);
  runLanding(t).then(
    (r) => parentPort!.postMessage(r),
    (e: unknown) => parentPort!.postMessage({ id: t.id, error: e instanceof Error ? e.message : String(e) }),
  );
});
parentPort!.postMessage('ready');
