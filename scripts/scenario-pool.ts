/**
 * Parallel scenario execution on worker threads. Results are returned in plan order, so the
 * output is identical for any number of workers (each run has its own world and seed).
 */
import { availableParallelism } from 'node:os';
import { Worker } from 'node:worker_threads';
import type { RunReport, TaskMessage } from './scenario-worker.js';

export interface PoolTask {
  readonly scenario: string;
  readonly seed: number;
}

export interface PoolOptions {
  readonly jobs: number;
  readonly save: 'all' | 'failed' | 'none';
  readonly outDir: string;
  readonly diagEvery: number;
  readonly bail?: boolean;
  readonly onResult?: (report: RunReport, done: number, total: number) => void;
  /** Worker module (default ./scenario-worker.ts); it must speak the same TaskMessage / RunReport protocol. */
  readonly workerFile?: URL;
  /** Passed to every worker as worker_threads `workerData` (worker-specific options, e.g. the phase 3 push scale). */
  readonly workerData?: unknown;
}

export function defaultJobs(): number {
  return Math.max(1, Math.min(8, availableParallelism() - 1));
}

export async function runPool(tasks: readonly PoolTask[], options: PoolOptions): Promise<RunReport[]> {
  const results: (RunReport | undefined)[] = new Array(tasks.length).fill(undefined);
  const workerFile = options.workerFile ?? new URL('./scenario-worker.ts', import.meta.url);
  const n = Math.max(1, Math.min(options.jobs, tasks.length));
  let next = 0;
  let done = 0;
  let stop = false;
  const workers: Worker[] = [];
  await new Promise<void>((resolve, reject) => {
    const finishIfDone = (): void => {
      if (done >= tasks.length || (stop && workers.every((w) => (w as Worker & { busy?: boolean }).busy !== true))) resolve();
    };
    const dispatch = (w: Worker & { busy?: boolean }): void => {
      if (stop || next >= tasks.length) {
        w.busy = false;
        finishIfDone();
        return;
      }
      const id = next++;
      const t = tasks[id]!;
      w.busy = true;
      w.postMessage({ id, scenario: t.scenario, seed: t.seed, save: options.save, outDir: options.outDir, diagEvery: options.diagEvery } satisfies TaskMessage);
    };
    for (let i = 0; i < n; i++) {
      const w: Worker & { busy?: boolean } = new Worker(workerFile, options.workerData === undefined ? undefined : { workerData: options.workerData });
      workers.push(w);
      w.on('message', (m: 'ready' | RunReport) => {
        if (m === 'ready') {
          dispatch(w);
          return;
        }
        results[m.id] = m;
        done++;
        options.onResult?.(m, done, tasks.length);
        if (options.bail && !m.pass) stop = true;
        dispatch(w);
      });
      w.on('error', reject);
    }
  });
  await Promise.all(workers.map((w) => w.terminate()));
  return results.filter((r): r is RunReport => r !== undefined);
}
