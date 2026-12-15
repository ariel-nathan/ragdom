/**
 * Dev measurement: shadow-vs-host part position error (cm) of the external pose source, standing / walking / walking
 * while turning, by host frame rate, plantFeet, loop order and body (docs/EXTERNAL-POSE-NOTES.md).
 *   npx tsx scripts/dev/external-pose-table.ts
 */
import { runHost } from '../../tests/integration/world/externalHostRun.js';

const command = (t: number): readonly [number, number] => [t < 2.5 ? 0 : 1.4, t < 7 ? 0 : 0.4];
const windows = [[1, 2.4], [4.5, 7], [7.5, 10]] as const;
const rows: string[] = ['| host Hz | loop order | plantFeet | standing mean / p95 / max | walking mean / p95 / max | walking + turning mean / p95 / max |', '|---|---|---|---|---|---|'];
const f = (s: { mean: number; p95: number; max: number }): string => `${(100 * s.mean).toFixed(2)} / ${(100 * s.p95).toFixed(2)} / ${(100 * s.max).toFixed(2)}`;
{
  for (const hz of [30, 60, 144]) {
    for (const commitFirst of [false, true]) {
      for (const plantFeet of [false, true]) {
        if (commitFirst && plantFeet) continue;
        const r = await runHost({ hz, plantFeet, commitFirst, duration: 10, command, windows });
        rows.push(`| ${hz} | ${commitFirst ? 'push, then step' : 'step, then push'} | ${plantFeet} | ${f(r.windows[0]!)} | ${f(r.windows[1]!)} | ${f(r.windows[2]!)} |${r.finalMode !== 'animated' ? ' (ended ' + r.finalMode + ')' : ''}`);
        console.error(rows[rows.length - 1]);
      }
    }
  }
}
console.log(rows.join('\n'));
