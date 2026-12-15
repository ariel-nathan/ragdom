/** Summarise a playground recording's events. Usage: tsx scripts/dev/recdump.ts <file.rec> */
import { readFileSync } from 'node:fs';
import { decodeRecording } from '../../src/harness/serialize.js';
const buf = readFileSync(process.argv[2]!);
const rec = decodeRecording(new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength)) as unknown as { steps: number; events: { step: number; type: string; source: string; data?: Record<string, unknown> }[]; meta?: unknown };
const count = new Map<string, number>();
for (const e of rec.events) count.set(e.type, (count.get(e.type) ?? 0) + 1);
console.log('steps', rec.steps, 'events', rec.events.length, JSON.stringify(rec.meta ?? {}).slice(0, 300));
console.log([...count].sort((a, b) => b[1] - a[1]).map(([k, v]) => `${k}:${v}`).join('  '));
const shots = rec.events.filter((e) => e.type === 'shot' || e.type === 'hit');
console.log('shots/hits', shots.length, 'first', shots[0]?.step, 'last', shots[shots.length - 1]?.step, JSON.stringify(shots[0]), JSON.stringify(rec.events.find((e) => e.type === 'hit')));
const tr = (rec as unknown as { tracks?: Record<string, ArrayLike<number>> | { name: string; values: ArrayLike<number> }[] }).tracks;
if (tr) for (const [k, v] of Array.isArray(tr) ? tr.map((t) => [t.name, t.values] as const) : Object.entries(tr)) {
  const a = Array.from(v as ArrayLike<number>); if (!a.length || typeof a[0] !== 'number') { console.log('track', k, typeof v); continue; }
  const seg = (lo: number, hi: number): string => { const s = a.slice(lo, hi); return s.length ? `mean ${(s.reduce((x, y) => x + y, 0) / s.length).toFixed(3)} max ${Math.max(...s).toFixed(3)}` : '-'; };
  console.log('track', k, 'n', a.length, '| 0-70:', seg(0, 70), '| 71-130:', seg(71, 130), '| 130-250:', seg(130, 250), '| 250-end:', seg(250, a.length));
}
