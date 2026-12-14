import v8 from 'node:v8';
const hs = (): { t: number; u: number } => { const s = v8.getHeapStatistics() as unknown as { total_allocated_bytes: number; used_heap_size: number }; return { t: s.total_allocated_bytes, u: s.used_heap_size }; };
const buf = new Float64Array(4); let x = 0;
const f = (a: number): number => { x += a; return x; };
for (let r = 0; r < 6; r++) { const a = hs(); for (let i = 0; i < 4000; i++) buf[0] = f(i * 0.5); const b = hs(); console.log('4000 boxed calls (expect ~64000): total_allocated', b.t - a.t, ' used_heap', b.u - a.u); }
