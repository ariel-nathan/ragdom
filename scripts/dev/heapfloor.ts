import v8 from 'node:v8';
const heap = (): number => (v8.getHeapStatistics() as unknown as { total_allocated_bytes: number }).total_allocated_bytes;
const buf = new Float64Array(4); let x = 0;
const f = (a: number): number => { x += a; return x; };
for (let r = 0; r < 5; r++) { const a = heap(); for (let i = 0; i < 4000; i++) buf[0] = f(i * 0.5); console.log('floor loop of 4000', heap() - a); }
const a = heap(); const b = heap(); console.log('two heap calls', b - a);
