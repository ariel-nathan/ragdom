import { runReachTable } from '../../integration/behaviours/reachTable.js';
const posture = (process.argv[2] ?? 'standing') as never;
const sites = process.argv[3] ? process.argv[3].split(',') : undefined;
const rows = await runReachTable({ postures: [posture], sites, seconds: Number(process.argv[4] ?? 4), params: process.env.LEGS ? { legs: true } : {} });
for (const r of rows) console.log(`${r.site.padEnd(14)} ${r.hand.padEnd(5)} ${r.posture.padEnd(8)} dist ${(100 * r.dist).toFixed(1).padStart(5)} palm ${(100 * r.palm).toFixed(1).padStart(5)} ${r.contact ? 'C' : '-'} t ${Number.isNaN(r.time) ? '  -  ' : r.time.toFixed(2)} lim ${r.maxLimitViolationDeg.toFixed(1)} ${r.events.join(' ')} ${r.assist ? JSON.stringify(r.assist) : ''}`);
const ok = rows.filter((r) => r.dist < 0.02 && r.contact).length;
console.log(`ok ${ok}/${rows.length}`);
