/**
 * Tuning overrides for parameter sweeps. `--tune '{"key": value}'` (CLI) or env `PHASE2_TUNE` (JSON object) overrides entries of the active
 * balance implementation's internal tuning object (B: `BALANCE_B_TUNING`, A: `BALANCE_TUNING`) in every worker before a scenario's world is
 * set up, and restores the original values when the run has been judged. Unknown keys and values of another type are an error.
 */
import { BALANCE_TUNING } from '../../../behaviours/library/balance/controller.js';
import { BALANCE_B_TUNING } from '../../../behaviours/library/balance2/controller.js';
import { currentBalanceImpl, type BalanceImpl } from './balanceImpl.js';

export type TuneValue = number | boolean | string;
export type Tune = Readonly<Record<string, TuneValue>>;

export function tuningObject(impl: BalanceImpl = currentBalanceImpl()): Record<string, TuneValue> {
  return (impl === 'B' ? BALANCE_B_TUNING : BALANCE_TUNING) as unknown as Record<string, TuneValue>;
}

/** Parse a JSON object of overrides; throws on anything else. Empty / undefined -> no overrides. */
export function parseTune(text: string | undefined | null): Tune {
  if (!text || !text.trim()) return {};
  let v: unknown;
  try {
    v = JSON.parse(text);
  } catch (e) {
    throw new Error(`--tune / PHASE2_TUNE is not valid JSON: ${(e as Error).message}`);
  }
  if (!v || typeof v !== 'object' || Array.isArray(v)) throw new Error('--tune / PHASE2_TUNE must be a JSON object');
  return v as Tune;
}

/** Throw when a key is not in the tuning object of `impl` or the value type differs from the default's. */
export function validateTune(tune: Tune, impl: BalanceImpl = currentBalanceImpl()): void {
  const obj = tuningObject(impl);
  for (const [k, val] of Object.entries(tune)) {
    if (!(k in obj)) throw new Error(`unknown tuning key "${k}" for balance ${impl} (known: ${Object.keys(obj).join(', ')})`);
    if (typeof val !== typeof obj[k]) throw new Error(`tuning key "${k}" is a ${typeof obj[k]}, got ${typeof val}`);
  }
}

/** The overrides requested through env PHASE2_TUNE (inherited by the worker threads). */
export function envTune(): Tune {
  const env = (globalThis as { process?: { env?: Record<string, string | undefined> } }).process?.env;
  return parseTune(env?.PHASE2_TUNE);
}

/** Apply `tune` to the active implementation's tuning object; returns the function that restores the previous values. */
export function applyTune(tune: Tune, impl: BalanceImpl = currentBalanceImpl()): () => void {
  validateTune(tune, impl);
  const obj = tuningObject(impl);
  const saved = Object.fromEntries(Object.keys(tune).map((k) => [k, obj[k]!]));
  Object.assign(obj, tune);
  return () => {
    Object.assign(obj, saved);
  };
}
