import initJolt from 'jolt-physics';

export type JoltModule = Awaited<ReturnType<typeof initJolt>>;

let joltPromise: Promise<JoltModule> | null = null;

/** The WASM module is instantiated once per process and shared by all backends. */
export function loadJolt(): Promise<JoltModule> {
  joltPromise ??= initJolt();
  return joltPromise;
}
