export function hashFloats(a: Float32Array): string;
export interface SceneResult { hash: string; steps: number; parts: number; bodies: number; pelvisY: number }
export function runScene(api: Record<string, unknown>, seed?: number): Promise<SceneResult>;
