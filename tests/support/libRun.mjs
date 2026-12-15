// Child process of tests/lib-bundle.test.ts: load a built bundle, run the scene, print the result as JSON.
//   node tests/support/libRun.mjs <path to bundle>
import { pathToFileURL } from 'node:url';
import { runScene } from './libScenario.mjs';

const api = await import(pathToFileURL(process.argv[2]).href);
const result = await runScene(api);
process.stdout.write('RESULT ' + JSON.stringify({ ...result, exports: Object.keys(api).sort() }) + '\n');
