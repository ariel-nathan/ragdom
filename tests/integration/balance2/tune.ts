// dev helper: apply JSON tuning overrides from env B2TUNE to BALANCE_B_TUNING
import { BALANCE_B_TUNING } from '../../../src/behaviours/library/balance2/index.js';
const t = process.env.B2TUNE;
if (t) Object.assign(BALANCE_B_TUNING, JSON.parse(t));
