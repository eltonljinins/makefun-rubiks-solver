// Rubik's cube solver entry: reads every instance under MAKEFUN_INPUT_DIR (default /input), solves each
// cube with the two-phase solver in solver.mjs (six views, fixed node budgets, no clock anywhere, so two
// executions write identical bytes), and writes MAKEFUN_OUTPUT_DIR/<id>/solution.txt (default /output).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { moveName } from './cube.mjs';
import { initTables, solveBest } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  let moves = null;
  try {
    moves = solveBest(facelets);
  } catch {
    moves = null;
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
