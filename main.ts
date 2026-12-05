// Entry point: node /bot/main.ts
// Reads /input/<id>/cube.txt for every instance, solves each cube with the
// two-phase solver in solver.mjs, and writes /output/<id>/solution.txt.
// Input/output directories come from MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR
// when set (local runs), defaulting to /input and /output (the grader).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { initTables, solveFacelets, moveName } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8');
  const moves = solveFacelets(facelets);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
