# Rubik's Cube Solver — make.fun entry

A from-scratch two-phase Rubik's cube solver, written for the make.fun
`rubiks-cube-solver-01-run-20261206` competition.

## Files

- `main.ts` — entry point (see "How it runs" below)
- `solver.mjs` — two-phase solver: full corner-permutation and U/D-edge-permutation
  coordinates, joint twist/flip pruning, six views, fixed node budgets
- `cube.mjs` — cube model and move tables
- `LICENSE`, `NOTICE` — license and attribution

## Results (local grading, practice set)

| Measure | This solver | House baseline |
| --- | --- | --- |
| Practice-set score | **716,323** | 585,405 |
| Practice set solved | 10 / 10 (passed) | — |
| Random scrambles solved | 200 / 200 | — |
| Runtime, 10 cubes | ~23 s (limit 60 s) | — |
| Solution lengths | 16–20 moves | 20–22 moves |

The score is about +22% over the house baseline.

Determinism: the solver uses fixed work budgets and never reads the clock,
so two runs over the same inputs produce byte-identical output (verified).

## How it runs

The competition runner executes:

```sh
node /bot/main.ts
```

- Input: for each instance id, `/input/<id>/cube.txt` holds a 54-character
  cube string in Kociemba facelet order (U, R, F, D, L, B). The input and
  output directories can be overridden with the `MAKEFUN_INPUT_DIR` and
  `MAKEFUN_OUTPUT_DIR` environment variables (defaults `/input` and `/output`).
- Output: `/output/<id>/solution.txt`, one line of moves in HTM notation
  (e.g. `R U R' F2`), at most 1024 bytes per solution.

Scoring per solved cube is `200 + 800 × min(1, par/moves)²`, where
`par = scramble length − 2`; an unsolved cube scores 0. The solver first
guarantees a solution of at most 22 moves, then spends its remaining fixed
node budget shortening it.
