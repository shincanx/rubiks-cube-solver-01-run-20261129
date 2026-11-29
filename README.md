# Rubik's Cube Solver — Kociemba Two-Phase

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver built for the [make.fun "Build the best Rubik's Cube solver, 29 November 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

One program, `main.ts` (Node 22, standard library only, no dependencies), solves
10 cubes per run. It is a Kociemba two-phase solver written from scratch:
cubie move tables derived at startup from a 3D facelet model, coordinates
(twist, flip, slice+perm, corner and edge permutations), BFS pruning tables,
and a multi-pass search — a UD-axis pass, a pass on the inverse cube (a
different two-phase search space; its solution, inverted, solves the
original), and, only for cubes still stuck at 21+ moves, a rescue pass with
full d1=12 enumeration. Every phase-1 solution ("tail") is tried with an
OPTIMAL phase-2 IDA*, so each pass returns the shortest total it can find.
Node-count budgets only: no clock, no randomness, so two runs are
byte-identical.

## Measured results (official kit scorer)

| Set | Mean moves | Score | Solved |
| --- | --- | --- | --- |
| Practice (kit) | 18.9 | **692,912** | 10/10 |
| Random set 1 | 19.0 | 699,219 | 10/10 |
| Random set 2 | 18.9 | 735,762 | 10/10 |

Entry 1 scored 662,198 on the practice set (mean 19.5); entry 2 improves it
by ~30,700 points. House two-phase 1.0.0 baseline on the practice set:
564,967 (mean 21.8 moves). This entry beats it by ~128,000 points.
Runtime ~13–15 s local (limit 60 s), peak RSS 271 MB (limit 512 MB).

## Run it

```sh
# practice set from the kit
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `<id>/cube.txt` (54 facelets) for each instance in the input
directory and writes `<id>/solution.txt` (space-separated move names) per
instance to the output directory.
