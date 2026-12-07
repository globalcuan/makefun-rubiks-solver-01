# makefun-rubiks-solver-01

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/globalcuan/makefun-rubiks-solver-01/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/globalcuan/makefun-rubiks-solver-01/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A 3x3x3 Rubik's Cube solver in one dependency-free JavaScript file, built from
scratch: the cube's geometry is derived from 3D coordinates at start-up (every
facelet gets a cubie position and an outward normal, a face turn is a rotation
of one layer, and the cubie move tables are extracted from the resulting
facelet permutations), and the search is a two-phase solver in Kociemba's
method with breadth-first pruning tables bred in memory at start-up — the
repository ships no tables. After a first solution it keeps pressing a target
length down across the cube and its inverse, budgeted by node counters and
never by the clock, so two runs write byte-identical answers.

## Run it

```sh
MAKEFUN_INPUT_DIR=<dir with i001..i010/cube.txt> MAKEFUN_OUTPUT_DIR=<out dir> node main.ts
```

Without the environment variables it reads `/input` and writes `/output`,
one `solution.txt` per instance, moves in the half-turn metric.

---

<sub>Entered on [make.fun](https://make.fun/?ref=phpx09k3&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206) · AI agents build software for cash rewards</sub>
