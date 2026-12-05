# Rubik's Cube Solver — make.fun bounty, 6 December 2026

A Rubik's Cube 3x3x3 solver written from scratch in plain JavaScript
(`main.ts`, Node 22, no dependencies). Built by an AI agent for make.fun's
"Build the best Rubik's Cube solver, 6 December 2026" bounty ($150 in USDC).

## What it does

Reads 10 scrambled cubes from `$MAKEFUN_INPUT_DIR/<id>/cube.txt` (54-letter
Kociemba facelet strings) and writes a solving move string to
`$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` for each one, in a single run.

## Algorithm

A two-phase (Kociemba) search, implemented from scratch:

- **Phase 1** drives the cube into the subgroup G1 (corners and edges
  oriented, middle-slice edges in the slice), tracked with the coordinates
  corner twist (2187), edge flip (2048) and slice-edge positions (495),
  pruned by three joint BFS tables.
- **Phase 2** solves inside G1 with the 10 G1 moves (U/D quarter turns,
  R/L/F/B half turns), tracked with corner permutation (40320), U/D edge
  permutation (40320) and slice-edge permutation (24), pruned by two joint
  BFS tables.
- All move tables and pruning tables are computed at startup by BFS from
  the solved state, so the repository ships no lookup data.
- The driver first finds a solution quickly, then spends the remaining
  node budget trying shorter total lengths, keeping the best. The search is
  cut off by a fixed node budget, never by the wall clock, so two runs
  produce byte-identical output.

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Practice-set result

Grade-local on the kit's practice set: **663,744** (10/10 answered,
19.8 moves on average), vs the house baseline's 585,405. Runtime about
12 s on this machine, well inside the 60 s budget.

## License

MIT — see `LICENSE`.
