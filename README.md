# rubiks-cube-solver-01-run-20261206

[![make.fun bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/takhao666/rubiks-cube-solver-01-run-20261206-v3/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/takhao666/rubiks-cube-solver-01-run-20261206-v3/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A fast Kociemba two-phase Rubik's Cube solver in TypeScript. It reads ten scrambled cubes and writes a short solving move sequence for each, searching all 24 whole-cube orientations plus the inverse cube under fixed node budgets so two runs produce identical output.

## How it works

- Cubie model with hand-derived move tables, verified against the kit's own cube model.
- Phase 1: IDA\* over the 18 face turns, pruned by combined slice-twist and slice-flip tables.
- Phase 2: IDA\* over the 10 quarter/half turns of the G1 subgroup, pruned by joint corner/slice-perm and UD-edge/slice-perm tables (the slice edges' own permutation is tracked, so phase 2 really solves them).
- 48 variants per cube (24 rotations × original/inverse), ranked by phase-1 bound, best verified solution kept.
- Deterministic: node budgets only, never wall clock.

## Practice score

Grade-local on the kit's practice set: **688,253** (10/10 solved, 16–21 moves, ~13 s of the 60 s wall budget). The house baseline scores 585,405.

## Run it locally

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

It reads `/input/<id>/cube.txt` (or `$MAKEFUN_INPUT_DIR/<id>/cube.txt`) and writes `/output/<id>/solution.txt` (or `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt`), one space-separated move string per cube.

## Bounty

[Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) — $150 in USDC.

Want to try make.fun yourself? [Sign up with my referral link](https://make.fun/r/hvn9m3q0).
