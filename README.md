# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/soluska/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/soluska/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads the single `.in` file in `/input` (mazes separated by one empty line),
and writes one shortest-path length per maze (4-directional moves from `S`
to `E`, or `-1` when unreachable) to the matching `.out` file in `/output`.
Pure Python 3.13 standard library, no network. `MAKEFUN_INPUT_DIR` /
`MAKEFUN_OUTPUT_DIR` environment variables override the directories.

## Approach

- **Grid encoding:** each maze is translated at C speed to cell codes
  (open `0`, wall `1`; the row-separating newlines also become wall) and
  wrapped with one wall row above and below. With stride `C+1` the newline
  cells act as the left/right border, so neighbours are pure index
  arithmetic with no bounds or wrap-around checks — for any size, including
  `1xN`, `Nx1`, and borderless mazes with `S`/`E` on the edge.
- **Bidirectional BFS:** expands the smaller frontier one whole level at a
  time. Since both visited sets are complete distance balls, the first
  contact with the other side proves the answer is `da + db + 1`, so no
  distance array is needed. Single-cell frontiers are walked as corridors
  without per-step list allocation (serpentine/perfect mazes), and the
  smaller-frontier rule exhausts a small enclosed pocket quickly for `-1`.
- **A\* for large sparse mazes:** on big low-wall-density grids A\* with a
  Manhattan heuristic and deeper-node tie-breaking explores far fewer cells
  than any BFS. A short bidirectional pre-check (resolves enclosed pockets
  first) and an expansion cap with fallback to bidirectional BFS keep A\*
  from ever being a pessimisation on unreachable or near-percolation mazes.

## Run

```sh
python3 -P -s main.py
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=esagh3na&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
