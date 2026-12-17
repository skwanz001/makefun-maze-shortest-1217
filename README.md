# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/skwanz001/makefun-maze-shortest-1217/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/skwanz001/makefun-maze-shortest-1217/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty
[u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447).

`main.py` (Python 3.13, standard library only) reads the mazes from
`/input/<id>.in` and writes one answer per maze to `/output/<id>.out`:
the number of moves in a shortest path from `S` to `E`, or `-1` when `E`
cannot be reached.

Approach: a hybrid solver. A small search out of `E` catches sealed
pockets; a monotone depth-first walk that only steps closer to `E` finds
Manhattan-length paths in open and lightly walled grids; a two-stack A*
handles sparse and looped mazes; and a bidirectional breadth-first search
(expanding the smaller frontier) covers perfect, serpentine, dense and
no-path mazes. The guided searches run under expansion budgets and fall
through to BFS, so correctness never depends on the heuristics.
