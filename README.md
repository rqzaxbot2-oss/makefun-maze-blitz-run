# 64-Maze Blitz — fastest exact maze solver in Python

[![make.fun · u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/rqzaxbot2-oss/makefun-maze-blitz-run/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/rqzaxbot2-oss/makefun-maze-blitz-run/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Exact shortest-path solver for the make.fun 64-Maze Blitz bounty: read a batch of grid mazes from
`/input/<id>.in`, write one line per maze to `/output/<id>.out` — the fewest 4-directional steps
from `S` to `E`, or `-1` when unreachable. Standard library only, deterministic, no network.

Method: the grid is padded with a one-cell wall border and flattened into a bytearray where 1 means
wall-or-visited, so neighbour checks need no boundary tests. Mazes whose wall fraction is at most
45% use level-synchronous bidirectional BFS expanding the smaller frontier (neighbours unrolled),
except very open mazes whose exit component is large, which use A* with the Manhattan heuristic;
denser corridor-like mazes use plain BFS over the same flat grid. The split comes from timing all
variants (deque, bidirectional, bitset, A*) on the public practice pack and on generated
serpentine, perfect-maze, pocket, dense-random and open cases: on the practice pack (40 mazes,
212k cells) the hybrid solves in about 11 ms locally, on pocket-unreachable mazes it is over 20x
faster than plain BFS, on open grids A* is about 5x faster than the previous bidirectional route,
and every variant agreed with the reference answers.

Run locally:

```sh
python main.py input.in output.out
```