# maze-shortest-path-py

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Ainzold88/maze-shortest-path-py/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Ainzold88/maze-shortest-path-py/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Fastest Python 3.13 maze shortest-path solver. Reads a batch of grid mazes
(`#` wall, `.` open, `S` start, `E` exit, one empty line between mazes) from
`/input/<id>.in` and writes one answer per maze to `/output/<id>.out`: the
number of moves in a shortest 4-directional path from `S` to `E`, or `-1` if
unreachable. With no input file it reads stdin instead, also accepting an
`R C` header, a leading batch count, and `G` as the goal.

## Approach

Adaptive hybrid BFS, chosen per maze by the shape of the search frontier:

- **Bidirectional bytearray BFS** (default): the grid is one padded
  `bytearray`; the newline at each row end and padded wall rows above/below
  act as walls, so neighbour checks need no bounds tests. The smaller
  frontier always expands next, and a lone frontier cell deep in a corridor
  is walked step by step without allocating a frontier list per level.
  Meeting the other side's visited cells at depths `da`/`db` proves the
  answer is `da + db + 1` whatever order the sides expanded in.
- **Bitset BFS** (open areas): if the `S` frontier grows large and fast —
  the signature of an open grid or random walls, not a corridor — the search
  switches to one Python `int` for the whole grid, one bit per cell, and a
  whole BFS layer expands with a few big-int shifts in C. It continues from
  the current frontier set, so no probe work is wasted.
- Shortcuts: a wall-free grid answers with the Manhattan distance, and
  single-row/column mazes are answered by a scan.

## Results (local, Python 3.12)

- Public examples `ex1-brief`, `ex2-edges`, `p1-practice`: all answers match
  the reference; practice (6 mazes, ~276 KB) solves in ~25 ms (~60 ms wall
  including interpreter start).
- 719 fuzz mazes (random, perfect, looped, lattice, serpentine) match a
  brute-force BFS reference, no mismatches.
- Large synthetic grids: 400×400 random walls (25%) ~22 ms, 401×401 perfect
  maze (path 15,936) ~20 ms, 400×400 serpentine (path 40,296) ~46 ms,
  500×500 lattice ~45 ms.

## Run it

```sh
python3 main.py < sample.txt
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=0wy36rh6&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
