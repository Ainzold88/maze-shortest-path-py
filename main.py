#!/usr/bin/env python3
"""Fastest Python maze shortest-path solver.

Input (make.fun): the only file in $MAKEFUN_INPUT_DIR (default /input),
holding one or more rectangular mazes separated by one empty line.  Each
maze is rows of '#', '.', 'S', 'E'.  One answer line per maze is written
to $MAKEFUN_OUTPUT_DIR/<id>.out (default /output): the number of moves
in a shortest 4-directional path from S to E, or -1 if unreachable.

Fallback: with no input file, mazes are read from stdin and answers are
printed.  The stdin parser also accepts an "R C" header before a maze,
a leading batch count T, and 'G' as the goal.

Algorithm: bidirectional BFS over a padded bytearray, always expanding
the smaller frontier.  The newline at each row end and a padded wall row
above/below act as walls, so neighbour checks need no bounds tests.
Meeting the other side's visited cells at depths da/db proves the
answer is da+db+1 whatever order the sides were expanded in: a shorter
path would have a cell visited by both sides, which the meeting check
would already have caught.

If the S frontier grows large and fast (open grid / random walls, not a
corridor or perfect maze), the search switches to a bitset BFS: the
whole grid is one Python int, one bit per cell (the newline bits are
walls, so shifts cannot wrap), and a whole BFS layer expands with a
few big-int shifts in C.  It continues from the current frontier set;
every frontier cell is at the same depth da, so da plus the bitset
distance from that set to E is the shortest path length.
"""

import os
import sys

_t = bytearray(256)
_t[35] = 1  # '#'
_t[10] = 1  # '\n'
WALL = bytes(_t)

_t = bytearray(b"1" * 256)
_t[35] = 48  # '#' -> '0'
_t[10] = 48  # '\n' -> '0'
BIT = bytes(_t)

_t = bytearray(b"0" * 256)
_t[1] = 49  # frontier mark -> '1'
FRONT = bytes(_t)
del _t


def _bit_finish(data, stride, frontier, depth, target):
    """Bitset BFS from a frontier set (data offsets) to target offset."""
    n = len(data)
    open_mask = int(data[::-1].translate(BIT), 2)
    if len(frontier) > 400:
        buf = bytearray(n)
        for p in frontier:
            buf[p] = 1
        f = int(bytes(buf)[::-1].translate(FRONT), 2)
    else:
        f = 0
        for p in frontier:
            f |= 1 << p
    unvisited = open_mask ^ f
    goal = 1 << target
    d = depth
    while f:
        d += 1
        f = ((f << 1) | (f >> 1) | (f << stride) | (f >> stride)) & unvisited
        if f & goal:
            return d
        unvisited ^= f
    return -1


def solve(data):
    """Shortest S->E moves for one maze (rows joined by '\\n'), or -1."""
    if not data.endswith(b"\n"):
        data += b"\n"
    n = len(data)
    stride = data.find(b"\n") + 1
    s = data.find(b"S")
    e = data.find(b"E")
    if e < 0:
        e = data.find(b"G")
    if s < 0 or e < 0:
        return -1
    cols = stride - 1
    rows = n // stride
    if rows == 1 or cols == 1:
        lo, hi = (s, e) if s < e else (e, s)
        if b"#" in data[lo:hi]:
            return -1
        return (hi - lo) // stride if cols == 1 else hi - lo
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    manh = abs(sr - er) + abs(sc - ec)
    if manh == 1:
        return 1
    if data.find(b"#") < 0:
        return manh

    g = bytearray(b"\x01" * stride)
    g += data.translate(WALL)
    g += b"\x01" * stride
    s += stride
    e += stride
    g[s] = 2
    g[e] = 3
    fa = [s]
    fb = [e]
    da = db = 0
    # Switch to bitset only for a frontier that is large for this grid,
    # still growing fast, and reached early: the signature of an open
    # area.  Corridors/perfect mazes keep a narrow, slow frontier and
    # stay on the bytearray search, which is far cheaper there.
    thr = n // 3000
    if thr < 32:
        thr = 32
    while fa and fb:
        if len(fa) <= len(fb):
            if (
                len(fa) > thr
                and da >= 8
                and da * 2 <= manh + 64
                and len(fa) * 5 > da * 2
            ):
                return _bit_finish(
                    data, stride, [p - stride for p in fa], da, e - stride
                )
            if len(fa) == 1 and da >= 32:
                # Corridor walk: a lone frontier cell deep into the maze
                # (perfect maze / serpentine) is followed step by step
                # without allocating a frontier list per level.  At most
                # 96 steps, then the sides rebalance.  Expansion order
                # does not affect the meeting answer (see module doc).
                p = fa[0]
                steps = 0
                while steps < 96:
                    da += 1
                    steps += 1
                    tot = da + db
                    nxtp = -1
                    branch = None
                    q = p - 1
                    v = g[q]
                    if not v:
                        nxtp = q
                    elif v == 3:
                        return tot
                    q = p + 1
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 3:
                        return tot
                    q = p - stride
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 3:
                        return tot
                    q = p + stride
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 3:
                        return tot
                    if branch is not None:
                        for q in branch:
                            g[q] = 2
                        fa = branch
                        break
                    if nxtp < 0:
                        fa = []
                        break
                    g[nxtp] = 2
                    p = nxtp
                else:
                    fa = [p]
                continue
            da += 1
            tot = da + db
            nxt = []
            ap = nxt.append
            for p in fa:
                q = p - 1
                v = g[q]
                if not v:
                    g[q] = 2
                    ap(q)
                elif v == 3:
                    return tot
                q = p + 1
                v = g[q]
                if not v:
                    g[q] = 2
                    ap(q)
                elif v == 3:
                    return tot
                q = p - stride
                v = g[q]
                if not v:
                    g[q] = 2
                    ap(q)
                elif v == 3:
                    return tot
                q = p + stride
                v = g[q]
                if not v:
                    g[q] = 2
                    ap(q)
                elif v == 3:
                    return tot
            fa = nxt
        else:
            if len(fb) == 1 and db >= 32:
                p = fb[0]
                steps = 0
                while steps < 96:
                    db += 1
                    steps += 1
                    tot = da + db
                    nxtp = -1
                    branch = None
                    q = p - 1
                    v = g[q]
                    if not v:
                        nxtp = q
                    elif v == 2:
                        return tot
                    q = p + 1
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 2:
                        return tot
                    q = p - stride
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 2:
                        return tot
                    q = p + stride
                    v = g[q]
                    if not v:
                        if nxtp < 0:
                            nxtp = q
                        elif branch is None:
                            branch = [nxtp, q]
                        else:
                            branch.append(q)
                    elif v == 2:
                        return tot
                    if branch is not None:
                        for q in branch:
                            g[q] = 3
                        fb = branch
                        break
                    if nxtp < 0:
                        fb = []
                        break
                    g[nxtp] = 3
                    p = nxtp
                else:
                    fb = [p]
                continue
            db += 1
            tot = da + db
            nxt = []
            ap = nxt.append
            for p in fb:
                q = p - 1
                v = g[q]
                if not v:
                    g[q] = 3
                    ap(q)
                elif v == 2:
                    return tot
                q = p + 1
                v = g[q]
                if not v:
                    g[q] = 3
                    ap(q)
                elif v == 2:
                    return tot
                q = p - stride
                v = g[q]
                if not v:
                    g[q] = 3
                    ap(q)
                elif v == 2:
                    return tot
                q = p + stride
                v = g[q]
                if not v:
                    g[q] = 3
                    ap(q)
                elif v == 2:
                    return tot
            fb = nxt
    return -1


def _parse_robust(data):
    """Parse header/batch forms: 'R C' + R rows, optional leading T."""
    lines = []
    for line in data.split(b"\n"):
        line = line.strip()
        if line:
            lines.append(line.replace(b" ", b"").replace(b"\t", b""))
    mazes = []
    i = 0
    total = len(lines)
    while i < total:
        line = lines[i]
        if 48 <= line[0] <= 57:  # digit: header or batch count
            parts = line.split()
            if len(parts) >= 2:
                r = int(parts[0])
                i += 1
                mazes.append(b"\n".join(lines[i : i + r]))
                i += r
            else:
                v = int(parts[0])
                if i + 1 < total and 48 <= lines[i + 1][0] <= 57:
                    i += 1  # batch count T before headered mazes
                elif v == total - i - 1 and sum(
                    row.count(b"S") for row in lines[i + 1 :]
                ) == 1:
                    i += 1  # R, width from the rows themselves
                    mazes.append(b"\n".join(lines[i : i + v]))
                    i += v
                else:
                    i += 1  # batch count T before bare grids
            continue
        # Bare grid: collect same-width rows until the next header, or
        # until a complete S..E grid is followed by a row holding S.
        width = len(line)
        grid = []
        seen_s = seen_e = False
        while i < total:
            row = lines[i]
            if 48 <= row[0] <= 57 or len(row) != width:
                break
            if grid and seen_s and seen_e and b"S" in row:
                break
            grid.append(row)
            seen_s = seen_s or b"S" in row
            seen_e = seen_e or b"E" in row or b"G" in row
            i += 1
        if grid:
            mazes.append(b"\n".join(grid))
    return mazes


def parse(data):
    """Split input bytes into maze byte strings."""
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    stripped = data.strip(b"\n")
    if not stripped:
        return []
    if 48 <= stripped[0] <= 57:
        return _parse_robust(stripped)
    mazes = []
    for block in stripped.split(b"\n\n"):
        block = block.strip(b"\n")
        if block:
            if 48 <= block[0] <= 57:
                mazes.extend(_parse_robust(block))
            else:
                mazes.append(block)
    return mazes


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    try:
        names = sorted(name for name in os.listdir(in_dir) if name.endswith(".in"))
    except OSError:
        names = []
    if not names:
        data = sys.stdin.buffer.read()
        if data.strip():
            answers = [str(solve(maze)) for maze in parse(data)]
            sys.stdout.write("\n".join(answers) + "\n")
        return
    os.makedirs(out_dir, exist_ok=True)
    for name in names:
        with open(os.path.join(in_dir, name), "rb") as fh:
            data = fh.read()
        answers = [str(solve(maze)) for maze in parse(data)]
        out_path = os.path.join(out_dir, name[:-3] + ".out")
        with open(out_path, "w") as fh:
            fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
