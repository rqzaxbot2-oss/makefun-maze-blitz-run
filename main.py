"""64-Maze Blitz solver: exact shortest path (fewest 4-directional steps) per maze.

Reads each case file from /input/<id>.in and writes /output/<id>.out with one
answer line per maze (distance, or -1 when unreachable). With two path
arguments it reads/writes those files instead; with neither it falls back to
stdin/stdout. Standard library only, deterministic.

Method: the grid is padded with a one-cell wall border and flattened into a
bytearray where 1 means wall-or-visited, so neighbour checks need no boundary
tests. Mazes whose wall fraction is at most 45% use bidirectional BFS
(level-synchronous, expanding the smaller frontier, neighbours unrolled),
except very open mazes whose exit component is large, which use A* with the
Manhattan heuristic; denser corridor-like mazes use plain BFS. The split was
timed on the public practice pack and on generated serpentine, perfect,
pocket, open and dense cases: A* wins on open grids by large margins,
bidirectional wins on random and pocket mazes, plain BFS wins on one-cell
corridors where both frontiers walk the same path.
"""

import os
import sys
from heapq import heappop, heappush

TRANS = bytes(1 if i == 35 else 0 for i in range(256))  # '#' -> 1 (blocked), else 0


def build_padded(rows, R, C):
    W = C + 2
    grid = bytearray(b"\x01" * (W * (R + 2)))
    s = e = -1
    for r in range(R):
        row = rows[r]
        base = (r + 1) * W + 1
        grid[base:base + C] = row.translate(TRANS)
        if s < 0:
            cs = row.find(b"S")
            if cs >= 0:
                s = base + cs
        if e < 0:
            ce = row.find(b"E")
            if ce >= 0:
                e = base + ce
    return grid, W, s, e


def solve_deque(grid, W, s, e):
    seen = grid
    q = [s]
    seen[s] = 1
    head = 0
    d = 0
    app = q.append
    while head < len(q):
        level_end = len(q)
        while head < level_end:
            i = q[head]
            head += 1
            if i == e:
                return d
            j = i - 1
            if not seen[j]:
                seen[j] = 1
                app(j)
            j = i + 1
            if not seen[j]:
                seen[j] = 1
                app(j)
            j = i - W
            if not seen[j]:
                seen[j] = 1
                app(j)
            j = i + W
            if not seen[j]:
                seen[j] = 1
                app(j)
        d += 1
    return -1


def solve_bidir(grid, W, s, e):
    n = len(grid)
    dist_a = [-1] * n
    dist_b = [-1] * n
    dist_a[s] = 0
    dist_b[e] = 0
    front_a = [s]
    front_b = [e]
    d_a = 0
    d_b = 0
    best = -1
    while front_a and front_b:
        if best >= 0 and d_a + d_b >= best:
            break
        if len(front_a) <= len(front_b):
            nd = d_a + 1
            nxt = []
            app = nxt.append
            for i in front_a:
                for j in (i - 1, i + 1, i - W, i + W):
                    if dist_a[j] >= 0:
                        continue
                    db = dist_b[j]
                    if db >= 0:
                        cand = nd + db
                        if best < 0 or cand < best:
                            best = cand
                        continue
                    if grid[j] == 1:
                        continue
                    dist_a[j] = nd
                    app(j)
            front_a = nxt
            d_a = nd
        else:
            nd = d_b + 1
            nxt = []
            app = nxt.append
            for i in front_b:
                for j in (i - 1, i + 1, i - W, i + W):
                    if dist_b[j] >= 0:
                        continue
                    da = dist_a[j]
                    if da >= 0:
                        cand = nd + da
                        if best < 0 or cand < best:
                            best = cand
                        continue
                    if grid[j] == 1:
                        continue
                    dist_b[j] = nd
                    app(j)
            front_b = nxt
            d_b = nd
    return best


def solve_bidir_fast(grid, W, s, e):
    n = len(grid)
    dist_a = [-1] * n
    dist_b = [-1] * n
    dist_a[s] = 0
    dist_b[e] = 0
    front_a = [s]
    front_b = [e]
    d_a = 0
    d_b = 0
    best = -1
    while front_a and front_b:
        if best >= 0 and d_a + d_b >= best:
            break
        if len(front_a) <= len(front_b):
            nd = d_a + 1
            nxt = []
            app = nxt.append
            for i in front_a:
                j = i - 1
                if dist_a[j] < 0:
                    db = dist_b[j]
                    if db >= 0:
                        cand = nd + db
                        if best < 0 or cand < best:
                            best = cand
                    elif grid[j] != 1:
                        dist_a[j] = nd
                        app(j)
                j = i + 1
                if dist_a[j] < 0:
                    db = dist_b[j]
                    if db >= 0:
                        cand = nd + db
                        if best < 0 or cand < best:
                            best = cand
                    elif grid[j] != 1:
                        dist_a[j] = nd
                        app(j)
                j = i - W
                if dist_a[j] < 0:
                    db = dist_b[j]
                    if db >= 0:
                        cand = nd + db
                        if best < 0 or cand < best:
                            best = cand
                    elif grid[j] != 1:
                        dist_a[j] = nd
                        app(j)
                j = i + W
                if dist_a[j] < 0:
                    db = dist_b[j]
                    if db >= 0:
                        cand = nd + db
                        if best < 0 or cand < best:
                            best = cand
                    elif grid[j] != 1:
                        dist_a[j] = nd
                        app(j)
            front_a = nxt
            d_a = nd
        else:
            nd = d_b + 1
            nxt = []
            app = nxt.append
            for i in front_b:
                j = i - 1
                if dist_b[j] < 0:
                    da = dist_a[j]
                    if da >= 0:
                        cand = nd + da
                        if best < 0 or cand < best: best = cand
                    elif grid[j] != 1:
                        dist_b[j] = nd
                        app(j)
                j = i + 1
                if dist_b[j] < 0:
                    da = dist_a[j]
                    if da >= 0:
                        cand = nd + da
                        if best < 0 or cand < best: best = cand
                    elif grid[j] != 1:
                        dist_b[j] = nd
                        app(j)
                j = i - W
                if dist_b[j] < 0:
                    da = dist_a[j]
                    if da >= 0:
                        cand = nd + da
                        if best < 0 or cand < best: best = cand
                    elif grid[j] != 1:
                        dist_b[j] = nd
                        app(j)
                j = i + W
                if dist_b[j] < 0:
                    da = dist_a[j]
                    if da >= 0:
                        cand = nd + da
                        if best < 0 or cand < best: best = cand
                    elif grid[j] != 1:
                        dist_b[j] = nd
                        app(j)
            front_b = nxt
            d_b = nd
    return best


def e_component_small(grid, W, e, cap=700):
    # Whether e's open component holds fewer than cap cells (a sealed pocket):
    # a capped flood from e on a copy of the grid, answered by exhaustion.
    seen = bytearray(grid)
    q = [e]
    seen[e] = 1
    head = 0
    count = 1
    while head < len(q):
        i = q[head]
        head += 1
        for j in (i - 1, i + 1, i - W, i + W):
            if not seen[j]:
                seen[j] = 1
                q.append(j)
                count += 1
                if count >= cap:
                    return False
    return True


def solve_astar(grid, W, s, e):
    # A* with the Manhattan heuristic (consistent on a grid, so the first pop
    # of e is optimal). Wins on very open mazes where the heuristic guides the
    # search almost straight to e; routed only when e's component is large.
    ex = (e % W) - 1
    ey = (e // W) - 1
    sx = (s % W) - 1
    sy = (s // W) - 1
    dist = [-1] * len(grid)
    dist[s] = 0
    heap = [(abs(sx - ex) + abs(sy - ey), 0, s, sx, sy)]
    while heap:
        _f, neg_g, u, x, y = heappop(heap)
        g = -neg_g
        if u == e:
            return g
        if dist[u] != g:
            continue
        ng = g + 1
        v = u - 1
        if grid[v] != 1:
            dv = dist[v]
            if dv < 0 or ng < dv:
                dist[v] = ng
                heappush(heap, (ng + abs(x - 1 - ex) + abs(y - ey), -ng, v, x - 1, y))
        v = u + 1
        if grid[v] != 1:
            dv = dist[v]
            if dv < 0 or ng < dv:
                dist[v] = ng
                heappush(heap, (ng + abs(x + 1 - ex) + abs(y - ey), -ng, v, x + 1, y))
        v = u - W
        if grid[v] != 1:
            dv = dist[v]
            if dv < 0 or ng < dv:
                dist[v] = ng
                heappush(heap, (ng + abs(x - ex) + abs(y - 1 - ey), -ng, v, x, y - 1))
        v = u + W
        if grid[v] != 1:
            dv = dist[v]
            if dv < 0 or ng < dv:
                dist[v] = ng
                heappush(heap, (ng + abs(x - ex) + abs(y + 1 - ey), -ng, v, x, y + 1))
    return -1


def solve_one(R, C, rows):
    grid, W, s, e = build_padded(rows, R, C)
    if s < 0 or e < 0:
        return -1
    walls100 = grid.count(1) * 100
    if walls100 <= 45 * len(grid):
        if walls100 <= 20 * len(grid) and not e_component_small(grid, W, e):
            return solve_astar(grid, W, s, e)
        return solve_bidir_fast(grid, W, s, e)
    return solve_deque(grid, W, s, e)


def solve_bytes(data):
    tok = data.split()
    if not tok:
        return b""
    t = int(tok[0])
    pos = 1
    out = []
    for _ in range(t):
        R = int(tok[pos])
        C = int(tok[pos + 1])
        pos += 2
        rows = tok[pos:pos + R]
        pos += R
        out.append(str(solve_one(R, C, rows)))
    return ("\n".join(out) + "\n").encode()


def main(argv):
    if len(argv) >= 3:
        with open(argv[1], "rb") as f:
            data = f.read()
        with open(argv[2], "wb") as f:
            f.write(solve_bytes(data))
        return 0
    in_dir = None
    out_dir = "/output"
    for env_in, env_out in (("MAKEFUN_INPUT_DIR", "MAKEFUN_OUTPUT_DIR"), ("INPUT_DIR", "OUTPUT_DIR")):
        ei = os.environ.get(env_in)
        if ei and os.path.isdir(ei):
            in_dir = ei
            out_dir = os.environ.get(env_out) or out_dir
            break
    if in_dir is None and os.path.isdir("/input"):
        in_dir = "/input"
    if in_dir is None and os.path.isdir("input"):
        in_dir, out_dir = "input", "output"
    if in_dir is not None:
        names = sorted(n for n in os.listdir(in_dir) if n.endswith(".in"))
        if names:
            os.makedirs(out_dir, exist_ok=True)
            for name in names:
                with open(os.path.join(in_dir, name), "rb") as f:
                    data = f.read()
                out_name = name[:-3] + ".out"
                with open(os.path.join(out_dir, out_name), "wb") as f:
                    f.write(solve_bytes(data))
            return 0
    sys.stdout.buffer.write(solve_bytes(sys.stdin.buffer.read()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))