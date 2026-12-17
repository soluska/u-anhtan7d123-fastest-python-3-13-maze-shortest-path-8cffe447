"""Fastest Python maze shortest-path solver.

Reads the single .in file from /input (or $MAKEFUN_INPUT_DIR), solves every
maze in it, and writes one answer line per maze to the matching .out file in
/output (or $MAKEFUN_OUTPUT_DIR).  Pure stdlib, no network.

Approach
--------
Parsing/grid: a maze chunk is translated in C speed to cell codes
(open=0, wall=1; '#' and the row-separating '\\n' both become wall) and
wrapped with one wall row above and below.  With stride W = C+1 the newline
cells act as the left/right border, so neighbours are pure index arithmetic
(idx-1, idx+1, idx-W, idx+W) with no bounds or wrap-around checks, for any
R x C including 1xN and Nx1.  The grid is a list of ints (faster to index
and store than a bytearray in the inner loops).

Core search: bidirectional BFS expanding the smaller frontier one whole
level at a time.  Because both visited sets are complete distance balls
(radius da from S, db from E), the first contact with the other side's mark
proves the answer is exactly da+db+1, so no distance array is needed.
A frontier of a single cell is walked as a corridor without allocating a
new frontier list per step, which speeds up serpentine/perfect mazes.
Expanding the smaller frontier also exhausts a small enclosed pocket
quickly, giving -1 without scanning the whole maze.

Large low-wall-density mazes are instead solved with A* (Manhattan
heuristic, deeper-node tie-breaking), which explores far fewer cells than
any BFS on open or sparsely walled grids.  Two guards keep A* from ever
being a pessimisation: a short bidirectional pre-check (which resolves
small-pocket unreachable mazes first), and an expansion cap after which
the search falls back to plain bidirectional BFS.
"""

import heapq
import os
import sys

# '.' (46), 'S' (83), 'E' (69) -> 0 (open); everything else ('#', '\n') -> 1.
_TABLE = bytes(0 if i in (46, 83, 69) else 1 for i in range(256))


def _bidir(g, W, s, e, budget):
    """Bidirectional BFS on grid list g (0 open, 1 wall).  Marks S-side
    cells 2 and E-side cells 3.  Returns the shortest distance, -1 if
    unreachable, or None if `budget` visited cells is exceeded first
    (grid is left marked in that case)."""
    g[s] = 2
    g[e] = 3
    fa = [s]
    fb = [e]
    da = 0
    db = 0
    visited = 0
    while fa and fb:
        if len(fa) <= len(fb):
            if budget is not None:
                visited += len(fa)
                if visited > budget:
                    return None
            if len(fa) == 1:
                idx = fa[0]
                while True:
                    cnt = 0
                    cand = cand2 = cand3 = cand4 = -1
                    n = idx - 1
                    v = g[n]
                    if not v:
                        cnt = 1
                        cand = n
                    elif v == 3:
                        return da + db + 1
                    n = idx + 1
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 3:
                        return da + db + 1
                    n = idx - W
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 3:
                        return da + db + 1
                    n = idx + W
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 3:
                        return da + db + 1
                    if cnt == 0:
                        fa = []
                        break
                    if cnt == 1:
                        g[cand] = 2
                        da += 1
                        idx = cand
                        continue
                    if cnt == 2:
                        fa = [cand, cand2]
                    elif cnt == 3:
                        fa = [cand, cand2, cand3]
                    else:
                        fa = [cand, cand2, cand3, cand4]
                    for n in fa:
                        g[n] = 2
                    da += 1
                    break
                continue
            nxt = []
            ap = nxt.append
            for idx in fa:
                n = idx - 1
                v = g[n]
                if not v:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    return da + db + 1
                n = idx + 1
                v = g[n]
                if not v:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    return da + db + 1
                n = idx - W
                v = g[n]
                if not v:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    return da + db + 1
                n = idx + W
                v = g[n]
                if not v:
                    g[n] = 2
                    ap(n)
                elif v == 3:
                    return da + db + 1
            fa = nxt
            da += 1
        else:
            if budget is not None:
                visited += len(fb)
                if visited > budget:
                    return None
            if len(fb) == 1:
                idx = fb[0]
                while True:
                    cnt = 0
                    cand = cand2 = cand3 = cand4 = -1
                    n = idx - 1
                    v = g[n]
                    if not v:
                        cnt = 1
                        cand = n
                    elif v == 2:
                        return da + db + 1
                    n = idx + 1
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 2:
                        return da + db + 1
                    n = idx - W
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 2:
                        return da + db + 1
                    n = idx + W
                    v = g[n]
                    if not v:
                        cnt += 1
                        if cnt == 1:
                            cand = n
                        elif cnt == 2:
                            cand2 = n
                        elif cnt == 3:
                            cand3 = n
                        else:
                            cand4 = n
                    elif v == 2:
                        return da + db + 1
                    if cnt == 0:
                        fb = []
                        break
                    if cnt == 1:
                        g[cand] = 3
                        db += 1
                        idx = cand
                        continue
                    if cnt == 2:
                        fb = [cand, cand2]
                    elif cnt == 3:
                        fb = [cand, cand2, cand3]
                    else:
                        fb = [cand, cand2, cand3, cand4]
                    for n in fb:
                        g[n] = 3
                    db += 1
                    break
                continue
            nxt = []
            ap = nxt.append
            for idx in fb:
                n = idx - 1
                v = g[n]
                if not v:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    return da + db + 1
                n = idx + 1
                v = g[n]
                if not v:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    return da + db + 1
                n = idx - W
                v = g[n]
                if not v:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    return da + db + 1
                n = idx + W
                v = g[n]
                if not v:
                    g[n] = 3
                    ap(n)
                elif v == 2:
                    return da + db + 1
            fb = nxt
            db += 1
    return -1


def _astar(g, W, s, e, cap):
    """A* with Manhattan heuristic.  Cells != 1 are open (so a grid left
    marked 2/3 by the bidirectional pre-check can be reused).  Returns the
    shortest distance, -1 if unreachable, or None if `cap` expansions is
    exceeded."""
    er, ec = divmod(e, W)
    sr, sc = divmod(s, W)
    gscore = [-1] * len(g)
    gscore[s] = 0
    heap = [(abs(sr - er) + abs(sc - ec), 0, s)]
    push = heapq.heappush
    pop = heapq.heappop
    expansions = 0
    while heap:
        f, negg, idx = pop(heap)
        gv = -negg
        if gv != gscore[idx]:
            continue
        if idx == e:
            return gv
        expansions += 1
        if expansions > cap:
            return None
        ng = gv + 1
        h = f - gv
        r, c = divmod(idx, W)
        n = idx - 1
        if g[n] != 1:
            old = gscore[n]
            if old < 0 or ng < old:
                gscore[n] = ng
                push(heap, (ng + h - 1 if c > ec else ng + h + 1, -ng, n))
        n = idx + 1
        if g[n] != 1:
            old = gscore[n]
            if old < 0 or ng < old:
                gscore[n] = ng
                push(heap, (ng + h - 1 if c < ec else ng + h + 1, -ng, n))
        n = idx - W
        if g[n] != 1:
            old = gscore[n]
            if old < 0 or ng < old:
                gscore[n] = ng
                push(heap, (ng + h - 1 if r > er else ng + h + 1, -ng, n))
        n = idx + W
        if g[n] != 1:
            old = gscore[n]
            if old < 0 or ng < old:
                gscore[n] = ng
                push(heap, (ng + h - 1 if r < er else ng + h + 1, -ng, n))
    return -1


def _build(chunk, W):
    pad = b"\x01" * W
    return list(pad + chunk.translate(_TABLE) + pad)


def solve(chunk):
    """Solve one maze given as bytes of LF-joined rows (trailing LF ok)."""
    if chunk.endswith(b"\n"):
        chunk = chunk[:-1]
    nl = chunk.find(b"\n")
    C = len(chunk) if nl < 0 else nl
    W = C + 1
    spos = chunk.find(b"S")
    epos = chunk.find(b"E")
    s = W + spos
    e = W + epos
    g = _build(chunk, W)
    cells = ((len(chunk) + 1) // W) * C
    if cells >= 20000:
        walls = chunk.count(b"#")
        if walls * 25 < cells * 8:  # wall density below 32%
            # Bidirectional pre-check: resolves small mazes and enclosed
            # pockets; only a genuinely large search proceeds to A*.
            ans = _bidir(g, W, s, e, 2000)
            if ans is not None:
                return ans
            sr, sc = divmod(spos, W)
            er, ec = divmod(epos, W)
            manhattan = abs(sr - er) + abs(sc - ec)
            if walls * 100 < cells * 8:
                cap = manhattan * 10
            elif walls * 100 < cells * 18:
                cap = manhattan * 16
            else:
                cap = manhattan * 20
            if cap < 6000:
                cap = 6000
            elif cap > 36000:
                cap = 36000
            ans = _astar(g, W, s, e, cap)
            if ans is not None:
                return ans
            g = _build(chunk, W)  # fresh grid for the fallback search
    return _bidir(g, W, s, e, None)


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    if os.path.isdir(input_dir):
        names = sorted(os.listdir(input_dir))
        files = [n for n in names
                 if os.path.isfile(os.path.join(input_dir, n))]
        if not files:
            return
        name = next((n for n in files if n.endswith(".in")), files[0])
        with open(os.path.join(input_dir, name), "rb") as fh:
            data = fh.read()
        out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    else:
        data = sys.stdin.buffer.read()
        out_name = None
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n")
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n")
               if chunk.strip()]
    text = "\n".join(answers)
    if text:
        text += "\n"
    if out_name is None:
        sys.stdout.write(text)
    else:
        os.makedirs(output_dir, exist_ok=True)
        with open(os.path.join(output_dir, out_name), "w") as fh:
            fh.write(text)


if __name__ == "__main__":
    main()
