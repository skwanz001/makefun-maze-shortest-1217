# Maze shortest-path solver, tuned for the mix of maze shapes in this bounty.
#
# Strategy, in the order it is tried for a large maze:
#   1. A tiny search out of E. If E sits in a small sealed pocket the answer
#      is -1 at once, instead of flooding the whole grid from S first.
#   2. A monotone depth-first walk that only steps closer to E (Manhattan
#      distance drops by one each move). Any path it finds has length equal
#      to the Manhattan lower bound, so it is automatically optimal. Open
#      grids, light random walls, pillars and room grids usually have such
#      a path, and the walk finds it after touching only a sliver of cells.
#      Preferring the axis with more distance left keeps the walk aimed at
#      E instead of hugging one wall.
#   3. An A* search whose buckets are just two stacks: a step either keeps
#      f = g + h or raises it by two, so the current-f stack and the next-f
#      stack are all the queue that is needed. Popping the deepest cell of
#      the current f first makes it dive along an optimal corridor.
#   4. Bidirectional breadth-first search, always expanding the smaller
#      frontier one level at a time. This is the workhorse for perfect and
#      serpentine mazes, dense walls and no-path barriers, where the
#      guided searches above would wander.
# Steps 2 and 3 run under an expansion budget; if the budget runs out the
# maze falls through to the next method, so a bad guess costs a bounded
# amount of work and never affects correctness.
#
# Representation: the maze bytes are translated once so walls and row
# breaks become '#' (35) and every open cell becomes 0. A padded wall row
# above and below means neighbour offsets (+1, -1, +stride, -stride) can
# never wrap around an edge or leave the buffer, so the inner loops need
# no bounds checks at all. Visited marks are written into a bytearray copy
# of that translated grid (1 for one side, 2 for the other).

from os import environ, listdir

_TAB = bytes(35 if i in (35, 10) else 0 for i in range(256))


def _bidirectional(g, stride, s, e):
    # Level-by-level search from both ends over the translated grid.
    # The first time a step lands on a cell marked by the other side, the
    # two level counts sum to the shortest distance: the visited sets were
    # disjoint before this level, so no shorter path can exist.
    g[s] = 1
    g[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nf = []
            ap = nf.append
            for p in fa:
                q = p - 1
                v = g[q]
                if v == 0:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p + 1
                v = g[q]
                if v == 0:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p - stride
                v = g[q]
                if v == 0:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
                q = p + stride
                v = g[q]
                if v == 0:
                    g[q] = 1
                    ap(q)
                elif v == 2:
                    return da + db
            fa = nf
        else:
            db += 1
            nf = []
            ap = nf.append
            for p in fb:
                q = p - 1
                v = g[q]
                if v == 0:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p + 1
                v = g[q]
                if v == 0:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p - stride
                v = g[q]
                if v == 0:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
                q = p + stride
                v = g[q]
                if v == 0:
                    g[q] = 2
                    ap(q)
                elif v == 1:
                    return da + db
            fb = nf
    return -1


def solve(m):
    n = len(m)
    w = m.find(b"\n")
    if w < 0:
        w = n
    stride = w + 1
    s = m.find(83) + stride
    e = m.find(69) + stride
    base = b"#" * stride + m.translate(_TAB) + b"#" * (stride + 1)
    if n < 8000:
        return _bidirectional(bytearray(base), stride, s, e)
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    manh = abs(sr - er) + abs(sc - ec)

    # Step 1: is E sealed inside a small pocket?
    g = bytearray(base)
    g[s] = 83
    g[e] = 1
    frontier = [e]
    seen = 1
    while frontier:
        nf = []
        ap = nf.append
        hit = False
        for p in frontier:
            q = p - 1
            v = g[q]
            if v == 0:
                g[q] = 1
                ap(q)
            elif v == 83:
                hit = True
                break
            q = p + 1
            v = g[q]
            if v == 0:
                g[q] = 1
                ap(q)
            elif v == 83:
                hit = True
                break
            q = p - stride
            v = g[q]
            if v == 0:
                g[q] = 1
                ap(q)
            elif v == 83:
                hit = True
                break
            q = p + stride
            v = g[q]
            if v == 0:
                g[q] = 1
                ap(q)
            elif v == 83:
                hit = True
                break
        if hit:
            break
        seen += len(nf)
        if seen > 512:
            break
        frontier = nf
        if not frontier:
            return -1

    # Step 2: monotone walk toward E; success means the Manhattan bound.
    g = bytearray(base)
    g[s] = 1
    stack = [(s, sr, sc)]
    budget = 4096 + 24 * manh
    exp = 0
    abort = False
    while stack:
        p, r, c = stack.pop()
        exp += 1
        if exp > budget:
            abort = True
            break
        if p == e:
            return manh
        dr = er - r
        dc = ec - c
        if abs(dc) >= abs(dr):
            if dr > 0:
                q = p + stride
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r + 1, c))
            elif dr < 0:
                q = p - stride
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r - 1, c))
            if dc > 0:
                q = p + 1
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r, c + 1))
            elif dc < 0:
                q = p - 1
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r, c - 1))
        else:
            if dc > 0:
                q = p + 1
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r, c + 1))
            elif dc < 0:
                q = p - 1
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r, c - 1))
            if dr > 0:
                q = p + stride
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r + 1, c))
            elif dr < 0:
                q = p - stride
                if g[q] == 0:
                    g[q] = 1
                    stack.append((q, r - 1, c))

    if not abort:
        # Decide whether A* is worth trying from a sample of rows taken
        # from the middle of the maze (counting every wall in the whole
        # maze costs more than the sample and tells us little more).
        # A* shines when walls are sparse, and also in looped mazes whose
        # walls sit mostly on alternating rows; it loses to plain BFS in
        # dense or uniformly random walls, where paths twist a lot.
        idx = m.find(b"\n", n // 2)
        if idx >= 0:
            rows = m[idx + 1:].split(b"\n", 24)[:24]
        else:
            rows = [m]
        ev = sum(r.count(35) for r in rows[0::2])
        od = sum(r.count(35) for r in rows[1::2])
        cells = sum(len(r) for r in rows) or 1
        density = (ev + od) / cells
        use_astar = density < 0.30 or (
            density < 0.42 and max(ev, od) > 1.8 * min(ev, od) + 20
        )
        if use_astar:
            # Step 3: A* with two stacks, one per f value in play.
            g = bytearray(base)
            cur = [(s, sr, sc, 0)]
            nxt = []
            gscore = [999999] * len(g)
            gscore[s] = 0
            budget = 4096 + 16 * manh
            exp = 0
            abort = False
            while cur and not abort:
                while cur:
                    p, r, c, gg = cur.pop()
                    exp += 1
                    if exp > budget:
                        abort = True
                        break
                    if gg != gscore[p] or g[p] == 1:
                        continue
                    if p == e:
                        return gg
                    g[p] = 1
                    ng = gg + 1
                    if r < er:
                        voff = stride
                        vs = 1
                        dfv = 0
                    elif r > er:
                        voff = -stride
                        vs = -1
                        dfv = 0
                    else:
                        voff = stride
                        vs = 1
                        dfv = 2
                    if c < ec:
                        hoff = 1
                        hs = 1
                        dfh = 0
                    elif c > ec:
                        hoff = -1
                        hs = -1
                        dfh = 0
                    else:
                        hoff = 1
                        hs = 1
                        dfh = 2
                    q = p - voff
                    if g[q] == 0 and ng < gscore[q]:
                        gscore[q] = ng
                        nxt.append((q, r - vs, c, ng))
                    q = p - hoff
                    if g[q] == 0 and ng < gscore[q]:
                        gscore[q] = ng
                        nxt.append((q, r, c - hs, ng))
                    if abs(ec - c) >= abs(er - r):
                        q = p + voff
                        if g[q] == 0 and ng < gscore[q]:
                            gscore[q] = ng
                            (cur if dfv == 0 else nxt).append(
                                (q, r + vs, c, ng))
                        q = p + hoff
                        if g[q] == 0 and ng < gscore[q]:
                            gscore[q] = ng
                            (cur if dfh == 0 else nxt).append(
                                (q, r, c + hs, ng))
                    else:
                        q = p + hoff
                        if g[q] == 0 and ng < gscore[q]:
                            gscore[q] = ng
                            (cur if dfh == 0 else nxt).append(
                                (q, r, c + hs, ng))
                        q = p + voff
                        if g[q] == 0 and ng < gscore[q]:
                            gscore[q] = ng
                            (cur if dfv == 0 else nxt).append(
                                (q, r + vs, c, ng))
                if not abort:
                    cur, nxt = nxt, []
            if not abort:
                return -1

    # Step 4: bidirectional BFS handles everything else.
    return _bidirectional(bytearray(base), stride, s, e)


def main():
    # The grader mounts one test file in the input directory and expects
    # the answers in the output directory under the matching name. Local
    # grading hands the directories over through the environment instead.
    in_dir = environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = listdir(in_dir)[0]
    with open(in_dir + "/" + name, "rb") as f:
        data = f.read()
    answers = [str(solve(m)) for m in data.split(b"\n\n") if len(m) > 1]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(out_dir + "/" + out_name, "w") as f:
        f.write("\n".join(answers) + "\n")


main()
