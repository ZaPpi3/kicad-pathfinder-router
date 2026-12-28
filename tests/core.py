"""Small boards for the router program alone, with every clearance worked out again from its output. Needs only Python."""
import math, random, subprocess, sys, tempfile
from pathlib import Path
root = Path(__file__).resolve().parent.parent
exe = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else next(p for p in sorted((root / "plugins" / "bin").glob("*")) if {"win32": "windows", "darwin": "macos"}.get(sys.platform, "linux") in p.name)
WIDTH, CLEAR, VIA, DRILL = 0.2, 0.2, 0.6, 0.3


def seg_gap(a, b, c, d):
    def pt(p, q, r):
        l = (r[0] - q[0]) ** 2 + (r[1] - q[1]) ** 2
        t = max(0, min(1, ((p[0] - q[0]) * (r[0] - q[0]) + (p[1] - q[1]) * (r[1] - q[1])) / l)) if l else 0
        return math.hypot(q[0] + t * (r[0] - q[0]) - p[0], q[1] + t * (r[1] - q[1]) - p[1])
    side = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
        return 0
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def board(seed, nets, size=30):
    rnd, spots, pads = random.Random(seed), [], []
    while len(spots) < 2 * nets:
        p = (rnd.uniform(1.5, size - 1.5), rnd.uniform(1.5, size - 1.5))
        if all(math.dist(p, q) > 1.8 for q in spots):
            spots.append(p)
    for i, (x, y) in enumerate(spots):
        pads.append((i // 2 + 1, rnd.choice((1, 2, 3)), x, y))
    n = int(size / 0.1) + 3
    lines = [f"BOARD -0.1 -0.1 {n} {n} 0.1 2 0.3 0.25 25 0", "LAYER 0 1", "LAYER 1 1", f"CLASS {WIDTH} {CLEAR} {VIA} {DRILL} -1", f"OUTLINE 4 0 0 {size} 0 {size} {size} 0 {size}"]
    lines += [f"NET {i + 1} 0 0 N{i + 1}" for i in range(nets)]
    lines += [f"PAD {net} {m} {CLEAR} 4 {x - .3:.4f} {y - .3:.4f} {x + .3:.4f} {y - .3:.4f} {x + .3:.4f} {y + .3:.4f} {x - .3:.4f} {y + .3:.4f}" for net, m, x, y in pads]
    return lines, pads


def check(seed, nets, ground=0):
    lines, pads = board(seed, nets + ground)
    if ground:                                  # the last pads all belong to a wide net with a zone on both layers
        g, size = nets + 1, 30
        pads = [(min(n, g), m, x, y) for n, m, x, y in pads]
        lines = [l for l in lines if not l.startswith("NET ") or int(l.split()[1]) < g]
        lines = [" ".join([l.split()[0], str(min(int(l.split()[1]), g))] + l.split()[2:]) if l.startswith("PAD ") else l for l in lines]
        k = next(i for i, l in enumerate(lines) if l.startswith("CLASS")) + 1
        lines.insert(k, f"CLASS 0.45 {CLEAR} {VIA} {DRILL} 0")
        lines += [f"NET {g} 1 0 GND", f"POUR {g} 3 0.1 4 0 0 {size} 0 {size} {size} 0 {size}"]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "20"], check=True, stdout=subprocess.DEVNULL)
        out = [l.split() for l in b.read_text().splitlines()]
    copper = [(int(f[1]), 1 << int(f[2]), (float(f[3]), float(f[4])), (float(f[5]), float(f[6])), float(f[7]) / 2) for f in out if f[0] == "SEG"]
    copper += [(int(f[1]), 3, (float(f[2]), float(f[3])), (float(f[2]), float(f[3])), float(f[4]) / 2) for f in out if f[0] == "VIA"]
    bad = 0
    for i, p in enumerate(copper):
        for q in copper[:i]:
            if p[0] != q[0] and p[1] & q[1] and seg_gap(p[2], p[3], q[2], q[3]) - p[4] - q[4] < CLEAR - 1e-3:
                bad += 1
        for net, m, x, y in pads:
            if net != p[0] and m & p[1]:
                c = [(x - .3, y - .3), (x + .3, y - .3), (x + .3, y + .3), (x - .3, y + .3)]
                bad += min(seg_gap(p[2], p[3], c[k], c[k - 1]) for k in range(4)) - p[4] < CLEAR - 1e-3
    # every net's pads joined, by flood through touching copper
    open_ = 0
    for net in range(1, nets + 1):
        mine = [p for p in copper if p[0] == net]
        ends = [(m, x, y) for n, m, x, y in pads if n == net]
        on = lambda e, p: e[0] & p[1] and any(abs(q[0] - e[1]) < 0.301 and abs(q[1] - e[2]) < 0.301 for q in p[2:4])
        seen = {k for k, p in enumerate(mine) if on(ends[0], p)}
        todo = list(seen)
        while todo:
            u = mine[todo.pop()]
            for k, v in enumerate(mine):
                if k not in seen and u[1] & v[1] and seg_gap(u[2], u[3], v[2], v[3]) < 0.001:
                    seen.add(k); todo.append(k)
        open_ += not any(on(ends[1], mine[k]) for k in seen)
    print(f"seed {seed}: {nets} nets{f' and a poured one with {2 * ground} pads' if ground else ''}, {open_} open, {bad} too close, {sum(f[0] == 'VIA' for f in out)} vias")
    return bad == 0 and open_ == 0


def wide(seed, nets):
    """A pair with tracks wider than its vias, made to change layer among other nets: those keep clear of the ends of its tracks too."""
    size, w, clear, box = 30, 0.8, 0.3, lambda x, y: f"4 {x - .3:.4f} {y - .3:.4f} {x + .3:.4f} {y - .3:.4f} {x + .3:.4f} {y + .3:.4f} {x - .3:.4f} {y + .3:.4f}"
    lines, pads = board(seed, nets)
    pads = [q for q in pads if abs(q[3] - 15) > 3 and not 12 < q[2] < 18]
    pads = [q for q in pads if sum(o[0] == q[0] for o in pads) == 2]
    lines = [f"CLASS {WIDTH} {clear} {VIA} {DRILL} -1" if l.startswith("CLASS") else l for l in lines if not l.startswith("PAD ")] + [f"NET {nets + k} 0 0 D{k}" for k in (1, 2)] + [f"KEEP 1 1 1 4 13 0 17 0 17 {size} 13 {size}", f"PAIR {nets + 1} {nets + 2} {w} 0.15"]
    pads += [(nets + k, 1, x, 14 + k * 0.95 - 0.425) for k in (1, 2) for x in (2, 28)]
    lines += [f"PAD {net} {m} {clear} {box(x, y)}" for net, m, x, y in pads]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "20"], check=True, stdout=subprocess.DEVNULL)
        out = [l.split() for l in b.read_text().splitlines()]
    copper = [(int(f[1]), 1 << int(f[2]), (float(f[3]), float(f[4])), (float(f[5]), float(f[6])), float(f[7]) / 2) for f in out if f[0] in ("SEG", "PSEG")]
    copper += [(int(f[1]), 3, (float(f[2]), float(f[3])), (float(f[2]), float(f[3])), float(f[4]) / 2) for f in out if f[0] in ("VIA", "PVIA")]
    bad = sum(p[0] != q[0] and min(p[0], q[0]) <= nets and p[1] & q[1] and seg_gap(p[2], p[3], q[2], q[3]) - p[4] - q[4] < clear - 1e-3 for i, p in enumerate(copper) for q in copper[:i])
    laid = sum(f[0] == "PVIA" for f in out)
    print(f"seed {seed}: a wide pair with {laid} vias among {nets} nets, {bad} too close")
    return not bad


def halfway():
    """Two vias level with the middle of a grid step: far enough from the points of the grid, 0.001 too near to the track between them."""
    posts = [(5 - 0.599, 5.05), (5 + 0.599, 5.05)]
    lines = ["BOARD -0.1 -0.1 103 103 0.1 1 0.3 0.25 25 0", "LAYER 0 1", f"CLASS {WIDTH} {CLEAR} {VIA} {DRILL} -1", "NET 1 0 0 A", "OUTLINE 4 0 0 10 0 10 10 0 10"]
    lines += [f"PAD 1 1 {CLEAR} 4 4.7 {y - .3} 5.3 {y - .3} 5.3 {y + .3} 4.7 {y + .3}" for y in (3, 7)] + [f"VIA 2 1 {CLEAR} {x} {y} {VIA}" for x, y in posts]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "5"], check=True, stdout=subprocess.DEVNULL)
        out = [list(map(float, l.split()[3:])) for l in b.read_text().splitlines() if l.startswith("SEG")]
    least = min((seg_gap((x, y), (X, Y), q, q) - w / 2 - VIA / 2 for x, y, X, Y, w in out for q in posts), default=0)
    print(f"vias halfway between grid points: {least:.4f} from the track, {CLEAR} asked")
    return least > CLEAR - 0.0005


def dear():
    """A way that costs a lot, whichever is taken: it must still be the shortest."""
    lines = ["BOARD -0.1 -0.1 403 403 0.1 2 0.3 0.25 25 0", "LAYER 0 1", "LAYER 1 1", f"CLASS {WIDTH} {CLEAR} {VIA} {DRILL} -1", "NET 1 0 0 A", "OUTLINE 4 0 0 40 0 40 40 0 40",
             "SOFT 3 2000 0 4 5 0 35 0 35 40 5 40"] + [f"PAD 1 1 {CLEAR} 4 {x - .3} 19.7 {x + .3} 19.7 {x + .3} 20.3 {x - .3} 20.3" for x in (3, 37)]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "5"], check=True, stdout=subprocess.DEVNULL)
        out = [l.split() for l in b.read_text().splitlines()]
    long = sum(math.hypot(*(float(f[k + 2]) - float(f[k]) for k in (3, 4))) for f in out if f[0] == "SEG")
    vias = sum(f[0] == "VIA" for f in out)
    print(f"dear all the way: {long:.1f} mm and {vias} vias for 34 mm")
    return 33 < long < 36 and not vias


if __name__ == "__main__":
    ok = [check(s, n) for s, n in ((1, 10), (2, 25), (3, 40), (4, 40), (5, 50), (6, 50))]
    ok += [check(s, 40, 12) for s in range(7, 13)]
    ok += [wide(s, n) for s, n in ((2, 55), (4, 30), (7, 30), (9, 55), (15, 30), (17, 55))]
    ok += [halfway(), dear()]
    sys.exit(0 if all(ok) else "FAILED")
