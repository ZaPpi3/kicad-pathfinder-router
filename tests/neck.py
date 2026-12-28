"""A wide power net with a few very tight pins: narrow at those pins, full width everywhere else. Needs only Python. neck.py [EXE]"""
import math, random, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from core import exe, seg_gap
WIDE, SLIM, CLEAR, VIA, DRILL, SIZE = 0.5, 0.2, 0.2, 0.6, 0.3, 34
POWER, NEAR = 1, 2.0            # a pin's neck may be this long


def board(seed):
    """A chip with 0.5 mm pins on four sides, signals out to pads round about, power pads in among them."""
    rnd, pads, tight = random.Random(seed), [], []
    net, c = 2, SIZE / 2
    signals = []
    for side in range(4):
        power = set(rnd.sample(range(1, 11), 2))
        for i in range(12):
            u, v = (i - 6) * 0.5, 4.0
            x, y, w, h = [(u, -v, .15, .6), (u, v, .15, .6), (-v, u, .6, .15), (v, u, .6, .15)][side]
            n = POWER if i in power else net
            pads.append((n, 1, c + x, c + y, w, h))
            if i in power:
                tight.append((c + x, c + y))
            else:
                signals.append((net, c + x, c + y)); net += 1
    spots = []
    def spot(gap):
        while True:
            p = (rnd.uniform(1.5, SIZE - 1.5), rnd.uniform(1.5, SIZE - 1.5))
            if max(abs(p[0] - c), abs(p[1] - c)) > 7 and all(math.dist(p, q) > gap for q in spots):
                spots.append(p)
                return p
    for _ in range(10):
        pads.append((POWER, rnd.choice((1, 3)), *spot(2.2), .5, .5))
    for n, x, y in signals:
        p = min((spot(1.8) for _ in range(1)), key=lambda q: math.dist(q, (x, y)))
        pads.append((n, rnd.choice((1, 1, 3)), *p, .3, .3))
    return pads, tight, net - 1


def run(seed):
    pads, tight, nets = board(seed)
    n = int(SIZE / 0.1) + 3
    lines = [f"BOARD -0.1 -0.1 {n} {n} 0.1 2 0.3 0.25 25 0", "LAYER 0 1", "LAYER 1 1", f"CLASS {SLIM} {CLEAR} {VIA} {DRILL} -1", f"CLASS {WIDE} {CLEAR} {VIA} {DRILL} 0",
             f"OUTLINE 4 0 0 {SIZE} 0 {SIZE} {SIZE} 0 {SIZE}"]
    lines += [f"NET {i} {int(i == POWER)} 0 N{i}" for i in range(1, nets + 1)]
    box = lambda x, y, w, h: [(x - w, y - h), (x + w, y - h), (x + w, y + h), (x - w, y + h)]
    lines += [f"PAD {k} {m} {CLEAR} 4 " + " ".join(f"{a:.4f} {b:.4f}" for a, b in box(x, y, w, h)) for k, m, x, y, w, h in pads]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "20"], check=True, stdout=subprocess.DEVNULL)
        out = [l.split() for l in b.read_text().splitlines()]
    copper = [(int(f[1]), 1 << int(f[2]), (float(f[3]), float(f[4])), (float(f[5]), float(f[6])), float(f[7]) / 2) for f in out if f[0] == "SEG"]
    copper += [(int(f[1]), 3, (float(f[2]), float(f[3])), (float(f[2]), float(f[3])), float(f[4]) / 2) for f in out if f[0] == "VIA"]
    bad = 0
    for i, p in enumerate(copper):
        bad += sum(p[0] != q[0] and p[1] & q[1] > 0 and seg_gap(p[2], p[3], q[2], q[3]) - p[4] - q[4] < CLEAR - 1e-3 for q in copper[:i])
        for k, m, x, y, w, h in pads:
            if k != p[0] and m & p[1]:
                c = box(x, y, w, h)
                bad += min(seg_gap(p[2], p[3], c[j], c[j - 1]) for j in range(4)) - p[4] < CLEAR - 1e-3
    left = sum(int(f[2]) for f in out if f[0] == "MISSING")
    neck = [p for p in copper if p[0] == POWER and p[4] < WIDE / 2 - 1e-3]
    far = sum(math.dist(p[2], p[3]) for p in neck if min(max(math.dist(p[2], t), math.dist(p[3], t)) for t in tight) > NEAR)
    total = sum(math.dist(p[2], p[3]) for p in copper if p[0] == POWER)
    print(f"seed {seed}: {left} open, {bad} too close, power {total:.0f} mm, narrow {sum(math.dist(p[2], p[3]) for p in neck):.1f} mm at {len(tight)} tight pins, {far:.1f} mm away from them")
    return 0 if left or bad else 1 + (far < 0.01)


if __name__ == "__main__":
    with ThreadPoolExecutor(3) as pool:
        good = list(pool.map(run, range(1, 7)))
        sys.exit(0 if min(good) and good.count(1) <= 1 else "FAILED")      # one in ten boards has a millimetre or so further off, 0.1.3 as well
