"""Pins so close that a track fits only down their middle, on and off the grid, and a chip's own pad with no way out but down.
Needs only Python. tight.py [EXE]"""
import math, random, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from core import exe, seg_gap
TRACK, CLEAR, VIA, DRILL, SIZE = 0.2, 0.2, 0.6, 0.3, 30


def run(job):
    seed, pitch, pin, off, mask = job               # mask: how far the solder mask opening asks tracks to stay away
    rnd, pads, c, net = random.Random(seed), [], SIZE / 2 + off, 2
    for side in range(4):
        for i in range(12):
            u, v = (i - 5.5) * pitch, 3.5 if pitch < 0.42 else 3.9
            u, v = round(u + pitch / 2, 4), v
            x, y, w, h = [(u, -v, pin / 2, .4), (u, v, pin / 2, .4), (-v, u, .4, pin / 2), (v, u, .4, pin / 2)][side]
            pads.append((net, 1, c + x, c + y, w, h)); net += 1
    pads.append((1, 1, c, c, 1.4, 1.4))
    spots = []
    while len(spots) < net - 1:
        p = rnd.uniform(1.5, SIZE - 1.5), rnd.uniform(1.5, SIZE - 1.5)
        if max(abs(p[0] - c), abs(p[1] - c)) > 6.5 and all(math.dist(p, q) > 1.8 for q in spots):
            spots.append(p)
    pads.append((1, 1, *spots.pop(), .3, .3))
    turn = lambda p: math.atan2(p[1] - c, p[0] - c)     # each pin's part on its own side of the chip, as laid out by hand: this is about the pins
    for k, p in zip(sorted(pads[:net - 2], key=lambda k: turn(k[2:4])), sorted(spots, key=turn)):
        pads.append((k[0], 1, *p, .3, .3))
    box = lambda x, y, w, h: [(x - w, y - h), (x + w, y - h), (x + w, y + h), (x - w, y + h)]
    n = int(SIZE / 0.1) + 3
    lines = [f"BOARD -0.1 -0.1 {n} {n} 0.1 2 0.3 0.25 25 0", "LAYER 0 1", "LAYER 1 1", f"CLASS {TRACK} {CLEAR} {VIA} {DRILL} -1", f"OUTLINE 4 0 0 {SIZE} 0 {SIZE} {SIZE} 0 {SIZE}"]
    lines += [f"NET {i} 0 0 N{i}" for i in range(1, net)]
    lines += [f"PAD {k} {m} {mask} 4 " + " ".join(f"{a:.4f} {b:.4f}" for a, b in box(x, y, w, h)) + f" {CLEAR} {c if h != w else x} {c if h != w else y}" for k, m, x, y, w, h in pads]
    with tempfile.TemporaryDirectory() as t:
        a, b = Path(t) / "in", Path(t) / "out"
        a.write_text("\n".join(lines) + "\n")
        subprocess.run([str(exe), str(a), str(b), "20"], check=True, stdout=subprocess.DEVNULL)
        out = [l.split() for l in b.read_text().splitlines()]
    copper = [(int(f[1]), 1 << int(f[2]), (float(f[3]), float(f[4])), (float(f[5]), float(f[6])), float(f[7]) / 2) for f in out if f[0] == "SEG"]
    copper += [(int(f[1]), 3, (float(f[2]), float(f[3])), (float(f[2]), float(f[3])), float(f[4]) / 2) for f in out if f[0] == "VIA"]
    bad = 0
    for i, p in enumerate(copper):
        bad += sum(p[0] != q[0] and p[1] & q[1] > 0 and seg_gap(p[2], p[3], q[2], q[3]) - p[4] - q[4] < CLEAR - 5e-4 for q in copper[:i])
        for k, m, x, y, w, h in pads:
            if k != p[0] and m & p[1]:
                q = box(x, y, w, h)
                bad += min(seg_gap(p[2], p[3], q[j], q[j - 1]) for j in range(4)) - p[4] < CLEAR - 5e-4
    left = sum(int(f[2]) for f in out if f[0] == "MISSING")
    print(f"pitch {pitch} pin {pin} off the grid by {off}, mask {mask}: {left} of {net - 1} open, {bad} too close")
    return not left and not bad


if __name__ == "__main__":
    jobs = [(1, .4, .2, 0, .2), (2, .4, .2, 0, .205), (3, .45, .22, .05, .2), (4, .45, .22, .03, .2), (5, .5, .3, .05, .205), (6, .4, .2, 0, .255)]
    with ThreadPoolExecutor(3) as pool:
        sys.exit(0 if all(list(pool.map(run, jobs))) else "FAILED")
