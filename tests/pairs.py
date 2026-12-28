"""Differential pairs: side by side at the right gap, and never at the cost of a connection. Run with KiCad's Python: pairs.py OUTDIR [ENGINE]"""
import json, math, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
root = Path(__file__).resolve().parent.parent
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
engine = sys.argv[2] if len(sys.argv) > 2 else str(root / "plugins" / "engine.py")
lib = next(p for p in (Path(sys.executable).parent.parent / "share" / "kicad" / "footprints", Path("/usr/share/kicad/footprints")) if p.exists())
MM, FM = pcbnew.ToMM, pcbnew.FromMM
pt = lambda x, y: pcbnew.VECTOR2I(FM(x), FM(y))
held = []
W, GAP = 0.2, 0.15                                      # closer together than the clearance of 0.2


def make(name, pairs=1, twist=False, wall=False, wires=0, tight=False):
    """Pairs from left to right over 40 mm. twist: + and - change places at the far end. wall: no copper on the front half way. tight: a slot one track wide."""
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (50, 0), (50, 30), (0, 30)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(FM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    def part(ref, x, y, net, turn=0):
        f = pcbnew.FootprintLoad(str(lib / "Resistor_SMD.pretty"), "R_0402_1005Metric"); f.SetReference(ref); f.SetPosition(pt(x, y)); f.SetOrientationDegrees(turn); b.Add(f)
        if net not in nets:
            nets[net] = pcbnew.NETINFO_ITEM(b, net); b.Add(nets[net])
        next(p for p in f.Pads() if p.GetNumber() == "1").SetNet(nets[net])
    for i in range(pairs):
        y, n = 8 + i * 5, f"/D{i}_"
        part(f"J{i}1", 4, y, n + "P", 180); part(f"J{i}2", 4, y + 1, n + "N", 180)
        part(f"K{i}1", 46, y + 3 + twist, n + "P"); part(f"K{i}2", 46, y + 4 - twist, n + "N")
    for i in range(wires):
        part(f"R{2 * i}", 10 + i * 3, 2, f"S{i}", 270); part(f"R{2 * i + 1}", 12 + i * 3, 28, f"S{i}", 90)
    def shut(layers, box):
        z = pcbnew.ZONE(b); z.SetIsRuleArea(True); s = pcbnew.LSET()
        for l in layers:
            s.AddLayer(l)
        z.SetLayerSet(s); z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False); z.SetDoNotAllowZoneFills(False); z.SetDoNotAllowFootprints(False); z.Outline().NewOutline()
        for q in ((box[0], box[1]), (box[2], box[1]), (box[2], box[3]), (box[0], box[3])):
            z.Outline().Append(pt(*q))
        b.Add(z)
    if wall:
        shut([pcbnew.F_Cu], (22, 0, 28, 30))
    if tight:                                           # two slots, each for one track
        for a, z in ((0, 10), (10.4, 18), (18.4, 30)):
            shut([pcbnew.F_Cu, pcbnew.B_Cu], (24, a, 26, z))
    f = out / f"{name}.kicad_pcb"
    pcbnew.SaveBoard(str(f), b)
    base = {"name": "Default", "clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3, "diff_pair_width": W, "diff_pair_gap": GAP, "diff_pair_via_gap": 0.25, "priority": 2147483647}
    f.with_suffix(".kicad_pro").write_text(json.dumps({"board": {"design_settings": {"rules": {"min_track_width": 0.15, "min_clearance": 0.1, "min_copper_edge_clearance": 0.3, "min_via_diameter": 0.5, "min_through_hole_diameter": 0.3, "min_hole_to_hole": 0.25, "min_hole_clearance": 0.2}}},
        "meta": {"filename": f.with_suffix(".kicad_pro").name, "version": 3}, "net_settings": {"classes": [base], "meta": {"version": 4}}}))
    return name


def together(dst, n):
    """mm of the + track with the - track beside it at the gap asked for, and mm of it in all"""
    b = pcbnew.LoadBoard(str(dst)); held.append(b)
    seg = {s: [(t.GetLayer(), t.GetStart(), t.GetEnd()) for t in b.GetTracks() if t.GetNetname() == n + s and t.Type() != pcbnew.PCB_VIA_T] for s in "PN"}
    beside = total = 0
    for l, a, z in seg["P"]:
        m = max(1, int(math.hypot(a.x - z.x, a.y - z.y) / FM(0.1)))
        for k in range(m):
            x, y = a.x + (z.x - a.x) * (k + 0.5) / m, a.y + (z.y - a.y) * (k + 0.5) / m
            d = min((pcbnew.SEG(u, v).Distance(pcbnew.VECTOR2I(int(x), int(y))) for o, u, v in seg["N"] if o == l), default=FM(9))
            step = MM(math.hypot(a.x - z.x, a.y - z.y)) / m; total += step
            beside += step * (abs(MM(d) - W - GAP) < 0.02)
    return beside, total, sum(t.Type() == pcbnew.PCB_VIA_T for t in b.GetTracks() if t.GetNetname()[:-1] == n)


def check(name):
    dst = out / f"{name}_done.kicad_pcb"
    p = subprocess.run([sys.executable, engine, str(out / f"{name}.kicad_pcb"), str(dst), "--time", "60", "--result", str(out / f"{name}.json")], capture_output=True, text=True)
    return name, dst, json.loads((out / f"{name}.json").read_text()) if p.returncode == 0 else p.stderr.splitlines()[-4:]


# least part of the way side by side, most vias a pair
BOARDS = {make("plain"): (0.85, 0), make("four", 4): (0.8, 0), make("twist", twist=True): (0.7, 4), make("wall", wall=True): (0.8, 4), make("crossed", 2, wires=9): (0.7, 8), make("tight", tight=True): (0, 9)}
good = []
with ThreadPoolExecutor(2) as pool:
    for name, dst, r in pool.map(check, BOARDS):
        if isinstance(r, list):
            good.append(False); print("FAIL", name, r); continue
        least, most = BOARDS[name]
        v = [together(dst, f"/D{i}_") for i in range(4) if any(c[0] == f"/D{i}_P" for c in r["pairs"])]
        ok = r["after"]["unconnected"] == 0 and not r["after"]["errors"] and all(a >= least * t and k <= most for a, t, k in v) and len(r["coupled"]) == (len(v) if least else 0)
        good.append(ok); print("PASS" if ok else "FAIL", name, [f"{a:.1f} of {t:.1f} mm, {k} vias" for a, t, k in v], r["after"]["unconnected"], r["after"]["errors"], r["seconds"], flush=True)
sys.exit(not all(good))
