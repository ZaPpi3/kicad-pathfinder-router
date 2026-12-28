"""RF nets: one layer, full width, no tees, nothing underneath, ground vias alongside. Run with KiCad's Python: rf.py OUTDIR [ENGINE]"""
import json, math, shutil, subprocess, sys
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
SMALL, WIDE = ("Resistor_SMD.pretty", "R_0805_2012Metric"), 1.0


def make(name, length, wires, shut=False, laid=False):
    """A line with two shunt parts along it, and wires that would like to go straight across. 40 x 30 mm, ground on both sides.
    shut: no way round the ends, so the wires have to cross. laid: the line is there already and only the wires are asked for."""
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (40, 0), (40, 30), (0, 30)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(FM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    def part(ref, x, y, pads, turn=0):
        f = pcbnew.FootprintLoad(str(lib / SMALL[0]), SMALL[1]); f.SetReference(ref); f.SetPosition(pt(x, y)); f.SetOrientationDegrees(turn); b.Add(f)
        for p in f.Pads():
            n = pads.get(p.GetNumber())
            if n:
                if n not in nets:
                    nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
                p.SetNet(nets[n])
    y = 15
    part("J1", 3, y, {"2": "ANT", "1": "GND"}); part("J2", 3 + length, y, {"1": "ANT", "2": "GND"})
    if laid:
        t = pcbnew.PCB_TRACK(b); t.SetStart(pt(4, y)); t.SetEnd(pt(2 + length, y)); t.SetWidth(FM(WIDE)); t.SetLayer(pcbnew.F_Cu); t.SetNet(nets["ANT"]); b.Add(t)
        (out / f"{name}.nets.json").write_text(json.dumps([f"S{i}" for i in range(wires)]))
    else:
        part("C1", 3 + length * 0.35, y - 3, {"1": "ANT", "2": "GND"}, 90); part("L1", 3 + length * 0.7, y + 3, {"1": "ANT", "2": "GND"}, 270)
    for i in range(wires):
        x = 6 + i * 4.2
        part(f"R{2 * i}", x, 2.5, {"2": f"S{i}", "1": "GND"}); part(f"R{2 * i + 1}", x + 1, 27.5, {"1": f"S{i}", "2": "GND"})
    for l in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(b); z.SetLayer(l); z.SetNet(nets["GND"]); z.SetLocalClearance(FM(0.25)); z.SetMinThickness(FM(0.2)); z.Outline().NewOutline()
        for q in ((0.5, 0.5), (39.5, 0.5), (39.5, 29.5), (0.5, 29.5)):
            z.Outline().Append(pt(*q))
        b.Add(z)
    for x0, x1 in ((0, 2.5), (37.5, 40)) if shut else ():
        z = pcbnew.ZONE(b); z.SetIsRuleArea(True); z.SetLayerSet(pcbnew.LSET.AllCuMask(2)); z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowPads(False); z.SetDoNotAllowZoneFills(False); z.SetDoNotAllowFootprints(False); z.Outline().NewOutline()
        for q in ((x0, 13), (x1, 13), (x1, 17), (x0, 17)):
            z.Outline().Append(pt(*q))
        b.Add(z)
    f = out / f"{name}.kicad_pcb"
    pcbnew.SaveBoard(str(f), b)
    base = {"name": "Default", "clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3, "priority": 2147483647}
    f.with_suffix(".kicad_pro").write_text(json.dumps({"board": {"design_settings": {"rules": {"min_track_width": 0.15, "min_copper_edge_clearance": 0.3, "min_via_diameter": 0.5, "min_through_hole_diameter": 0.3}}},
        "meta": {"filename": f.with_suffix(".kicad_pro").name, "version": 3}, "net_settings": {"classes": [base, {**base, "name": "RF_50", "priority": 0, "clearance": 0.3, "track_width": WIDE}], "netclass_patterns": [{"netclass": "RF_50", "pattern": "ANT"}], "meta": {"version": 4}}}))
    return name


def ruled(name, least, source="short"):
    """The same board with ground 0.2 mm below the line, and a rule for how narrow the line may get"""
    f = out / f"{name}.kicad_pcb"
    s = (out / f"{source}.kicad_pcb").read_text(encoding="utf-8")
    assert s.count("(setup") == 1
    s = s.replace("(setup", '(setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "dielectric 1" (type "core") (thickness 0.2) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02)) (layer "B.Cu" (type "copper") (thickness 0.035)))')
    f.write_text(s, encoding="utf-8")
    shutil.copy(out / f"{source}.kicad_pro", f.with_suffix(".kicad_pro"))
    f.with_suffix(".kicad_dru").write_text(f"(version 1)\n(rule line (constraint track_width (min {least}mm) (opt 1mm)) (condition \"A.NetClass == 'RF_50'\"))\n" if least else "(version 1)\n")
    return name


def check(name):
    dst = out / f"{name}_done.kicad_pcb"
    more = ["--ghz", "1.3"] if "plugins" in engine and engine.startswith(str(root)) else []
    if name in SLIM:
        more.append("--rf-50")
    if (out / f"{name}.nets.json").exists():
        more += ["--nets", str(out / f"{name}.nets.json")]
    p = subprocess.run([sys.executable, engine, str(out / f"{name}.kicad_pcb"), str(dst), "--time", "30", "--result", str(out / f"{name}.json"), *more], capture_output=True, text=True)
    return name, dst, json.loads((out / f"{name}.json").read_text()) if p.returncode == 0 else p.stderr.splitlines()[-4:]


def look(dst, spacing):
    """(vias on the line, mm of it that are thin, tees, wires underneath, longest stretch without a ground via beside it)"""
    b = pcbnew.LoadBoard(str(dst)); held.append(b)
    ts = [t for t in b.GetTracks() if t.GetNetname() == "ANT"]
    line, vias = [t for t in ts if t.Type() != pcbnew.PCB_VIA_T], [t for t in ts if t.Type() == pcbnew.PCB_VIA_T]
    pads = [p for p in b.GetPads() if p.GetNetname() == "ANT"]
    thin = sum(MM(t.GetLength()) for t in line if MM(t.GetWidth()) < WIDE - 0.01 and not any(p.HitTest(t.GetStart(), FM(0.35)) and p.HitTest(t.GetEnd(), FM(0.35)) for p in pads))
    ends = {}
    for t in line:
        for q in (t.GetStart(), t.GetEnd()):
            if not any(p.HitTest(q) for p in pads):
                ends[q.x // 1000, q.y // 1000] = ends.get((q.x // 1000, q.y // 1000), 0) + 1
    under = {o.GetNetname() for o in b.GetTracks() if o.GetNetname().startswith("S") and o.Type() != pcbnew.PCB_VIA_T for t in line if o.GetLayer() != t.GetLayer() and t.GetEffectiveShape(t.GetLayer()).Collide(o.GetEffectiveShape(o.GetLayer()), 0)}
    posts = [t.GetPosition() for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == "GND"]
    along = [(t.GetStart().x + (t.GetEnd().x - t.GetStart().x) * k / 20, t.GetStart().y + (t.GetEnd().y - t.GetStart().y) * k / 20) for t in line for k in range(21)]
    own = [p.GetPosition() for p in b.GetPads() if p.GetNetname() == "GND"]
    added = [v for v in posts if all(math.hypot(v.x - o.x, v.y - o.y) > FM(1.4) for o in own)]      # not a pad's own way down
    away = lambda q, to=posts: MM(min((math.hypot(v.x - q[0], v.y - q[1]) for v in to), default=FM(99)))
    close, gap = min((away(q, added) for q in along), default=0) - WIDE / 2 - 0.3, max(map(away, along), default=99)
    return len(vias), round(thin, 2), sum(n != 2 for n in ends.values()), sorted(under), round(gap, 1), round(close, 2)


names = [make("short", 20, 5), make("across", 34, 7), make("forced", 34, 4, True), make("laid", 26, 5, laid=True)]
SLIM = {ruled("fifty", 0): 0.35, ruled("fifty_ruled", 0.1): 0.35, ruled("not_so_thin", 0.6): 0.6}      # 50 ohm, unless a rule wants more
names += SLIM
good = []
with ThreadPoolExecutor(4) as pool:
    for name, dst, r in pool.map(check, names):
        if isinstance(r, list):
            good.append(False); print("FAIL", name, r); continue
        vias, thin, tees, under, gap, close = look(dst, 11)
        if name in SLIM:
            widths = sorted({round(MM(t.GetWidth()), 2) for t in held[-1].GetTracks() if t.GetNetname() == "ANT" and t.Type() != pcbnew.PCB_VIA_T})
            ok = all(abs(w - SLIM[name]) < 0.03 for w in widths) and not vias and r["after"]["unconnected"] == 0 and not r["after"]["errors"]
            good.append(ok); print("PASS" if ok else "FAIL", name, widths, r["after"], r["seconds"], flush=True); continue
        said = r.get("rf") or {}
        clean = r["after"]["unconnected"] == 0 and not {k for k, v in r["after"]["errors"].items() if v > r["before"]["errors"].get(k, 0)} - {"starved_thermal"}
        if name == "laid":                              # no ground asked for, so none alongside either
            gap, close, clean = 0, 9, not any(k.startswith("S") for k in r["missing"])
        ok = clean and not vias and thin == 0 and tees == 0 and gap < 11.2 and close > WIDE - 0.15 and (under and said.get("crossed") == ["ANT"] if name == "forced" else not under and not said.get("crossed"))
        good.append(ok); print("PASS" if ok else "FAIL", name, {"vias": vias, "thin mm": thin, "tees": tees, "under": under, "furthest ground via": gap, "nearest": close}, r["after"], said, r["seconds"], flush=True)
sys.exit(0 if all(good) else 1)
