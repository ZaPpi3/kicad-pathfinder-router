"""Two copper areas of the same priority and without an ID, which KiCad waits on for ever. Run with KiCad's Python: ties.py OUTDIR"""
import json, re, subprocess, sys
from pathlib import Path
import wx
wx.DisableAsserts(); wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew

ENGINE, OUT = Path(__file__).resolve().parent.parent / "plugins" / "engine.py", Path(sys.argv[1])
mm = pcbnew.FromMM
at = lambda x, y: pcbnew.VECTOR2I(mm(x), mm(y))
OUT.mkdir(parents=True, exist_ok=True)
if len(sys.argv) > 2:                                   # KiCad by itself, to see whether it still hangs
    b = pcbnew.LoadBoard(sys.argv[2]); pcbnew.ZONE_FILLER(b).Fill(b.Zones()); print("filled"); sys.exit()

def make(src, other):
    b = pcbnew.CreateEmptyBoard()
    edge = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_RECT); edge.SetLayer(pcbnew.Edge_Cuts); edge.SetStart(at(0, 0)); edge.SetEnd(at(40, 20)); b.Add(edge)
    nets = {}
    for n in ("A", "B", "S"):
        nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
    for i, (n, x, y) in enumerate((("A", 5, 5), ("A", 15, 5), (other, 25, 15), (other, 35, 15), ("S", 5, 15), ("S", 35, 5))):
        fp = pcbnew.FOOTPRINT(b); fp.SetReference(f"P{i}"); fp.SetPosition(at(x, y)); b.Add(fp)
        p = pcbnew.PAD(fp); p.SetNumber("1"); p.SetSize(at(1.6, 1.6)); p.SetDrillSize(at(0.8, 0.8)); p.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        p.SetLayerSet(pcbnew.PAD.PTHMask()); p.SetPosition(at(x, y)); p.SetNet(nets[n]); fp.Add(p)
    for n, q in (("A", ((1, 1), (26, 1), (14, 19), (1, 19))), (other, ((27, 1), (39, 1), (39, 19), (15, 19)))):      # their boxes overlap, they do not
        z = pcbnew.ZONE(b); z.SetLayer(pcbnew.F_Cu); z.SetNet(nets[n]); z.SetAssignedPriority(3); z.Outline().NewOutline()
        for c in q:
            z.Outline().Append(at(*c))
        b.Add(z)
    pcbnew.SaveBoard(str(src), b)
    head, *zones = re.split(r"(?=\n\t\(zone\b)", src.read_text(encoding="utf-8"))
    src.write_text(head + "".join(re.sub(r'\(uuid "[^"]*"\)', '(uuid "00000000-0000-0000-0000-000000000000")', z, count=1) for z in zones), encoding="utf-8")

def run(*a):
    try:
        return subprocess.run([sys.executable, *map(str, a)], capture_output=True, timeout=30).returncode == 0
    except subprocess.TimeoutExpired:
        return False

good = []
for name, other in (("ties", "B"), ("same", "A")):      # two nets, and two areas of one
    src = OUT / f"{name}.kicad_pcb"; make(src, other)
    print("KiCad by itself:", "fills it" if run(__file__, OUT, src) else "hangs")
    ok = run(ENGINE, src, OUT / f"{name}_done.kicad_pcb", "--time", "10", "--result", OUT / f"{name}.json")
    r = json.loads((OUT / f"{name}.json").read_text(encoding="utf-8")) if ok else {}
    ok = ok and r["tied"] == [f"A and {other}"] and not r["after"]["unconnected"] and not r["after"]["errors"]
    good.append(ok); print("PASS" if ok else "FAIL", name, r.get("tied"), r.get("after"), flush=True)
sys.exit(not all(good))
