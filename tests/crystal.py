"""Strangers keep clear of a crystal when they can, and are named when they cannot. Run with KiCad's Python: crystal.py OUTDIR"""
import json, subprocess, sys
from pathlib import Path
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
root = Path(__file__).resolve().parent.parent
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
engine = sys.argv[2] if len(sys.argv) > 2 else str(root / "plugins" / "engine.py")
lib = next(p for p in (Path(sys.executable).parent.parent / "share" / "kicad" / "footprints", Path("/usr/share/kicad/footprints")) if p.exists())
pt = lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))


def make(name, height, wires):
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (40, 0), (40, height), (0, height)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(pcbnew.FromMM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    def net(n):
        if n not in nets:
            nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
        return nets[n]
    def part(folder, fp, ref, x, y, pads):
        f = pcbnew.FootprintLoad(str(lib / folder), fp); f.SetReference(ref); f.SetPosition(pt(x, y)); b.Add(f)
        for p in f.Pads():
            if pads.get(p.GetNumber()):
                p.SetNet(net(pads[p.GetNumber()]))
    part("Crystal.pretty", "Crystal_SMD_3225-4Pin_3.2x2.5mm", "Y1", 20, height / 2, {"1": "XIN", "2": "GND", "3": "XOUT", "4": "GND"})
    for i in range(wires):                      # straight across the board, the crystal in the middle
        y = height / 2 + (i - (wires - 1) / 2) * 0.7
        part("Resistor_SMD.pretty", "R_0402_1005Metric", f"R{2 * i + 1}", 3 + i % 2 * 3, y, {"2": f"S{i}"})
        part("Resistor_SMD.pretty", "R_0402_1005Metric", f"R{2 * i + 2}", 34 + i % 2 * 3, y, {"1": f"S{i}"})
    pcbnew.SaveBoard(str(out / f"{name}.kicad_pcb"), b)
    subprocess.run([sys.executable, engine, str(out / f"{name}.kicad_pcb"), str(out / f"{name}_done.kicad_pcb"), "--time", "15", "--result", str(out / f"{name}.json")], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    d = pcbnew.LoadBoard(str(out / f"{name}_done.kicad_pcb")); held.append(d)
    bb = d.FindFootprintByReference("Y1").GetBoundingBox(False)
    near = lambda t, gap: t.GetNetname().startswith("S") and pcbnew.SHAPE_RECT(bb.GetLeft(), bb.GetTop(), bb.GetWidth(), bb.GetHeight()).Collide(t.GetEffectiveShape(t.GetLayer()), pcbnew.FromMM(gap))
    r = json.loads((out / f"{name}.json").read_text())
    return r, sorted({t.GetNetname() for t in d.GetTracks() if near(t, 0)}), sorted({t.GetNetname() for t in d.GetTracks() if near(t, 0.3)})


held = []
r, under, near = make("roomy", 24, 6)
fine = lambda r: r["after"]["unconnected"] == 0 and r["after"]["errors"] == r["before"]["errors"]
a = fine(r) and not near and not r.get("under")
print("PASS" if a else "FAIL", "a way round is taken:", len(under), "under,", len(near), "close by,", r["after"], flush=True)
r, under, near = make("tight", 6.4, 8)
z = fine(r) and under and r.get("under", {}).get("Y1") == under
print("PASS" if z else "FAIL", "no way round is said:", under, r.get("under"), r["after"], flush=True)
sys.exit(0 if a and z else 1)
