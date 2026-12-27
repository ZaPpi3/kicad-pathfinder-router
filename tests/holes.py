"""Holes: a bare copper ring is a wall; stitching vias that wall pins in give way and come back. Run with KiCad's Python: holes.py OUTDIR [ENGINE]"""
import json, subprocess, sys
from pathlib import Path
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
root = Path(__file__).resolve().parent.parent
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
engine = sys.argv[2] if len(sys.argv) > 2 else str(root / "plugins" / "engine.py")
FM = pcbnew.FromMM
pt = lambda x, y: pcbnew.VECTOR2I(FM(x), FM(y))
held = []


def board(w, h):
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (w, 0), (w, h), (0, h)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(FM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    def net(n):
        if n not in nets:
            nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
        return nets[n]
    def pad(ref, x, y, size, n=None, drill=0, plated=True):
        f = pcbnew.FOOTPRINT(b); f.SetReference(ref); f.SetPosition(pt(x, y)); b.Add(f)
        p = pcbnew.PAD(f); p.SetNumber("1"); p.SetShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_CIRCLE if drill else pcbnew.PAD_SHAPE_RECTANGLE); p.SetSize(pcbnew.F_Cu, pt(size, size))
        if drill:
            p.SetAttribute(pcbnew.PAD_ATTRIB_PTH if plated else pcbnew.PAD_ATTRIB_NPTH); p.SetDrillSize(pt(drill, drill)); p.SetLayerSet(p.PTHMask() if plated else p.UnplatedHoleMask())
        else:
            p.SetAttribute(pcbnew.PAD_ATTRIB_SMD); p.SetLayerSet(p.SMDMask())
        p.SetPosition(pt(x, y)); f.Add(p)
        if n:
            p.SetNet(net(n))
    return b, net, pad


def go(b, name, *more):
    f = out / f"{name}.kicad_pcb"; pcbnew.SaveBoard(str(f), b)
    base = {"name": "Default", "clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3, "priority": 2147483647}
    f.with_suffix(".kicad_pro").write_text(json.dumps({"board": {"design_settings": {"rules": {"min_copper_edge_clearance": 0.3, "min_via_diameter": 0.5, "min_through_hole_diameter": 0.3}}},
        "meta": {"filename": f.with_suffix(".kicad_pro").name, "version": 3}, "net_settings": {"classes": [base], "meta": {"version": 4}}}))
    p = subprocess.run([sys.executable, engine, str(f), str(out / f"{name}_done.kicad_pcb"), "--time", "20", "--result", str(out / f"{name}.json"), *more], capture_output=True, text=True)
    return json.loads((out / f"{name}.json").read_text()) if p.returncode == 0 else {"after": "\n".join(p.stderr.splitlines()[-4:]), "before": None}


good = []
def tell(name, ok, *what):
    good.append(ok); print("PASS" if ok else "FAIL", name, *what, flush=True)


b, net, pad = board(30, 20)                             # an unplated hole with a wide ring, right between the pads
pad("H1", 15, 10, 6, drill=3.2, plated=False)
for i in range(5):
    pad(f"A{i}", 3, 8 + i, 0.6, f"S{i}"); pad(f"B{i}", 27, 8 + i, 0.6, f"S{i}")
r = go(b, "ring")
tell("ring", not r["after"]["errors"] and not r["after"]["unconnected"], r["after"])

b, net, pad = board(30, 20)                             # pins behind a fence of ground vias, on both layers
for i in range(4):
    pad(f"A{i}", 4, 5 + i * 3, 0.6, f"S{i}"); pad(f"B{i}", 26, 5 + i * 3, 0.6, f"S{i}")
fence = [(x, 1 + i * 0.75) for x in (8, 22) for i in range(25)]
for x, y in fence:
    v = pcbnew.PCB_VIA(b); v.SetPosition(pt(x, y)); v.SetWidth(FM(0.6)); v.SetDrill(FM(0.3)); v.SetNet(net("GND")); b.Add(v)
for l in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(b); z.SetLayer(l); z.SetNet(net("GND")); z.SetLocalClearance(FM(0.2)); z.SetMinThickness(FM(0.2)); z.Outline().NewOutline()
    for q in ((0.4, 0.4), (29.6, 0.4), (29.6, 19.6), (0.4, 19.6)):
        z.Outline().Append(pt(*q))
    b.Add(z)
stays = go(b, "fence_stays") if "plugins" in engine and len(sys.argv) < 3 else None
r = go(b, "fence", *(["--give-way"] if len(sys.argv) < 3 else []))
left = [t for t in pcbnew.LoadBoard(str(out / "fence_done.kicad_pcb")).GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == "GND"] if r["before"] else []
ok = not r["after"]["errors"] and not r["after"]["unconnected"] and r.get("lifted") == len(fence) and len(r["off"]) <= 16 and len(left) >= len(fence) - len(r["off"])
tell("fence", ok, r["after"], "lifted", r.get("lifted"), "left off", len(r.get("off", [])), "ground vias now", len(left))
if stays:
    tell("said so", stays["after"]["unconnected"] == 4 and stays["loose"] == len(fence) and not stays["lifted"] and not stays["off"], stays["after"], "loose", stays["loose"])
sys.exit(0 if all(good) else 1)
