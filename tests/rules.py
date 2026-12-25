"""Custom rules (.kicad_dru) are followed while routing, going by KiCad's own check. Run with KiCad's Python: rules.py OUTDIR [ENGINE]"""
import json, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
root = Path(__file__).resolve().parent.parent
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
engine = sys.argv[2] if len(sys.argv) > 2 else str(root / "plugins" / "engine.py")
lib = next(p for p in (Path(sys.executable).parent.parent / "share" / "kicad" / "footprints", Path("/usr/share/kicad/footprints")) if p.exists())
pt = lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
held = []


def board(name, rules, classes=(), chip=False, fence=False, area=None, minimum=0.0):
    """Six wires across a 40 x 24 mm board, neighbours swapped, or a chip in the middle. The fence is a track that they have to dive under."""
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (40, 0), (40, 24), (0, 24)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(pcbnew.FromMM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    def part(folder, fp, ref, x, y, pads):
        f = pcbnew.FootprintLoad(str(lib / folder), fp); f.SetReference(ref); f.SetPosition(pt(x, y)); b.Add(f)
        for p in f.Pads():
            n = pads.get(p.GetNumber())
            if n:
                if n not in nets:
                    nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
                p.SetNet(nets[n])
    small = ("Resistor_SMD.pretty", "R_1206_3216Metric")
    if chip:                                    # every pin to a part of its own
        part("Package_SO.pretty", "TSSOP-16_4.4x5mm_P0.65mm", "U1", 20, 12, {str(i + 1): f"RF{i}" if i % 3 == 1 else f"S{i}" for i in range(16)})
        for i in range(16):
            part(*small, f"R{i}", 5 if i < 8 else 35, 1.5 + (i % 8 if i < 8 else 7 - i % 8) * 3, {"2" if i < 8 else "1": f"RF{i}" if i % 3 == 1 else f"S{i}"})
    else:
        for i in range(6):
            n = f"HV{i}" if i % 3 == 1 else f"S{i}"
            part(*small, f"R{2 * i}", 4, 3 + i * 3.4, {"2": n}); part(*small, f"R{2 * i + 1}", 36, 3 + (i ^ 1) * 3.4, {"1": n})
    if fence:
        t = pcbnew.PCB_TRACK(b); t.SetLayer(pcbnew.F_Cu); t.SetStart(pt(20, 0.6)); t.SetEnd(pt(20, 23.4)); t.SetWidth(pcbnew.FromMM(0.3)); t.SetNet(nets["S0"]); b.Add(t)
        t = pcbnew.PCB_TRACK(b); t.SetLayer(pcbnew.F_Cu); t.SetStart(pt(5.5, 3)); t.SetEnd(pt(20, 3)); t.SetWidth(pcbnew.FromMM(0.3)); t.SetNet(nets["S0"]); b.Add(t)
    if area:
        z = pcbnew.ZONE(b); z.SetIsRuleArea(True); z.SetZoneName(area[0]); z.SetLayerSet(pcbnew.LSET.AllCuMask(2)); z.SetDoNotAllowTracks(False); z.SetDoNotAllowVias(False); z.SetDoNotAllowPads(False); z.SetDoNotAllowZoneFills(False); z.SetDoNotAllowFootprints(False)
        z.Outline().NewOutline(); x0, y0, x1, y1 = area[1:]
        for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            z.Outline().Append(pt(*q))
        b.Add(z)
    f = out / f"{name}.kicad_pcb"
    pcbnew.SaveBoard(str(f), b)
    base = {"name": "Default", "clearance": 0.2, "track_width": 0.2, "via_diameter": 0.6, "via_drill": 0.3, "priority": 2147483647}
    more = [{**base, "name": n, "priority": i, "clearance": c, "track_width": w} for i, (n, c, w) in enumerate(classes)]
    f.with_suffix(".kicad_pro").write_text(json.dumps({"board": {"design_settings": {"rules": {"min_track_width": 0.15, "min_clearance": minimum, "min_copper_edge_clearance": 0.3, "min_via_diameter": 0.5, "min_through_hole_diameter": 0.3, "min_via_annular_width": 0.1}}},
        "meta": {"filename": f"{name}.kicad_pro", "version": 3}, "net_settings": {"classes": [base] + more, "netclass_patterns": [{"netclass": n, "pattern": f"{n}*"} for n, *_ in classes], "meta": {"version": 4}}}))
    f.with_suffix(".kicad_dru").write_text("(version 1)\n" + rules)
    return name


def check(name):
    p = subprocess.run([sys.executable, engine, str(out / f"{name}.kicad_pcb"), str(out / f"{name}_done.kicad_pcb"), "--time", "20", "--result", str(out / f"{name}.json")], capture_output=True, text=True)
    if p.returncode:
        return name, False, p.stderr.splitlines()[-3:]
    r = json.loads((out / f"{name}.json").read_text())
    return name, r["after"]["unconnected"] == 0 and r["after"]["errors"] == r["before"]["errors"], (r["before"]["errors"], r["after"], r["seconds"], r.get("rules"))


HV = [("HV", 0.2, 0.2)]
boards = [
    board("width_by_layer", """(rule wide_front (layer "F.Cu") (constraint track_width (min 0.5mm) (opt 0.6mm)) (condition "A.NetClass == 'HV'"))
        (rule less_behind (layer "B.Cu") (constraint track_width (min 14mil) (opt 0.4mm)) (condition "A.NetClass == 'h?'"))""", HV),
    board("chip_courtyard", """(rule wide (constraint track_width (min 0.5mm) (opt 0.5mm)) (condition "A.NetClass == 'RF' && !A.intersectsCourtyard('U*')"))
        (rule thin (constraint track_width (min 0.2mm) (opt 0.25mm)) (condition "A.NetClass == 'RF' && A.intersectsCourtyard('U*')"))
        (rule apart (constraint clearance (min 0.5mm)) (condition "A.NetClass == 'RF'"))
        # both of these count, whichever of the two is in there
        (rule close (constraint clearance (min 0.15mm)) (condition "A.intersectsCourtyard('U*') || B.intersectsCourtyard('U*')"))""", [("RF", 0.5, 0.5)], chip=True),
    board("strict_area", """(rule keep_off (constraint clearance (min 0.8mm)) (condition "A.Type == 'Track' && B.Type != 'Pad' && A.intersectsArea('quiet')"))
        (rule fat (constraint track_width (min 0.35mm)) (condition "A.intersectsArea('qui*')"))""", area=("quiet", 14, 2, 26, 22)),
    board("two_classes", """(rule mains (constraint clearance (min 1.5mm)) (condition "A.NetClass == 'HV' && B.NetClass != 'HV'"))""", HV),
    board("not_here", """(rule no_holes (constraint disallow via) (condition "A.intersectsArea('quiet')"))
        (rule not_in_front (layer "F.Cu") (constraint disallow track) (condition "A.NetName == 'HV*' && A.intersectsArea('quiet')"))""", area=("quiet", 16, 0, 24, 24), fence=True),
    # The last rule that fits decides, and none goes below the board's own minimum.
    board("last_one_wins", """(rule first (constraint clearance (min 3mm)))
        (rule via_size (constraint via_diameter (min 0.8mm)) (constraint hole_size (min 0.4mm)))
        (rule last (constraint clearance (min 0.1mm)) (condition "A.NetClass == 'HV' || B.NetClass == 'HV' || A.NetClass == 'Default'"))
        (rule length_only (constraint length (max 200mm)))""", HV, minimum=0.3, fence=True)]
good = []
with ThreadPoolExecutor(3) as pool:
    for name, ok, note in pool.map(check, boards):
        good.append(ok); print("PASS" if ok else "FAIL", name, note, flush=True)
sys.exit(0 if all(good) else 1)
