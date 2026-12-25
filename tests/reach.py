"""Pins that take some getting to. Run with KiCad's Python: reach.py OUTDIR [ENGINE]
small: a wide RF line in and out of a part whose pads are closer together than its clearance, so it has to end beside the middle of the pad.
row: RF pins among others in a tight row, their tracks wide right outside the chip. The pins beside them must still get out."""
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
FM = pcbnew.FromMM
pt = lambda x, y: pcbnew.VECTOR2I(FM(x), FM(y))
held = []
BIG = "Resistor_SMD.pretty", "R_1206_3216Metric"


def make(name, parts, classes, patterns, rules=""):
    b = pcbnew.CreateEmptyBoard(); held.append(b)
    c = [(0, 0), (40, 0), (40, 30), (0, 30)]
    for i in range(4):
        s = pcbnew.PCB_SHAPE(b, pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(FM(0.1)); s.SetStart(pt(*c[i])); s.SetEnd(pt(*c[i - 1])); b.Add(s)
    nets = {}
    for (folder, fp), ref, x, y, pads in parts:
        f = pcbnew.FootprintLoad(str(lib / folder), fp); f.SetReference(ref); f.SetPosition(pt(x, y)); b.Add(f)
        for p in f.Pads():
            n = pads.get(p.GetNumber())
            if n:
                if n not in nets:
                    nets[n] = pcbnew.NETINFO_ITEM(b, n); b.Add(nets[n])
                p.SetNet(nets[n])
    f = out / f"{name}.kicad_pcb"
    pcbnew.SaveBoard(str(f), b)
    base = {"name": "Default", "clearance": 0.15, "track_width": 0.2, "via_diameter": 0.6, "via_drill": 0.3, "priority": 2147483647}
    f.with_suffix(".kicad_pro").write_text(json.dumps({"board": {"design_settings": {"rules": {"min_track_width": 0.1, "min_copper_edge_clearance": 0.3, "min_via_diameter": 0.5, "min_through_hole_diameter": 0.3}}},
        "meta": {"filename": f.with_suffix(".kicad_pro").name, "version": 3}, "net_settings": {"classes": [base] + [{**base, **k, "priority": i} for i, k in enumerate(classes)], "netclass_patterns": patterns, "meta": {"version": 4}}}))
    if rules:
        f.with_suffix(".kicad_dru").write_text("(version 1)\n" + rules)
    return name


def check(name):
    dst = out / f"{name}_done.kicad_pcb"
    p = subprocess.run([sys.executable, engine, str(out / f"{name}.kicad_pcb"), str(dst), "--time", "30", "--result", str(out / f"{name}.json")], capture_output=True, text=True)
    return name, json.loads((out / f"{name}.json").read_text()) if p.returncode == 0 else p.stderr.splitlines()[-4:]


small = [(BIG, "J1", 4, 15, {"2": "RF_A"}), (("Capacitor_SMD.pretty", "C_0402_1005Metric"), "C1", 14, 15, {"1": "RF_A", "2": "RF_B"}),
         (("Capacitor_SMD.pretty", "C_0402_1005Metric"), "C2", 26, 15, {"1": "RF_B", "2": "RF_C"}), (BIG, "J2", 36, 15, {"1": "RF_C"})]
chip = {str(i + 1): f"RF_{i}" if i in (1, 9) else f"S{i}" for i in range(16)}
row = [(("Package_DFN_QFN.pretty", "QFN-16-1EP_3x3mm_P0.5mm_EP1.7x1.7mm"), "U1", 20, 15, chip)]
row += [(BIG, f"R{i}", *((3 + i % 4 * 0.1, 4 + i % 4 * 7) if i < 4 else (8 + (i - 4) * 7, 27) if i < 8 else (37, 25 - (i - 8) * 6.5) if i < 12 else (29 - (i - 12) * 7, 3)), {"1" if 8 <= i < 12 else "2": chip[str(i + 1)]}) for i in range(16)]
names = [make("small", small, [{"name": "RF_50", "track_width": 1.2, "clearance": 0.6}], [{"netclass": "RF_50", "pattern": "RF_*"}],
              """(rule wide (constraint track_width (min 1.2mm) (opt 1.2mm)) (condition "A.NetClass == 'RF_50'"))"""),
         make("row", row, [{"name": "RF_50", "track_width": 1.2, "clearance": 0.6}], [{"netclass": "RF_50", "pattern": "RF_*"}], """
(rule wide (constraint track_width (min 1.2mm) (opt 1.2mm)) (condition "A.NetClass == 'RF_50' && !A.intersectsCourtyard('U*')"))
(rule thin (constraint track_width (min 0.2mm) (opt 0.2mm)) (condition "A.NetClass == 'RF_50' && A.intersectsCourtyard('U*')"))
(rule apart (constraint clearance (min 0.15mm)) (condition "A.intersectsCourtyard('U*') || B.intersectsCourtyard('U*')"))
""")]
good = []
with ThreadPoolExecutor(2) as pool:
    for name, r in pool.map(check, names):
        if isinstance(r, list):
            good.append(False); print("FAIL", name, r); continue
        new = {k: v - r["before"]["errors"].get(k, 0) for k, v in r["after"]["errors"].items() if v > r["before"]["errors"].get(k, 0)}
        ok = r["after"]["unconnected"] == 0 and not new
        good.append(ok); print("PASS" if ok else "FAIL", name, "open", r["after"]["unconnected"], "new errors", new, "shut", r.get("shut"), r["seconds"], flush=True)
sys.exit(0 if all(good) else 1)
