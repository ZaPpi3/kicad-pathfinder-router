"""again.py BOARD OUT: "remove existing tracks first" on a board with zones, custom rules for holes and widths, spokes that lead somewhere, and a finished board left alone. KiCad's Python."""
import json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import wx
wx.DisableAsserts(); wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew

ENGINE = Path(__file__).resolve().parent.parent / "plugins" / "engine.py"
SRC, OUT = Path(sys.argv[1]), Path(sys.argv[2])


def go(name, src, rules="", strip=True):
    d = OUT / name
    d.mkdir(parents=True, exist_ok=True)
    a, r = d / "in.kicad_pcb", d / "r.json"
    shutil.copy(src, a)
    if SRC.with_suffix(".kicad_pro").exists():
        shutil.copy(SRC.with_suffix(".kicad_pro"), a.with_suffix(".kicad_pro"))
    if rules:
        a.with_suffix(".kicad_dru").write_text("(version 1)\n" + rules)
    if r.exists():
        r.unlink()
    p = subprocess.run([sys.executable, str(ENGINE), str(a), str(d / "out.kicad_pcb"), "--time", "40", "--result", str(r)] + ["--strip"] * strip, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    if p.returncode or not r.exists():
        print("FAIL", name, [l for l in p.stdout.splitlines() if "Error" in l][-1:])
        return None
    return json.load(open(r, encoding="utf-8")), d / "out.kicad_pcb"


def new(res, *kinds):
    a, b = res["after"]["errors"], res["before"]["errors"]
    return {k: v - b.get(k, 0) for k, v in a.items() if v > b.get(k, 0) and (not kinds or k in kinds)}


def spokes(path, res):
    """Tracks added for lost spokes that end on ground which holds nothing else"""
    b, bad = pcbnew.LoadBoard(str(path)), 0
    for it in res["items"][len(res["items"]) - res["propped"]:]:
        net, l, q = it["net"], it["layer"], pcbnew.VECTOR2I_MM(it["seg"][2], it["seg"][3])
        things = [t for t in list(b.GetTracks()) + list(b.GetPads()) if t.GetNetname() == net and t.IsOnLayer(l)]
        for z in b.Zones():
            if z.GetNetname() == net and z.IsOnLayer(l) and not z.GetIsRuleArea():
                f = z.GetFilledPolysList(l)
                for i in range(f.OutlineCount()):
                    if f.Contains(q, i):
                        bit = pcbnew.SHAPE_POLY_SET(f.COutline(i))
                        bad += sum(bit.Collide(t.GetEffectiveShape(l), 0) for t in things) < 3      # the pad, the spoke and one more
    return bad


ok = True
def tell(name, good, *more):
    global ok
    ok &= bool(good)
    print("PASS" if good else "FAIL", name, *more)


ground = next(z.GetNetname() for z in pcbnew.LoadBoard(str(SRC)).Zones() if not z.GetIsRuleArea() and "GND" in z.GetNetname().upper())
with ThreadPoolExecutor(2) as pool:
    strip, hole, wide = pool.map(lambda a: go(*a), [("strip", SRC), ("hole", SRC, "(rule h (constraint hole_clearance (min 0.4mm)))\n"),
                                                   ("wide", SRC, f"(rule w (constraint track_width (min 0.6mm)) (condition \"A.NetName == '{ground}'\"))\n")])
if strip:
    r, out = strip
    tell("strip", not r["after"]["unconnected"] and not set(new(r)) - {"starved_thermal"}, new(r), "spokes added", r["propped"])
    tell("spokes lead somewhere", not spokes(out, r))
    again = go("again", out, strip=False)
    tell("finished board left alone", again and not again[0]["items"])
if hole:
    tell("hole clearance rule", not new(hole[0], "hole_clearance"), new(hole[0]))
if wide:
    tell("track width rule", not new(wide[0], "track_width"), new(wide[0]))
sys.exit(0 if ok and strip and hole and wide else "FAILED")
