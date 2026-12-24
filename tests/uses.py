"""Ways people use it, through the engine. Run with KiCad's Python: uses.py DEMOS OUTDIR"""
import json, subprocess, sys
from pathlib import Path
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(root / "plugins"))
import engine
demos, out = Path(sys.argv[1]), Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
held = []           # boards and removed items stay referenced; freeing them upsets pcbnew
key = lambda t: (t.Type(), t.GetNetname(), t.GetLayer(), t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y)


def load(path):
    held.append(pcbnew.LoadBoard(path))
    return held[-1]


def run(src, name, *more):
    dst = out / f"{name}.kicad_pcb"
    p = subprocess.run([sys.executable, str(root / "plugins" / "engine.py"), str(src), str(dst), "--time", "20", "--result", str(out / f"{name}.json"), *more], capture_output=True, text=True)
    res = out / f"{name}.json"
    return dst, json.loads(res.read_text()) if p.returncode == 0 else p.stdout.splitlines()[-1:] + p.stderr.splitlines()[-3:]


def say(name, ok, note):
    print("\nPASS" if ok else "\nFAIL", name, note, flush=True)
    return ok


good = []
# Half the nets not routed yet: the tracks of the others must stay exactly as they were.
b = load(str(demos / "pic_programmer" / "pic_programmer.kicad_pcb"))
gone = [t for t in b.GetTracks() if t.GetNetCode() % 2]
held += gone
for t in gone:
    b.Remove(t)
kept = {key(t) for t in b.GetTracks()}
half = out / "half.kicad_pcb"
pcbnew.SaveBoard(str(half), b)
dst, r = run(half, "kept")
after = {key(t) for t in load(str(dst)).GetTracks()}
good.append(say("existing tracks kept", kept <= after and r["after"]["unconnected"] == 0 and not set(r["after"]["errors"]) - {"starved_thermal"}, (len(kept), r["after"])))
# Only two nets asked for.
src = demos / "sonde xilinx" / "sonde xilinx.kicad_pcb"
b = load(str(src))
two = sorted({p.GetNetname() for fp in b.GetFootprints() for p in fp.Pads()} - {"", "GND"})[:2]
held += list(b.GetTracks())
for t in list(b.GetTracks()):
    b.Remove(t)
bare = out / "bare.kicad_pcb"
pcbnew.SaveBoard(str(bare), b)
(out / "nets.json").write_text(json.dumps(two))
dst, r = run(bare, "two", "--nets", str(out / "nets.json"))
good.append(say("only the chosen nets", {i["net"] for i in r["items"]} <= set(two) and r["items"], sorted({i["net"] for i in r["items"]})))
# One layer only.
dst, r = run(bare, "one", "--layers", "B.Cu")
good.append(say("one layer", all(i.get("layer") == pcbnew.B_Cu for i in r["items"]) and all(r["before"]["errors"].get(k, 0) >= v for k, v in r["after"]["errors"].items() if k != "starved_thermal"), (r["before"], r["after"])))
# Habits a design rule check does not look at: tracks no wider than the pads they enter, fine pitch pads left by their ends, no sharp joints.
dst, r = run(demos / "multichannel" / "multichannel_mixer.kicad_pcb", "habits", "--strip")
p = subprocess.run([sys.executable, str(root / "tests" / "habits.py"), str(dst)], capture_output=True, text=True)      # its own process: pcbnew gets muddled after removals
head, row = [l.split() for l in p.stdout.splitlines() if l.startswith("board") or "habits.kicad_pcb" in l]
h = dict(zip(head[1:], map(float, row[1:])))
good.append(say("layout habits", r["after"]["unconnected"] == 0 and not h["fat"] + h["sharp"] and h["askew"] <= 1, ({k: round(h[k]) for k in ("fat", "sharp", "askew", "vias", "lone")}, r["stitched"], r["lone"], r["after"])))
# Nothing to do, and no outline: both must end politely.
dst, r = run(demos / "ecc83" / "ecc83-pp.kicad_pcb", "done")
good.append(say("finished board", isinstance(r, dict) and not r["items"], r if isinstance(r, list) else r["after"]))
(out / "open.kicad_pcb").write_text(bare.read_text(encoding="utf-8").replace('"Edge.Cuts")\n\t\t(uuid', '"Dwgs.User")\n\t\t(uuid'), encoding="utf-8")
dst, r = run(out / "open.kicad_pcb", "open_out")
good.append(say("no board outline", isinstance(r, dict) or "outline" in " ".join(r), r if isinstance(r, list) else r["after"]))
sys.exit(0 if all(good) else 1)
