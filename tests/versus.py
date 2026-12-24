"""Head to head with Freerouting on the same bare board, both judged by KiCad's own design rule check.

    python versus.py BOARD.kicad_pcb OUTDIR SECONDS ours|freerouting [FREEROUTING_CLI]

Run with KiCad's Python. All tracks and vias are removed first. Prints one line of JSON.
"""
import json, os, shutil, subprocess, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "plugins"))
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
import engine

board, out, secs, who = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
threads = os.environ.setdefault("PATHFINDER_THREADS", "4")
work = out / f"{board.stem}_{who}"
work.mkdir(parents=True, exist_ok=True)
bare, done = work / f"bare{board.suffix}", work / f"{board.stem}{board.suffix}"
b = pcbnew.LoadBoard(str(board))
gone = list(b.GetTracks())
for t in gone:
    b.Remove(t)
for ext in (".kicad_pro", ".kicad_dru"):
    if board.with_suffix(ext).exists():
        shutil.copy(board.with_suffix(ext), bare.with_suffix(ext))
        shutil.copy(board.with_suffix(ext), done.with_suffix(ext))
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(str(bare), b)
# After the save, which writes the project file too. KiCad's DSN export knows only the net classes, not the board's own minimums. Raise the classes so that both routers get the real rules.
for pro in (bare.with_suffix(".kicad_pro"), done.with_suffix(".kicad_pro")):
    if pro.exists():
        d = json.load(open(pro, encoding="utf-8"))
        r = d["board"]["design_settings"]["rules"]
        for c in d["net_settings"]["classes"]:
            low = {"track_width": r.get("min_track_width", 0), "clearance": r.get("min_clearance", 0), "via_drill": r.get("min_through_hole_diameter", 0)}
            for k, v in low.items():
                if k in c:
                    c[k] = max(c[k], v)
            if "via_diameter" in c:
                c["via_diameter"] = max(c["via_diameter"], r.get("min_via_diameter", 0), c.get("via_drill", 0) + 2 * r.get("min_via_annular_width", 0))
        json.dump(d, open(pro, "w", encoding="utf-8"), indent=2)
before = engine.drc(bare)
log = open(work / "log.txt", "w", encoding="utf-8")
if who == "ours":
    t0 = time.time()
    subprocess.run([sys.executable, engine.__file__, str(bare), str(done), "--time", str(secs)], stdout=log, stderr=log, check=True)
    took = time.time() - t0
else:
    dsn, ses = work / "b.dsn", work / "b.ses"
    if ses.exists():
        ses.unlink()
    # In a new process: this one still has the board's old net classes in memory.
    subprocess.run([sys.executable, "-c", "import sys, wx; wx.Log.SetActiveTarget(wx.LogStderr()); import pcbnew; "
                    "sys.exit(not pcbnew.ExportSpecctraDSN(pcbnew.LoadBoard(sys.argv[1]), sys.argv[2]))", str(bare), str(dsn)], stdout=log, stderr=log, check=True)
    t0 = time.time()
    subprocess.run([sys.argv[5], "-de", str(dsn), "-do", str(ses), "--router.max_threads=" + threads,
                    f"--router.job_timeout={secs // 3600:02}:{secs // 60 % 60:02}:{secs % 60:02}"], stdout=log, stderr=log, timeout=secs * 2 + 60)
    b = pcbnew.LoadBoard(str(bare))
    if not ses.exists() or not pcbnew.ImportSpecctraSES(b, str(ses)):
        sys.exit("no session file")
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(str(done), b)
    took = time.time() - t0
after = engine.drc(done)
b = pcbnew.LoadBoard(str(done))
tr = list(b.GetTracks())
new = {k: v - before["errors"].get(k, 0) for k, v in after["errors"].items() if v > before["errors"].get(k, 0)}
print("RESULT " + json.dumps({"board": board.stem, "router": who, "to_join": before["unconnected"], "left": after["unconnected"], "new_errors": new, "seconds": round(took, 1),
      "length": round(sum(pcbnew.ToMM(t.GetLength()) for t in tr if t.Type() != pcbnew.PCB_VIA_T)), "vias": sum(t.Type() == pcbnew.PCB_VIA_T for t in tr)}))
