# Copyright (c) 2026 ZaPpi3, https://github.com/ZaPpi3/kicad-pathfinder-router
# PolyForm Noncommercial License 1.0.0, see LICENSE.
"""The toolbar button: a small window, the engine in the background, tracks back onto the open board."""
import json, os, re, shutil, subprocess, sys, tempfile, threading, time
from pathlib import Path
import pcbnew
import wx
from . import engine

HERE = Path(__file__).resolve().parent
TITLE = "Pathfinder Router"


def python():
    """KiCad's own Python. Inside KiCad sys.executable can be KiCad itself."""
    d = Path(sys.executable).resolve().parent
    for p in (d / "python.exe", d / "python3", d / "python", Path(sys.prefix) / "bin" / "python3",
              Path("/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3")):
        if p.exists():
            return str(p)
    return shutil.which("python3") or shutil.which("python")


class Window(wx.Dialog):
    def __init__(self, parent, board):
        super().__init__(parent, title=TITLE, style=wx.DEFAULT_DIALOG_STYLE | wx.RESIZE_BORDER)
        self.board, self.proc, self.result, self.tmp = board, None, None, None
        self.cu = [l for l in board.GetEnabledLayers().CuStack()]
        chosen = sum(p.IsSelected() for fp in board.GetFootprints() for p in fp.Pads()) + sum(fp.IsSelected() for fp in board.GetFootprints())

        self.limit = wx.SpinCtrl(self, min=1, max=600, initial=30)
        self.limit.SetToolTip("For the routing. Filling zones and the design rule check come after it, from a few seconds to a minute or so.")
        self.only = wx.CheckBox(self, label="Only the nets of the selected parts and pads")
        self.only.Enable(bool(chosen)); self.only.SetValue(False)
        self.clear = wx.CheckBox(self, label="Remove existing tracks and vias first (locked ones stay)")
        self.stitch = wx.CheckBox(self, label="Add ground vias beside signal vias (needs ground poured on two layers)")
        self.stitch.SetValue(True)
        self.pairs = wx.CheckBox(self, label="Lay differential pairs side by side, where there is room")
        self.pairs.SetToolTip("Nets named like USB_D+ and USB_D-, or TX_P and TX_N. Width and gap come from the net class. Those that would cost a connection go as single tracks, and the report says which.")
        self.pairs.SetValue(True)
        self.yield_ = wx.CheckBox(self, label="Let ground stitching vias give way (put back where there is room)")
        self.yield_.SetToolTip("Ground vias with no track on them are taken out first. After routing, each goes back unless a new track is in its place. Locked ones stay.")
        rf = sorted({k for n in board.GetNetInfo().NetsByNetcode().values() for k in (n.GetNetClassSlow() if hasattr(n, "GetNetClassSlow") else n.GetNetClass()).GetName().split(",") if engine.is_rf(k)})
        self.rf = wx.TextCtrl(self, value=", ".join(rf))
        self.rf.SetToolTip("Net classes or nets, with commas between. Best laid by hand before routing. Those that are left are laid first: one layer, full width, no branches between pads, others kept out from underneath, ground vias alongside.")
        self.ghz = wx.SpinCtrlDouble(self, min=0.1, max=30, initial=2.4, inc=0.1); self.ghz.SetDigits(1)
        self.ghz.SetToolTip("The highest frequency on them. Ground vias go along them at most a tenth of a wavelength apart.")
        wide = engine.fifty(board, board.GetFileName())
        self.thin = wx.CheckBox(self, label="RF tracks no wider than 50 ohm needs" + (f" ({wide:g} mm on this board)" if wide else " (the board file does not give its layers)"))
        self.thin.SetToolTip("Worked out for the top layer over the nearest ground plane. Never narrower than the board's rules allow. Leave it off if ground is cleared from under them.")
        self.thin.Enable(bool(wide))
        self.layers = wx.CheckListBox(self, choices=[board.GetLayerName(l) for l in self.cu], size=(-1, min(6, len(self.cu)) * 24 + 8))
        for i, on in enumerate(self.usual()):
            self.layers.Check(i, on)
        self.stage = wx.StaticText(self, label="Track widths, clearances and vias come from the board's net classes and custom rules.\nExisting tracks are kept and routed around.")
        odd = engine.mismatch(board, board.GetFileName())
        self.warn = wx.StaticText(self, label=odd + "\nNew tracks follow the settings. If those are wrong (is the project file missing?), put them right in Board Setup, Net Classes, before you route." if odd else "")
        self.warn.SetForegroundColour(wx.Colour(176, 80, 0)); self.warn.Wrap(430); self.warn.Show(bool(odd))
        self.bar = wx.Gauge(self, range=100)
        self.clock = wx.StaticText(self, label="")
        self.timer = wx.Timer(self)
        self.Bind(wx.EVT_TIMER, self.tick, self.timer)
        self.go = wx.Button(self, label="Route")
        self.close = wx.Button(self, wx.ID_CANCEL, "Close")

        row = wx.BoxSizer(wx.HORIZONTAL)
        row.Add(wx.StaticText(self, label="Time limit in minutes (stops sooner when done or stuck)"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 8)
        row.Add(self.limit)
        radio = wx.BoxSizer(wx.HORIZONTAL)
        radio.Add(wx.StaticText(self, label="RF nets or classes"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 8); radio.Add(self.rf, 1, wx.RIGHT, 8)
        radio.Add(wx.StaticText(self, label="up to GHz"), 0, wx.ALIGN_CENTER_VERTICAL | wx.RIGHT, 8); radio.Add(self.ghz)
        buttons = wx.BoxSizer(wx.HORIZONTAL)
        buttons.AddStretchSpacer(); buttons.Add(self.go, 0, wx.RIGHT, 8); buttons.Add(self.close)
        s = wx.BoxSizer(wx.VERTICAL)
        for w in (row, self.only, self.clear, self.yield_, self.stitch, self.pairs, radio, self.thin, wx.StaticText(self, label="Layers to route on"), self.layers, self.warn, self.stage, self.bar, self.clock, buttons):
            s.Add(w, 1 if w is self.stage else 0, wx.EXPAND | wx.ALL, 8)
        self.SetSizerAndFit(s)
        self.SetSize((460, max(420, self.GetSize().y)))
        self.CentreOnParent()
        self.go.SetDefault()
        self.go.Bind(wx.EVT_BUTTON, self.start)
        self.close.Bind(wx.EVT_BUTTON, self.stop)
        self.Bind(wx.EVT_CLOSE, self.stop)

    def usual(self):
        """Outer layers, and inner ones that are not mostly filled with a plane."""
        area = lambda z: z.Outline().Area()
        bb = self.board.GetBoardEdgesBoundingBox()
        whole = max(1.0, float(bb.GetWidth()) * bb.GetHeight())
        for l in self.cu:
            full = sum(area(z) for z in self.board.Zones() if z.IsOnLayer(l) and not z.GetIsRuleArea())
            yield l in (pcbnew.F_Cu, pcbnew.B_Cu) or (self.board.GetLayerType(l) != pcbnew.LT_POWER and full < 0.5 * whole)

    def start(self, _):
        picked = [i for i in range(len(self.cu)) if self.layers.IsChecked(i)]
        if not picked:
            return wx.MessageBox("Choose at least one layer.", TITLE, wx.OK | wx.ICON_INFORMATION, self)
        self.tmp = Path(tempfile.mkdtemp(prefix="pathfinder_"))
        name = Path(self.board.GetFileName() or "board.kicad_pcb").name
        work = self.tmp / name
        # A copy as it is on screen now, unsaved changes included. The open board is not touched until the end.
        pcbnew.SaveBoard(str(work), self.board, True)
        for ext in (".kicad_pro", ".kicad_dru"):
            real = Path(self.board.GetFileName()).with_suffix(ext)
            if self.board.GetFileName() and real.exists():
                shutil.copy(real, work.with_suffix(ext))
        cmd = [python(), str(HERE / "engine.py"), str(work), str(self.tmp / ("routed_" + name)), "--minutes", str(self.limit.GetValue()),
               "--result", str(self.tmp / "result.json"), "--stop", str(self.tmp / "stop")]
        if picked != [i for i, on in enumerate(self.usual()) if on]:
            cmd += ["--layers", ",".join(pcbnew.LayerName(self.cu[i]) for i in picked)]
        if self.only.GetValue():
            nets = {p.GetNetname() for fp in self.board.GetFootprints() for p in fp.Pads() if p.IsSelected() or fp.IsSelected()} - {""}
            (self.tmp / "nets.json").write_text(json.dumps(sorted(nets)), encoding="utf-8")
            cmd += ["--nets", str(self.tmp / "nets.json")]
        if self.clear.GetValue():
            cmd.append("--strip")
        if not self.stitch.GetValue():
            cmd.append("--no-stitch")
        if not self.pairs.GetValue():
            cmd.append("--no-pairs")
        if self.yield_.GetValue():
            cmd.append("--give-way")
        if self.thin.GetValue():
            cmd.append("--rf-50")
        cmd += ["--rf", self.rf.GetValue().strip(), "--ghz", f"{self.ghz.GetValue():.1f}"]
        for w in (self.go, self.limit, self.only, self.clear, self.yield_, self.stitch, self.pairs, self.rf, self.ghz, self.thin, self.layers):
            w.Disable()
        self.close.SetLabel("Stop")
        self.began, self.last = time.time(), ""
        self.timer.Start(1000)
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONHOME", "PYTHONPATH")} if os.name == "nt" else None
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", env=env,
                                     **({"creationflags": 0x08000000} if os.name == "nt" else {}))
        threading.Thread(target=self.listen, daemon=True).start()

    def listen(self):
        tail = []
        for line in self.proc.stdout:
            line = line.strip()
            if line and "memory leak" not in line and "image handler" not in line:
                tail = (tail + [line])[-6:]
            wx.CallAfter(self.show, line)
        self.proc.wait()
        wx.CallAfter(self.finish, tail)

    def show(self, line):
        if not self:
            return
        f = line.split()
        if line.startswith("STAGE"):
            self.say(line[6:])
        elif line.startswith("ROUND") and len(f) == 5:
            left = int(f[2])
            self.say(f"Round {int(f[1]) + 1}: {left} nets still in each other's way" if left else "Every net has its own way through")
        elif line.startswith("FINISH") or line.startswith("LEFT"):
            self.say(f"Working on the last {f[1]}" if f[1] != "0" else "Every net has its own way through")
        elif line.startswith("TIDY"):
            self.say("Shortening tracks and saving vias")
        elif line.startswith("POUR"):
            self.say(f"Joining {f[1]} places where tracks cut a zone")

    def tick(self, _):
        t = int(time.time() - self.began)
        self.bar.SetValue(min(100, t * 100 // (self.limit.GetValue() * 60)))
        self.clock.SetLabel(f"{t // 60}:{t % 60:02d} of {self.limit.GetValue()}:00")

    def say(self, text):
        self.stage.SetLabel(text)
        self.Layout()

    def finish(self, tail):
        if not self:
            return
        self.timer.Stop()
        f = self.tmp / "result.json"
        if f.exists():
            self.result = json.loads(f.read_text(encoding="utf-8"))
            self.EndModal(wx.ID_OK)
            return
        err = next((l[6:] for l in tail if l.startswith("ERROR")), "\n".join(tail) or "The router stopped without a word.")
        wx.MessageBox(err, TITLE, wx.OK | wx.ICON_ERROR, self)
        self.EndModal(wx.ID_CANCEL)

    def stop(self, _):
        if self.proc and self.proc.poll() is None:
            (self.tmp / "stop").write_text("")          # the router hands over what it has so far
            self.say("Stopping, and keeping what is done")
            self.close.Disable()
            return
        self.EndModal(wx.ID_CANCEL)


def place(board, res, clear):
    """Put the finished tracks on the open board, in one group that can be deleted in one go."""
    off = set(res["off"])
    old = [t for t in board.GetTracks() if clear and not t.IsLocked() or t.m_Uuid.AsString() in off]
    for t in old:                                       # not Delete(): that frees them, and KiCad still wants them for its undo list
        board.Remove(t)
    engine.GONE.extend(old + (engine.bare_drops(board) if clear else []))
    if not res["items"]:
        return pcbnew.Refresh()
    group = pcbnew.PCB_GROUP(board)
    group.SetName(TITLE + time.strftime(" %Y-%m-%d %H:%M"))
    board.Add(group)
    nets = {n.GetNetname(): c for c, n in board.GetNetInfo().NetsByNetcode().items()}
    for it in res["items"]:
        t = engine.make(board, it, nets[it["net"]])
        board.Add(t)
        group.AddItem(t)
    if board.Zones():
        had, _ = engine.untie(board)                     # or KiCad would hang here
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
        for z, was in had:
            z.SetAssignedPriority(was)
    pcbnew.Refresh()


def report(res):
    if res.get("finished"):
        return "Everything is connected already, so nothing was added."
    a, b = res["after"], res["before"]
    t = int(res["seconds"])
    took = f"{t // 60} min {t % 60} s" if t >= 60 else f"{t} s"
    lines = [f"{sum('seg' in i for i in res['items'])} track pieces and {sum('via' in i for i in res['items'])} vias in {took}."]
    if a and b:
        lines.append(f"Connections left to make: {a['unconnected']} of {b['unconnected']}.")
        new = {k: v - b["errors"].get(k, 0) for k, v in a["errors"].items() if v > b["errors"].get(k, 0)}
        lines.append("Design rule check: no new errors." if not new else "New design rule errors: " + ", ".join(f"{v} {k.replace('_', ' ')}" for k, v in new.items()) + ".")
    else:
        lines.append("kicad-cli was not found, so run the design rule check yourself.")
    lay = sorted(set(res["missing"]) & set((res.get("rf") or {}).get("nets", ())))
    if lay:
        lines.append("RF nets to lay by hand: " + ", ".join(lay) + ".")
    if res["missing"]:
        other = sorted(set(res["missing"]) - set(lay))
        if other:
            lines.append("No way through for: " + ", ".join(other[:12]) + (" and more." if len(other) > 12 else "."))
        pins = sorted({p for v in res["shut"].values() for p in v})
        if pins:
            lines.append("No track of the net class width and clearance fits out of these pins: " + ", ".join(pins[:20]) + (" and more." if len(pins) > 20 else ".") + " A narrower track or a smaller clearance for their nets would let them out.")
            if res["loose"] and not res["lifted"]:
                lines.append(f"There are {res['loose']} ground stitching vias on the board, and some may be in the way. Try again with \"Let ground stitching vias give way\" ticked.")
        if res["spare"]:
            lines.append("Layers not routed on: " + ", ".join(res["spare"]) + ". Ticking one or two of them gives more room, at the cost of cutting into any plane there.")
    if res["missing"] and res.get("finer"):
        lines.append(res["finer"] + " With the smaller sizes more may fit: see Board Setup, Net Classes.")
    if res.get("tied"):
        lines.append("Copper areas side by side with the same priority: " + ", ".join(res["tied"]) + ". KiCad can hang when it fills them. Give them different priorities in their properties before you fill or check this board.")
    if res["adrift"]:
        lines.append(f"Vias from before that touch nothing now, counted by KiCad as not connected: {len(res['adrift'])}, at " + ", ".join(f"{x:g} / {y:g}" for _, x, y in res["adrift"][:6]) + (" and more." if len(res["adrift"]) > 6 else ".") + " Delete them if they are not needed.")
    if res["inner"]:
        lines.append("Some nets fitted only through a second ground layer: " + ", ".join(f"{v:g} mm on {l}" for l, v in res["inner"].items()) + ".")
    some = lambda v, n=12: ", ".join(v[:n]) + (" and more" if len(v) > n else "")
    r = res.get("rules")
    if r:
        lines.append(f"Custom rules followed: {r['followed']}." + (f" Not looked at while routing, so check these yourself (lengths, pairs, spacing of holes): {some(r['skipped'])}." if r["skipped"] else "")
                     + (f" Partly understood, taken at their strictest: {some(r['vague'])}." if r["vague"] else ""))
    r = res.get("rf")
    if r:
        faults = [f"changed layer: {some(r['vias'])}"] * bool(r["vias"]) + [f"have another net crossing them on the next layer: {some(r['crossed'])}"] * bool(r["crossed"])
        lines.append((f"RF nets laid first: {len(r['nets'])}. " if r["nets"] else "RF nets: ") + ("These " + "; these ".join(faults) + "." if faults else "None changes layer or has another net crossing underneath.")
                     + (f" At {r['bare']} places there was no room for a ground via within {r['fence']:g} mm." if r["bare"] else "")
                     + (f" Ground copper is best kept a track width away, their clearance is less than that: {some(r['close'])}." if r["close"] else ""))
        if r.get("width"):
            lines.append(f"RF tracks were kept to {r['width']:g} mm, 50 ohm over the nearest ground plane, where the rules allow it. That is an estimate, so have it checked.")
    for ref, nets in res["under"].items():
        lines.append(f"Under the crystal {ref}, for want of another way: " + ", ".join(nets[:12]) + ".")
    if res["propped"]:
        lines.append(f"Short tracks or vias added where the thermal spokes between a pad and its copper area were cut: {res['propped']}.")
    if res["stitched"]:
        lines.append(f"Ground vias added beside signal vias{' and along RF tracks' if res.get('rf') else ''}: {res['stitched']}." + (f" Signal vias with no room for one: {res['lone']}." if res["lone"] else ""))
    if res["lifted"]:
        lines.append(f"Ground stitching vias taken out: {res['lifted']}. Put back: {res['lifted'] - len(res['off'])}.")
    if res["narrow"]:
        lines.append("Narrower than their net class in places, to get to tight pins: " + ", ".join(f"{n} ({v:g} mm)" for n, v in sorted(res["narrow"].items(), key=lambda q: -q[1])[:12]) + ".")
    short = lambda n: n.rstrip("+Pp").rstrip("_") or n
    if res.get("coupled"):
        lines.append("Differential pairs laid side by side: " + "; ".join(f"{short(p)} {mm:g} mm, one is {abs(a_ - b_):.1f} mm longer" for p, _, mm, a_, b_ in res["coupled"][:12]) + (" and more" if len(res["coupled"]) > 12 else "")
                     + ". Lengths are not matched, so check them where that matters.")
    single = [p[0] for p in res["pairs"] if p[0] not in {c[0] for c in res.get("coupled", ())}]
    if single:
        lines.append("These look like differential pairs but went as two single tracks: " + some(list(map(short, single)), 10) + ".")
    return "\n\n".join(lines).replace("{slash}", "/")


class PathfinderRouter(pcbnew.ActionPlugin):
    def defaults(self):
        self.name = TITLE
        self.category = "Routing"
        self.description = "Autoroute the board, or the selected parts, inside KiCad"
        self.show_toolbar_button = True
        self.icon_file_name = str(HERE / "icon.png")

    def Run(self):
        board = pcbnew.GetBoard()
        parent = next((w for w in wx.GetTopLevelWindows() if w.GetName() == "PcbFrame"), None)
        d = Window(parent, board)
        try:
            if d.ShowModal() == wx.ID_OK and d.result:
                place(board, d.result, d.clear.GetValue())
                wx.MessageBox(report(d.result), TITLE, wx.OK | wx.ICON_INFORMATION, parent)
        finally:
            if d.tmp:
                shutil.rmtree(d.tmp, ignore_errors=True)
            d.Destroy()
