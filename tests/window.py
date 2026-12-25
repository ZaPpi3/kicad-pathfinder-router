"""Drives the plugin window without KiCad: open, press Route, place the tracks, save. window.py BOARD OUT FOLDER [stop|give]"""
import shutil, sys, time
from pathlib import Path
import wx
app = wx.App()
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
pcbnew.ActionPlugin.register = lambda self: None
sys.path.insert(0, str(Path(sys.argv[3])))
from pathfinder_router import action
b = pcbnew.LoadBoard(sys.argv[1])
d = action.Window(None, b)
give = "give" in sys.argv[4:]                         # keep what is there, stitching vias give way
d.clear.SetValue(not give); d.yield_.SetValue(give); d.limit.SetValue(1)
shots = []
def shot():
    if d and d.IsShown():
        r = d.GetClientSize(); bmp = wx.Bitmap(r.width, r.height); m = wx.MemoryDC(bmp); m.Blit(0, 0, r.width, r.height, wx.ClientDC(d), 0, 0); m.SelectObject(wx.NullBitmap)     # its own pixels, never the screen's
        im = bmp.ConvertToImage(); im.HasAlpha() and im.ClearAlpha(); im.SaveFile(str(Path(sys.argv[2]).parent / f"window{len(shots)}.png"), wx.BITMAP_TYPE_PNG); shots.append(1)
wx.CallLater(800, shot); wx.CallLater(1000, d.start, None); wx.CallLater(8000, shot)
if "stop" in sys.argv[4:]:
    wx.CallLater(9000, d.stop, None)
t = time.time(); ok = d.ShowModal() == wx.ID_OK
print("ended", ok, round(time.time() - t, 1), "s")
if ok:
    action.place(b, d.result, not give)
    print(action.report(d.result))
    pcbnew.SaveBoard(sys.argv[2], b)
    for e in (".kicad_pro", ".kicad_dru"):            # its rules, for the check
        if Path(sys.argv[1]).with_suffix(e).exists():
            shutil.copy(Path(sys.argv[1]).with_suffix(e), Path(sys.argv[2]).with_suffix(e))
    from pathfinder_router import engine
    print("on the open board:", engine.drc(sys.argv[2]))
