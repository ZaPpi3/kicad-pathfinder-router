"""Counts routing habits a design rule check says nothing about. Run with KiCad's Python: habits.py BOARD.kicad_pcb...

sharp    tracks of one net meeting at less than 90 degrees outside a pad (etchant trap, and it looks bad)
square   corners of 90 degrees
fat      tracks wider than the surface pad they run into (heat and solder drain away, small parts stand up)
askew    tracks that leave a long narrow pad through its side, within reach of the next pad
lone     signal vias without a ground via or ground pin within 1.27 mm, on boards with a ground pour
beside   mm of track running along another net at less than twice the clearance
narrow   mm of track under the width of its net class
"""
import collections, math, sys
import wx
wx.Log.SetActiveTarget(wx.LogStderr())
import pcbnew
MM, held = pcbnew.ToMM, []


def audit(path):
    b = pcbnew.LoadBoard(path); held.append(b)
    pads = [p for f in b.GetFootprints() for p in f.Pads()]
    segs = [t for t in b.GetTracks() if t.Type() != pcbnew.PCB_VIA_T]
    vias = [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]
    pt = lambda v: (MM(v.x), MM(v.y))
    out = collections.Counter()
    cell = collections.defaultdict(list)
    for p in pads:
        bb = p.GetBoundingBox()
        for x in range(int(MM(bb.GetLeft())) - 1, int(MM(bb.GetRight())) + 2):
            for y in range(int(MM(bb.GetTop())) - 1, int(MM(bb.GetBottom())) + 2):
                cell[x, y].append(p)
    def inpad(v, layer, net):
        return next((p for p in cell[int(MM(v.x)), int(MM(v.y))] if p.GetNetCode() == net and p.IsOnLayer(layer) and p.HitTest(v)), None)
    ends = collections.defaultdict(list)
    for t in segs:
        for a, z in ((t.GetStart(), t.GetEnd()), (t.GetEnd(), t.GetStart())):
            if a != z:
                ends[t.GetNetCode(), t.GetLayer(), a.x, a.y].append((math.atan2(z.y - a.y, z.x - a.x), t))
    # an end lying part way along another track is a joint too
    grid = collections.defaultdict(list)
    for t in segs:
        (x, y), (u, v) = pt(t.GetStart()), pt(t.GetEnd()); n = int(math.hypot(u - x, v - y)) + 1
        for c in {(int((x + (u - x) * k / n) // 1), int((y + (v - y) * k / n) // 1)) for k in range(n + 1)}:
            grid[(t.GetLayer(),) + c].append(t)
    for (net, layer, x, y), v in list(ends.items()):
        p = pcbnew.VECTOR2I(x, y); c = (layer, int(MM(x) // 1), int(MM(y) // 1))
        for t in {id(t): t for dx in (-1, 0, 1) for dy in (-1, 0, 1) for t in grid.get((c[0], c[1] + dx, c[2] + dy), [])}.values():
            if t.GetNetCode() != net or p in (t.GetStart(), t.GetEnd()):
                continue
            a, z = t.GetStart(), t.GetEnd(); L = math.hypot(z.x - a.x, z.y - a.y)
            s = ((x - a.x) * (z.x - a.x) + (y - a.y) * (z.y - a.y)) / L if L else 0
            if 0 < s < L and abs((z.x - a.x) * (y - a.y) - (z.y - a.y) * (x - a.x)) / L < 2000:
                d = math.atan2(z.y - a.y, z.x - a.x); v += [(d, t), (d + math.pi, t)]
    at = {(v.GetNetCode(), v.GetPosition().x, v.GetPosition().y) for v in vias}
    for (net, layer, x, y), v in ends.items():
        if len(v) < 2 or (net, x, y) in at or inpad(pcbnew.VECTOR2I(x, y), layer, net):
            continue
        a = sorted(q[0] % (2 * math.pi) for q in v)
        gaps = [math.degrees((a[i] - a[i - 1]) % (2 * math.pi)) for i in range(len(a))]
        gaps = [g for g in gaps if g > 1]
        if gaps and min(gaps) < 88: out["sharp"] += 1
        elif len(v) == 2 and gaps and min(gaps) < 92: out["square"] += 1
    for t in segs:
        for a, z in ((t.GetStart(), t.GetEnd()), (t.GetEnd(), t.GetStart())):
            p = inpad(a, t.GetLayer(), t.GetNetCode())
            if not p or p.HitTest(z) or p.GetDrillSize().x: continue
            w, h = MM(p.GetSize().x), MM(p.GetSize().y)
            if MM(t.GetWidth()) > min(w, h) + 0.01: out["fat"] += 1
            if max(w, h) > 2 * min(w, h):
                d = math.atan2(-(z.y - a.y), z.x - a.x) - p.GetOrientation().AsRadians()
                along = abs(math.cos(d)) if w > h else abs(math.sin(d))
                close = any(q is not p and q.GetNetCode() != p.GetNetCode() and q.IsOnLayer(t.GetLayer()) and math.dist(pt(q.GetPosition()), pt(p.GetPosition())) < 2.5 * min(w, h) + 0.2 for q in cell[int(MM(a.x)), int(MM(a.y))])
                if along < 0.5 and close: out["askew"] += 1
    ground = [z for z in b.Zones() if not z.GetIsRuleArea() and "GND" in z.GetNetname().upper()]
    if ground:
        g = {z.GetNetCode() for z in ground}
        spots = [pt(v.GetPosition()) for v in vias if v.GetNetCode() in g] + [pt(p.GetPosition()) for p in pads if p.GetNetCode() in g and p.GetDrillSize().x]
        sig = [pt(v.GetPosition()) for v in vias if v.GetNetCode() not in g]
        out["vias"], out["lone"] = len(sig), sum(not any(math.dist(v, s) < 1.27 for s in spots) for v in sig)
    for t in segs:
        L, cl = MM(t.GetLength()), t.GetNetClassSlow() if hasattr(t, "GetNetClassSlow") else t.GetNet().GetNetClassSlow()
        out["mm"] += L
        if MM(t.GetWidth()) < MM(cl.GetTrackWidth()) - 0.001: out["narrow"] += L
        n = max(1, int(L / 0.5)); a, z = pt(t.GetStart()), pt(t.GetEnd()); clr = max(MM(cl.GetClearance()), MM(b.GetDesignSettings().m_MinClearance), 0.1)
        for k in range(n):
            q = (a[0] + (z[0] - a[0]) * (k + .5) / n, a[1] + (z[1] - a[1]) * (k + .5) / n)
            for o in {id(o): o for dx in (-1, 0, 1) for dy in (-1, 0, 1) for o in grid.get((t.GetLayer(), int(q[0] // 1) + dx, int(q[1] // 1) + dy), [])}.values():
                if o.GetNetCode() == t.GetNetCode(): continue
                (x, y), (u, v) = pt(o.GetStart()), pt(o.GetEnd()); l = math.hypot(u - x, v - y)
                if l < 0.5 or abs((z[0] - a[0]) * (v - y) - (z[1] - a[1]) * (u - x)) > 0.1 * l * max(L, 1e-9): continue
                s = ((q[0] - x) * (u - x) + (q[1] - y) * (v - y)) / l
                if 0 <= s <= l and abs((u - x) * (q[1] - y) - (v - y) * (q[0] - x)) / l - MM(t.GetWidth() + o.GetWidth()) / 2 < 2 * clr:
                    out["beside"] += L / n; break
    return out


if __name__ == "__main__":
    print(f"{'board':44s}" + "".join(f"{k:>8s}" for k in ("mm", "sharp", "square", "fat", "askew", "vias", "lone", "beside", "narrow")))
    for f in sys.argv[1:]:
        r = audit(f)
        print(f"{f[-44:]:44s}" + "".join(f"{r[k]:8.0f}" for k in ("mm", "sharp", "square", "fat", "askew", "vias", "lone", "beside", "narrow")), flush=True)
