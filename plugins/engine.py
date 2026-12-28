# Copyright (c) 2026 ZaPpi3, https://github.com/ZaPpi3/kicad-pathfinder-router
# PolyForm Noncommercial License 1.0.0, see LICENSE.
"""Routes a copy of a board. Runs in its own process with KiCad's Python, so KiCad itself stays usable.

    python engine.py BOARD.kicad_pcb OUT.kicad_pcb [--time 120] [--grid 0.1] [--nets nets.json]
                     [--layers F.Cu,B.Cu] [--strip] [--result result.json] [--stop FILE]
"""
import argparse, functools, itertools, json, math, os, re, shutil, subprocess, sys, tempfile, threading, time
from collections import Counter
from pathlib import Path
import pcbnew
import wx
if __name__ == "__main__":
    wx.Log.SetActiveTarget(wx.LogStderr())      # or a missing font puts up a message box and waits for a click
    wx.DisableAsserts()                         # and so does anything KiCad finds odd about a board

HERE = Path(__file__).resolve().parent
try:
    from . import places
except ImportError:                             # run as a program
    import places
MM = pcbnew.ToMM
MASKS = pcbnew.ERROR_OUTSIDE
ERR = pcbnew.FromMM(0.005)
NOWIN = {"creationflags": 0x08000000} if os.name == "nt" else {}


def say(*a):
    print(*a, flush=True)


def core():
    """The router program: shipped, or built here once if there is a C++ compiler."""
    env = os.environ.get("PATHFINDER_ROUTER")
    if env:
        return env
    name = {"win32": "pathfinder-router-windows-x64.exe", "darwin": "pathfinder-router-macos"}.get(sys.platform, "pathfinder-router-linux-x64")
    shipped = HERE / "bin" / name
    if shipped.exists():
        if os.name != "nt" and not os.access(shipped, os.X_OK):
            shipped.chmod(0o755)
        return str(shipped)
    src = next((p for p in (HERE / "router.cpp", HERE.parent / "src" / "router.cpp") if p.exists()), None)
    cxx = next((c for c in ("c++", "g++", "clang++") if shutil.which(c)), None)
    if not src or not cxx:
        raise SystemExit("ERROR no router program for this system, and no C++ compiler to build it with. See the README.")
    out = Path.home() / ".cache" / "kicad-pathfinder-router" / name
    if not out.exists() or out.stat().st_mtime < src.stat().st_mtime:
        out.parent.mkdir(parents=True, exist_ok=True)
        say("STAGE Building the router (once)")
        subprocess.run([cxx, "-O3", "-std=c++17", "-o", str(out), str(src)], check=True, **NOWIN)
    return str(out)


def find_cli():
    d = Path(sys.executable).resolve().parent
    for p in (d / "kicad-cli.exe", d / "kicad-cli", d.parent / "MacOS" / "kicad-cli", Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")):
        if p.exists():
            return str(p)
    return shutil.which("kicad-cli")


# What a router cannot change. Leaving these out makes the check three times as fast.
IDLE = """lib_footprint_issues lib_footprint_mismatch silk_overlap silk_edge_clearance text_height text_thickness text_on_edge_cuts
    nonmirrored_text_on_back_layer mirrored_text_on_front_layer courtyards_overlap malformed_courtyard missing_courtyard pth_inside_courtyard npth_inside_courtyard
    footprint_type_mismatch footprint_symbol_mismatch footprint_symbol_field_mismatch footprint_filters_mismatch duplicate_footprints missing_footprint
    extra_footprint net_conflict unresolved_variable""".split()


def drc(path):
    """(errors other than unconnected, unconnected) by KiCad's own check, or None. On a copy, with the tests that have nothing to do with routing off."""
    cli = find_cli()
    if not cli:
        return None
    path = Path(path)
    out, tmp = str(path) + ".drc.json", Path(tempfile.mkdtemp(prefix="pathfinder_"))
    try:
        copy = path
        try:
            d = json.load(open(path.with_suffix(".kicad_pro"), encoding="utf-8"))
            how = d["board"]["design_settings"].setdefault("rule_severities", {})
            how.update({k: "ignore" for k in [*IDLE, *(k for k, v in how.items() if v != "error")]})      # only errors are read below
            for f in (path, path.with_suffix(".kicad_dru")):
                if f.exists():
                    shutil.copy(f, tmp / f.name)
            json.dump(d, open((tmp / path.name).with_suffix(".kicad_pro"), "w", encoding="utf-8"))
            copy = tmp / path.name
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            pass                                        # no project file, or an odd one: the whole check then
        subprocess.run([cli, "pcb", "drc", "--severity-error", "--format", "json", "-o", out, str(copy)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **NOWIN)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    try:
        d = json.load(open(out, encoding="utf-8"))
    except OSError:
        return None
    kinds = {}
    for v in d["violations"]:
        kinds[v["type"]] = kinds.get(v["type"], 0) + 1
    open_ = [m.group(1) for u in d["unconnected_items"] for m in [re.search(r"\[(.*)\]", u["items"][0]["description"] if u.get("items") else "")] if m]
    return {"errors": kinds, "unconnected": len(d["unconnected_items"]), "nets": dict(Counter(open_))}


def to_join(b):
    """Open connections on the board. The check stops listing them at 499."""
    b.BuildConnectivity()
    return b.GetConnectivity().GetUnconnectedCount(False)


def polys(s):
    for i in range(s.OutlineCount()):
        o = s.Outline(i)
        yield [(MM(o.CPoint(k).x), MM(o.CPoint(k).y)) for k in range(o.PointCount())]


def fifty(b, path):
    """Track width for 50 ohm on the top layer over the nearest ground plane, from the layers in the board file. None if it does not say."""
    try:
        text = open(path, encoding="utf-8").read(400000)
    except OSError:
        return None
    o = pcbnew.SHAPE_POLY_SET()
    if "(stackup" not in text or not b.GetBoardPolygonOutlines(o, True):
        return None
    planes = {l for z in b.Zones() if not z.GetIsRuleArea() and "GND" in z.GetNetname().upper() and z.Outline().Area() > 0.5 * o.Area() for l in z.GetLayerSet().CuStack()}
    text = text[text.index("(stackup"):]
    h, t, er = 0, 0, []
    for m in re.finditer(r'\(layer\s+"([^"]+)"(.*?)(?=\(layer\s|\(copper_finish|\Z)', text, re.S):
        thick = sum(float(v) for v in re.findall(r"\(thickness\s+([\d.]+)", m.group(2)))
        if m.group(1).endswith(".Cu"):
            if t and b.GetLayerID(m.group(1)) in planes:
                break
            h += thick if t else 0
            t = t or thick or 0.035
        elif t:
            h += thick
            er += [float(v) for v in re.findall(r"\(epsilon_r\s+([\d.]+)", m.group(2))]
    else:
        return None
    if not h or not er:
        return None
    er = sum(er) / len(er)

    def ohms(w):                                        # Hammerstad and Jensen
        u, k = w / h, t / h
        u += k / math.pi * math.log(1 + 4 * math.e / (k / math.tanh(math.sqrt(6.517 * u)) ** 2)) * (1 + 1 / math.cosh(math.sqrt(er - 1))) / 2
        f = 6 + (2 * math.pi - 6) * math.exp(-(30.666 / u) ** 0.7528)
        return 60 * math.log(f / u + math.sqrt(1 + 4 / u / u)) / math.sqrt((er + 1) / 2 + (er - 1) / 2 / math.sqrt(1 + 12 / u))
    lo, hi = 0.01, 20 * h
    for _ in range(50):
        lo, hi = ((lo + hi) / 2, hi) if ohms((lo + hi) / 2) > 50 else (lo, (lo + hi) / 2)
    return round(lo, 2)


def is_rf(netclass):
    return re.search(r"(?<![A-Za-z])RF(?![A-Za-z])", netclass, re.I) is not None


def fmt(pts):
    return f"{len(pts)} " + " ".join(f"{x:.4f} {y:.4f}" for x, y in pts)


def shape(it, layer):
    s = pcbnew.SHAPE_POLY_SET()
    it.TransformShapeToPolygon(s, layer, 0, ERR, MASKS)
    return s


class Exporter:
    def __init__(self, b, args, nets, custom=None):
        self.b, self.args, self.nets, self._grid, self.custom, self.P = b, args, nets, None, custom, None
        self._pads, self.partial, self.focus, self.necks, self.coupled = {}, set(), None, [], {}
        self.cu = list(b.GetEnabledLayers().CuStack())
        self.ds = b.GetDesignSettings()
        o = pcbnew.SHAPE_POLY_SET()
        if not b.GetBoardPolygonOutlines(o, True) or not o.OutlineCount():
            raise SystemExit("ERROR the board needs a closed outline on Edge.Cuts")
        self.outline = []
        for i in range(o.OutlineCount()):
            for ring in [o.Outline(i)] + [o.Hole(i, j) for j in range(o.HoleCount(i))]:
                self.outline.append([(MM(ring.CPoint(k).x), MM(ring.CPoint(k).y)) for k in range(ring.PointCount())])
        xs, ys = [p[0] for r in self.outline for p in r], [p[1] for r in self.outline for p in r]
        self.box = min(xs), min(ys), max(xs), max(ys)
        area = (self.box[2] - self.box[0]) * (self.box[3] - self.box[1])
        self.pours, self.parts, self.solid, self.rules = [], [], [], []
        planes = {}
        zones = list(b.Zones()) + [z for fp in b.GetFootprints() for z in fp.Zones()]
        for z in zones:
            if z.GetIsRuleArea():
                self.rules.append(z)
            elif not z.IsTeardropArea():
                a = MM(MM(z.Outline().Area()))
                small = a < 0.5 * area                  # only a pour over most of the board can be trusted to join its pads
                local = a < 0.05 * area
                if small and not local:
                    self.partial.add(z.GetNetCode())    # tracks do the joining, the pour adds to them
                    self.parts.append(z)
                elif small:                             # counted as copper, unless other nets' pads sit in it
                    if not any(self.under(z.Outline(), l) - {z.GetNetCode()} for l in self.cu if z.IsOnLayer(l)):
                        self.solid.append(z)
                else:
                    self.pours.append(z)
                    for l in self.cu:
                        if z.IsOnLayer(l):
                            planes[l] = planes.get(l, 0) + a
        # Inner layers that are power planes, by type or by being mostly pour, are not routed on.
        if args.layers:
            want = args.layers.split(",")
            self.routed = [l for l in self.cu if b.GetLayerName(l) in want or pcbnew.LayerName(l) in want]
            if not self.routed:
                raise SystemExit("ERROR none of those layers exist")
        else:
            outer = (pcbnew.F_Cu, pcbnew.B_Cu)
            self.routed = [l for l in self.cu if l in outer or (b.GetLayerType(l) != pcbnew.LT_POWER and planes.get(l, 0) < 0.5 * area)]
        # Ground on several inner layers: one stays whole, the others may take the nets that fit nowhere else.
        self.spare, kept = [], {}
        for l in self.cu if not args.layers else ():
            if l not in self.routed and b.GetLayerType(l) != pcbnew.LT_POWER:
                on = {z.GetNetCode() for z in self.pours if z.IsOnLayer(l)}
                if on and on <= set(kept):
                    self.spare.append(l)
                kept.update(dict.fromkeys(on, l))
        self.find_rf()
        if self.rf:                                     # their return current runs in those layers
            self.spare = []
        self.cap = fifty(b, args.board) if getattr(args, "rf_50", False) else None
        self.classes()
        self.find_crystals()
        ground = Counter(n for n, _ in {(z.GetNetCode(), l) for z in self.pours if "GND" in z.GetNetname().upper() for l in self.cu if z.IsOnLayer(l)})
        self.ground = {n for n, k in ground.most_common(1) if k > 1 and n in self.of and not args.no_stitch}

    def classes(self):
        d, self.cls, self.of = self.ds, [], {}
        if self.custom:
            wanted = [c for c, n in self.b.GetNetInfo().NetsByNetcode().items() if c > 0 and (self.nets is None or n.GetNetname() in self.nets)]
            if not wanted:
                raise SystemExit("ERROR nothing to route")
            self.P = places.Places(self.b, self.custom, self.cu, wanted, self.box, {c: self.cap for c in self.rf} if self.cap else None)
            self.cls, self.of = self.P.classes(), {c: self.P.of_sig[self.P.sig_of[c]] for c in wanted}
            return
        floor = MM(d.m_TrackMinWidth) or 0.15
        keys = {}

        def add(w, c, v, h, alt):
            k = (round(w, 6), round(c, 6), round(v, 6), round(h, 6), alt)
            if k not in keys:
                keys[k] = len(self.cls)
                self.cls.append(k)
            return keys[k]
        for code, net in self.b.GetNetInfo().NetsByNetcode().items():
            if code <= 0 or (self.nets is not None and net.GetNetname() not in self.nets):
                continue
            n = net.GetNetClassSlow() if hasattr(net, "GetNetClassSlow") else net.GetNetClass()
            w = max(min(MM(n.GetTrackWidth()), self.cap if self.cap and code in self.rf else 1e9), MM(d.m_TrackMinWidth))
            c = max(MM(n.GetClearance()), MM(d.m_MinClearance))
            h = max(MM(n.GetViaDrill()), MM(d.m_MinThroughDrill))
            v = max(MM(n.GetViaDiameter()), MM(d.m_ViasMinSize), h + 2 * MM(d.m_ViasMinAnnularWidth))
            alt = add(floor, c, v, h, -1) if w > floor + 0.001 else -1
            self.of[code] = add(w, c, v, h, alt)
        if not self.of:
            raise SystemExit("ERROR nothing to route")

    def full(self, it):
        """The width a track of ours should have where it is."""
        return self.P.sizes(self.P.item(it["track"], it["layer"]))[0] if self.P else self.cls[self.of[it["net"]]][0]

    def weight(self, layer):
        """Of two outer layers with ground poured on both, keep tracks off the one with fewer parts: it is the return path."""
        ground = [l for l in self.routed if any(z.IsOnLayer(l) and "GND" in z.GetNetname().upper() for z in self.pours)]
        if layer not in ground or len(self.cu) > 2:
            return 1
        parts = {l: sum(fp.GetLayer() == l for fp in self.b.GetFootprints()) for l in self.routed}
        return 1.3 if parts[layer] == min(parts.values()) and (layer == pcbnew.B_Cu or len(set(parts.values())) > 1) else 1

    def find_crystals(self):
        """Crystals want short tracks, no layer changes and no strangers underneath."""
        self.crystals, self.crystal_nets = [], set()
        for fp in self.b.GetFootprints():
            name = f"{fp.GetFPIDAsString()} {fp.GetValue()}".lower()
            nets = {p.GetNetCode() for p in fp.Pads() if p.GetNetCode() > 0 and "GND" not in p.GetNetname().upper()}
            if len(nets) == 2 and ("crystal" in name or "xtal" in name or "resonator" in name or (re.match(r"[XY]\d", fp.GetReference()) and "hz" in name)):
                self.crystal_nets |= nets
                own = {p.GetNetCode() for p in fp.Pads() if p.GetNetCode() > 0}
                self.crystals.append((fp.GetReference(), own, box(fp, 0), box(fp, pcbnew.FromMM(0.5))))

    def find_rf(self):
        """Nets to treat as transmission lines: named by the user, or by default those in a net class with RF in its name."""
        ask = self.args.rf
        names = [a.strip() for a in (ask or "").split(",") if a.strip()]
        self.rf = set()
        for c, net in self.b.GetNetInfo().NetsByNetcode().items():
            if c <= 0 or any(z.GetNetCode() == c for z in self.pours):
                continue
            kinds = (net.GetNetClassSlow() if hasattr(net, "GetNetClassSlow") else net.GetNetClass()).GetName().split(",")
            if any(map(is_rf, kinds)) if ask is None else any(places.like(k, a) for a in names for k in kinds + [net.GetNetname()]):
                self.rf.add(c)
        self.fence = min(20, max(2, 14.5 / max(self.args.ghz, 0.1)))        # a tenth of a wavelength in FR4

    def beside_rf(self):
        """Areas round and under the RF tracks on the board, for others to stay out of: [(layer mask, cost, polygon)]"""
        near, under = {}, {}
        for t in self.b.GetTracks():
            if t.GetNetCode() not in self.rf or t.Type() == pcbnew.PCB_VIA_T:
                continue
            i, s = self.cu.index(t.GetLayer()), pcbnew.SHAPE_POLY_SET()
            t.TransformShapeToPolygon(s, t.GetLayer(), t.GetWidth(), ERR, MASKS)
            s.ClearArcs()
            near.setdefault(i, pcbnew.SHAPE_POLY_SET()).BooleanAdd(s)
            for way in (-1, 1):                         # down to the first plane, that one shields what is behind it
                j = i + way
                while 0 <= j < len(self.cu) and self.cu[j] in self.routed:
                    under.setdefault(j, pcbnew.SHAPE_POLY_SET()).BooleanAdd(s)
                    j += way
        out = []
        for cost, areas in ((4, near), (40, under)):
            for i, s in areas.items():
                s.Fracture()
                out += [(1 << i, cost, q) for q in polys(s)]
        return out

    def hole(self):
        """Room from the copper of others to a hole of ours, the most that any rule asks."""
        return max(MM(self.ds.m_HoleClearance), self.P.hole() if self.P else 0)

    def thermal(self, z, p):
        """Is this pad held by spokes?"""
        how = p.GetLocalZoneConnection()
        how = z.GetPadConnection() if how == pcbnew.ZONE_CONNECTION_INHERITED else how
        return how == pcbnew.ZONE_CONNECTION_THERMAL or how == pcbnew.ZONE_CONNECTION_THT_THERMAL and p.GetDrillSize().x > 0

    def spokes(self):
        """Where the pour holds on to its pads: tracks of others cost more there, the most where a pad has none to spare. [(layer mask, cost, net, polygon)]"""
        out, pads = [], {}
        cell = pcbnew.FromMM(2)
        for fp in self.b.GetFootprints():
            for p in fp.Pads():
                bb = p.GetBoundingBox()
                for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1):
                    for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1):
                        pads.setdefault((x, y), []).append(p)
        w, c = self.cls[Counter(self.of.values()).most_common(1)[0][0]][:2]
        for z in self.pours:
            least = max(self.ds.m_MinResolvedSpokes, 1)
            for l in self.routed:
                if not z.IsOnLayer(l):
                    continue
                for p in self.touching(z.Outline(), l):
                    if p.GetNetCode() != z.GetNetCode():
                        continue
                    if not self.thermal(z, p):
                        continue
                    gap, wide = MM(p.GetLocalThermalGapOverride() or z.GetThermalReliefGap()), MM(p.GetLocalThermalSpokeWidthOverride() or z.GetThermalReliefSpokeWidth())
                    at, turn, s = p.ShapePos(l), p.GetOrientation().AsRadians() + math.radians(p.GetThermalSpokeAngle().AsDegrees() if hasattr(p.GetThermalSpokeAngle(), "AsDegrees") else 90), shape(p, l)
                    clr, free = max(MM(z.GetOwnClearance(l)), c), []
                    for k in range(4):
                        ux, uy = math.cos(turn + k * math.pi / 2), -math.sin(turn + k * math.pi / 2)
                        edge = 0
                        while s.Collide(pcbnew.VECTOR2I(int(at.x + ux * pcbnew.FromMM(edge)), int(at.y + uy * pcbnew.FromMM(edge)))) and edge < 20:
                            edge += 0.05
                        end = edge + gap + MM(z.GetMinThickness())
                        tip = pcbnew.VECTOR2I(int(at.x + ux * pcbnew.FromMM(end)), int(at.y + uy * pcbnew.FromMM(end)))
                        core = pcbnew.SHAPE_SEGMENT(at, tip, pcbnew.FromMM(wide))
                        near = {id(q): q for x in (-1, 0, 1) for y in (-1, 0, 1) for q in pads.get((tip.x // cell + x, tip.y // cell + y), ()) if q.IsOnLayer(l) and q.GetNetCode() != p.GetNetCode()}
                        if any(q.GetEffectiveShape(l).Collide(core, pcbnew.FromMM(clr) - 1000) for q in near.values()):
                            continue                    # another pad is in the way as it is
                        a, e, h = max(edge - 0.1, 0), end + clr + w / 2, wide / 2 + clr + w / 2
                        free.append([(MM(at.x) + ux * i - uy * j, MM(at.y) + uy * i + ux * j) for i, j in ((a, -h), (e, -h), (e, h), (a, h))])
                    spare = len(free) - least
                    if spare >= 0:
                        out += [(1 << self.cu.index(l), (8, 3, 1)[min(spare, 2)], p.GetNetCode(), q) for q in free]
        return out

    def pins_free(self):
        """Areas round the pads of other nets, for the RF tracks to stay out of where they can: [(layer mask, cost, polygon)]"""
        sizes = lambda nets: [self.cls[self.of[n]] for n in nets if n in self.of]
        rest = sizes(set(self.of) - self.rf) or [(0, 0, 0, 0)]
        reach = max(c[0] / 2 + c[1] for c in sizes(self.rf)) + min(c[1] + c[2] for c in rest)      # room for a via between them
        out, cost = [], AWAY
        for i, l in enumerate(self.cu):
            s = pcbnew.SHAPE_POLY_SET()
            for fp in self.b.GetFootprints() if l in self.routed and cost else ():
                for p in fp.Pads():
                    if p.GetNetCode() in self.of and p.GetNetCode() not in self.rf and p.IsOnLayer(l) and not p.GetDrillSize().x and not any(z.GetNetCode() == p.GetNetCode() for z in self.pours):
                        q = shape(p, l); q.ClearArcs(); q.Inflate(pcbnew.FromMM(reach), pcbnew.CORNER_STRATEGY_CHAMFER_ALL_CORNERS, ERR); s.BooleanAdd(q)
            s.Fracture()
            out += [(1 << i, cost, q) for q in polys(s)]
        return out

    def rf_report(self, items):
        """What came out less than ideal: {what: names}"""
        name = lambda n: self.b.FindNet(n).GetNetname()
        vias = sorted({name(it["net"]) for it in items if "via" in it and it["net"] in self.rf})
        crossed = set()
        lines = [t for t in self.b.GetTracks() if t.GetNetCode() in self.rf and t.Type() != pcbnew.PCB_VIA_T]
        others = [it["track"] for it in items if "seg" in it and it["net"] not in self.rf]
        for t in lines:
            i, sh, bb = self.cu.index(t.GetLayer()), t.GetEffectiveShape(t.GetLayer()), t.GetBoundingBox()
            open_ = {self.cu[j] for way in (range(i - 1, -1, -1), range(i + 1, len(self.cu))) for j in itertools.takewhile(lambda j: self.cu[j] in self.routed, way)}
            if any(o.GetLayer() in open_ and bb.Intersects(o.GetBoundingBox()) and sh.Collide(o.GetEffectiveShape(o.GetLayer()), 0) for o in others):
                crossed.add(name(t.GetNetCode()))
        close = sorted({k for c in self.rf & set(self.of) for k in [name(c)] if self.cls[self.of[c]][1] < self.cls[self.of[c]][0] - 0.001})
        return {"nets": sorted(map(name, self.rf & set(self.of))), "vias": vias, "crossed": sorted(crossed), "close": close, "fence": round(self.fence, 1), "bare": getattr(self, "bare", 0), "width": self.cap}

    def beneath(self, items):
        """Strangers' tracks and vias that had no other way than past under a crystal: {crystal: nets}"""
        out = {}
        for ref, own, body, _ in self.crystals:
            for it in items:
                t = it["track"]
                if t.GetNetCode() not in own and body.Collide(t.GetEffectiveShape(t.GetLayer()), 0):
                    out.setdefault(ref, set()).add(t.GetNetname())
        return {k: sorted(v) for k, v in out.items()}

    def couples(self):
        """Pairs to lay side by side: [(net, net, width, gap)]. Not those of power or of a speaker, that only look like one."""
        if self.P or self.focus is not None or getattr(self.args, "no_pairs", False):
            return []
        by, out = {n.GetNetname(): (c, n) for c, n in self.b.GetNetInfo().NetsByNetcode().items() if c in self.of}, []
        poured = {z.GetNetCode() for z in self.pours + self.parts}
        for one, two in self.pairs():
            (p, a), (n, _) = by[one], by[two]
            k = a.GetNetClassSlow() if hasattr(a, "GetNetClassSlow") else a.GetNetClass()
            if {p, n} & (poured | self.rf) or self.cls[self.of[p]][0] > 0.5 or POWER.search(one.split("/")[-1].upper()):
                continue
            w = max(MM(k.GetDiffPairWidth()) or self.cls[self.of[p]][0], MM(self.ds.m_TrackMinWidth))
            out.append((p, n, w, max(MM(k.GetDiffPairGap()) or self.cls[self.of[p]][1], MM(self.ds.m_MinClearance))))
        return out

    def pairs(self):
        """Nets that look like differential pairs."""
        names = {n.GetNetname() for c, n in self.b.GetNetInfo().NetsByNetcode().items() if c in self.of}
        swap = lambda n: n[:-1] + {"+": "-", "P": "N", "p": "n"}[n[-1]] if re.search(r"\w\+$|[_D][Pp]$", n) else None
        return sorted((n, swap(n)) for n in names if swap(n) in names)

    def grid(self):
        """Grid step and origin (g, x, y): tracks pack well on it and the pads have a legal point to start from."""
        if self._grid:
            return self._grid
        pads = [p for fp in self.b.GetFootprints() for p in fp.Pads()]
        at = [(MM(p.GetPosition().x), MM(p.GetPosition().y)) for p in pads]
        size = lambda bb: (MM(bb.GetLeft()), MM(bb.GetTop()), MM(bb.GetRight()), MM(bb.GetBottom()))
        box = [size(p.GetBoundingBox()) for p in pads]
        layers = [self.mask(p) for p in pads]
        cells = {}
        for i, q in enumerate(box):
            for x in range(int(q[0] - 1), int(q[2] + 1) + 1):
                for y in range(int(q[1] - 1), int(q[3] + 1) + 1):
                    cells.setdefault((x, y), []).append(i)
        tight = []                                      # pads with company: (box, [(other box, room needed)])
        for i, p in enumerate(pads):
            if p.GetNetCode() not in self.of:
                continue
            c = self.cls[self.of[p.GetNetCode()]]
            c = self.cls[c[4]] if c[4] >= 0 else c
            near = [(box[j], (self.P.pins(p, pads[j]) if self.P else c[0] / 2 + max(c[1], MM(pads[j].GetOwnClearance(pcbnew.F_Cu)))) - 0.0002) for j in cells.get((int(at[i][0]), int(at[i][1])), ())
                    if j != i and layers[i] & layers[j] and pads[j].GetNetCode() != p.GetNetCode()]
            if near:
                tight.append((box[i], near))

        def fit(g):
            off, on = [], 1
            for k in (0, 1):
                c = Counter(round((p[k] % g) / 0.002) % round(g / 0.002) for p in at).most_common(1)
                off.append(c[0][0] * 0.002 if c else 0)
                on = min(on, c[0][1] / len(at)) if c else 0
            stuck = 0
            for q, near in tight:
                xs = [off[0] + i * g for i in range(math.ceil((q[0] - off[0]) / g), math.floor((q[2] - off[0]) / g) + 1)]
                ys = [off[1] + i * g for i in range(math.ceil((q[1] - off[1]) / g), math.floor((q[3] - off[1]) / g) + 1)]
                stuck += not any(all(math.hypot(max(o[0] - x, 0, x - o[2]), max(o[1] - y, 0, y - o[3])) >= need for o, need in near) for x in xs for y in ys)
            return stuck, off, on
        w, h = self.box[2] - self.box[0], self.box[3] - self.box[1]
        if self.args.grid:
            g, off = self.args.grid, fit(self.args.grid)[1]
        else:
            tries = [(g, *fit(g)) for g in (0.127, 0.1, 0.0635, 0.05) if w * h / g / g * len(self.cu) < 2.5e7] or [(0.127, *fit(0.127))]
            few = min(t[1] for t in tries) + len(pads) // 200
            common = Counter(self.of.values()).most_common(1)[0][0]
            pitch = self.cls[common][0] + self.cls[common][1]

            def score(t):                               # room lost between tracks side by side, pads off the grid, and time
                return math.ceil(pitch / t[0] - 0.01) * t[0] / pitch * (1.25 - 0.25 * t[3]) * (1.6 if t[0] < 0.09 else 1)
            g, _, off, _ = min((t for t in tries if t[1] <= few), key=score)
        x0, y0 = self.box[0] - g, self.box[1] - g
        self._grid = g, x0 - (x0 - off[0]) % g, y0 - (y0 - off[1]) % g
        return self._grid

    def under(self, area, layer):
        """Nets of the pads that touch an area."""
        return {p.GetNetCode() for p in self.touching(area, layer)}

    def touching(self, area, layer):
        area = pcbnew.SHAPE_POLY_SET(area)
        area.ClearArcs()                                # boolean operations want straight edges
        found, bb = [], area.BBox()
        l, t, r, b = bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()
        if layer not in self._pads:
            self._pads[layer] = [(q.GetLeft(), q.GetTop(), q.GetRight(), q.GetBottom(), p) for fp in self.b.GetFootprints() for p in fp.Pads()
                                 if p.IsOnLayer(layer) for q in [p.GetBoundingBox()]]
        for x0, y0, x1, y1, p in self._pads[layer]:
            if x0 < r and x1 > l and y0 < b and y1 > t:
                s = shape(p, layer)
                s.ClearArcs()
                s.BooleanIntersection(area)
                if s.OutlineCount():
                    found.append(p)
        return found

    def mask(self, it):
        return sum(1 << i for i, l in enumerate(self.cu) if it.IsOnLayer(l))

    def write(self, path, join=False, look=False):
        b, d, cu, out = self.b, self.ds, self.cu, []
        every = (1 << len(cu)) - 1
        g, x0, y0 = self.grid()
        w, h = int((self.box[2] - x0) / g) + 3, int((self.box[3] - y0) / g) + 3
        out.append(f"BOARD {x0:.4f} {y0:.4f} {w} {h} {g} {len(cu)} {max(MM(d.m_CopperEdgeClearance), 0.01):.4f} {MM(d.m_HoleToHoleMin):.4f} {2.5 / g:.2f} {int(join)}")
        out.append(f"HOLE {self.hole():.4f}")
        out += [f"LAYER {cu.index(l)} {self.weight(l):.2f}" for l in self.routed]
        out += [f"SPARE {cu.index(l)} 2" for l in self.spare if not (join or look or self.focus)]
        out += ["CLASS " + " ".join(map(str, c)) for c in self.cls]
        P = self.P
        out += P.lines() if P else []
        def put(kind, it, mask, clr, rest, floor=0, hole=False, net=None):
            """One fixed item. With custom rules what it keeps clear depends on who comes near, else it is just clr."""
            net = net or it.GetNetCode() or -1
            if not P:
                out.append(f"{kind} {net} {mask} {clr:.4f} {rest}")
                return
            row = {}
            for i, l in enumerate(cu):
                if mask >> i & 1:
                    k = P.room(it, l, hole)
                    row[k] = row.get(k, 0) | 1 << i
            out.extend(f"{k}\n{kind} {net} {m} {floor:.4f} {rest}" for k, m in row.items())
        names = b.GetNetInfo().NetsByNetcode()
        out += [f"NET {n} {c} {int(n in self.crystal_nets) + 2 * int(n in self.partial) + 4 * int(n in self.ground) + 8 * int(n in self.rf)} {names[n].GetNetname()}" for n, c in self.of.items() if self.focus is None or n in self.focus]
        out += [f"SOFT {m} {cost} 1 {n} {fmt(q)}" for m, cost, n, q in ([] if join or look or self.focus else self.spokes())]
        out += [f"SOFT {every} 150 {len(own)} {' '.join(map(str, sorted(own)))} {fmt(q)}" for _, own, _, s in self.crystals for q in polys(s)]
        out += ["LOOK"] if look else [f"NECK {n} {x:.6f} {y:.6f}" for n, x, y in self.necks if self.focus]
        if not (join or look):
            out += [f"PAIR {p} {n} {w:.4f} {gap:.4f}" for p, n, w, gap in self.couples()]
        if self.rf and self.focus is None:
            out.append(f"FENCE {self.fence:.2f}")
            out += [f"SOFT {m} {cost} {len(self.rf)} {' '.join(map(str, sorted(self.rf)))} {fmt(q)}" for m, cost, q in self.beside_rf()]
        if self.focus:
            out += [f"SOFT {m} {cost} 0 {fmt(q)}" for m, cost, q in self.pins_free()]
        out += ["OUTLINE " + fmt(r) for r in self.outline]
        for fp in b.GetFootprints():
            at = [p.GetPosition() for p in fp.Pads()]
            mid = f"{MM((min(q.x for q in at) + max(q.x for q in at)) / 2):.4f} {MM((min(q.y for q in at) + max(q.y for q in at)) / 2):.4f}" if at else ""
            for p in fp.Pads():
                bare = p.GetDrillSize().x and p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
                if bare:
                    s = pcbnew.SHAPE_POLY_SET()
                    p.TransformHoleToPolygon(s, 0, ERR, MASKS)
                    for q in polys(s):
                        put("PAD", p, every, max(MM(d.m_HoleClearance), MM(p.GetOwnClearance(pcbnew.F_Cu))), fmt(q), hole=True, net=-1)
                    if p.GetSize().x <= p.GetDrillSize().x and p.GetSize().y <= p.GetDrillSize().y:
                        continue                        # else there is copper round it, of no net
                elif p.GetDrillSize().x:                # a hole can want more room than its thin ring
                    s = pcbnew.SHAPE_POLY_SET()
                    p.TransformHoleToPolygon(s, 0, ERR, MASKS)
                    for q in polys(s):
                        put("PAD", p, every, MM(d.m_HoleClearance), fmt(q), hole=True)
                same = {}
                for i, l in enumerate(cu):
                    if p.IsOnLayer(l):
                        for q in polys(shape(p, l)):
                            same[fmt(q)] = same.get(fmt(q), 0) | 1 << i
                side = pcbnew.F_Cu if p.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu
                own = MM(p.GetOwnClearance(side))
                mask = MM(p.GetSolderMaskExpansion(side) + d.m_SolderMaskToCopperClearance) + 0.005     # not under the mask opening
                for q, m in same.items():
                    put("PAD", p, m, max(own, mask), f"{q} {0 if P else own:.4f} {mid}", max(mask, 0))
        out += ["GAPS"] if P else []
        for it in list(b.GetDrawings()) + [g_ for fp in b.GetFootprints() for g_ in list(fp.GraphicalItems()) + [p for p in fp.Pads() if not self.mask(p)]]:
            for m, l in ((pcbnew.F_Mask, pcbnew.F_Cu), (pcbnew.B_Mask, pcbnew.B_Cu)):
                if it.IsOnLayer(m):                     # copper is bare there: only the net whose pads it opens
                    s = shape(it, m)
                    nets = self.under(s, l)
                    if len(nets) < 2:                   # more is a solder jumper, open on purpose
                        out += [f"OPEN {(nets.pop() if nets else 0) or -1} {1 << cu.index(l)} 0.005 {fmt(q)}" for q in polys(s)]
            if it.GetLayer() in cu and it.Type() != pcbnew.PCB_PAD_T:       # copper drawings and text
                net, s = it.GetNetCode() if hasattr(it, "GetNetCode") else 0, shape(it, it.GetLayer())
                if not net:                             # KiCad calls any track on it a short, even from the pad it grows out of
                    on = self.under(s, it.GetLayer()) - {0}
                    if on:                              # antenna, net tie, jumper, fuse: the pads stay open, the rest is a wall
                        s.ClearArcs()
                        for p in self.touching(s, it.GetLayer()):
                            q = shape(p, it.GetLayer())
                            q.ClearArcs()
                            q.Inflate(pcbnew.FromMM(0.25), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, ERR)
                            s.BooleanSubtract(q)
                if P:
                    out.append(P.room(it, it.GetLayer()))
                out += [f"SOLID {net or -1} {1 << cu.index(it.GetLayer())} {MM(d.m_MinClearance):.4f} {fmt(q)}" for q in polys(s)]
                out += ["GAPS"] if P else []
        for t in b.GetTracks():
            clr = MM(t.GetOwnClearance(t.GetLayer()))
            if t.Type() == pcbnew.PCB_VIA_T:
                p = t.GetPosition()
                put("VIA", t, self.mask(t), clr, f"{MM(p.x):.4f} {MM(p.y):.4f} {MM(t.GetWidth(pcbnew.F_Cu)):.4f}")
                if MM(d.m_HoleClearance) > clr + MM(t.GetWidth(pcbnew.F_Cu) - t.GetDrillValue()) / 2:
                    put("VIA", t, self.mask(t), MM(d.m_HoleClearance), f"{MM(p.x):.4f} {MM(p.y):.4f} {MM(t.GetDrillValue()):.4f}", hole=True)
                continue
            if t.Type() == pcbnew.PCB_ARC_T:
                for q in polys(shape(t, t.GetLayer())):
                    put("SOLID", t, self.mask(t), clr, fmt(q))
                continue
            s, e = t.GetStart(), t.GetEnd()
            put("SEG", t, self.mask(t), clr, f"{MM(s.x):.4f} {MM(s.y):.4f} {MM(e.x):.4f} {MM(e.y):.4f} {MM(t.GetWidth()):.4f}")
        for z in self.solid if not join else ():
            for m in (1 << i for i, l in enumerate(cu) if z.IsOnLayer(l)):      # one for each layer: only a via joins them
                for q in polys(z.Outline()):
                    put("SOLID", z, m, MM(z.GetOwnClearance(z.GetFirstLayer())), fmt(q))
        out += ["GAPS"] if P else []
        banned = {z.m_Uuid.AsString() for z in self.rules if z.GetDoNotAllowVias()}        # areas from old files can share an ID, and then the check goes by any of them
        for z in self.rules:
            vias = z.m_Uuid.AsString() in banned
            if z.GetDoNotAllowTracks() or vias:
                out += [f"KEEP {self.mask(z)} {int(z.GetDoNotAllowTracks())} {int(vias)} {fmt(q)}" for q in polys(z.Outline())]
        for z in self.pours:
            if z.GetNetCode() <= 0:
                continue
            c = self.cls[self.of[z.GetNetCode()]] if z.GetNetCode() in self.of else (0, 0)
            gap = max(0, MM(z.GetOwnClearance(z.GetFirstLayer())) + MM(z.GetMinThickness()) / 2 - c[1] - c[0] / 2)
            clr, same = MM(z.GetOwnClearance(z.GetFirstLayer())) + MM(z.GetMinThickness()) / 2, {}
            for i, l in enumerate(cu):
                if z.IsOnLayer(l):
                    s = places.plain(z.Outline())       # less what zones of other nets take out of it
                    for o in self.b.Zones():
                        if o.IsOnLayer(l) and not o.GetIsRuleArea() and o.GetNetCode() != z.GetNetCode() and o.GetAssignedPriority() > z.GetAssignedPriority() and o.GetBoundingBox().Intersects(z.GetBoundingBox()):
                            q = places.plain(o.Outline()); q.Inflate(pcbnew.FromMM(clr), pcbnew.CORNER_STRATEGY_CHAMFER_ALL_CORNERS, ERR); s.BooleanSubtract(q)
                    s.Fracture()
                    for q in polys(s):
                        same[fmt(q)] = same.get(fmt(q), 0) | 1 << i
            out += [f"POUR {z.GetNetCode()} {m} {gap:.4f} {q}" for q, m in same.items()]
        for z in self.b.Zones() if join else ():        # what was really filled
            for i, l in enumerate(cu):
                if z.GetNetCode() > 0 and not z.GetIsRuleArea() and not z.IsTeardropArea() and z.IsOnLayer(l) and z.HasFilledPolysForLayer(l):
                    out += [f"FILL {z.GetNetCode()} {1 << i} 0 {fmt(q)}" for q in polys(z.GetFilledPolysList(l))]
        Path(path).write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")


POWER = re.compile(r"BAT|VCC|VDD|VIN|VOUT|VBUS|VAC|\dV|PWR|POW|SPK|SPEAK|MOT|OUT[LR+-]|LED|GND")

# Which net wins an early fight is partly luck, so several routers with different habits race and the first complete board is taken.
HABITS = ({}, {"SEED": "2", "VFIGHT": "1.5"}, {"SEED": "4", "VFIGHT": "1", "HADD": "0.3"})


def race(exe, infile, tmp, secs, stop, runners, quiet, brief=False):
    """Run the router program. Returns (its output file, its DONE line)."""
    cores = int(os.environ.get("PATHFINDER_THREADS") or os.cpu_count() or 4)
    procs, ended, lock, began, first = [], [], threading.Lock(), time.time(), 0

    def follow(k, p, out):
        last = ""
        for line in p.stdout:
            line = line.strip()
            if line.startswith("DONE"):
                last = line
            if k == 0 and not quiet and not line.startswith("DONE"):
                say(line)
        code = p.wait()
        with lock:
            ended.append((k, code, out, last))
    for k in range(runners):
        out = tmp / f"out{k}.txt"
        if out.exists():
            out.unlink()
        env = {**os.environ, **HABITS[k], "PATHFINDER_THREADS": str(max(1, cores // runners))}
        if brief or quiet:                       # less patience with the last few
            env["FWAIT"] = "5" if quiet else "15"
        p = subprocess.Popen([exe, str(infile), str(out), str(secs), str(stop)], stdout=subprocess.PIPE, text=True, env=env, **NOWIN)
        t = threading.Thread(target=follow, args=(k, p, out), daemon=True)
        t.start()
        procs.append((p, t))

    def score(e):                                       # what is left open, then vias
        f = e[3].split()
        cut = sum(int(l.split()[1]) for l in open(e[2]) if l.startswith("CUT"))
        return int(f[2]) - int(f[1]) + cut, int(f[4])
    while True:
        time.sleep(0.05)
        with lock:
            good = [e for e in ended if e[1] == 0 and e[3] and e[2].exists()]
            if len(ended) == runners or any(score(e)[0] == 0 for e in good):
                break
        # Every net joined, only bits of pour cut off: the joining pass can see to those, so the others get a little longer and no more.
        if any(e[3].split()[1] == e[3].split()[2] for e in good):
            first = first or time.time()
            if time.time() - first > max(5, (first - began) * 0.15):
                break
    for p, t in procs:
        if p.poll() is None:
            p.terminate()
    for p, t in procs:
        t.join()
    if not good:
        raise SystemExit(f"ERROR the router program stopped with code {ended[0][1]}")
    best = min(good, key=score)
    if not quiet:
        say(best[3])
    return best[2], best[3]


def run(exe, ex, tmp, secs, stop, join=False, brief=False):
    """One go of the router, brief if there may be another. Adds its tracks to the board: (items, missing, narrow, summary)."""
    b = ex.b
    a = tmp / "in.txt"
    ex.write(a, join)
    if os.environ.get("PATHFINDER_KEEP"):               # for debugging: a folder for the router's input files
        shutil.copy(a, Path(os.environ["PATHFINDER_KEEP"]) / f"{time.time():.0f}{'_join' if join else ''}.txt")
    _, _, w, h = open(a).readline().split()[1:5]
    cores = int(os.environ.get("PATHFINDER_THREADS") or os.cpu_count() or 4)
    small = int(w) * int(h) * len(ex.routed) < 3e6      # big boards need the memory and the cores for one
    o, done = race(exe, a, tmp, secs, stop, 1 if join or not small else int(os.environ.get("PATHFINDER_RUNNERS") or max(1, min(len(HABITS), cores // (2 if cores < 6 else 6)))), join, brief)
    items, missing, narrow, ex.lone = [], {}, [], getattr(ex, "lone", 0)
    ex.shut = getattr(ex, "shut", [])
    ex.land = getattr(ex, "land", set())
    for line in open(o):
        f = line.split()
        net = int(f[1])
        if f[0] == "MISSING":
            missing[net] = int(f[2])
        elif f[0] == "CUT":
            continue
        elif f[0] == "SHUT":                            # a pin with no legal way out
            if not join:                                # later on it may only be the new tracks round it
                ex.shut.append((net, float(f[2]), float(f[3])))
        elif f[0] == "LONE":                            # vias too crowded for a ground via beside them
            ex.lone = net
        elif f[0] == "BARE":
            ex.bare = net
        elif f[0] == "NARROW":
            narrow.append(net)
        elif f[0] == "PAIR":
            ex.coupled[net, int(f[2])] = float(f[3])
        elif f[0] == "LAND":
            ex.land.add((net, pcbnew.FromMM(float(f[2])), pcbnew.FromMM(float(f[3]))))
        else:
            v = [float(x) for x in f[2:]]
            items.append({"via": v, "net": net, "stitch": f[0] == "STITCH"} if f[0] not in ("SEG", "PSEG") else {"seg": v[1:], "layer": ex.cu[int(v[0])], "net": net})
            if f[0][0] == "P":
                items[-1]["pair"] = True
    for it in items:
        it["track"] = make(b, it, it["net"])
        b.Add(it["track"])
    return items, missing, narrow, done


def walled(exe, ex, tmp):
    """Pins that no track could get out of as things are now: {(net, x, y)}"""
    ex.write(tmp / "in.txt", look=True)
    subprocess.run([str(exe), str(tmp / "in.txt"), str(tmp / "look.txt"), "0"], check=True, stdout=subprocess.DEVNULL, **NOWIN)
    return {(int(f[1]), float(f[2]), float(f[3])) for f in map(str.split, open(tmp / "look.txt")) if f[0] == "SHUT"}


def lay_rf(exe, ex, tmp, limit, stop, joint=frozenset()):
    """The RF nets before all others. Where they wall in pins of others, those nets are laid along with them, like the ones in `joint`. (items, narrow)"""
    lines = ex.rf & set(ex.of)
    before, joint, best = None, set(joint), None
    pads = [(p, MM(p.GetPosition().x), MM(p.GetPosition().y)) for fp in ex.b.GetFootprints() for p in fp.Pads()]
    for go in range(3):
        ex.focus, ex.land = lines | joint, set()
        items, left, thin, _d = run(exe, ex, tmp, min(60, limit / 4), stop, brief=True)
        ex.focus = None
        shut = walled(exe, ex, tmp)
        lost = sum(n not in ex.rf for n, _, _ in shut), sum(left.values())      # pins of other nets come first
        if best is None or lost < best[2]:
            best = items, thin, lost, ex.land
        for it in items:
            ex.b.Remove(it["track"]); GONE.append(it["track"])
        if not any(lost) or go == 2 or stop.exists():
            break
        if before is None:
            before = walled(exe, ex, tmp)
        more = {n for n, x, y in shut - before if n not in ex.rf} - joint
        if not more:
            break
        say(f"STAGE Laying {len(joint | more)} more nets along with them, to keep their pins free")
        joint |= more
        ex.necks = [(p.GetNetCode(), x, y) for p, x, y in pads if p.GetNetCode() in lines and any(math.hypot(x - u, y - v) < 1 for _, u, v in shut - before)]
    items, thin, _, ex.land = best
    ex.necks, ex.shut = [], []
    for it in items:
        ex.b.Add(it["track"])
    return items, thin


def box(fp, more):
    s, bb = pcbnew.SHAPE_POLY_SET(), fp.GetBoundingBox(False)
    s.NewOutline()
    for x, y in ((bb.GetLeft() - more, bb.GetTop() - more), (bb.GetRight() + more, bb.GetTop() - more),
                 (bb.GetRight() + more, bb.GetBottom() + more), (bb.GetLeft() - more, bb.GetBottom() + more)):
        s.Append(x, y)
    return s


class Around:
    """What a track has for neighbours, to see whether it may be a little wider or go somewhere new."""
    def __init__(self, ex):
        self.ex, self.grid, self.step = ex, {}, pcbnew.FromMM(2)
        b, ds = ex.b, ex.ds
        for o in list(b.GetTracks()) + [p for fp in b.GetFootprints() for p in fp.Pads()]:
            self.add(o)
        for d in [d for d in b.GetDrawings()] + [g for fp in b.GetFootprints() for g in fp.GraphicalItems()]:
            for l in ex.cu:
                if d.IsOnLayer(l) or d.IsOnLayer(pcbnew.Edge_Cuts):
                    self.put(d, l, d.GetEffectiveShape(d.GetLayer()), ds.m_CopperEdgeClearance if d.IsOnLayer(pcbnew.Edge_Cuts) else ds.m_MinClearance, -1)
        zones = list(b.Zones()) + [z for fp in b.GetFootprints() for z in fp.Zones()]
        self.walls = [z for z in zones if z.GetIsRuleArea() and z.GetDoNotAllowTracks()]

    def cells(self, bb):
        return ((x, y) for x in range(bb.GetLeft() // self.step, bb.GetRight() // self.step + 1) for y in range(bb.GetTop() // self.step, bb.GetBottom() // self.step + 1))

    def put(self, o, l, shape, gap, net):
        for c in self.cells(o.GetBoundingBox()):
            self.grid.setdefault((l,) + c, []).append((net, shape, gap, o))

    def add(self, o):
        ds = self.ex.ds
        for l in self.ex.cu:
            if o.IsOnLayer(l):
                bare = 0                                # not under another pad's mask opening
                if o.Type() == pcbnew.PCB_PAD_T:
                    bare = max(0, o.GetSolderMaskExpansion(pcbnew.F_Cu if o.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu) + ds.m_SolderMaskToCopperClearance)
                self.put(o, l, whole(o, l), max(bare, 0 if self.ex.P else max(o.GetOwnClearance(l), ds.m_MinClearance)), o.GetNetCode())
            if o.HasHole():
                self.put(o, l, o.GetEffectiveHoleShape(), pcbnew.FromMM(self.ex.hole()), o.GetNetCode())

    def by(self, t, wide, l=None):
        """The neighbours that count for a track of up to this width, or for a via on layer l: [(shape, clearance)]"""
        ex, l, net = self.ex, t.GetLayer() if l is None else l, t.GetNetCode()
        gap, bb = ex.cls[ex.of[net]][1], t.GetBoundingBox()
        bb.Inflate(pcbnew.FromMM(wide / 2 + max(0.5, gap, ex.P.most if ex.P else 0)))
        me = ex.P and ex.P.item(t, l)
        apart = lambda q: max(q[2], pcbnew.FromMM(ex.P.need(me, q[3], l) if ex.P else gap)) if not ex.P or q[3].Type() in (pcbnew.PCB_TRACE_T, pcbnew.PCB_ARC_T, pcbnew.PCB_VIA_T, pcbnew.PCB_PAD_T) else q[2]
        return [(q[1], apart(q)) for q in {id(q[1]): q for c in self.cells(bb) for q in self.grid.get((l,) + c, []) if q[0] != net}.values()]

    def clear(self, s, l, by):
        return not any(o.Collide(s, gap - 100) for o, gap in by) and not any(z.IsOnLayer(l) and z.Outline().Collide(s, 0) for z in self.walls)


def widen(ex, items, nets):
    """Pieces that came out narrower than their class, each as wide as its neighbours allow. Returns [(item, old width)]."""
    done = []
    todo = [it for it in items if "seg" in it and not it.get("pair") and it["net"] in nets and it["seg"][4] < ex.full(it) - 0.001]
    if not todo:
        return done
    around = Around(ex)
    for it in todo:
        t, full = it["track"], ex.full(it)
        l, had, by = t.GetLayer(), t.GetWidth(), around.by(t, full)
        for part in (1, 0.85, 0.7, 0.6, 0.5):
            w = pcbnew.FromMM(round(full * part, 3))
            if w <= had:
                break
            if not around.clear(pcbnew.SHAPE_SEGMENT(t.GetStart(), t.GetEnd(), w), l, by):
                continue
            done.append((it, it["seg"][4]))
            t.SetWidth(w)
            around.add(t)                               # for the next one to see
            it["seg"][4] = pcbnew.ToMM(w)
            break
    return done


def starved(ex):
    """Pads that hang on their pour by fewer spokes than the board asks for, or on a scrap of it: [(zone, layer, pad, scraps)]"""
    b, cell, out = ex.b, pcbnew.FromMM(2), []
    least = max(ex.ds.m_MinResolvedSpokes, 1)
    poured, ends = {z.GetNetCode() for z in ex.pours + ex.parts}, {}
    vias = [t for t in b.GetTracks() if t.GetNetCode() in poured]
    for t in vias:
        if t.Type() != pcbnew.PCB_VIA_T:
            ends.setdefault((t.GetNetCode(), t.GetLayer()), []).append([(q.x, q.y) for q in (t.GetStart(), t.GetEnd())])
    for z in ex.pours + ex.parts:
        if z.GetNetCode() not in ex.of:
            continue
        for l in ex.routed:
            if not z.IsOnLayer(l) or not z.HasFilledPolysForLayer(l):
                continue
            fill, edges = z.GetFilledPolysList(l), {}
            for i in range(fill.OutlineCount()):
                o = fill.COutline(i); n = o.PointCount(); pts = [(o.CPoint(k).x, o.CPoint(k).y) for k in range(n)]
                for k in range(n):
                    (x, y), (u, v) = pts[k], pts[(k + 1) % n]
                    for c in {(p, q) for p in range(min(x, u) // cell, max(x, u) // cell + 1) for q in range(min(y, v) // cell, max(y, v) // cell + 1)}:
                        edges.setdefault(c, []).append((x, y, u, v, i))
            holds, pads = Counter(), []
            for p in ex.touching(z.Outline(), l):
                if p.GetNetCode() != z.GetNetCode() or not ex.thermal(z, p):
                    continue
                s = shape(p, l); s.ClearArcs()
                s.Inflate(max(p.GetLocalThermalGapOverride() or z.GetThermalReliefGap(), 2000) // 2, pcbnew.CORNER_STRATEGY_CHAMFER_ALL_CORNERS, ERR)
                r = s.Outline(0); ring = [(r.CPoint(k).x, r.CPoint(k).y) for k in range(r.PointCount())]; bb = s.BBox()
                near = {q for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1) for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1) for q in edges.get((x, y), ())
                        if max(q[0], q[2]) >= bb.GetLeft() and min(q[0], q[2]) <= bb.GetRight() and max(q[1], q[3]) >= bb.GetTop() and min(q[1], q[3]) <= bb.GetBottom()}
                cut = Counter()
                for k in range(len(ring)):
                    (ax, ay), (bx, by) = ring[k - 1], ring[k]
                    for x, y, u, v, i in near:
                        if ((bx - ax) * (y - ay) > (by - ay) * (x - ax)) != ((bx - ax) * (v - ay) > (by - ay) * (u - ax)) and ((u - x) * (ay - y) > (v - y) * (ax - x)) != ((u - x) * (by - y) > (v - y) * (bx - x)):
                            cut[i] += 1
                for i in cut:
                    holds[i] += 1
                pads.append((p, {i: k / 2 for i, k in cut.items()}))
            tied = {}
            def alone(i):                               # nothing else of the net on that piece
                if i not in tied:
                    bit = pcbnew.SHAPE_POLY_SET(fill.COutline(i)); bb = bit.BBox()
                    tied[i] = holds[i] > 1 or any(t.IsOnLayer(l) and t.GetNetCode() == z.GetNetCode() and t.GetBoundingBox().Intersects(bb) and bit.Collide(t.GetEffectiveShape(l), 0) for t in vias)
                return not tied[i]
            for p, cut in pads:
                bb = p.GetBoundingBox(); x0, y0, x1, y1 = bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom()
                own = sum(any(x0 <= x <= x1 and y0 <= y <= y1 and p.HitTest(pcbnew.VECTOR2I(x, y)) for x, y in e) for e in ends.get((p.GetNetCode(), l), ()))
                if cut and (sum(cut.values()) + own < least or any(alone(i) for i in cut)):
                    out.append((z, l, p, {i for i in range(fill.OutlineCount()) if holds[i] < 2 and alone(i)}))
    return out


def tie(ex, around, l, p, bits, lay, holes):
    """A via where the scrap of pour that a pad hangs on crosses a track of the same net on another layer. Returns its item or None."""
    b, net, ds = ex.b, p.GetNetCode(), ex.ds
    size, drill = ex.cls[ex.of[net]][2:4]
    if ex.rf or not size:
        return None
    r, body = pcbnew.FromMM(size / 2), shape(p, l)
    by = body.BBox(); by.Inflate(pcbnew.FromMM(1))
    bits = [q for box, q in bits if box.Intersects(by) and q.Collide(body, pcbnew.FromMM(1))]
    if not bits:
        return None
    round_ = [(math.cos(k * math.pi / 4), math.sin(k * math.pi / 4)) for k in range(8)]
    pads = [o for fp in b.GetFootprints() for o in fp.Pads() if o.GetNetCode() == net]
    shut = [z for z in list(b.Zones()) + [z for fp in b.GetFootprints() for z in fp.Zones()] if z.GetIsRuleArea() and z.GetDoNotAllowVias()]
    for bit in bits:
        box = bit.BBox()
        for t in lay:
            if t.Type() != pcbnew.PCB_TRACE_T or t.IsOnLayer(l) or not t.GetBoundingBox().Intersects(box):
                continue
            s, e = t.GetStart(), t.GetEnd()
            n = max(1, int(MM(t.GetLength()) / 0.25))
            for k in range(n + 1):
                q = pcbnew.VECTOR2I(s.x + (e.x - s.x) * k // n, s.y + (e.y - s.y) * k // n)
                if not bit.Contains(q) or not all(bit.Contains(pcbnew.VECTOR2I(int(q.x + x * r * 1.1), int(q.y + y * r * 1.1))) for x, y in round_):
                    continue
                it = {"via": [MM(q.x), MM(q.y), size, drill], "net": net}
                v = make(b, it, net)
                bore = v.GetEffectiveHoleShape()
                if any(z.Outline().Collide(q, r) for z in shut) or any(o.GetEffectiveHoleShape().Collide(bore, ds.m_HoleToHoleMin) for o in holes):
                    continue
                if any(o.IsOnLayer(m) and o.GetEffectiveShape(m).Collide(v.GetEffectiveShape(m), 0) for o in pads for m in ex.cu):
                    continue                            # not in a pad
                if all(around.clear(v.GetEffectiveShape(m), m, around.by(v, size, m)) for m in ex.cu):
                    return {**it, "track": v}
    return None


def props(ex, pads):
    """Short straight tracks in place of the spokes that a pad has lost, each to ground that leads somewhere. Returns them as items."""
    if not pads:
        return []
    b, items, around, lay, bits = ex.b, [], Around(ex), {}, {}
    holes = [o for fp in b.GetFootprints() for o in fp.Pads() if o.HasHole()]
    for t in b.GetTracks():
        lay.setdefault(t.GetNetCode(), []).append(t)
        if t.HasHole():
            holes.append(t)
    def bit(z, l, i):
        k = z.m_Uuid.AsString(), l, i
        if k not in bits:
            q = pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(l).COutline(i)); bits[k] = q.BBox(), q
        return bits[k]
    for z, l, p, scraps in pads:
        c, at, fill = ex.cls[ex.of[p.GetNetCode()]], p.ShapePos(l), z.GetFilledPolysList(l)
        thin = min(MM(min(p.GetSize().x, p.GetSize().y)), MM(p.GetLocalThermalSpokeWidthOverride() or z.GetThermalReliefSpokeWidth()))
        gap, s = MM(p.GetLocalThermalGapOverride() or z.GetThermalReliefGap()), shape(p, l)
        others = [o for o in b.Zones() if o.GetNetCode() != p.GetNetCode() and not o.GetIsRuleArea() and o.IsOnLayer(l) and o.HasFilledPolysForLayer(l)]
        used = [math.atan2(at.y - e.y, e.x - at.x) for t in lay.get(p.GetNetCode(), ()) if t.Type() != pcbnew.PCB_VIA_T and t.IsOnLayer(l)
                for a_, e in ((t.GetStart(), t.GetEnd()), (t.GetEnd(), t.GetStart())) if p.HitTest(a_)]
        found = None
        for k in range(8):
            a = p.GetOrientation().AsRadians() + k * math.pi / 4
            spot = lambda d: pcbnew.VECTOR2I(int(at.x + math.cos(a) * pcbnew.FromMM(d)), int(at.y - math.sin(a) * pcbnew.FromMM(d)))
            edge = next((i / 20 for i in range(400) if not s.Contains(spot(i / 20))), 20)
            if fill.Contains(spot(edge + gap / 2)) or any(abs(math.remainder(a - u, 2 * math.pi)) < 0.5 for u in used):
                continue                                # held on that side already
            for far in (0.2, 0.5, 1, 1.5, 2):
                q = spot(edge + gap + far)
                on = next((i for i in range(fill.OutlineCount()) if fill.Contains(q, i)), None)
                if on is None or on in scraps:
                    continue
                it = {"seg": [MM(at.x), MM(at.y), MM(q.x), MM(q.y), thin], "layer": l, "net": p.GetNetCode()}
                t = make(b, it, it["net"])
                if ex.P:
                    full, least, _, no = ex.P.sizes(ex.P.item(t, l))
                    wide = [] if no else [w for w in (thin, full, least) if least - 1e-6 <= w <= full + 1e-6]
                else:
                    wide = [w for w in (thin, c[0], ex.cls[c[4]][0] if c[4] >= 0 else c[0]) if w <= thin + 0.001 and w >= MM(ex.ds.m_TrackMinWidth)]
                for w in sorted({round(w, 4) for w in wide}, reverse=True):
                    bar = pcbnew.SHAPE_SEGMENT(at, q, pcbnew.FromMM(w))
                    if around.clear(bar, l, around.by(t, w)) and not any(o.GetFilledPolysList(l).Collide(bar, 0) for o in others):
                        it["seg"][4] = w; t.SetWidth(pcbnew.FromMM(w)); found = {**it, "track": t}; break
                if found: break
            if found: break
        found = found or scraps and tie(ex, around, l, p, [bit(z, l, i) for i in scraps], lay.get(p.GetNetCode(), ()), holes)
        if found:
            b.Add(found["track"]); around.add(found["track"]); items.append(found)
            lay.setdefault(p.GetNetCode(), []).insert(0, found["track"])
            if found["track"].HasHole():
                holes.append(found["track"])
    return items


def taper(ex, items):
    """A track wider than the surface pad it runs into draws the heat and the solder off it: no wider than the pad there, and just before it."""
    b, reach, cell = ex.b, pcbnew.FromMM(0.25), pcbnew.FromMM(2)
    least, near = max(MM(ex.ds.m_TrackMinWidth), 0.1), {}
    for fp in b.GetFootprints():
        for p in fp.Pads():
            if not p.GetDrillSize().x and p.GetNetCode() in ex.of:
                bb = p.GetBoundingBox(); bb.Inflate(reach)
                for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1):
                    for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1):
                        near.setdefault((p.GetNetCode(), x, y), []).append(p)
    for it in [i for i in items if "seg" in i]:
        for end in (0, 1):
            t = it["track"]
            a, z = (t.GetEnd(), t.GetStart()) if end else (t.GetStart(), t.GetEnd())
            if (it["net"], a.x, a.y) in ex.land:         # it is the width that reaches the pad there
                continue
            for p in near.get((it["net"], a.x // cell, a.y // cell), ()):
                w = max(MM(min(p.GetSize().x, p.GetSize().y)), least)
                if it["seg"][4] <= w + 0.01 or not p.IsOnLayer(t.GetLayer()) or not p.HitTest(a, reach):
                    continue
                n = max(1, int(math.hypot(z.x - a.x, z.y - a.y) / pcbnew.FromMM(0.05)))
                k = next((k for k in range(1, n) if not p.HitTest(pcbnew.VECTOR2I(a.x + (z.x - a.x) * k // n, a.y + (z.y - a.y) * k // n), reach)), n)
                m = pcbnew.VECTOR2I(a.x + (z.x - a.x) * k // n, a.y + (z.y - a.y) * k // n)
                if ex.P:                                # a custom rule may not have it that narrow
                    part = lambda u, v, wide: ex.P.sizes(ex.P.item(make(b, {"seg": [MM(u.x), MM(u.y), MM(v.x), MM(v.y), wide], "layer": t.GetLayer()}, it["net"]), t.GetLayer()))[1]
                    w = max(w, part(a, m, w))
                    if it["seg"][4] <= w + 0.01 or k < n and part(m, z, it["seg"][4]) > it["seg"][4] + 0.001:
                        continue
                if k < n:                               # the rest keeps its width
                    rest = {**it, "seg": [MM(m.x), MM(m.y), MM(z.x), MM(z.y), it["seg"][4]]}
                    rest["track"] = make(b, rest, it["net"]); b.Add(rest["track"]); items.append(rest)
                    it["seg"][:4] = [MM(a.x), MM(a.y), MM(m.x), MM(m.y)]
                    t.SetStart(a); t.SetEnd(m)
                it["seg"][4] = w; t.SetWidth(pcbnew.FromMM(w))
                break
            else:
                continue
            break


def whole(o, l):
    """Copper of a pad, track or via, rings on layers where it joins nothing included: the check counts them."""
    return o.GetEffectiveShape(l, pcbnew.FLASHING_ALWAYS_FLASHED)


def make(b, it, netcode):
    pt = lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
    if "via" in it:
        x, y, w, h = it["via"]
        t = pcbnew.PCB_VIA(b)
        t.SetPosition(pt(x, y)); t.SetWidth(pcbnew.FromMM(w)); t.SetDrill(pcbnew.FromMM(h))
    else:
        x, y, x2, y2, w = it["seg"]
        t = pcbnew.PCB_TRACK(b)
        t.SetLayer(it["layer"]); t.SetStart(pt(x, y)); t.SetEnd(pt(x2, y2)); t.SetWidth(pcbnew.FromMM(w))
    t.SetNetCode(netcode)
    return t


def adrift(b, group):
    """Do these tracks only touch bits of pour that hold nothing else?"""
    net, mine = group[0].GetNetCode(), {t.m_Uuid.AsString() for t in group}
    others = [o for o in list(b.GetTracks()) + list(b.GetPads()) if o.GetNetCode() == net and o.m_Uuid.AsString() not in mine]
    for z in b.Zones():
        if z.GetNetCode() != net or z.GetIsRuleArea():
            continue
        for l in z.GetLayerSet().CuStack():
            fill = z.GetFilledPolysList(l)
            for i in range(fill.OutlineCount()):
                bit = pcbnew.SHAPE_POLY_SET(fill.COutline(i))
                touch = lambda o: o.IsOnLayer(l) and bit.Collide(o.GetEffectiveShape(l), 0)
                if any(map(touch, group)) and any(map(touch, others)):
                    return False
    return True


def strays(b, items):
    """Take out tracks of ours that ended up joining nothing. Returns the items that stay."""
    b.BuildConnectivity()
    conn = b.GetConnectivity()
    uid = lambda t: t.m_Uuid.AsString()
    ours, alive, dead = {uid(it["track"]) for it in items}, set(), set()
    for it in items:
        if uid(it["track"]) in alive | dead:
            continue
        seen, todo, group, held, poured = {uid(it["track"])}, [it["track"]], [], False, False
        while todo and not held:
            group.append(todo.pop())
            for o in conn.GetConnectedItems(group[-1]):
                kind = o.Type()
                if kind == pcbnew.PCB_ZONE_T:
                    poured = True
                    continue
                k = kind != pcbnew.PCB_PAD_T and uid(o)
                if not k or k not in ours or k in alive:
                    held = True
                    break
                if k not in seen:
                    seen.add(k); todo.append(o)
        (alive if held or poured and not adrift(b, group) else dead).update(seen)
    for it in items:
        if uid(it["track"]) in dead:
            b.Remove(it["track"])
    GONE.extend(it["track"] for it in items if uid(it["track"]) in dead)
    return [it for it in items if uid(it["track"]) not in dead]


def dead(ex, items):
    """Take out tracks and vias of ours that only tie scraps of pour to each other, with no pad on any of them. Returns the items that stay."""
    b, cell, ours, gone = ex.b, pcbnew.FromMM(1), {}, set()
    for it in items:
        ours.setdefault(it["net"], []).append(it["track"])
    for net in {z.GetNetCode() for z in ex.pours} & set(ours):
        things = [t for t in b.GetTracks() if t.GetNetCode() == net]
        n, pads = len(things), [p for p in b.GetPads() if p.GetNetCode() == net]
        things += pads
        par = list(range(len(things)))
        def root(i):
            while par[i] != i:
                par[i] = par[par[i]]; i = par[i]
            return i
        ends = [{(q.x, q.y) for q in (t.GetStart(), t.GetEnd())} if i < n else {(t.GetPosition().x, t.GetPosition().y)} for i, t in enumerate(things)]
        at = {}
        for i, e in enumerate(ends):
            for x, y in e:
                at.setdefault((x // cell, y // cell), []).append((i, x, y))
        half = [(t.GetWidth(pcbnew.F_Cu) if t.Type() == pcbnew.PCB_VIA_T else t.GetWidth()) // 2 - 1000 if i < n else 0 for i, t in enumerate(things)]      # it is the copper that touches, not the point
        reach = max(half, default=0)
        boxed = lambda bb: ((x, y) for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1) for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1))
        for i, t in enumerate(things):                  # who has an end on it
            bb = t.GetBoundingBox()
            bb.Inflate(max(reach, 0))
            for c in boxed(bb):
                for j, x, y in at.get(c, ()):
                    if root(i) != root(j) and t.HitTest(pcbnew.VECTOR2I(x, y), max(half[j], 0)) and any(t.IsOnLayer(l) and things[j].IsOnLayer(l) for l in ex.cu):
                        par[root(i)] = root(j)
        for z in b.Zones():
            if z.GetNetCode() != net or z.GetIsRuleArea():
                continue
            for l in ex.cu:
                if not z.IsOnLayer(l) or not z.HasFilledPolysForLayer(l):
                    continue
                fill = z.GetFilledPolysList(l)
                for k in range(fill.OutlineCount()):
                    bit, first = pcbnew.SHAPE_POLY_SET(fill.COutline(k)), None
                    bb = bit.BBox()
                    for i, t in enumerate(things):
                        if (first is None or root(i) != root(first)) and t.IsOnLayer(l) and bb.Intersects(t.GetBoundingBox()) and bit.Collide(t.GetEffectiveShape(l), 0):
                            if first is not None:
                                par[root(i)] = root(first)
                            first = i
        alive = {root(i) for i in range(n, len(things))}
        mine = {t.m_Uuid.AsString() for t in ours[net]}
        alive |= {root(i) for i in range(n) if things[i].m_Uuid.AsString() not in mine}      # what was there before is not ours to judge
        gone |= {things[i].m_Uuid.AsString() for i in range(n) if root(i) not in alive}
    if not gone:
        return items
    out = [it for it in items if it["track"].m_Uuid.AsString() in gone]
    for it in out:
        b.Remove(it["track"]); GONE.append(it["track"])
    return [it for it in items if it["track"].m_Uuid.AsString() not in gone]


def mismatch(b, path=""):
    """Is the board laid out finer than its settings say, as when its project file is missing? A sentence about it, or None."""
    if path and Path(path).with_suffix(".kicad_dru").exists():      # those may have their own sizes
        return None
    wide, vias, cls = {}, {}, {code: n.GetNetClassSlow() for code, n in b.GetNetInfo().NetsByNetcode().items()}
    for t in b.GetTracks():
        c = cls[t.GetNetCode()]
        if t.Type() == pcbnew.PCB_VIA_T:
            vias.setdefault((round(MM(t.GetWidth(pcbnew.F_Cu)), 3), round(MM(c.GetViaDiameter()), 3)), []).append(1)
        else:
            wide.setdefault((round(MM(t.GetWidth()), 3), round(MM(c.GetTrackWidth()), 3)), []).append(MM(t.GetLength()))
    said = []
    for what, seen, least in (("tracks", wide, 100), ("vias", vias, 10)):
        total, finer = sum(map(sum, seen.values())), {k: sum(v) for k, v in seen.items() if k[0] < 0.85 * k[1]}
        if total >= least and sum(finer.values()) > 0.5 * total:
            is_, says = max(finer, key=finer.get)
            said.append(f"{what} are mostly {is_:g} mm, its settings say {says:g} mm")
    return "On this board " + "; ".join(said) + "." if said else None


def untie(b):
    """Two copper areas of the same priority and without an ID of their own (old files): KiCad fills neither, and waits for ever.
    Gives every area a priority of its own, in the order they had. Returns (what they had, names of the pairs)."""
    zs = [z for z in b.Zones() if not z.GetIsRuleArea()]
    ties = [(a, z) for i, z in enumerate(zs) for a in zs[:i] if a.GetAssignedPriority() == z.GetAssignedPriority() and not a.HigherPriority(z) and not z.HigherPriority(a)
            and a.GetBoundingBox().Intersects(z.GetBoundingBox()) and any(a.IsOnLayer(l) for l in z.GetLayerSet().CuStack())]
    if not ties:
        return [], []
    had = [(z, z.GetAssignedPriority()) for z in zs]
    order = sorted(range(len(zs)), key=functools.cmp_to_key(lambda i, j: zs[i].HigherPriority(zs[j]) - zs[j].HigherPriority(zs[i]) or i - j))
    for rank, i in enumerate(order):
        zs[i].SetAssignedPriority(rank)
    return had, sorted({" and ".join(sorted((a.GetNetname(), z.GetNetname()))) for a, z in ties})


def bare_drops(b):
    """Take out teardrops with no track left in them. Returns them."""
    tracks = [t for t in b.GetTracks() if t.Type() != pcbnew.PCB_VIA_T]
    out = [z for z in b.Zones() if z.IsTeardropArea() and not any(
        t.GetNetCode() == z.GetNetCode() and z.IsOnLayer(t.GetLayer()) and z.GetBoundingBox().Intersects(t.GetBoundingBox())
        and z.Outline().Collide(t.GetEffectiveShape(t.GetLayer()), 0) for t in tracks)]
    for z in out:
        b.Remove(z)
    return out


def loose(b):
    """Stitching: ground vias with nothing but zones on them, where ground is poured on two layers. Locked ones are left alone."""
    on = {}
    for z in b.Zones():
        if not z.GetIsRuleArea() and "GND" in z.GetNetname().upper():
            on.setdefault(z.GetNetCode(), set()).update(z.GetLayerSet().CuStack())
    on, cell, used = {n for n, k in on.items() if len(k) > 1}, pcbnew.FromMM(1), {}
    spots = [q for t in b.GetTracks() if t.Type() != pcbnew.PCB_VIA_T and t.GetNetCode() in on for q in (t.GetStart(), t.GetEnd())]
    for q in spots:
        used.setdefault((q.x // cell, q.y // cell), []).append(q)
    for p in b.GetPads():
        if p.GetNetCode() in on:
            bb = p.GetBoundingBox()
            for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1):
                for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1):
                    used.setdefault((x, y), []).append(p)
    def idle(v):
        at = v.GetPosition()
        near = [q for i in (-1, 0, 1) for j in (-1, 0, 1) for q in used.get((at.x // cell + i, at.y // cell + j), ())]
        return not any(q.HitTest(at) if isinstance(q, pcbnew.PAD) else v.HitTest(q) for q in near)
    return [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetCode() in on and not t.IsLocked() and idle(t)]


def stranded(b, items):
    """Vias from before that no copper of their net reaches: the check lists them as open, and no track can be asked for."""
    ours, out = {i["track"].m_Uuid.AsString() for i in items}, []
    vias = [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T and t.GetNetCode() > 0 and t.m_Uuid.AsString() not in ours]
    if not vias:
        return out
    by = {}
    for t in list(b.GetTracks()) + list(b.GetPads()) + [z for z in b.Zones() if not z.GetIsRuleArea()]:
        by.setdefault(t.GetNetCode(), []).append(t)
    for v in vias:
        bb, held = v.GetBoundingBox(), False
        for t in by[v.GetNetCode()]:
            if t.m_Uuid.AsString() == v.m_Uuid.AsString() or not bb.Intersects(t.GetBoundingBox()):
                continue
            for l in b.GetEnabledLayers().CuStack():
                if not t.IsOnLayer(l):
                    continue
                s = t.GetFilledPolysList(l) if isinstance(t, pcbnew.ZONE) and t.HasFilledPolysForLayer(l) else None if isinstance(t, pcbnew.ZONE) else t.GetEffectiveShape(l)
                if s is not None and s.Collide(v.GetEffectiveShape(l), 0):
                    held = True
                    break
            if held:
                break
        if not held:
            out.append((v.GetNetname(), round(MM(v.GetPosition().x), 2), round(MM(v.GetPosition().y), 2)))
    return out


def put_back(ex, vias, items):
    """Vias that were taken out go back where no new track or via is in the way. Returns the ones left off."""
    b, ds, cell, near, off = ex.b, ex.ds, pcbnew.FromMM(2), {}, []
    cells = lambda bb: ((x, y) for x in range(bb.GetLeft() // cell, bb.GetRight() // cell + 1) for y in range(bb.GetTop() // cell, bb.GetBottom() // cell + 1))
    for it in items:
        for c in cells(it["track"].GetBoundingBox()):
            near.setdefault(c, []).append(it)
    seen, far = {}, pcbnew.FromMM(max(ex.P.most if ex.P else 0, 1.5))
    def known(t, l):
        k = id(t), l
        if k not in seen:
            seen[k] = whole(t, l), ex.P and ex.P.item(t, l)
        return seen[k]
    for v in vias:
        me, at, bb = ex.P and ex.P.item(v, ex.cu[0]), v.GetPosition(), v.GetBoundingBox()
        bb.Inflate(pcbnew.FromMM(max(1.5, ex.P.most if ex.P else 0)))
        def blocks(it):
            t = it["track"]
            if "via" in it and math.hypot(t.GetPosition().x - at.x, t.GetPosition().y - at.y) < (t.GetDrillValue() + v.GetDrillValue()) / 2 + ds.m_HoleToHoleMin:
                return True
            if it["net"] == v.GetNetCode():
                return False
            for l in ex.cu if "via" in it else [t.GetLayer()]:
                s, it_is = known(t, l)
                if not s.Collide(at, far + v.GetWidth(l) // 2):
                    continue
                gap = pcbnew.FromMM(ex.P.need(me, t, l)) if ex.P else max(v.GetOwnClearance(l), t.GetOwnClearance(l), ds.m_MinClearance)
                hole = pcbnew.FromMM(ex.P.gap(me, it_is, "hole_clearance")) if ex.P else ds.m_HoleClearance
                if s.Collide(whole(v, l), max(gap, t.GetWidth() if "seg" in it and it["net"] in ex.rf else 0)) or s.Collide(v.GetEffectiveHoleShape(), hole):
                    return True
            return False
        if any(blocks(it) for it in {id(i): i for c in cells(bb) for i in near.get(c, ())}.values()):
            off.append(v)
        else:
            b.Add(v)
    return off


AWAY = 30       # what each step costs an RF track so near to another net's pad that no via fits between them
GONE = []       # removed tracks stay referenced; freeing them upsets pcbnew


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board"); ap.add_argument("out")
    ap.add_argument("--minutes", type=float, default=30, help="time limit, it ends sooner when everything is joined or it gets no further")
    ap.add_argument("--time", type=float, help="limit in seconds instead, for tests"); ap.add_argument("--grid", type=float, default=0)
    ap.add_argument("--nets"); ap.add_argument("--layers", default=""); ap.add_argument("--result"); ap.add_argument("--stop", default="")
    ap.add_argument("--rf", help="nets or net classes to lay first as RF lines, with commas; left out: classes with RF in their name; '': none")
    ap.add_argument("--ghz", type=float, default=2.4, help="highest frequency on them, for the spacing of the ground vias along them")
    ap.add_argument("--rf-50", action="store_true", help="RF tracks no wider than 50 ohm needs over the nearest ground plane, where the board's rules allow it")
    ap.add_argument("--no-pairs", action="store_true", help="differential pairs as two separate tracks")
    ap.add_argument("--no-stitch", action="store_true", help="no ground vias beside signal vias")
    ap.add_argument("--give-way", action="store_true", help="take out ground stitching vias first and put back those that still fit")
    ap.add_argument("--strip", action="store_true", help="remove all tracks and vias first, except locked ones")
    args = ap.parse_args()
    until = time.time() + (args.time or args.minutes * 60)
    exe = core()
    src, dst = Path(args.board), Path(args.out)
    tmp = Path(tempfile.mkdtemp(prefix="pathfinder_"))
    stop = Path(args.stop) if args.stop else tmp / "stop"
    b = pcbnew.LoadBoard(str(src))
    for ext in (".kicad_pro", ".kicad_dru"):            # net classes and rules live beside the board
        if src.with_suffix(ext).exists() and src.with_suffix(ext).resolve() != dst.with_suffix(ext).resolve():
            shutil.copy(src.with_suffix(ext), dst.with_suffix(ext))
    finer = mismatch(b, args.board)
    if args.strip:
        old = [t for t in b.GetTracks() if not t.IsLocked()]
        for t in old:
            b.Remove(t)
        GONE.extend(old + bare_drops(b))
    say("STAGE Getting the board ready")
    tied = untie(b)[1]
    filler = pcbnew.ZONE_FILLER(b)
    filling = time.time()
    if b.Zones():
        filler.Fill(b.Zones())
    filling = time.time() - filling
    pcbnew.SaveBoard(str(dst), b)
    joins = to_join(b)
    if not joins:                                       # a finished board stays as it is
        now = drc(dst)
        res = {"items": [], "tied": tied, "finer": finer, "missing": {}, "shut": {}, "narrow": {}, "pairs": [], "coupled": [], "under": {}, "stitched": 0, "lone": 0, "propped": 0, "spare": [], "rules": None, "rf": None, "loose": 0,
               "adrift": [], "inner": {}, "lifted": 0, "off": [], "before": now, "after": now, "seconds": 0, "summary": "DONE 0 0 0 0 0", "finished": True}
        if args.result:
            json.dump(res, open(args.result, "w", encoding="utf-8"))
        say("RESULT " + json.dumps(res))
        shutil.rmtree(tmp, ignore_errors=True)
        return
    was = []                                            # the check can take as long as the routing, so side by side
    checking = threading.Thread(target=lambda: was.append(drc(dst)), daemon=True)
    checking.start()
    nets = json.load(open(args.nets, encoding="utf-8")) if args.nets else None
    custom = places.load(src.with_suffix(".kicad_dru"), b, list(b.GetEnabledLayers().CuStack()))
    if custom:
        say("STAGE Reading the custom rules")
    lifted, off = loose(b), []
    spare = len(lifted)
    if args.give_way:
        for v in lifted:
            b.Remove(v)
        GONE.extend(lifted)
    else:
        lifted = []
    ex = Exporter(b, args, nets, custom)
    say(f"STAGE Routing on {', '.join(b.GetLayerName(l) for l in ex.routed)}, {ex.grid()[0]:g} mm grid")
    t0 = time.time()
    whole = args.time or args.minutes * 60
    limit = max(until - t0 - min(whole * 0.4, filling * 15), whole / 2)      # what comes after the routing takes its share of the time too
    early, thin = [], []
    if ex.rf & set(ex.of):                              # those outside the selection are only kept clear of
        say(f"STAGE Laying {len(ex.rf & set(ex.of))} RF nets first")
        early, thin = lay_rf(exe, ex, tmp, limit, stop)
        say("STAGE Routing the other nets")
    items, missing, narrow, done = run(exe, ex, tmp, limit, stop, brief=bool(early))
    items, narrow = early + items, thin + narrow
    joint = set(missing) - ex.rf if early else set()    # two nets can share the only way out the RF lines left: once more, with those laid along with them
    if joint and not stop.exists() and time.time() - t0 < limit / 2:
        say(f"STAGE Laying the RF nets again, {len(joint)} still open along with them")
        old = items, missing, narrow, done, set(ex.land), list(ex.shut), ex.lone
        for it in items:
            b.Remove(it["track"]); GONE.append(it["track"])
        early, thin = lay_rf(exe, ex, tmp, limit, stop, joint)
        say("STAGE Routing the other nets")
        items, missing, narrow, done = run(exe, ex, tmp, limit, stop)
        items, narrow = early + items, thin + narrow
        if sum(missing.values()) >= sum(old[1].values()):       # no better: as it was
            for it in items:
                b.Remove(it["track"]); GONE.append(it["track"])
            items, missing, narrow, done, ex.land, ex.shut, ex.lone = old
            for it in items:
                b.Add(it["track"])
    if lifted:
        off = put_back(ex, lifted, items)
    wider = widen(ex, items, set(narrow))
    taper(ex, items)
    propped = 0
    if b.Zones():
        say("STAGE Filling zones and joining cut-off pieces")
        joining = 0
        for _ in range(5):                              # a refill can part a thin neck, so look again
            began = time.time()
            pcbnew.ZONE_FILLER(b).Fill(b.Zones())
            kept = dead(ex, strays(b, items))
            fewer, items = len(kept) < len(items), kept
            more = []
            now = time.time()
            if _ < 4 and (not _ or now + joining + 2 * (now - began) < until):      # that much again to fill and to check
                more, missing, thin, _d = run(exe, ex, tmp, 15, stop, join=True)
                joining = time.time() - now
                wider += widen(ex, more, set(thin))
                taper(ex, more)
                items += more
                narrow += thin
            if not more:
                break
        if fewer:
            pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        for _ in range(2):                              # a new track may cost the pad beside it a spoke
            if time.time() + (2 + 2 * _) * filling > until:
                break
            more = props(ex, starved(ex))
            if not more:
                break
            propped += len(more)
            items += more
            pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    say("STAGE Checking the result with KiCad's design rules")
    checking.join()
    before = was[0] if was else None
    if before and before["unconnected"] >= 499:
        before["unconnected"] = max(499, joins)
    pcbnew.SaveBoard(str(dst), b)
    after = drc(dst)
    worse = lambda a, z: a and z and (a["unconnected"] + sum(a["errors"].values()) > z["unconnected"] + sum(z["errors"].values()))
    if wider and before and after and time.time() + 4 * filling < until and (after["unconnected"] or any(v > before["errors"].get(k, 0) for k, v in after["errors"].items())):
        for it, w in wider:                             # was it the widening? Then not
            w = min(w, it["seg"][4]); it["was"] = it["seg"][4]; it["seg"][4] = w; it["track"].SetWidth(pcbnew.FromMM(w))
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        pcbnew.SaveBoard(str(dst), b)
        plain = drc(dst)
        if worse(after, plain):
            after = plain
        else:
            for it, w in wider:
                it["seg"][4] = it["was"]; it["track"].SetWidth(pcbnew.FromMM(it["was"]))
            pcbnew.ZONE_FILLER(b).Fill(b.Zones())
            pcbnew.SaveBoard(str(dst), b)
    if after and after["unconnected"] >= 499:
        after["unconnected"] = max(499, to_join(b))
    if after:                                           # the check knows best what is open
        codes = {n.GetNetname(): c for c, n in b.GetNetInfo().NetsByNetcode().items()}
        missing = {codes[n]: k for n, k in after["nets"].items() if n in codes}
    under = ex.beneath(items)
    lines = ex.rf_report(items) if ex.rf else None
    slim = {}                                           # mm of track that stayed under the class width
    for it in items:
        if it["net"] in narrow and "seg" in it and not it.get("pair") and it["seg"][4] < ex.full(it) - 0.001:
            slim[it["net"]] = slim.get(it["net"], 0) + pcbnew.ToMM(it["track"].GetLength())
    adrift = stranded(b, items) if after and after["unconnected"] else []
    inner = {}                                          # mm of track in ground layers that were to stay whole
    for it in items:
        if "seg" in it and it["layer"] in ex.spare:
            inner[b.GetLayerName(it["layer"])] = inner.get(b.GetLayerName(it["layer"]), 0) + MM(it["track"].GetLength())
    name = lambda n: b.FindNet(n).GetNetname()
    coupled = []                                        # pairs laid side by side: [name, name, mm together, mm of track in each]
    for (p, n), together in ex.coupled.items():
        if together:
            whole_ = [sum(MM(t.GetLength()) for t in b.GetTracks() if t.GetNetCode() == k and t.Type() != pcbnew.PCB_VIA_T) for k in (p, n)]
            coupled.append([name(p), name(n), round(together, 1)] + [round(v, 1) for v in whole_])
    for it in items:
        it["net"] = name(it["net"])
        del it["track"]; it.pop("was", None)
    shut = {}                                           # pins with no legal way out: {net: [part-pin]}
    for n, x, y in ex.shut:
        if n in missing:
            near = [(math.hypot(MM(p.GetPosition().x) - x, MM(p.GetPosition().y) - y), f"{fp.GetReference()}-{p.GetNumber()}") for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetCode() == n]
            shut.setdefault(name(n), []).append(min(near)[1])
    res = {"items": items, "tied": tied, "finer": finer, "shut": shut, "missing": {name(n): k for n, k in missing.items()}, "narrow": {name(n): round(v, 1) for n, v in slim.items()}, "pairs": ex.pairs(), "coupled": coupled, "under": under, "stitched": sum(bool(i.get("stitch")) for i in items), "lone": ex.lone, "propped": propped, "spare": [b.GetLayerName(l) for l in ex.cu if l not in ex.routed],
           "rules": custom and custom.report(), "rf": lines, "loose": spare, "adrift": adrift, "inner": {l: round(v, 1) for l, v in inner.items()}, "lifted": len(lifted), "off": [v.m_Uuid.AsString() for v in off], "before": before, "after": after, "seconds": round(time.time() - t0, 1), "summary": done}
    if args.result:
        json.dump(res, open(args.result, "w", encoding="utf-8"))
    say("RESULT " + json.dumps({k: v for k, v in res.items() if k != "items"}))
    shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
