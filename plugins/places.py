# Copyright (c) 2026 ZaPpi3, https://github.com/ZaPpi3/kicad-pathfinder-router
# PolyForm Noncommercial License 1.0.0, see LICENSE.
"""Custom rules on the map: the board is cut into places where they come to the same thing, and each class of net gets its widths and
clearances for every place. The router only ever sees the numbers."""
import functools
import re
import pcbnew
try:
    from .rules import MAYBE, Rules, Thing, like
except ImportError:
    from rules import MAYBE, Rules, Thing, like

MM, ERR, ROUND = pcbnew.ToMM, pcbnew.FromMM(0.005), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS
VIAS = -1               # vias have a map of their own, next to one for each layer
STEP = 0.2              # a track may stick out this much further than its half width: one and a half grid steps


def load(path, b, cu):
    """The rules beside a board, or None if there are none that matter to a router."""
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    rules = Rules(text, {l: tuple({b.GetLayerName(l), pcbnew.LayerName(l)}) for l in cu})
    return rules if rules or rules.skipped else None


def suffix(name):
    """(name of the other half, common part) of a differential pair, or None."""
    m = re.search(r"(P|N|\+|-)([\d_]*)$", name)
    if not m or not m.start() or (m.group(1) in "PN" and not re.search(r"[\d_]$", name[:m.start()])):
        return None
    return name[:m.start()] + {"P": "N", "N": "P", "+": "-", "-": "+"}[m.group(1)] + m.group(2), name[:m.start()]


class Places:
    def __init__(self, b, rules, cu, wanted, box, thin=None):
        self.b, self.r, self.cu, self.ds, self.memo, self.known, self.seen = b, rules, cu, b.GetDesignSettings(), {}, {}, {}
        d = self.ds
        self.floor = MM(d.m_TrackMinWidth) or 0.15
        self.cap = []                                   # by signature: no wider than this, where the rules let it
        self.sigs, self.sig_of, names = [], {}, {n.GetNetname() for n in b.GetNetInfo().NetsByNetcode().values()}
        need_name, need_pair = any(q[1] in ("netname", "net") for q in rules.asks), any(q[1] == "indiffpair" for q in rules.asks)
        index = {}
        for code, net in b.GetNetInfo().NetsByNetcode().items():
            n = net.GetNetClassSlow() if hasattr(net, "GetNetClassSlow") else net.GetNetClass()
            pair = suffix(net.GetNetname()) if need_pair else None
            t = Thing("Track", tuple(n.GetName().split(",")), net.GetNetname() if need_name else "", pair[1] if pair and pair[0] in names else None)
            size = MM(n.GetTrackWidth()), max(MM(n.GetClearance()), 0), MM(n.GetViaDiameter()), MM(n.GetViaDrill())
            cap = (thin or {}).get(code)
            k = rules.alike(t), size, cap
            if k not in index:
                index[k] = len(self.sigs)
                self.sigs.append((t, (min(size[0], cap or 1e9),) + size[1:])); self.cap.append(cap)
            self.sig_of[code] = index[k]
        self.group = {}                                 # layers that no rule tells apart
        for l in cu:
            k = tuple(r.layer is None or l in r.layer for r in rules.rules), l if rules.by_layer else None, tuple(self.area(s, l).Area() for s in rules.spots)
            self.group[l] = next((g for g, q in self.memo.items() if q == k), l)
            self.memo[l] = k
        self.memo.clear()
        self.reps = sorted(set(self.group.values()), key=cu.index)
        self.slim = {}
        self.cut(box)
        self.merge({self.sig_of[c] for c in wanted})

    # -- where the areas are
    def area(self, spot, l):
        """What a rule means by a courtyard or an area. For vias: (on every layer it is on, on any of them)."""
        if (spot, l) in self.known:
            return self.known[spot, l]
        kind, arg = spot
        out = pcbnew.SHAPE_POLY_SET()
        if kind in ("courtyard", "front", "back"):
            if arg.upper().startswith("${CLASS:"):
                self.r.odd.add(arg)
            for fp in self.b.GetFootprints():
                if like(fp.GetReference(), arg) or (":" in arg and like(fp.GetFPIDAsString(), arg)):
                    for side, no in ((pcbnew.F_CrtYd, "back"), (pcbnew.B_CrtYd, "front")):
                        if kind != no:
                            out.BooleanAdd(plain(fp.GetCourtyard(side)))
        else:
            zones = [z for z in list(self.b.Zones()) + [z for fp in self.b.GetFootprints() for z in fp.Zones()] if like(z.GetZoneName(), arg)]
            for z in zones:
                if l == VIAS and all(z.IsOnLayer(q) for q in self.cu) or l != VIAS and z.IsOnLayer(l):
                    out.BooleanAdd(plain(z.Outline()))
            if l == VIAS:                               # an area on some layers only: it may or may not count for a via
                some = pcbnew.SHAPE_POLY_SET(out)
                for z in zones:
                    some.BooleanAdd(plain(z.Outline()))
                self.known[spot, "some"] = some
        self.known[spot, l] = out
        return out

    def lies(self, it, l):
        """How a pad, track or zone lies to each area: {spot: True or False}"""
        out = {}
        for s in self.r.spots:
            p = self.area(s, l)
            if not p.OutlineCount():
                continue
            zone = it.Type() == pcbnew.PCB_ZONE_T
            if s[0] == "enclosed":
                q = pcbnew.SHAPE_POLY_SET()
                if zone:
                    q = plain(it.Outline())
                else:
                    it.TransformShapeToPolygon(q, l, 0, ERR, pcbnew.ERROR_INSIDE)
                    q.ClearArcs()
                q.BooleanSubtract(p)
                out[s] = q.Area() < 1e6
            elif zone:
                q = plain(it.Outline()); q.BooleanIntersection(p)
                out[s] = q.OutlineCount() > 0
            else:
                bb, ab = it.GetBoundingBox(), p.BBox()
                out[s] = bb.Intersects(ab) and p.Collide(it.GetEffectiveShape(l), 0)
        return out

    # -- what the rules come to
    def thing(self, kind, sig, l, inside=(), part=None):
        t = self.sigs[sig][0]
        if any(isinstance(v, float) for v in dict(inside).values()):
            inside = {s: v if not isinstance(v, float) else True if self.touch(s, sig, l) >= v else MAYBE for s, v in dict(inside).items()}
        k = kind, sig, l, tuple(sorted(dict(inside).items(), key=str)), part
        if k not in self.seen:
            self.seen[k] = Thing(kind, t.classes, t.net, t.pair, frozenset(self.cu if l == VIAS else (l,)), part, inside), sig, l, k
        return self.seen[k]

    def gap(self, a, z, kind="clearance"):
        """Clearance two things must keep, in mm."""
        k = (a[3], z[3], kind)
        if k not in self.memo:
            low = max(0 if t[0].kind == "Graphic" else self.sigs[t[1]][1][1] for t in (a, z))
            if kind == "hole_clearance":
                low = MM(self.ds.m_HoleClearance)
            on = [a[2]] if a[2] != VIAS else [z[2]] if z[2] != VIAS else self.reps
            v = max(self.r.limits(kind, a[0], z[0], self.group.get(l, l), low)[0] for l in on)
            self.memo[k] = self.memo[(z[3], a[3], kind)] = max(v, MM(self.ds.m_MinClearance)) if kind == "clearance" else v
        return self.memo[k]

    def hole(self):
        """The most room any rule asks between a via hole of ours and copper of another net."""
        if "hole_clearance" not in self.r.has:
            return 0
        vias = [self.thing("Via", s, VIAS, i) for i in self.states[VIAS] for s in range(len(self.sigs))]
        return max(self.gap(v, o, "hole_clearance") for v in vias for o in self.partners())

    def sizes(self, t):
        """(full width or via size, narrowest or drill, edge clearance, forbidden)"""
        th, sig, l, _ = t
        d, (w, c, v, h) = self.ds, self.sigs[sig][1]
        edge = max(MM(d.m_CopperEdgeClearance), 0.01)
        edge = self.r.limits("edge_clearance", th, Thing("Graphic"), None if l == VIAS else l, edge)[0] if "edge_clearance" in self.r.has else edge
        inside = lambda lim: max(lim[0], min(lim[1], lim[2] if lim[2] is not None else 1e9))
        if l == VIAS:
            h = inside(self.r.limits("hole_size", th, None, None, MM(d.m_MinThroughDrill), h))
            ring = self.r.limits("annular_width", th, None, None, MM(d.m_ViasMinAnnularWidth))[0]
            return max(inside(self.r.limits("via_diameter", th, None, None, MM(d.m_ViasMinSize), v)), h + 2 * ring), h, edge, self.r.banned(th, {"via", "through_via", "hole"})
        base = MM(d.m_TrackMinWidth)
        lim = self.r.limits("track_width", th, None, l, base, w)
        full = inside(lim)
        if self.cap[sig]:
            full = max(lim[0], min(full, self.cap[sig]))
        return full, min(full, lim[0] if lim[0] != base else self.floor), edge, self.r.banned(th, {"track"})

    def partners(self, spot=None):
        """One of everything a clearance rule could tell apart."""
        parts = {None} | {(a, a) for r in self.r.rules if r.test for a in re.findall(r"'([^']*)'", str(r.test)) if "memberoffootprint" in str(r.test) or "parent" in str(r.test) or "reference" in str(r.test)}
        for l in self.reps + [VIAS]:
            for ins in self.states[l]:
                for s in range(len(self.sigs)):
                    if l == VIAS:
                        yield self.thing("Via", s, l, ins)
                    else:
                        yield self.thing("Track", s, l, ins)
                        yield self.thing("Zone", s, l, ins)
                        for part in parts:
                            yield self.thing("Pad", s, l, ins, part)

    def fringe(self, spot, l):
        """How far outside an area copper must already obey its rules, because it could reach in. 0 if they are never the stricter ones."""
        far = 0
        others = {s: v for v in (False, True) for s in self.r.spots if s != spot}
        enclosed = spot[0] == "enclosed"
        for sig in range(len(self.sigs)):
            for rest in ({**others}, {s: False for s in others}):
                a, z = (self.thing("Via" if l == VIAS else "Track", sig, l, {**rest, spot: v}) for v in ((False, True) if enclosed else (True, False)))
                sa, sz = self.sizes(a), self.sizes(z)
                worse = sa[3] > sz[3] or sa[0] < sz[0] or sa[1] > sz[0] or sa[2] > sz[2]
                if l == VIAS and not worse:
                    worse = sa[1] != sz[1]
                if not worse:
                    for other in range(len(self.sigs)):
                        for kind, q in (("Track", self.reps[0] if l == VIAS else l), ("Via", VIAS), ("Pad", self.reps[0] if l == VIAS else l), ("Zone", self.reps[0] if l == VIAS else l)):
                            for v in (False, True):
                                t = self.thing(kind, other, q, {**rest, spot: v})
                                worse = worse or self.gap(a, t) > self.gap(z, t) + 1e-6
                if worse:
                    far = max(far, max(sa[0], sz[0]) / 2 + STEP)
        return far

    def touch(self, spot, sig, l):
        """Copper this near an area reaches into it even at its smallest, and that counts as inside."""
        if (spot, sig, l) not in self.slim:
            v = [self.sizes(self.thing("Via" if l == VIAS else "Track", sig, l, {**{s: r for s in self.r.spots}, spot: w})) for r in (False, True) for w in (False, True)]
            self.slim[spot, sig, l] = 0 if spot[0] == "enclosed" else round(max(0, min(q[0 if l == VIAS else 1] for q in v) / 2 - 0.004), 4)
        return self.slim[spot, sig, l]

    def cut(self, box):
        """Cut each layer into pieces by the areas: self.pieces[layer] = [(how it lies, outline)]"""
        self.pieces, self.states = {}, {}
        for l in self.reps + [VIAS]:
            whole = pcbnew.SHAPE_POLY_SET(); whole.NewOutline()
            for x, y in ((box[0], box[1]), (box[2], box[1]), (box[2], box[3]), (box[0], box[3])):
                whole.Append(pcbnew.FromMM(x + (1 if x == box[2] else -1)), pcbnew.FromMM(y + (1 if y == box[3] else -1)))
            pieces = [({}, whole)]
            for s in self.r.spots:
                sure = pcbnew.SHAPE_POLY_SET(self.area(s, l))
                some = pcbnew.SHAPE_POLY_SET(self.known[s, "some"] if l == VIAS and (s, "some") in self.known else sure)
                if not some.OutlineCount():
                    continue
                far = pcbnew.FromMM(self.fringe(s, l))
                if far:
                    if s[0] == "enclosed":
                        sure.Deflate(far, ROUND, ERR)
                    else:
                        some.Inflate(far, ROUND, ERR)
                inner, near = sure, None
                reach = [r for r in sorted({self.touch(s, k, l) for k in range(len(self.sigs))}) if not far or pcbnew.FromMM(r) < far] if s[0] != "enclosed" else []
                if reach and reach[0]:                  # so close that all copper touches it
                    inner = pcbnew.SHAPE_POLY_SET(sure); inner.Inflate(pcbnew.FromMM(reach[0]), ROUND, ERR); sure = inner
                if len(reach) > 1 and l != VIAS:        # and where all but the thinnest does
                    sure = pcbnew.SHAPE_POLY_SET(self.area(s, l)); sure.Inflate(pcbnew.FromMM(reach[1]), ROUND, ERR)
                    near = pcbnew.SHAPE_POLY_SET(sure); near.BooleanSubtract(inner)
                some.BooleanAdd(sure)
                more = []
                for lie, area in pieces:
                    q = pcbnew.SHAPE_POLY_SET(area); q.BooleanIntersection(inner)
                    m = pcbnew.SHAPE_POLY_SET(area); m.BooleanIntersection(some); m.BooleanSubtract(sure)
                    o = pcbnew.SHAPE_POLY_SET(area); o.BooleanSubtract(some)
                    n = pcbnew.SHAPE_POLY_SET(area if near else pcbnew.SHAPE_POLY_SET()); n.BooleanIntersection(near or n)
                    more += [({**lie, s: v}, p) for v, p in ((True, q), (reach[1] if near else 0, n), (MAYBE, m), (False, o)) if p.Area() > 1e8]       # 0.0001 mm2
                pieces = more
            self.pieces[l] = pieces
            states = {tuple(sorted(lie.items(), key=str)): lie for lie, _ in pieces}
            self.states[l] = list(states.values())

    def merge(self, wanted):
        """Nets that come to the same everywhere share a class. Gives self.base (class records), self.of_sig, self.effs and self.at."""
        partners = list(self.partners())
        def vector(t):
            return tuple(round(self.gap(t, p), 4) for p in partners if p[2] in (t[2], VIAS) or t[2] == VIAS)
        spots = [(l, i) for l in self.reps + [VIAS] for i in range(len(self.states[l]))]
        look = lambda sig, l, i: self.thing("Via" if l == VIAS else "Track", sig, l, self.states[l][i])
        same, self.base, self.of_sig = {}, [], {}
        for sig in sorted(wanted):
            has = [look(sig, l, i) for l, i in spots]
            k = tuple((self.sizes(t), vector(t)) for t in has)
            if k not in same:
                w, c, v, h = self.sigs[sig][1]
                tight = any(q[0][1] < q[0][0] - 0.001 for q, (l, _) in zip(k, spots) if l != VIAS)
                same[k] = len(self.base) + tight
                if tight:
                    self.base.append((sig, True, -1))   # the same nets, as narrow as they may go
                self.base.append((sig, False, len(self.base) - 1 if tight else -1))
            self.of_sig[sig] = same[k]
        self.effs, self.at, index = [], {}, {}
        for l, i in spots:
            row = []
            for sig, slim, _ in self.base:
                t = look(sig, l, i)
                a, z, edge, no = self.sizes(t)
                size = (0, a, z) if l == VIAS else (z if slim else a, 0, 0)
                k = (size, edge, no, l == VIAS or l, vector(t))
                if k not in index:
                    index[k] = len(self.effs)
                    self.effs.append((size, edge, no, t))
                row.append(index[k])
            self.at[l, i] = row

    # -- for the router
    def number(self, l, lie):
        """Which place a piece is: counted through all layers, from 1."""
        n = 1
        for g in self.reps + [VIAS]:
            if g == l:
                return n + next(i for i, s in enumerate(self.states[g]) if s == lie)
            n += len(self.states[g])

    def classes(self):
        """(width, clearance, via, drill, narrower class) of each, the widths as the net class has them."""
        out = []
        for sig, slim, alt in self.base:
            w, c, v, h = self.sigs[sig][1]
            sizes = [self.sizes(self.thing("Via", sig, VIAS, s)) for s in self.states[VIAS]]       # the biggest via anywhere, to keep a net's own holes apart
            out.append((round(self.floor if slim else w, 6), round(c, 6), round(max(s[0] for s in sizes), 6), round(max(s[1] for s in sizes), 6), alt))
        return out

    def holds(self, here, there):
        """Is one straight track that runs through both judged as if all of it were here?"""
        return all(a is MAYBE or isinstance(a, float) or (a is False if s[0] == "enclosed" else a is True) or a is b for s in here for a, b in ((here[s], there[s]),))

    def lines(self):
        nb, out = len(self.base), []
        out += [f"EFF {round(s[0], 6)} {round(s[1], 6)} {round(s[2], 6)} {round(edge, 4)} {int(no)}" for s, edge, no, _ in self.effs]
        far = lambda a, z: a[2] != z[2] and VIAS not in (a[2], z[2])        # tracks on different layers never meet
        out += [f"APART {i} " + " ".join("-1" if far(a[3], z[3]) else f"{self.gap(a[3], z[3]):.6g}" for z in self.effs) for i, a in enumerate(self.effs)]
        for g in self.reps + [VIAS]:
            mask = 1 << len(self.cu) if g == VIAS else sum(1 << i for i, l in enumerate(self.cu) if self.group[l] == g)
            for i, lie in enumerate(self.states[g]):
                if g != VIAS:
                    out.append(f"REACH {self.number(g, lie)} {sum(2 if v is MAYBE else isinstance(v, float) for v in lie.values())} " + " ".join(str(self.number(g, q)) for q in self.states[g] if self.holds(lie, q)))
                out.append(f"AT {self.number(g, lie)} " + " ".join(str(nb + e) for e in self.at[g, i]))
            for lie, area in self.pieces[g]:
                p = pcbnew.SHAPE_POLY_SET(area); p.Fracture()
                for k in range(p.OutlineCount()):
                    o = p.Outline(k)
                    out.append(f"PLACE {self.number(g, lie)} {mask} {o.PointCount()} " + " ".join(f"{MM(o.CPoint(j).x):.4f} {MM(o.CPoint(j).y):.4f}" for j in range(o.PointCount())))
        return out

    def item(self, it, l):
        """A pad, track, via or zone on the board as a thing."""
        kind = {pcbnew.PCB_VIA_T: "Via", pcbnew.PCB_PAD_T: "Pad", pcbnew.PCB_ZONE_T: "Zone", pcbnew.PCB_TRACE_T: "Track", pcbnew.PCB_ARC_T: "Arc"}.get(it.Type(), "Graphic")
        code = it.GetNetCode() if hasattr(it, "GetNetCode") else 0
        fp = it.GetParentFootprint() if kind in ("Pad", "Graphic") else None
        k = (it.m_Uuid.AsString(), l) if kind == "Pad" else None        # those stay where they are
        if k not in self.memo or not k:
            at = VIAS if kind == "Via" else self.group[l]
            t = self.thing(kind, self.sig_of.get(max(code, 0), 0), at, self.lies(it, at if kind == "Via" else l), (fp.GetReference(), fp.GetFPIDAsString()) if fp else None)
            if not k:
                return t
            self.memo[k] = t
        return self.memo[k]

    def own(self, it):
        """(clearance set on the pad itself, which beats every rule; the most a zone or anything else asks for by itself), in mm."""
        if it.Type() == pcbnew.PCB_PAD_T:
            v, fp = it.GetLocalClearance(), it.GetParentFootprint()
            v = fp.GetLocalClearance() if v is None and fp else v
            return (max(MM(v), MM(self.ds.m_MinClearance)) if v else None), 0
        v = it.GetLocalClearance() if it.Type() == pcbnew.PCB_ZONE_T else None
        return None, MM(v or 0)

    def need(self, me, it, l):
        """What a track or via must keep from an item, in mm."""
        over, more = self.own(it)
        return over if over is not None else max(self.gap(me, self.item(it, l)), more)

    def room(self, it, l, hole=False):
        """The same for all of self.effs, as a line for the router."""
        t, own = self.item(it, l), self.own(it)
        k = "room", t[3], own, hole
        if k not in self.memo:
            row = [own[0] if own[0] is not None else max(self.gap(e[3], t), own[1]) for e in self.effs]
            if hole:
                row = [max(v, self.gap(e[3], t, "hole_clearance")) for v, e in zip(row, self.effs)]
            self.memo[k] = "GAPS " + " ".join(f"{v:.6g}" for v in row)
        return self.memo[k]

    def pins(self, p, q):
        """How far the middle of a track on pad p has to stay from pad q."""
        l = next(l for l in self.cu if p.IsOnLayer(l) and q.IsOnLayer(l))
        t = self.thing("Track", self.sig_of[p.GetNetCode()], self.group[l], self.item(p, l)[0].inside)
        return self.sizes(t)[1] / 2 + self.need(t, q, l)

    @functools.cached_property
    def most(self):
        """No two things ever have to stay further apart than this."""
        asked = [r.limits[k].get("min", 0) for r in self.r.rules for k in ("clearance", "hole_clearance") if k in r.limits]
        return max(asked + [s[1][1] for s in self.sigs] + [MM(self.ds.m_MinClearance), MM(self.ds.m_HoleClearance)])


def plain(p):
    q = pcbnew.SHAPE_POLY_SET(p)
    q.ClearArcs()
    return q
