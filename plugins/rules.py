# Copyright (c) 2026 ZaPpi3, https://github.com/ZaPpi3/kicad-pathfinder-router
# PolyForm Noncommercial License 1.0.0, see LICENSE.
"""Custom design rules (.kicad_dru): what they ask of a track or via, given its net, its layer and where it is.

Later rules override earlier ones, and min, opt and max each on their own, as in KiCad. A condition can be true, false,
MAYBE (it depends on exactly where the copper ends, near the edge of an area) or UNKNOWN (something not understood here).
For the last two the stricter outcome counts.
"""
import itertools
import re

MAYBE, UNKNOWN = "maybe", "unknown"
UNITS = {"mm": 1, "um": 0.001, "mil": 0.0254, "mils": 0.0254, "thou": 0.0254, "in": 25.4, '"': 25.4, "cm": 10}
USED = ("clearance", "track_width", "via_diameter", "hole_size", "annular_width", "edge_clearance", "hole_clearance", "disallow")
SKIPPED = ("hole_to_hole", "physical_clearance", "physical_hole_clearance", "creepage", "length", "skew", "via_count", "diff_pair_gap", "diff_pair_uncoupled",
           "track_angle", "track_segment_length", "bridged_mask")     # about routing, but not followed: named in the report
AREAS = {"intersectscourtyard": "courtyard", "insidecourtyard": "courtyard", "intersectsfrontcourtyard": "front", "insidefrontcourtyard": "front",
         "intersectsbackcourtyard": "back", "insidebackcourtyard": "back", "intersectsarea": "area", "insidearea": "area", "intersectskeepout": "area", "enclosedbyarea": "enclosed"}


def like(text, pattern):
    """KiCad's string comparison: no case, * and ? as wildcards."""
    if "*" in pattern or "?" in pattern:
        return re.fullmatch(re.escape(pattern).replace(r"\*", ".*").replace(r"\?", "."), text, re.I | re.S) is not None
    return text.lower() == pattern.lower()


# ---- the file

def sexpr(text):
    """Nested lists of strings; quoted ones come as ('q', text)."""
    text = "\n".join(l for l in text.splitlines() if not l.lstrip().startswith("#"))
    out = [[]]
    for m in re.finditer(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)', text):
        if m.group(2) == "(":
            out.append([])
        elif m.group(2) == ")":
            if len(out) > 1:
                done = out.pop()
                out[-1].append(done)
        else:
            out[-1].append(("q", re.sub(r"\\(.)", r"\1", m.group(1))) if m.group(1) is not None else m.group(3))
    while len(out) > 1:
        done = out.pop()
        out[-1].append(done)
    return out[0]


def flat(v):
    return v[1] if isinstance(v, tuple) else v


def size(words):
    """'0.2mm', '8 mil' or a small sum of those, in mm. None if it is something else."""
    s = " ".join(flat(w) if not isinstance(w, list) else f"( {' '.join(map(flat, w))} )" for w in words)
    s = re.sub(r"(\d*\.?\d+)\s*(mm|um|mils|mil|thou|in|cm|\")(?![a-z])", lambda m: repr(float(m.group(1)) * UNITS[m.group(2).lower()]), s, flags=re.I)
    if not re.fullmatch(r"[\d.eE+\-*/() ]+", s):
        return None
    try:
        return float(eval(s, {"__builtins__": {}}))         # digits and + - * / ( ) only, see above
    except (SyntaxError, ArithmeticError, TypeError):
        return None


class Rule:
    def __init__(self, name):
        self.name, self.layer, self.test, self.limits, self.bans = name, None, None, {}, set()


# ---- conditions

def tokens(s):
    out = []
    for m in re.finditer(r"\s*(?:'([^']*)'|(\d*\.?\d+)\s*(mm|um|mils|mil|thou|in|cm|deg)?(?![\w.])|([A-Za-z_]\w*)|(==|!=|<=|>=|&&|\|\||[-+*/<>!().,]))", s):
        if m.group(1) is not None:
            out.append(("str", m.group(1)))
        elif m.group(2):
            out.append(("num", float(m.group(2)) * UNITS.get((m.group(3) or "mm").lower(), 1)))
        elif m.group(4):
            out.append(("id", m.group(4)))
        else:
            out.append(("op", m.group(5)))
    if re.sub(r"\s", "", s) and not out:
        raise ValueError(s)
    return out + [("end", "")]


class Parser:
    """KiCad's grammar: && binds loosest, then ||, then comparisons, then !."""
    def __init__(self, s):
        self.t, self.i = tokens(s), 0

    def take(self, *ops):
        if self.t[self.i][0] == "op" and self.t[self.i][1] in ops:
            self.i += 1
            return self.t[self.i - 1][1]

    def parse(self):
        v = self.both()
        if self.t[self.i][0] != "end":
            raise ValueError("left over")
        return v

    def both(self):
        v = self.either()
        while self.take("&&"):
            v = ("and", v, self.either())
        return v

    def either(self):
        v = self.compare()
        while self.take("||"):
            v = ("or", v, self.compare())
        return v

    def compare(self):
        v = self.negate()
        op = self.take("==", "!=", "<=", ">=", "<", ">")
        return (op, v, self.negate()) if op else v

    def negate(self):
        return ("not", self.negate()) if self.take("!") else self.sum()

    def sum(self):
        v = self.atom()
        while True:
            op = self.take("+", "-", "*", "/")
            if not op:
                return v
            v = ("sum", op, v, self.atom())

    def atom(self):
        if self.take("("):
            v = self.both()
            if not self.take(")"):
                raise ValueError("bracket")
            return v
        kind, v = self.t[self.i]
        self.i += 1
        if kind in ("str", "num"):
            return (kind, v)
        if kind != "id":
            raise ValueError(v)
        if not self.take("."):
            return ("num", 1.0) if v.lower() == "true" else ("num", 0.0) if v.lower() == "false" else ("odd", v)
        name = self.t[self.i][1]
        self.i += 1
        if not self.take("("):
            return ("get", v.upper(), name.lower().replace("_", ""), name)
        args = []
        while not self.take(")"):
            if self.t[self.i][0] == "end":
                raise ValueError("bracket")
            if not self.take(","):
                args.append(self.t[self.i][1])
                self.i += 1
        return ("call", v.upper(), name.lower(), tuple(map(str, args)), name)


def walk(node):
    yield node
    for c in node:
        if isinstance(c, tuple) and c and isinstance(c[0], str):
            yield from walk(c)


class Thing:
    """What a condition can ask about: a track, via, pad or zone. `inside` holds how it lies to the areas the rules name."""
    __slots__ = ("kind", "classes", "net", "pair", "layers", "part", "inside", "key", "no")
    count = itertools.count()

    def __init__(self, kind, classes=(), net="", pair=None, layers=frozenset(), part=None, inside=()):
        self.kind, self.classes, self.net, self.pair, self.layers, self.part, self.inside = kind, classes, net, pair, layers, part, dict(inside)
        self.no = next(Thing.count)
        self.key = (kind, classes, net, pair, layers, part, tuple(sorted(self.inside.items(), key=str)))


class Rules:
    def __init__(self, text, layers):
        """layers: {layer id: (its names)}, copper from front to back."""
        self.layers, self.rules, self.odd, self.skipped, self.known, self.about = layers, [], set(), [], {}, {}
        ids = list(layers)
        for node in sexpr(text):
            if not isinstance(node, list) or len(node) < 2 or node[0] != "rule":
                continue
            r = Rule(flat(node[1]) if not isinstance(node[1], list) else "")
            for part in node[2:]:
                if not isinstance(part, list) or len(part) < 2:
                    continue
                if part[0] == "layer":
                    n = flat(part[1])
                    r.layer = {ids[0], ids[-1]} if n == "outer" else set(ids[1:-1]) if n == "inner" else {l for l in ids if any(like(x, n) for x in layers[l])}
                elif part[0] == "condition":
                    s = flat(part[1])
                    try:
                        r.test = Parser(s).parse() if s.strip() else None
                    except (ValueError, IndexError):
                        r.test = ("odd", s)
                elif part[0] == "constraint":
                    kind = flat(part[1])
                    if kind == "disallow":
                        r.bans |= {flat(w) for w in part[2:] if not isinstance(w, list)}
                    elif kind in USED:
                        lim = {w[0]: size(w[1:]) for w in part[2:] if isinstance(w, list) and w and w[0] in ("min", "opt", "max")}
                        r.limits[kind] = {k: v for k, v in lim.items() if v is not None}
                    elif kind in SKIPPED and r.name not in self.skipped:
                        self.skipped.append(r.name)
            if r.limits or r.bans & {"track", "via", "through_via", "hole"}:
                self.rules.append(r)
        nodes = [n for r in self.rules if r.test for n in walk(r.test)]
        self.spots = sorted({(AREAS[n[2]], n[3][0]) for n in nodes if n[0] == "call" and n[2] in AREAS and n[3] and n[3][0] not in "AB"})
        self.by_layer = any(n[0] == "get" and n[2] == "layer" or n[0] == "call" and n[2] == "existsonlayer" for n in nodes)
        # Nets that every condition treats alike can share a class. What is asked about them:
        self.asks = sorted({(n[0], a[2], b[1]) for n in nodes if n[0] in ("==", "!=") for a, b in ((n[1], n[2]), (n[2], n[1])) if a[0] == "get" and b[0] == "str" and a[2] in ("netclass", "netname", "net")}
                           | {("call", n[2], n[3][0]) for n in nodes if n[0] == "call" and n[2] in ("hasnetclass", "hasexactnetclass", "indiffpair") and n[3]})
        self.cross = any(n[0] in ("==", "!=") and all(x[0] == "get" and x[2] == "netclass" for x in n[1:3]) for n in nodes)
        self.has = {k for r in self.rules for k in r.limits} | ({"disallow"} if any(r.bans for r in self.rules) else set())

    def __bool__(self):
        return bool(self.rules)

    def alike(self, t):
        """Everything the conditions can tell about a net."""
        yes = tuple(self.net(t, *q) for q in self.asks)
        return yes + (t.classes,) if self.cross else yes

    def net(self, t, op, prop, want):
        if op == "call":
            if prop == "indiffpair":
                return t.pair is not None and any(like(x, want) for x in {t.pair, t.pair.rstrip("_")})
            return any(like(c, want) for c in t.classes) if prop == "hasnetclass" else like(",".join(t.classes), want)
        have = t.classes + (",".join(t.classes),) if prop == "netclass" else (t.net,)
        return any(like(x, want) for x in have) == (op == "==")

    # -- conditions
    def value(self, n, a, b):
        t = {"A": a, "B": b}.get(n[1])
        if t is None:
            return UNKNOWN
        p = n[2]
        if p == "type":
            return (t.kind,)
        if p == "netclass":
            return t.classes + (",".join(t.classes),)
        if p in ("netname", "net"):
            return (t.net,)
        if p == "layer" and len(t.layers) == 1:
            return self.layers.get(next(iter(t.layers)), ())
        if p == "viatype" and t.kind == "Via":
            return ("Through",)
        if p in ("parent", "reference") and (t.part or t.kind in ("Track", "Via")):
            return (t.part[0] if t.part else "",)
        self.odd.add(n[3])
        return UNKNOWN

    def side(self, n):
        """Which of the two things a condition asks about: "", "A", "B" or both."""
        if id(n) not in self.about:
            own = n[1] if n[0] in ("get", "call") else ""
            self.about[id(n)] = "".join(sorted(set(own).union(*(self.side(m) for m in n[1:] if isinstance(m, tuple) and m and n[0] not in ("get", "call")))))
        return self.about[id(n)]

    def ask(self, n, a, b):
        """True, False, MAYBE or UNKNOWN"""
        s = self.side(n)
        if len(s) != 1:
            return self.work_out(n, a, b)
        t = a if s == "A" else b                        # asked again and again with other partners
        k = id(n), t and t.no
        if k not in self.known:
            self.known[k] = self.work_out(n, a, b)
        return self.known[k]

    def work_out(self, n, a, b):
        op = n[0]
        if op in ("and", "or"):
            v = self.ask(n[1], a, b)
            end = op == "or"
            if v is end:
                return end
            w = self.ask(n[2], a, b)
            return end if w is end else UNKNOWN if UNKNOWN in (v, w) else MAYBE if MAYBE in (v, w) else not end
        if op == "not":
            v = self.ask(n[1], a, b)
            return not v if isinstance(v, bool) else v
        if op in ("==", "!="):
            x, y = n[1], n[2]
            if x[0] in ("str", "num") and y[0] == "get":
                x, y = y, x
            if x[0] == "call" and y[0] == "num":
                v = self.ask(x, a, b)
                return v if not isinstance(v, bool) else (v == bool(y[1])) == (op == "==")
            if x[0] != "get":
                return UNKNOWN
            v = self.value(x, a, b)
            if v is UNKNOWN:
                return v
            if y[0] == "str":
                return any(like(s, y[1]) for s in v) == (op == "==")
            if y[0] == "get":
                w = self.value(y, a, b)
                if w is UNKNOWN:
                    return w
                same = v[-1].lower() == w[-1].lower() if x[2] != "layer" else v == w
                return same == (op == "==")
            return UNKNOWN
        if op == "num":
            return n[1] != 0
        if op == "call":
            f, args = n[2], n[3]
            if n[1] == "AB":
                if f == "iscoupleddiffpair":
                    return False                        # single tracks is all we lay
                self.odd.add(n[4] + "()")
                return UNKNOWN
            t = {"A": a, "B": b}.get(n[1])
            if t is None:
                return False
            if f in AREAS and args:
                return t.inside.get((AREAS[f], args[0]), UNKNOWN if args[0] in ("A", "B") else False)
            if f in ("hasnetclass", "hasexactnetclass", "indiffpair") and args:
                return self.net(t, "call", f, args[0])
            if f == "memberoffootprint" and args:
                return bool(t.part) and any(like(x, args[0]) for x in t.part)
            if f == "existsonlayer" and args:
                return any(like(x, args[0]) for l in t.layers for x in self.layers.get(l, ()))
            if f in ("ismicrovia", "isblindvia", "isburiedvia", "isblindburiedvia"):
                return False
            if f == "isplated" and t.kind in ("Via", "Track"):
                return t.kind == "Via"
            if t.kind in ("Track", "Via") and f in ("memberof", "memberofgroup", "memberofsheet", "memberofsheetorchildren", "hascomponentclass"):
                return False                            # ours belong to nothing
            if f != "fromto":
                self.odd.add(n[4] + "()")
            return UNKNOWN
        self.odd.add(str(n[-1]))
        return UNKNOWN

    def holds(self, r, a, b, layer):
        if r.layer is not None and layer is not None and layer not in r.layer:
            return False
        if r.test is None:
            return True
        v = self.ask(r.test, a, b)
        if b is None or v is True:
            return v
        w = self.ask(r.test, b, a)                      # A and B can be either way round
        return True if w is True else UNKNOWN if UNKNOWN in (v, w) else MAYBE if MAYBE in (v, w) else False

    def limits(self, kind, a, b, layer, low=0.0, opt=None, high=None):
        """(min, opt, max) once all the rules have had their say, starting from what the board and the net classes give."""
        for r in self.rules:
            c = r.limits.get(kind)
            if not c:
                continue
            v = self.holds(r, a, b, layer)
            if v is False:
                continue
            if "min" in c:
                low = c["min"] if v is True else max(low, c["min"])
            if "opt" in c:
                opt = c["opt"] if v is True or opt is None else max(opt, c["opt"])
            if "max" in c:
                high = c["max"] if v is True or high is None else min(high, c["max"])
        return low, opt, high

    def banned(self, t, words):
        for r in self.rules:
            if r.bans & words and (r.layer is None or r.layer & t.layers):
                v = True if r.test is None else self.ask(r.test, t, None)
                if v is True or v is MAYBE:
                    return True
        return False

    def report(self):
        """For the user: how many are followed, and by name the ones that are not or not quite."""
        vague = sorted({r.name for r in self.rules if r.test and any(n[0] == "odd" or n[0] in ("get", "call") and (n[3] if n[0] == "get" else n[4] + "()") in self.odd for n in walk(r.test))})
        return {"followed": len(self.rules), "vague": vague, "skipped": self.skipped}
