// Copyright (c) 2026 ZaPpi3, https://github.com/ZaPpi3/kicad-pathfinder-router
// PolyForm Noncommercial License 1.0.0, see LICENSE.
// Negotiated congestion (PathFinder) grid router for printed circuit boards.
// Nets may overlap at first; contested cells get dearer every round until nobody shares one.
//
//   pathfinder-router IN OUT SECONDS [STOPFILE]
//
// IN and OUT are plain text, see docs/format.md. All sizes are in mm. No dependencies.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
using namespace std;

const double EPS = 1e-6, M = 0.0005, TIGHT = -0.0002;      // margin to fixed copper; for leads an exact fit is a fit, KiCad allows 0.0005
inline double tune(const char *k, double d) { const char *v = getenv(k); return v ? atof(v) : d; }
const double GREED = tune("GREED", 1.3), PRES0 = tune("PRES0", 0.5), PGROW = tune("PGROW", 1.8), CGROW = tune("CGROW", 1.3), PMAX = tune("PMAX", 30), FADE = tune("FADE", 1), HADD = tune("HADD", 1), SEED = tune("SEED", 1), SHARE = tune("SHARE", 0.5), KICK = tune("KICK", 25), SPOKE = tune("SPOKE", 1.5), ROOM = tune("ROOM", 0.3), BACK = tune("BACK", 1), VFIGHT = tune("VFIGHT", 2), VTIDY = tune("VTIDY", 10), NECK = tune("NECK", 4), WAIT = tune("WAIT", 4), WPART = tune("WPART", 0.25), CPART = tune("CPART", 0.75), QUICK = tune("QUICK", GREED), SHARP = tune("SHARP", 12), SIDE = tune("SIDE", 4), NEAR = tune("NEAR", 1), BLIND = tune("BLIND", 1), LANE = tune("LANE", 1.5), GAIN = tune("GAIN", 0.8), ROUNDS = tune("ROUNDS", 12), CROUNDS = tune("CROUNDS", 40), AROUND = tune("AROUND", 8), SQUEEZE = tune("SQUEEZE", 4), HOP = tune("HOP", 3), PVIAS = tune("PVIAS", 4), LWAIT = tune("LWAIT", 5), PWAIT = tune("PWAIT", 1.5), SWAIT = tune("SWAIT", 60), TRIES = tune("TRIES", 6), SPATIENCE = tune("SPATIENCE", 40), PGREED = tune("PGREED", 1.1);
struct P { double x, y; };
struct Class { double hw, clr, vr, drill; int alt; };       // half width, clearance, via radius, via drill, narrower class or -1
enum Kind { SEG, VIA, POLY, FILL };
struct Item { Kind kind; int net, mask; double r, clr; bool pad, opening = false; vector<P> p; P lo, hi; double bare = 0; P part{1e9, 0}; int end = -1; uint8_t back = 0; int gaps = -1; bool trunk = false; int tie = -1; bool mute = false; };      // bare: clr without the solder mask; part: middle of the part it is on; end, back: see Lead; gaps: row of `rows`; mute: left only by its lead

double G = 0.1, X0 = 0, Y0 = 0, EDGE = 0.3, H2H = 0.25, HOLE = 0, VIACOST = 25;      // HOLE: copper of others to the edge of a drill hole
const double FWAIT = tune("FWAIT", 45);           // seconds without one more joined before finish() gives up
const double LEAN = tune("LEAN", 1.4), LEANT = tune("LEANT", 1.4);                        // even layers prefer across, odd ones down, so that they cross
int W = 0, H = 0, N = 0, L = 2, NC = 0;
bool joinMode = false;
vector<bool> routable, spare;                 // spare: a second ground layer, opened only for nets that fit nowhere else
vector<float> layerCost;                        // above 1 for a layer best left whole, such as the main ground pour
vector<Class> cls;
vector<Item> items;
// Custom rules: a class can have other sizes and clearances in some places. Without any, what a class comes to is the class itself.
struct Eff { double hw, clr, vr, drill, edge; bool no; };   // no: nothing of the kind allowed there
vector<Eff> effs;
int NE = 0;
vector<double> gap;                             // [a * NE + b] clearance between two of them, below 0 if they never meet
vector<vector<uint16_t>> place;                 // [layer, or L for vias][cell], empty without custom rules
vector<int> row;                                // [place * NC + class]
vector<vector<double>> rows;                    // what each of effs must keep from a fixed item
map<int, set<int>> holdsIn;                      // place -> where a straight track from it may go and still be judged as in there
map<int, int> doubt;                            // place -> how many conditions may go either way there
vector<vector<vector<uint16_t>>> closeBy;       // [layer or L][tile] places within reach of a brush
const int TILE = 16;
inline int effAt(int m, int l, int c) { return place.empty() ? m : row[place[l][c] * NC + m]; }
map<int, string> netName;
map<int, int> netCls;
set<int> thin;                                  // nets with a pour to help them: may neck down from the start
struct Soft { int mask; float cost; set<int> own; vector<vector<P>> p; }; vector<Soft> soft;      // areas only for their own nets, unless there is no other way
vector<vector<uint16_t>> guard;                 // which of those a cell is in, 0 for none
set<int> ground;                                // poured on two layers or more: wants a via beside every via of another net
set<int> shy;                                   // nets that should not change layer: crystals
set<int> rf;                                    // nor should these, and they branch at pads only
bool look = false;                              // only say which pins are shut in
vector<pair<int, P>> necks;                     // pins to be left by a long narrow lead, to let the ones beside them out
struct Pair { int p, n; double w, gap; int fat = -1, leg[2] = {-1, -1}; }; vector<Pair> pairs;      // two nets to lay side by side, fat: the class of the two as one track, leg: of each on its own, at the pair's width
int FAT = 0;                                    // classes from here on are only for those
double fence = 0;                               // ground vias at most this far apart along their tracks
vector<vector<int32_t>> hard;                   // [class * L + layer] 0 free, net = only that net, -1 nobody
vector<vector<int32_t>> hardV;                  // [class]
vector<char> needed;                            // classes that have something to route: only these have maps
vector<vector<float>> bias;                     // standing extra cost, see walls()
struct Maps {                                   // where the tracks are now, and what the fights have cost so far
    vector<vector<uint8_t>> occ, occV;
    vector<vector<float>> hist;
    vector<float> histV;
    map<int, vector<vector<uint8_t>>> kin;      // poured nets are routed in several goes: how much of occ is their own
    vector<uint32_t> mark; uint32_t markv = 0;
} shared;
thread_local Maps *in_use = &shared;            // threads that try things out on their own point this at a copy
vector<vector<uint8_t>> laid;                   // [layer] ways that tracks already on the board leave a cell, one bit each of the eight

P at(int c) { return {X0 + (c % W) * G, Y0 + (c / W) * G}; }
double dseg(P a, P b, P q) {
    double dx = b.x - a.x, dy = b.y - a.y, l = dx * dx + dy * dy;
    double t = l > 0 ? max(0.0, min(1.0, ((q.x - a.x) * dx + (q.y - a.y) * dy) / l)) : 0;
    return hypot(a.x + t * dx - q.x, a.y + t * dy - q.y);
}
double dist(const Item &it, P q) {              // to the copper edge, 0 inside
    if (it.kind == SEG) return max(0.0, dseg(it.p[0], it.p[1], q) - it.r);
    if (it.kind == VIA) return max(0.0, hypot(it.p[0].x - q.x, it.p[0].y - q.y) - it.r);
    bool in = false; double d = 1e9; int n = it.p.size();
    for (int i = 0, j = n - 1; i < n; j = i++) {
        const P &a = it.p[i], &b = it.p[j];
        if ((a.y > q.y) != (b.y > q.y) && q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x) in = !in;
        d = min(d, dseg(a, b, q));
    }
    return in ? 0 : d;
}
void bounds(Item &it) {
    it.lo = {1e9, 1e9}; it.hi = {-1e9, -1e9};
    for (P q : it.p) it.lo = {min(it.lo.x, q.x - it.r), min(it.lo.y, q.y - it.r)}, it.hi = {max(it.hi.x, q.x + it.r), max(it.hi.y, q.y + it.r)};
}
thread_local int row0 = 0, row1 = 1 << 30;      // the rows this thread sees to
template <class F> void near(const Item &it, double r, F f) {
    int i0 = max(0, (int)floor((it.lo.x - r - X0) / G)), i1 = min(W - 1, (int)ceil((it.hi.x + r - X0) / G));
    int j0 = max(row0, (int)floor((it.lo.y - r - Y0) / G)), j1 = min({H - 1, row1, (int)ceil((it.hi.y + r - Y0) / G)});
    for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) { int c = j * W + i; double d = dist(it, at(c)); if (d <= r) f(c, d); }
}
template <class F> void raster(const vector<P> &p, F f) {    // cells inside a polygon, by scan line
    double a = 1e9, b = -1e9; for (P q : p) a = min(a, q.y), b = max(b, q.y);
    vector<double> xs; int n = p.size();
    const int j0 = max(0, (int)ceil((a - Y0) / G)), j1 = min(H - 1, (int)floor((b - Y0) / G)); if (j0 > j1) return;
    vector<vector<int>> begins(j1 - j0 + 1); vector<int> on;      // edges by the first row they can cross
    for (int i = 0, k = n - 1; i < n; k = i++) if (p[i].y != p[k].y) { int j = max(j0, (int)ceil((min(p[i].y, p[k].y) - Y0) / G) - 1); if (j <= j1) begins[j - j0].push_back(i); }
    for (int j = j0; j <= j1; j++) {
        double y = Y0 + j * G; xs.clear();
        on.insert(on.end(), begins[j - j0].begin(), begins[j - j0].end());
        size_t keep = 0;
        for (int i : on) { int k = i ? i - 1 : n - 1; if (max(p[i].y, p[k].y) <= y) continue; on[keep++] = i;
            if ((p[i].y > y) != (p[k].y > y)) xs.push_back((p[k].x - p[i].x) * (y - p[i].y) / (p[k].y - p[i].y) + p[i].x); }
        on.resize(keep);
        sort(xs.begin(), xs.end());
        for (size_t i = 0; i + 1 < xs.size(); i += 2)
            for (int x = max(0, (int)ceil((xs[i] - X0) / G)); x <= min(W - 1, (int)floor((xs[i + 1] - X0) / G)); x++) f(j * W + x);
    }
}
void own(int32_t &c, int net) { if (c == 0) c = net; else if (c != net) c = -1; }

struct Path : vector<int> { vector<char> slim; int cl = -1; bool fat = false; };      // nodes, and which of them are drawn in the narrower class (empty: none); cl: a class of its own; fat: a pair as one track, its vias are paths of their own
struct Net {
    int id = 0, c = 0;
    bool neck = false;                          // has a pin too tight for its width: narrower track there
    vector<vector<int>> comps;                  // nodes of each piece that is already joined up
    vector<Path> paths;                         // routed node lists
    vector<char> bad;                           // paths that share cells with another net
    int lost = 0;                               // pieces with no legal way out, given up for good
    bool moved = true;                          // since the last tidy
    int fights = 0;                             // rounds in a row with a conflict
    bool roams = false;                         // the way near its pins crosses a guarded area, so always look further
    int missing = 0;                            // joins with no way through
    int toPour = 0;                             // layers with a pour of this net: any via into one will do
    vector<int> vias;                           // cells
    int link = -1;                              // the middle of a pair, see Link; -2: given up, its nets go one by one
    vector<array<int, 4>> way;                  // layer, cell, heading of each step, and which side the first net is on
    bool extra = false;                         // joins up a cut pour: gives way to the rest, the joining pass can still do it
};
unordered_map<int, vector<uint16_t>> pour;      // net -> layers poured at each cell
map<int, double> pourGap;                       // how much further than a track the pour stays from other copper
struct Piece { vector<int> nodes; int pads = 0, layers = 0; bool fill = false; };
map<int, vector<uint16_t>> flows;               // net -> layers its pour really reaches at each cell, after pourGaps()
map<int, vector<Piece>> inPour;                 // the poured nets' own copper, grouped where it touches
struct Off { int dx, dy; };
// Cells a track may not use around copper at (ox, oy). A diagonal step can cut closer than both its ends,
// so of any such pair the nearer end is taken out as well.
vector<Off> disc(double r, double ox, double oy) {
    vector<Off> o; int n = (int)ceil(r / G) + 2;
    auto d = [&](double x, double y) { return hypot(x * G - ox, y * G - oy); };
    for (int y = -n; y <= n; y++) for (int x = -n; x <= n; x++) {
        bool in = d(x, y) < r - EPS;
        for (int k = 0; k < 4 && !in; k++) { int a = k & 1 ? 1 : -1, b = k & 2 ? 1 : -1;
            in = d(x + a, y + b) >= max(r - EPS, d(x, y) - EPS) && d(x + a * .5, y + b * .5) < r - EPS; }
        if (in) o.push_back({x, y});
    }
    return o;
}
const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
// Cost of a turn: 45 degrees is cheap, a square corner is not, doubling back never pays.
struct Turns { float t[8][8]; Turns(double slight) { for (int a = 0; a < 8; a++) for (int b = 0; b < 8; b++) {
    double c = (DX[a] * DX[b] + DY[a] * DY[b]) / hypot(DX[a], DY[a]) / hypot(DX[b], DY[b]); t[a][b] = c > 0.9 ? 0 : c > 0.5 ? (float)slight : c > -0.1 ? 4 : 12; } }
    const float *operator[](int a) const { return t[a]; } };
const Turns TURN(0.2), CALM(tune("CALM", 1));    // the second for the last time round: a long gentle curve would come out as a staircase
// Ways to leave a joint that make a sharp corner with a track already there: one bit for each of those it lies next to.
struct Beside { uint8_t b[8]; Beside() { for (int a = 0; a < 8; a++) { b[a] = 0; for (int c = 0; c < 8; c++) if (c != a && (DX[a] * DX[c] + DY[a] * DY[c]) / hypot(DX[a], DY[a]) / hypot(DX[c], DY[c]) > 0.5) b[a] |= 1 << c; } }
    uint8_t operator[](int a) const { return b[a]; } };
const Beside BESIDE;
const int BACKWARDS[8] = {1, 0, 3, 2, 7, 6, 5, 4};
struct Brush { vector<Off> all, step[8], mid[8]; };    // whole disc, what one step adds to it, what a diagonal step's middle adds
Brush brush(double r) {
    Brush b; b.all = disc(r, 0, 0);
    set<pair<int, int>> in; for (Off o : b.all) in.insert({o.dx, o.dy});
    for (int g = 0; g < 8; g++) {
        for (Off o : b.all) if (!in.count({o.dx + DX[g], o.dy + DY[g]})) b.step[g].push_back(o);
        if (g > 3) for (Off o : disc(r, DX[g] * G / 2, DY[g] * G / 2)) if (!in.count({o.dx, o.dy}) && !in.count({o.dx - DX[g], o.dy - DY[g]})) b.mid[g].push_back(o);
    }
    return b;
}
vector<const Brush *> dTT, dTV;                 // [a * NE + b]
vector<const vector<Off> *> dVT, dVV;
map<double, Brush> brushes; map<double, vector<Off>> discs;       // by radius
const Brush *brushOf(double r) { auto it = brushes.find(r); if (it == brushes.end()) it = brushes.emplace(r, brush(r)).first; return &it->second; }
const vector<Off> *discOf(double r) { auto it = discs.find(r); if (it == discs.end()) it = discs.emplace(r, disc(r, 0, 0)).first; return &it->second; }

int clsAt(const Net &n, const Path &p, size_t i) { return p.cl >= 0 ? p.cl : i < p.slim.size() && p.slim[i] ? cls[n.c].alt : n.c; }
int dirOf(int d) { for (int g = 0; g < 8; g++) if (d == DY[g] * W + DX[g]) return g; return -1; }
int wide_ = 0;                                  // no brush reaches further than this many cells
// Every cell counts once per net and map. With `beside`: n.paths are only a part of the net, and what the rest of it covers already counts.
void stamp(const Net &n, int sgn, const vector<Path> *beside = nullptr) {
    if (n.paths.empty()) return;
    int near_[4] = {W, H, -1, -1};
    if (beside) { for (auto &p : n.paths) for (int k : p) { const int x = k % N % W, y = k % N / W; near_[0] = min(near_[0], x); near_[1] = min(near_[1], y); near_[2] = max(near_[2], x); near_[3] = max(near_[3], y); }
        for (int i = 0; i < 4; i++) near_[i] += (i < 2 ? -2 : 2) * wide_; }
    auto away = [&](int c) { const int x = c % W, y = c / W; return x < near_[0] || y < near_[1] || x > near_[2] || y > near_[3]; };
    bool dry = false;                           // only mark, for `beside`
    auto &occ = in_use->occ, &occV = in_use->occV; auto &kin = in_use->kin; auto &mark = in_use->mark; auto &markv = in_use->markv;
    auto own = kin.find(n.id); vector<uint8_t> *also = nullptr;
    int fs[64], fn = 1; const uint16_t *map_ = nullptr;      // what the class stamped for comes to near here, and the map that says where
    auto targets = [&](int m, int l, int c) {
        if (place.empty()) { fs[0] = m; return; }
        const auto &by = closeBy[l][c / W / TILE * ((W + TILE - 1) / TILE) + c % W / TILE]; fn = 0;
        for (int q : by) { int f = row[q * NC + m]; bool had = false; for (int i = 0; i < fn; i++) had |= fs[i] == f; if (!had && fn < 64) fs[fn++] = f; }
        map_ = fn > 1 ? place[l].data() : nullptr;
    };
    auto put = [&](vector<uint8_t> &m, const vector<Off> &o, int c, int to, int f) {
        int x = c % W, y = c / W;
        for (Off q : o) {
            int X = x + q.dx, Y = y + q.dy; if (X < 0 || Y < 0 || X >= W || Y >= H) continue;
            int k = Y * W + X; if (mark[k] == markv || (map_ && row[map_[k] * NC + to] != f)) continue;
            mark[k] = markv; if (dry) continue; m[k] += sgn; if (also) (*also)[k] += sgn;
        }
    };
    auto track = [&](vector<uint8_t> &m, const vector<const Brush *> &d, int to, int layer) {      // layer -1: all
        for (auto &p : dry ? *beside : n.paths) { int g = -1, was = -1;
            for (size_t i = 0; i < p.size(); i++) {
                if (dry && away(p[i] % N)) { g = -1; continue; }
                int l = p[i] / N, c = p[i] % N, cl = clsAt(n, p, i), e = effAt(cl, l, c); bool on = layer < 0 || l == layer;
                const int h = i + 1 < p.size() && p[i + 1] / N == l ? dirOf(p[i + 1] - p[i]) : -1;
                if (on) { targets(to, layer < 0 ? L : l, c);
                    for (int j = 0; j < fn; j++) { const Brush &b = *d[e * NE + fs[j]]; put(m, g < 0 || e != was ? b.all : b.step[g], c, to, fs[j]); }
                    if (h > 3) { int cl2 = clsAt(n, p, i + 1), e2 = effAt(cl2, l, p[i + 1] % N);
                        for (int j = 0; j < fn; j++) {
                            if (place.empty()) put(m, d[(cl == n.c ? cl : cl2) * NE + fs[j]]->mid[h], c, to, fs[j]);     // the wider of the two: conflicts() goes by that
                            else { put(m, d[e * NE + fs[j]]->mid[h], c, to, fs[j]); if (e2 != e) put(m, d[e2 * NE + fs[j]]->mid[h], c, to, fs[j]); } } } }
                g = h; was = e;
            } }
    };
    auto holes = [&](vector<uint8_t> &m, const vector<const vector<Off> *> &d, int to, int l) {
        for (auto &p : dry ? *beside : n.paths) for (size_t i = 0; i + 1 < p.size(); i++) if (p[i + 1] / N != p[i] / N) { if (p.fat) break; int c = p[i] % N, e = effAt(p.cl >= 0 ? p.cl : n.c, L, c); if (dry && away(c)) continue; targets(to, l, c);
            for (int j = 0; j < fn; j++) put(m, *d[e * NE + fs[j]], c, to, fs[j]); } };
    for (int m = 0; m < NC; m++) if (needed[m]) {
        for (int l = 0; l < L; l++) if (routable[l]) { if (own != kin.end()) also = &own->second[m * L + l]; markv++;
            for (int k = beside ? 0 : 1; k < 2; k++) dry = !k, track(occ[m * L + l], dTT, m, l), holes(occ[m * L + l], dVT, m, l); }
        const auto theirs = own != kin.end() ? &own->second[NC * L + m] : nullptr; also = nullptr; markv++;
        if (beside) dry = true, holes(occV[m], dVV, m, L), track(occV[m], dTV, m, -1), dry = false;
        holes(occV[m], dVV, m, L);              // holes keep apart whoever they belong to, a track may pass its own net's via
        also = theirs; track(occV[m], dTV, m, -1); also = nullptr;
    }
}
// The maps show `a`: make them show `b`, another state of the same net.
void restamp(const Net &a, const Net &b) {
    if (in_use->kin.count(a.id)) { stamp(a, -1); stamp(b, 1); return; }        // two counts to keep there
    Net gone, come; gone.id = come.id = a.id; gone.c = come.c = a.c; vector<Path> both; vector<char> used(b.paths.size(), 0);
    for (auto &p : a.paths) { size_t j = 0; while (j < b.paths.size() && (used[j] || b.paths[j].size() != p.size() || b.paths[j].slim != p.slim || b.paths[j].cl != p.cl || b.paths[j] != p)) j++;
        if (j < b.paths.size()) used[j] = 1, both.push_back(p); else gone.paths.push_back(p); }
    for (size_t j = 0; j < b.paths.size(); j++) if (!used[j]) come.paths.push_back(b.paths[j]);
    stamp(gone, -1, &both); stamp(come, 1, &both);
}

struct Node { float g; uint32_t seen, goal; int8_t from; bool done, slim; };
// Queue in cost steps of a quarter cell. Newest first within a step, so ties run straight for the goal.
struct Queue {
    static constexpr double MOST = 4e5;         // steps; dearer than that is rare and goes in a heap, or the last step would be searched blindly
    vector<vector<pair<float, int>>> b; vector<pair<float, int>> far; size_t lo = 0, hi = 0; double f0 = 0;
    void clear(double f) { for (size_t i = lo; i <= hi && i < b.size(); i++) b[i].clear(); far.clear(); lo = hi = 0; f0 = f; }
    void push(float f, int u) {
        const double s = max(0.0, (f - f0) * 4); if (s >= MOST) { far.push_back({f, u}); push_heap(far.begin(), far.end(), greater<>()); return; }
        size_t i = (size_t)s; if (i >= b.size()) b.resize(i + i / 2 + 64); b[i].push_back({f, u}); lo = min(lo, i); hi = max(hi, i); }
    bool pop(pair<float, int> &e) {
        while (lo <= hi && lo < b.size() && b[lo].empty()) lo++;
        if (lo <= hi && lo < b.size()) { e = b[lo].back(); b[lo].pop_back(); return true; }
        if (far.empty()) return false;
        pop_heap(far.begin(), far.end(), greater<>()); e = far.back(); far.pop_back(); return true; }
};
struct Search { vector<float> toll; vector<uint8_t> lane;     // lane: where it may look, all over if empty                                 // one per thread
    vector<Node> node; uint32_t gver = 0; Queue q;
    vector<pair<uint32_t, int>> label; uint32_t lver = 0;      // which piece of the net a node is in
    vector<uint8_t> ways;                       // as `laid`, for the net in hand; good where the label is
    double around = 0;                          // look no further than this many mm outside the pins to be joined; 0: all over
    vector<int> aim; vector<array<int, 4>> spot; // for each square of the board the nearest one with a goal in it, and the box round the goals there
};
// Cells across and down to a box. Straight steps cost 1, or LEAN against the grain of the layer.
inline float ahead(int x, int y, const array<int, 4> &b, float &any, bool down, const float lean) {
    const int u = max({b[0] - x, 0, x - b[2]}), v = max({b[1] - y, 0, y - b[3]}), m = min(u, v);
    const float diag = 0.7071f * (1 + lean); any = u + v - m * (2 - diag);
    return m * diag + (down ? (u - m) * lean + (v - m) : (u - m) + (v - m) * lean);
}
// A net with pins all over the board: without this the search would only know the box round all of them, and spread out inside it.
void take_aim(Search &S, const vector<int> &dst, int T) {
    const int tw = (W + T - 1) / T, th = (H + T - 1) / T; auto &aim = S.aim; auto &spot = S.spot;
    aim.assign(tw * th, -1); spot.assign(tw * th, {W, H, -1, -1});
    for (int t : dst) { const int x = t % N % W, y = t % N / W, q = y / T * tw + x / T; auto &b = spot[q]; aim[q] = q; b = {min(b[0], x), min(b[1], y), max(b[2], x), max(b[3], y)}; }
    auto look = [&](int x, int y, int X, int Y, float &d) { if (X < 0 || Y < 0 || X >= tw || Y >= th) return; const int o = aim[Y * tw + X]; int &a = aim[y * tw + x]; if (o < 0 || o == a) return;
        float e; ahead(x * T + T / 2, y * T + T / 2, spot[o], e, false, (float)LEAN); if (e < d) d = e, a = o; };
    auto far = [&](int x, int y) { float e = 1e18f; if (aim[y * tw + x] >= 0) ahead(x * T + T / 2, y * T + T / 2, spot[aim[y * tw + x]], e, false, (float)LEAN); return e; };
    for (int y = 0; y < th; y++) { for (int x = 0; x < tw; x++) { float d = far(x, y); look(x, y, x - 1, y, d); look(x, y, x - 1, y - 1, d); look(x, y, x, y - 1, d); look(x, y, x + 1, y - 1, d); }
        for (int x = tw; x-- > 0;) { float d = far(x, y); look(x, y, x + 1, y, d); } }
    for (int y = th; y-- > 0;) { for (int x = tw; x-- > 0;) { float d = far(x, y); look(x, y, x + 1, y, d); look(x, y, x + 1, y + 1, d); look(x, y, x, y + 1, d); look(x, y, x - 1, y + 1, d); }
        for (int x = 0; x < tw; x++) { float d = far(x, y); look(x, y, x - 1, y, d); } }
}
// block: other nets' tracks are walls, not just dear
// greed: above 1 the search runs harder at the goal and settles for a slightly longer way
bool astar(Search &S, double greed, const Net &n, const vector<int> &src, const vector<int> &dst, double pres, bool block, Path &path) {
    if (S.node.empty()) S.node.assign((size_t)L * N, {0, 0, 0, 0, false, false});
    auto &node = S.node; auto &gver = S.gver; auto &q = S.q;
    const auto &occ = in_use->occ, &occV = in_use->occV; const auto &hist = in_use->hist; const auto &histV = in_use->histV; const auto &kin = in_use->kin;
    const int cl = n.c, id = n.id, alt = n.neck ? cls[cl].alt : -1;
    const Class &C = cls[cl];
    const vector<uint16_t> *pr = n.toPour ? &pour.at(id) : nullptr;
    const auto &hv = hardV[cl]; const auto &ov = occV[cl]; const auto kn = kin.find(id); const uint8_t *kv = kn != kin.end() ? kn->second[NC * L + cl].data() : nullptr;
    gver++;
    int a = W, b = H, c = 0, d = 0;
    for (int t : dst) { node[t].goal = gver; int x = t % N % W, y = t % N / W; a = min(a, x); b = min(b, y); c = max(c, x); d = max(d, y); }
    const float lean = (float)(block ? LEANT : LEAN), diag = 0.7071f * (1 + lean), fv = (float)(VIACOST * (block ? VTIDY : VFIGHT)), fg = (float)greed, fpres = (float)pres;
    float step[32][8]; for (int l = 0; l < L; l++) for (int g = 0; g < 8; g++) step[l][g] = layerCost[l] * (g > 3 ? diag : (g < 2) == (l % 2 == 0) ? 1 : lean);
    const bool line = rf.count(id) > 0; const float viaCost = fv * (line ? 12 : shy.count(id) ? 4 : 1);
    const int T = N > 1000000 ? 16 : 8, tw = (W + T - 1) / T; const array<int, 4> all{a, b, c, d};
    const bool wide = !n.toPour && c - a + d - b > 6 * T; if (wide) take_aim(S, dst, T);
    auto h = [&](int node) -> float {
        if (n.toPour) return 0;
        const int k = node % N, x = k % W, y = k / W; float any;
        // straight there on this layer, or by a via and the best way of any layer
        const float here = ahead(x, y, wide ? S.spot[S.aim[y / T * tw + x / T]] : all, any, node / N & 1, lean);
        return fg * min(here, fv + any);
    };
    const double apart = max(2 * C.vr, C.drill + H2H) / G;
    auto viaOk = [&](int k) {
        if ((hv[k] && hv[k] != id) || (block && ov[k] > (kv ? kv[k] : 0))) return false;
        for (int q : n.vias) if (q != k && hypot(q % W - k % W, q / W - k / W) < apart) return false;     // the net's own holes
        return true;
    };
    const Turns &turn = block ? CALM : TURN;
    array<int, 4> in{0, 0, W - 1, H - 1};
    if (S.around > 0 && !n.toPour) { const int m = (int)(S.around / G); int p = a, q = b, r = c, t = d; for (int s : src) { int x = s % N % W, y = s % N / W; p = min(p, x); q = min(q, y); r = max(r, x); t = max(t, y); }
        in = {max(0, p - m), max(0, q - m), min(W - 1, r + m), min(H - 1, t + m)}; }
    const uint8_t *lane = S.lane.empty() ? nullptr : S.lane.data();
    float f0 = 1e18f; for (int s : src) f0 = min(f0, h(s));
    q.clear(f0);
    auto mine = kin.find(id);
    auto ways = [&](int v) -> uint8_t { return !S.ways.empty() && S.label[v].first == S.lver && !n.toPour ? S.ways[v] : 0; };
    auto &toll = S.toll; toll.assign(soft.size() + 1, 0); for (size_t i = 0; i < soft.size(); i++) if (!soft[i].own.count(id)) toll[i + 1] = soft[i].cost;
    auto fits = [&](int c, int l, int k) { int hd = hard[c * L + l][k];     // block: not too near another net either
        return (!hd || hd == id) && !(block && occ[c * L + l][k] > (mine != kin.end() ? mine->second[c * L + l][k] : 0)); };
    for (int s : src) { int l = s / N, k = s % N; if (!routable[l]) continue; bool full = fits(cl, l, k); if (!full && (alt < 0 || !fits(alt, l, k))) continue;
        node[s].g = 0; node[s].seen = gver; node[s].from = -1; node[s].done = false; node[s].slim = !full; q.push(h(s), s); }
    pair<float, int> e;
    while (q.pop(e)) {
        const int u = e.second; const float gu = node[u].g; const int from = node[u].from;
        if (node[u].done) continue;
        node[u].done = true;
        if (n.toPour ? from >= 8 && (n.toPour >> (u / N) & 1) && ((*pr)[u % N] >> (u / N) & 1) : node[u].goal == gver) {
            path.clear(); path.slim.clear();
            for (int x = u;;) { path.push_back(x); if (alt >= 0) path.slim.push_back(node[x].slim); int g = node[x].from; if (g < 0) break; if (g >= 8) x = (g - 8) * N + x % N; else x -= DY[g] * W + DX[g]; }
            reverse(path.begin(), path.end()); reverse(path.slim.begin(), path.slim.end());
            return true;
        }
        const int l = u / N, k = u % N, x = k % W, y = k / W;
        const uint8_t joint = from < 0 ? ways(u) : 0;
        auto relax = [&](int v, float nd, int g, bool slim) {
            Node &t = node[v];
            if (t.seen != gver || nd < t.g) { t.seen = gver; t.done = false; t.g = nd; t.from = (int8_t)g; t.slim = slim; q.push(nd + h(v), v); }
        };
        if (routable[l]) {
            const int32_t *hd = hard[cl * L + l].data(); const uint8_t *oc = occ[cl * L + l].data(); const float *hi = hist[l].data(); const uint16_t *gd = guard.empty() ? nullptr : guard[l].data();
            const uint8_t *mo = mine != kin.end() ? mine->second[cl * L + l].data() : nullptr;
            const int32_t *hs = alt < 0 ? nullptr : hard[alt * L + l].data(); const uint8_t *os = alt < 0 ? nullptr : occ[alt * L + l].data(), *ms = alt >= 0 && mo ? mine->second[alt * L + l].data() : nullptr;
            for (int g = 0; g < 8; g++) {
                const int X = x + DX[g], Y = y + DY[g];
                if (X < in[0] || Y < in[1] || X > in[2] || Y > in[3]) continue;
                const int kk = Y * W + X, v = l * N + kk;
                if (lane && !lane[kk]) continue;
                float base = step[l][g] + (from >= 0 && from < 8 ? turn[from][g] : 0);
                const Node &t = node[v];
                if (t.seen == gver && (t.done || t.g <= gu + base)) continue;      // cannot be bettered
                if (joint & BESIDE[g]) base += (float)SHARP;
                if (line && S.label[v].first == S.lver && S.ways[v]) base *= 8;      // not along its own track
                if (t.goal == gver && ways(v) & BESIDE[BACKWARDS[g]]) base += (float)SHARP;
                int others = oc[kk] - (mo ? mo[kk] : 0); float much = base; bool slim = false;
                if ((hd[kk] && hd[kk] != id) || (block && others)) {       // while others can still move, only fixed copper makes it narrow
                    if (alt < 0 || (hs[kk] && hs[kk] != id)) continue;
                    others = os[kk] - (ms ? ms[kk] : 0); if (block && others) continue;
                    slim = true; much *= (float)(hd[kk] && hd[kk] != id ? NECK : NECK * SQUEEZE);      // dearer past a track than past a pin: that could have gone elsewhere
                }
                float w = much * (1 + hi[kk]) * (1 + fpres * others); if (gd) w += base * toll[gd[kk]];
                if (block && x > 1 && y > 1 && x < W - 2 && y < H - 2 && (oc[kk - 1] | oc[kk + 1] | oc[kk - W] | oc[kk + W])) w += (float)ROOM;     // room to spare is worth a little
                relax(v, gu + w, g, slim);
            }
        }
        bool asked = false, ok = false;
        for (int o = 0; o < L; o++) {
            if (o == l || (!routable[o] && !(n.toPour >> o & 1))) continue;
            const Node &t = node[o * N + k];
            if (t.seen == gver && (t.done || t.g <= gu + viaCost)) continue;
            int hd = hard[cl * L + o][k]; bool slim = false;
            if (routable[o] && hd && hd != id) { if (alt < 0 || ((hd = hard[alt * L + o][k]) && hd != id)) continue; slim = true; }
            if (!asked) asked = true, ok = viaOk(k);
            if (!ok) break;
            relax(o * N + k, gu + viaCost * (1 + histV[k]) * (1 + fpres * (ov[k] - (kv ? kv[k] : 0))) + (guard.empty() ? 0 : 5 * toll[guard[o][k]]), 8 + l, slim);
        }
    }
    return false;
}
// Is this piece shut in by copper that will never move? Looks no further than a few thousand points.
bool shutIn(Search &S, const Net &n, int cl, size_t piece) {
    if (S.node.empty()) S.node.assign((size_t)L * N, {0, 0, 0, 0, false, false});
    const uint32_t ver = ++S.gver; vector<int> todo;
    for (size_t i = 0; i < n.comps.size(); i++) if (i != piece) for (int k : n.comps[i]) S.node[k].goal = ver;
    auto visit = [&](int v) { int hd = hard[cl * L + v / N][v % N]; if (!routable[v / N] || (hd && hd != n.id) || S.node[v].seen == ver) return; S.node[v].seen = ver; todo.push_back(v); };
    for (int k : n.comps[piece]) visit(k);
    for (size_t i = 0; i < todo.size(); i++) {
        if (i > 4000 + n.comps[piece].size() || S.node[todo[i]].goal == ver) return false;
        int u = todo[i], k = u % N, x = k % W, y = k / W;
        for (int g = 0; g < 8; g++) if (x + DX[g] >= 0 && y + DY[g] >= 0 && x + DX[g] < W && y + DY[g] < H) visit(u + DY[g] * W + DX[g]);
        if (!hardV[cl][k] || hardV[cl][k] == n.id) for (int o = 0; o < L; o++) if (o != u / N) visit(o * N + k);
    }
    return true;
}
// Does it cross an area that is well guarded for other nets, such as an RF line or a crystal?
bool trespass(const Net &n, const Path &p) {
    if (guard.empty()) return false;
    for (int v : p) { const int g = guard[v / N][v % N]; if (g && soft[g - 1].cost >= 20 && !soft[g - 1].own.count(n.id)) return true; }
    return false;
}
// The same for the far end of a search among other nets' tracks: if none of the pieces to be reached can be left, there is no
// need to look all over the board first. Lets through a little more than astar() does, so a yes is certain.
bool walledIn(Search &S, const Net &n, const vector<vector<int>> &left, int from) {
    if (S.node.empty()) S.node.assign((size_t)L * N, {0, 0, 0, 0, false, false});
    const auto &occ = in_use->occ, &occV = in_use->occV; const auto kn = in_use->kin.find(n.id); const bool own = kn != in_use->kin.end();
    const int alt = n.neck ? cls[n.c].alt : -1; const uint32_t ver = ++S.gver; vector<int> todo;
    auto free_ = [&](int c, int l, int k) { int m = c * L + l, hd = hard[m][k]; return (!hd || hd == n.id) && occ[m][k] <= (own ? kn->second[m][k] : 0); };
    auto visit = [&](int v) { int l = v / N, k = v % N; if (!routable[l] || S.node[v].seen == ver || !(free_(n.c, l, k) || (alt >= 0 && free_(alt, l, k)))) return; S.node[v].seen = ver; todo.push_back(v); };
    for (int k : left[from]) S.node[k].goal = ver;
    for (size_t j = 0; j < left.size(); j++) { if ((int)j == from) continue;
        todo.clear(); for (int k : left[j]) visit(k);
        const size_t most = todo.size() + 3000;
        for (size_t i = 0; i < todo.size(); i++) {
            if (i > most || S.node[todo[i]].goal == ver) return false;
            int u = todo[i], k = u % N, x = k % W, y = k / W, hd = hardV[n.c][k];
            for (int g = 0; g < 8; g++) if (x + DX[g] >= 0 && y + DY[g] >= 0 && x + DX[g] < W && y + DY[g] < H) visit(u + DY[g] * W + DX[g]);
            if ((!hd || hd == n.id) && occV[n.c][k] <= (own ? kn->second[NC * L + n.c][k] : 0)) for (int o = 0; o < L; o++) if (o != u / N) visit(o * N + k);
        } }
    return true;
}
// Keep the paths that are clear, drop the others and whatever hung on them.
void prune(Net &n) {
    if (n.link != -1) { if (any_of(n.bad.begin(), n.bad.end(), [](char b) { return b; })) n.paths.clear(); return; }      // a pair goes as a whole
    unordered_map<int, int> on; vector<Path> keep;
    for (size_t i = 0; i < n.paths.size(); i++) if (i >= n.bad.size() || !n.bad[i]) keep.push_back(n.paths[i]);
    if (n.toPour || keep.empty()) { n.paths = keep; return; }
    for (auto &c : n.comps) for (int k : c) on[k] += 2;
    for (auto &p : keep) for (int k : p) on[k]++;
    for (bool again = true; again;) { again = false;
        for (size_t i = 0; i < keep.size(); i++) if (on[keep[i][0]] < 2 || on[keep[i].back()] < 2) {
            for (int k : keep[i]) on[k]--;
            keep.erase(keep.begin() + i); again = true; break; } }
    n.paths = keep;
}
// Join up what is not joined yet. fresh: forget the old paths first.
void routeLink(Net &n, double pres, bool fresh, bool block, double greed);
double split(const Pair &q, const vector<array<int, 4>> &v, vector<struct Trunk> &out);
unordered_map<int, int> feet;                   // node -> link * 2 + end: where one net of a pair leaves the side by side part
const double OWNPINS = 5;                        // mm, its pins are no further away than this
void route(Search &S, Net &n, double pres, bool fresh, bool block = false, double greed = 0) {
    if (greed == 0) greed = block ? 1 : GREED;
    if (n.link != -1) return routeLink(n, pres, fresh, block, greed);
    if (fresh) n.paths.clear(); else prune(n);
    n.bad.clear(); n.vias.clear(); n.missing = n.lost;
    Path p;
    if (n.toPour) { if (n.paths.empty()) { if (astar(S, greed, n, n.comps[0], {}, pres, block, p)) n.paths.push_back(p); else n.missing = 1; } return; }
    if (S.label.empty()) S.label.assign((size_t)L * N, {0, 0}), S.ways.assign((size_t)L * N, 0);
    S.lver++;
    vector<int> par(n.comps.size()); for (size_t i = 0; i < par.size(); i++) par[i] = i;
    auto root = [&](int a) { while (par[a] != a) a = par[a] = par[par[a]]; return a; };
    auto piece = [&](int k) { return S.label[k].first == S.lver ? root(S.label[k].second) : -1; };
    auto holes = [&](const vector<int> &p) { for (size_t i = 0; i + 1 < p.size(); i++) if (p[i] / N != p[i + 1] / N) n.vias.push_back(p[i] % N); };
    vector<vector<int>> left = n.comps;
    for (size_t i = 0; i < n.comps.size(); i++) for (int k : n.comps[i]) {
        int q = piece(k), r = root(i);
        if (q >= 0 && q != r) { par[q] = r; left[r].insert(left[r].end(), left[q].begin(), left[q].end()); left[q].clear(); }     // the same point: already touching
        S.label[k] = {S.lver, (int)i}; S.ways[k] = laid[k / N].empty() ? 0 : laid[k / N][k % N];
    }
    auto lay = [&](const vector<int> &p) {      // merges every piece the path touches
        int r = -1;
        for (int k : p) { int q = piece(k); if (q < 0 || q == r) continue; if (r < 0) { r = q; continue; }
            if (left[q].size() > left[r].size()) swap(q, r);
            par[q] = r; left[r].insert(left[r].end(), left[q].begin(), left[q].end()); left[q].clear(); }
        for (size_t i = 0; i < p.size(); i++) {
            int k = p[i]; uint8_t w = S.label[k].first == S.lver ? S.ways[k] : 0; bool via = false;
            for (int o : {i ? p[i - 1] : -1, i + 1 < p.size() ? p[i + 1] : -1}) if (o >= 0) { if (o / N != k / N) via = true; else w |= 1 << dirOf(o - k); }
            S.label[k] = {S.lver, r}; S.ways[k] = via ? 0 : w; }        // a via's ring covers the corner
        if (!rf.count(n.id)) left[r].insert(left[r].end(), p.begin(), p.end());
        holes(p);
        return r;
    };
    vector<Path> kept, wait_; swap(kept, n.paths);      // one may hang on another that comes later; those that only hold each other go
    for (bool more = true; more && !kept.empty(); swap(kept, wait_), wait_.clear()) { more = false;
        for (auto &q : kept) if (any_of(q.begin(), q.end(), [&](int k) { return piece(k) >= 0; })) lay(q), n.paths.push_back(move(q)), more = true; else wait_.push_back(move(q)); }
    if (!feet.empty()) {                        // first each end of a pair to a pin beside it, then its middle joins the two ends
        map<int, vector<int>> ends; vector<char> bare(n.comps.size(), 0);
        for (size_t i = 0; i < n.comps.size(); i++) for (int k : n.comps[i]) if (auto f = feet.find(k); f != feet.end()) ends[f->second / 2].push_back(i), bare[i] = n.comps[i].size() == 1;
        auto pinned = [&](int t) { for (size_t i = 0; i < n.comps.size(); i++) if (!bare[i] && root(i) == t) return true; return false; };
        for (auto &e : ends) for (int i : e.second) { const int t = root(i); if (pinned(t)) continue;
            const P f = at(n.comps[i][0] % N); vector<int> dst;
            for (size_t j = 0; j < left.size(); j++) if (!left[j].empty() && pinned(j)) for (int k : left[j]) { const P o = at(k % N); if (hypot(o.x - f.x, o.y - f.y) < OWNPINS) dst.push_back(k); }
            S.around = OWNPINS / 2; if (!dst.empty() && astar(S, greed, n, left[t], dst, pres, block, p)) n.paths.push_back(p), lay(p); else n.missing++; }
        S.around = 0;
        for (auto &e : ends) for (int i : e.second) { const int a = root(e.second[0]), b = root(i); if (a != b) par[b] = a, left[a].insert(left[a].end(), left[b].begin(), left[b].end()), left[b].clear(); }
    }
    auto smallest = [&] { int b = -1; for (size_t i = 0; i < left.size(); i++) if (!left[i].empty() && (b < 0 || left[i].size() < left[b].size())) b = i; return b; };
    vector<int> gone;                           // other nets are never walls here, so these will not get out later either
    int t = smallest(); if (t < 0) return;
    for (;;) {
        if (t < 0) break;
        vector<int> dst; for (size_t i = 0; i < left.size(); i++) if ((int)i != t) dst.insert(dst.end(), left[i].begin(), left[i].end());
        if (dst.empty()) break;
        S.around = block || n.roams || n.fights % 5 == 4 ? 0 : AROUND;
        bool ok = !(block && walledIn(S, n, left, t)) && astar(S, greed, n, left[t], dst, pres, block, p);
        const bool over = ok && S.around > 0 && trespass(n, p); n.roams |= over;
        if (S.around > 0 && (!ok || over)) {      // further off there may be a way, or a way round
            Path q; S.around = 0;
            if (astar(S, greed, n, left[t], dst, pres, block, q)) p = q, ok = true;
        }
        S.around = 0;
        if (!ok) {
            n.missing++;
            bool shut = !block;
            if (shut && !n.vias.empty()) { vector<int> own; swap(own, n.vias); shut = !astar(S, greed, n, left[t], dst, pres, block, p); swap(own, n.vias); }      // or was it only one of its own vias?
            if (shut) for (size_t i = 0; i < n.comps.size(); i++) if (n.comps[i].size() == left[t].size() && n.comps[i][0] == left[t][0]) { gone.push_back(i); break; }
            left[t].clear(); t = smallest(); continue; }
        n.paths.push_back(p); t = lay(p); if (NEAR) t = smallest();
    }
    if (cls[n.c].alt >= 0 && !n.neck) return;   // may still get out with a narrower track
    sort(gone.rbegin(), gone.rend());
    for (int i : gone) n.comps.erase(n.comps.begin() + i), n.lost++;
}
int conflicts(Net &n, bool addHist, int own = 0) {             // own: 1 if the net's own stamp is on the maps
    int k = 0; auto &occ = in_use->occ, &occV = in_use->occV; auto &hist = in_use->hist; auto &histV = in_use->histV; auto &kin = in_use->kin;
    n.bad.assign(n.paths.size(), 0); auto mine = kin.find(n.id);
    for (size_t j = 0; j < n.paths.size(); j++) { auto &p = n.paths[j]; int was = k;
        for (size_t i = 0; i < p.size(); i++) {
            int l = p[i] / N, c = p[i] % N, m = clsAt(n, p, i) * L + l;
            if (routable[l] && occ[m][c] > (mine != kin.end() ? mine->second[m][c] : own)) { k++; if (addHist) hist[l][c] += (float)HADD; }
            if (const int v = p.cl >= 0 ? p.cl : n.c; !p.fat && i + 1 < p.size() && p[i + 1] / N != l && occV[v][c] - (mine != kin.end() ? mine->second[NC * L + v][c] : 0) > own) { k++; if (addHist) histV[c] += (float)HADD; }
        }
        n.bad[j] = k > was; }
    return k;
}

vector<vector<P>> outline;
bool load(const char *file) {
    ifstream f(file); if (!f) return false;
    string line; int gaps = -1; map<string, int> known; vector<vector<int>> at_;
    auto poly = [](istringstream &s, vector<P> &p) { int k = 0; s >> k; p.resize(k); for (P &q : p) s >> q.x >> q.y; };
    while (getline(f, line)) {
        istringstream s(line); string t; s >> t;
        if (t == "BOARD") { int j; s >> X0 >> Y0 >> W >> H >> G >> L >> EDGE >> H2H >> VIACOST >> j; joinMode = j; N = W * H; routable.assign(L, false); spare.assign(L, false); layerCost.assign(L, 1); }
        else if (t == "LAYER") { int l; float w; s >> l >> w; routable[l] = true; layerCost[l] = 1 + (w - 1) * (float)BACK; }
        else if (t == "SPARE") { int l; float w; s >> l >> w; routable[l] = spare[l] = true; layerCost[l] = w; }
        else if (t == "CLASS") { Class c; s >> c.hw >> c.clr >> c.vr >> c.drill >> c.alt; c.hw /= 2; c.vr /= 2; cls.push_back(c); }
        else if (t == "NET") { int id, c, few; string nm; s >> id >> c >> few; getline(s >> ws, nm); if (few & 1) shy.insert(id);
            if (few & 2) thin.insert(id);
            if (few & 4) ground.insert(id);
            if (few & 8) rf.insert(id);
            netCls[id] = c; netName[id] = nm; }
        else if (t == "FENCE") s >> fence;
        else if (t == "PAIR") { Pair q; s >> q.p >> q.n >> q.w >> q.gap; pairs.push_back(q); }
        else if (t == "HOLE") s >> HOLE;
        else if (t == "LOOK") look = true;
        else if (t == "NECK") { int id; P p; s >> id >> p.x >> p.y; necks.push_back({id, p}); }
        else if (t == "OUTLINE") { outline.emplace_back(); poly(s, outline.back()); }
        else if (t == "PAD" || t == "SOLID" || t == "OPEN" || t == "FILL") { Item it; it.opening = t == "OPEN"; it.r = 0; it.pad = t == "PAD"; it.kind = t == "FILL" ? FILL : POLY; s >> it.net >> it.mask >> it.clr; poly(s, it.p); if (it.p.size() < 3) continue; if (!it.pad || !(s >> it.bare)) it.bare = it.clr; else if (!(s >> it.part.x >> it.part.y)) it.part = {1e9, 0}; bounds(it); it.gaps = gaps; items.push_back(it); }
        else if (t == "SEG") { Item it; it.pad = false; it.kind = SEG; it.p.resize(2); s >> it.net >> it.mask >> it.clr >> it.p[0].x >> it.p[0].y >> it.p[1].x >> it.p[1].y >> it.r; it.r /= 2; bounds(it); it.gaps = gaps; items.push_back(it); }
        else if (t == "VIA") { Item it; it.pad = false; it.kind = VIA; it.p.resize(1); s >> it.net >> it.mask >> it.clr >> it.p[0].x >> it.p[0].y >> it.r; it.r /= 2; bounds(it); it.gaps = gaps; items.push_back(it); }
        else if (t == "KEEP") { Item it; it.pad = false; it.kind = POLY; it.r = 0; int a, v; s >> it.mask >> a >> v; poly(s, it.p); it.net = a | v << 1; it.clr = -1; if (it.p.size() < 3) continue; bounds(it); items.push_back(it); }
        else if (t == "SOFT") { int m, k, id; float w; set<int> own; vector<P> p; s >> m >> w >> k; while (k-- > 0) s >> id, own.insert(id); poly(s, p); size_t i = soft.size() > 3000 ? soft.size() - 1 : 0; while (i < soft.size() && !(soft[i].mask == m && soft[i].cost == w && soft[i].own == own)) i++; if (i == soft.size() && i < 65000) soft.push_back({m, w, own, {}}); if (i < soft.size()) soft[i].p.push_back(p); }
        else if (t == "POUR") { int id, m; double e; vector<P> p; s >> id >> m >> e; poly(s, p); pourGap[id] = max(pourGap[id], e); auto &v = pour[id]; if (v.empty()) v.assign(N, 0); raster(p, [&](int c) { v[c] |= m; }); }
        else if (t == "EFF") { Eff e; s >> e.hw >> e.vr >> e.drill >> e.edge >> e.no; e.hw /= 2; e.vr /= 2; e.clr = 0; effs.push_back(e); }
        else if (t == "APART") { size_t i; double v; s >> i; while (s >> v) gap.push_back(v); }
        else if (t == "AT") { size_t p; int e; s >> p; if (at_.size() <= p) at_.resize(p + 1); while (s >> e) at_[p].push_back(e - (int)cls.size()); }
        else if (t == "PLACE") { int p, m; vector<P> q; s >> p >> m; poly(s, q); if (place.empty()) place.assign(L + 1, vector<uint16_t>(N, 0)); raster(q, [&](int c) { for (int l = 0; l <= L; l++) if (m >> l & 1) place[l][c] = p; }); }
        else if (t == "REACH") { int p, q; s >> p >> doubt[p]; while (s >> q) holdsIn[p].insert(q); }
        else if (t == "GAPS") { auto it = known.find(line); if (it == known.end()) { vector<double> v; double x; while (s >> x) v.push_back(x); it = known.emplace(line, v.empty() ? -1 : (int)rows.size()).first; if (!v.empty()) rows.push_back(v); } gaps = it->second; }
    }
    if (N <= 0 || cls.empty()) return false;
    if (place.size()) pairs.clear();
    for (auto &q : pairs) for (int h = 0; h < 2; h++) { const int id = h ? q.n : q.p; if (!netCls.count(id)) return false;
        Class c = cls[q.leg[h] = netCls[id]]; if (q.w / 2 <= c.hw + EPS) continue;      // wider than the net's own tracks, wider than its via perhaps
        c.hw = q.w / 2; c.alt = -1; q.leg[h] = -1;
        for (size_t i = 0; i < cls.size() && q.leg[h] < 0; i++) if (cls[i].hw == c.hw && cls[i].clr == c.clr && cls[i].vr == c.vr && cls[i].drill == c.drill) q.leg[h] = i;
        if (q.leg[h] < 0) q.leg[h] = cls.size(), cls.push_back(c); }
    FAT = cls.size();
    for (auto &q : pairs) {
        const Class &a = cls[netCls[q.p]], &b = cls[netCls[q.n]]; Class c{q.w / 2 + (q.w + q.gap) / 2 / 0.92388, max(a.clr, b.clr), max(a.vr, b.vr), max(a.drill, b.drill), -1};
        for (size_t i = FAT; i < cls.size() && q.fat < 0; i++) if (cls[i].hw == c.hw && cls[i].clr == c.clr && cls[i].vr == c.vr && cls[i].drill == c.drill) q.fat = i;      // at a bend the outer corner is that bit further out: cos 22.5
        if (q.fat < 0) q.fat = cls.size(), cls.push_back(c); }
    NC = cls.size();
    if (effs.empty() || place.empty()) { effs.clear(); place.clear(); for (auto &c : cls) effs.push_back({c.hw, c.clr, c.vr, c.drill, EDGE, false}); }
    NE = effs.size();
    if (place.empty()) { gap.clear(); for (auto &a : effs) for (auto &b : effs) gap.push_back(max(a.clr, b.clr)); return true; }
    if ((int)gap.size() != NE * NE) return false;
    for (auto &v : rows) if ((int)v.size() != NE) return false;
    for (auto &v : at_) { if (v.empty()) v = at_.back(); if ((int)v.size() != NC) return false; for (int e : v) if (e < 0 || e >= NE) return false; row.insert(row.end(), v.begin(), v.end()); }
    for (auto &m : place) {                     // a point that fell between two of them goes with its neighbour
        uint16_t was = 0;
        for (int pass = 0; pass < 2; pass++) for (auto &q : m) if (q) was = q; else q = was;
        for (auto q : m) if (!q || q >= at_.size()) return false;
    }
    return true;
}
double need(const Item &it, int e, double floor) { return max(it.gaps < 0 ? effs[e].clr : rows[it.gaps][e], floor); }      // clearance from a fixed item

// A step from here would pass too close. over: margin in r that a straight one may use up; map: steps to a blocked point don't count.
bool cuts(const Item &it, int c, double d, double r, double over = 0, const vector<int32_t> *map = nullptr) {
    if (d >= hypot(r, G * 0.7072)) return false;
    P q = at(c);
    for (int k = 0; k < 8; k++) if (!(map && (*map)[c + DY[k] * W + DX[k]] == -1) && dist(it, {q.x + DX[k] * G, q.y + DY[k] * G}) >= d - EPS)       // on a tie both ends go
        for (int e = 1; e < 8; e++) if (dist(it, {q.x + DX[k] * G * e / 8, q.y + DY[k] * G * e / 8}) < (k < 4 ? r - over : r)) return true;
    return false;
}

int cores() { const char *v = getenv("PATHFINDER_THREADS"); return max(1, min(8, v ? atoi(v) : (int)thread::hardware_concurrency())); }
double reach = 0;                               // furthest that any copper keeps a track or via away
void wall(const Item &it) {
    if (it.kind == FILL) return;
    if (it.clr < 0) {                       // rule area
        near(it, reach + G, [&](int c, double d) { for (int m = 0; m < NC; m++) if (needed[m]) {
            if (it.net & 1) for (int l = 0, w = -1, no = 0; l < L; l++) if (it.mask >> l & 1 && routable[l]) { int e = effAt(m, l, c); if (e != w) w = e, no = d < effs[e].hw || cuts(it, c, d, effs[e].hw); if (no) hard[m * L + l][c] = -1; }
            if (it.net & 2 && d < effs[effAt(m, L, c)].vr) hardV[m][c] = -1; } });
        return;
    }
    double far = reach + it.clr;
    if (it.gaps >= 0) { far = 0; for (int e = 0; e < NE; e++) far = max({far, max(effs[e].hw, effs[e].vr + H2H) + need(it, e, it.clr), effs[e].drill / 2 + HOLE}); }
    const double slack = it.end == -1 ? M : TIGHT;
    vector<pair<double, bool>> known;           // many classes and layers come to the same distance
    near(it, far + G, [&](int c, double d) {
        known.clear();
        auto shut = [&](double r) { if (d < r) return true; if (d >= r + G * 0.7072) return false; for (auto &k : known) if (k.first == r) return k.second; known.push_back({r, cuts(it, c, d, r, slack + 0.0004)}); return known.back().second; };
        for (int m = 0; m < NC; m++) if (needed[m]) {
            for (int l = 0, w = -1, no = 0; l < L; l++) if (it.mask >> l & 1 && routable[l]) { int e = effAt(m, l, c); if (e != w) w = e, no = shut(need(it, e, it.clr) + slack + effs[e].hw); if (no) own(hard[m * L + l][c], it.net); }
            const int v = effAt(m, L, c); const Eff &V = effs[v];
            if (d < max(need(it, v, it.clr) + V.vr, it.opening ? 0 : V.drill / 2 + HOLE) + slack) own(hardV[m][c], it.net);
            if ((it.pad || it.kind == VIA) && d < V.vr + max(0.0, H2H - (V.vr - V.drill / 2))) hardV[m][c] = -1;    // no via in a pad, holes apart
        }
    });
}
double edgeReach = 0;
void measure(int from, int to) { reach = edgeReach = 0; for (int i = from; i < to; i++) { auto &e = effs[i]; reach = max({reach, max(e.hw, e.vr + H2H) + e.clr, e.drill / 2 + HOLE}); edgeReach = max(edgeReach, e.edge); } }
void drawItems() {
    const int hands = cores(); vector<thread> pool;
    auto strip = [&](int t) { row0 = (int)((long long)H * t / hands); row1 = (int)((long long)H * (t + 1) / hands) - 1; for (auto &it : items) wall(it); row0 = 0; row1 = 1 << 30; };
    for (int t = 1; t < hands; t++) pool.emplace_back(strip, t);
    strip(0); for (auto &t : pool) t.join();
}
void drawEdge() {
    vector<uint8_t> in(N, outline.empty());
    for (auto &o : outline) raster(o, [&](int c) { in[c] ^= 1; });          // holes in the board flip back
    for (int c = 0; c < N; c++) if (!in[c]) { for (auto &h : hard) if (h.size()) h[c] = -1; for (auto &h : hardV) if (h.size()) h[c] = -1; }
    for (auto &o : outline) for (size_t i = 0, j = o.size() - 1; i < o.size(); j = i++) {
        Item it; it.kind = SEG; it.r = 0; it.p = {o[j], o[i]}; bounds(it);
        near(it, reach + edgeReach, [&](int c, double d) { for (int m = 0; m < NC; m++) if (needed[m]) {
            for (int l = 0; l < L; l++) if (routable[l]) { const Eff &e = effs[effAt(m, l, c)]; if (d < e.edge + e.hw) hard[m * L + l][c] = -1; }
            const Eff &v = effs[effAt(m, L, c)]; if (d < v.edge + v.vr) hardV[m][c] = -1; } });
    }
    for (auto &o : outline) for (size_t i = 0, j = o.size() - 1; i < o.size(); j = i++) {      // round its inner corners
        Item it; it.kind = SEG; it.r = 0; it.p = {o[j], o[i]}; bounds(it);
        near(it, reach + edgeReach, [&](int c, double d) { if (c < W || c >= N - W) return; for (int m = 0; m < NC; m++) if (needed[m]) for (int l = 0; l < L; l++) if (routable[l]) {
            auto &h = hard[m * L + l]; const Eff &e = effs[effAt(m, l, c)]; if (h[c] != -1 && cuts(it, c, d, e.edge + e.hw, 0.0004, &h)) h[c] = -1; } });
    }
}
void walls() {
    auto &[occ, occV, hist, histV, kin, mark, markv] = shared; (void)kin; (void)markv;
    hard.assign(NC * L, {}); occ.assign(NC * L, {}); hardV.assign(NC, {}); occV.assign(NC, {});
    for (int m = 0; m < NC; m++) if (needed[m]) { hardV[m].assign(N, 0); occV[m].assign(N, 0); for (int l = 0; l < L; l++) hard[m * L + l].assign(N, 0), occ[m * L + l].assign(N, 0); }
    bias.assign(L, vector<float>(N, 0)); histV.assign(N, 0);
    mark.assign(N, 0);
    measure(0, place.empty() ? FAT : NE);
    drawItems();
    // Leave the thermal spokes of pads in a pour alone where there is another way.
    for (auto &it : items) if (it.pad && pour.count(it.net)) {
        const auto &pr = pour[it.net];
        near(it, 0.8, [&](int c, double) { for (int l = 0; l < L; l++) if (it.mask >> l & 1 && pr[c] >> l & 1) bias[l][c] = (float)SPOKE; });
    }
    // Long narrow pads in a row are left by their ends, not through the gap to the next one.
    vector<int> pads; for (int i = 0; i < (int)items.size(); i++) if (items[i].pad && __builtin_popcount(items[i].mask) == 1) pads.push_back(i);
    for (int i : pads) { const Item &a = items[i];
        P u{0, 0}; double m = 0; for (size_t j = 0, k = a.p.size() - 1; j < a.p.size(); k = j++) { double d = hypot(a.p[j].x - a.p[k].x, a.p[j].y - a.p[k].y); if (d > m) m = d, u = {(a.p[j].x - a.p[k].x) / d, (a.p[j].y - a.p[k].y) / d}; }
        double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9; for (P q : a.p) { double s = q.x * u.x + q.y * u.y, t = q.y * u.x - q.x * u.y; u0 = min(u0, s); u1 = max(u1, s); v0 = min(v0, t); v1 = max(v1, t); }
        const double wide = v1 - v0; if (u1 - u0 < 1.9 * wide) continue;
        const double um = (u0 + u1) / 2, vm = (v0 + v1) / 2; P mid{um * u.x - vm * u.y, um * u.y + vm * u.x}; bool row = false;
        for (int j : pads) { const Item &b = items[j]; if (j == i || b.mask != a.mask || b.net == a.net) continue;
            P q{(b.lo.x + b.hi.x) / 2 - mid.x, (b.lo.y + b.hi.y) / 2 - mid.y}; if (hypot(q.x, q.y) < 2.5 * wide + 0.2) { row = true; break; } }
        if (row) near(a, max(0.3, wide), [&](int c, double) { P q = at(c); double s = q.x * u.x + q.y * u.y, t = q.y * u.x - q.x * u.y;
            if (s > u0 && s < u1 && (t < v0 || t > v1)) for (int l = 0; l < L; l++) if (a.mask >> l & 1) bias[l][c] = max(bias[l][c], (float)SIDE); });
    }
    if (soft.size()) guard.assign(L, vector<uint16_t>(N, 0));
    for (size_t i = 0; i < soft.size(); i++) for (auto &p : soft[i].p) raster(p, [&](int c) { for (int l = 0; l < L; l++) if (soft[i].mask >> l & 1) guard[l][c] = i + 1; });
    hist = bias;
    drawEdge();
    if (place.size()) for (int m = 0; m < NC; m++) if (needed[m]) for (int c = 0; c < N; c++) { for (int l = 0; l < L; l++) if (effs[effAt(m, l, c)].no) hard[m * L + l][c] = -1; if (effs[effAt(m, L, c)].no) hardV[m][c] = -1; }
    double most = 0;                            // reach of the widest brush
    for (int i = 0; i < NE; i++) for (int j = 0; j < NE; j++) {
        const Eff &a = effs[i], &b = effs[j]; const double c = gap[i * NE + j];
        if (c < 0) { dTT.push_back(nullptr); dTV.push_back(nullptr); dVT.push_back(nullptr); dVV.push_back(nullptr); continue; }
        const double tt = a.hw + b.hw + c, tv = a.hw + max(b.vr + c, b.drill / 2 + HOLE), vt = b.hw + max(a.vr + c, a.drill / 2 + HOLE), vv = max({a.vr + b.vr + c, a.drill / 2 + b.drill / 2 + H2H, a.drill / 2 + HOLE + b.vr, b.drill / 2 + HOLE + a.vr});
        dTT.push_back(brushOf(tt)); dTV.push_back(brushOf(tv)); dVT.push_back(discOf(vt)); dVV.push_back(discOf(vv)); most = max({most, tt, tv, vt, vv});
    }
    wide_ = (int)ceil(most / G) + 2;
    if (place.empty()) return;
    const int tw = (W + TILE - 1) / TILE, th = (H + TILE - 1) / TILE, R = ((int)ceil(most / G) + 2) / TILE + 1;
    closeBy.assign(L + 1, vector<vector<uint16_t>>(tw * th));
    for (int l = 0; l <= L; l++) {
        vector<set<uint16_t>> own_(tw * th); for (int c = 0; c < N; c++) if (!c || c % W == 0 || c % W % TILE == 0 || place[l][c] != place[l][c - 1]) own_[c / W / TILE * tw + c % W / TILE].insert(place[l][c]);
        set<uint16_t> all; for (auto &q : own_) all.insert(q.begin(), q.end());
        for (int y = 0; y < th; y++) for (int x = 0; x < tw; x++) { set<uint16_t> in;
            for (int j = max(0, y - R); j <= min(th - 1, y + R) && in.size() < all.size(); j++) for (int i = max(0, x - R); i <= min(tw - 1, x + R); i++) in.insert(own_[j * tw + i].begin(), own_[j * tw + i].end());
            closeBy[l][y * tw + x].assign(in.begin(), in.end()); }
    }
}

// Pins in a tight row may take a track only down the very middle, and the grid need not pass there.
// Such a pin gets a short track of its own, off the grid, to the first point where the grid can take over.
struct Lead { int net, layer, end; double hw; P a, b, c; int pin; bool beside; };
vector<Lead> leads;
struct Axis { P mid, u; double half, wide; };
Axis axis(const Item &a) {
    P u{1, 0}; double m = 0; for (size_t j = 0, k = a.p.size() - 1; j < a.p.size(); k = j++) { double d = hypot(a.p[j].x - a.p[k].x, a.p[j].y - a.p[k].y); if (d > m) m = d, u = {(a.p[j].x - a.p[k].x) / d, (a.p[j].y - a.p[k].y) / d}; }
    double u0 = 1e9, u1 = -1e9, v0 = 1e9, v1 = -1e9; for (P q : a.p) { double s = q.x * u.x + q.y * u.y, t = q.y * u.x - q.x * u.y; u0 = min(u0, s); u1 = max(u1, s); v0 = min(v0, t); v1 = max(v1, t); }
    const double um = (u0 + u1) / 2, vm = (v0 + v1) / 2;
    return {{um * u.x - vm * u.y, um * u.y + vm * u.x}, u, (u1 - u0) / 2, v1 - v0};
}
bool addLeads(Search &S, const vector<Net> &nets) {
    set<pair<int, int>> stuck;                  // net, node
    for (auto &n : nets) for (size_t i = 0; i < n.comps.size(); i++) if (shutIn(S, n, n.c, i) && (cls[n.c].alt < 0 || shutIn(S, n, cls[n.c].alt, i))) for (int k : n.comps[i]) stuck.insert({n.id, k});
    if (stuck.empty() && necks.empty()) return false;
    const size_t had = items.size(); bool below = false;
    for (size_t i = 0; i < had; i++) {
        const Item pin = items[i]; if (!pin.pad || __builtin_popcount(pin.mask) != 1 || !netCls.count(pin.net)) continue;
        const int l = __builtin_ctz(pin.mask); if (!routable[l]) continue;
        const Axis x = axis(pin); int cx = lround((x.mid.x - X0) / G), cy = lround((x.mid.y - Y0) / G); bool in = false;
        for (int j = -1; j < 2; j++) for (int k = -1; k < 2; k++) in |= stuck.count({pin.net, l * N + (cy + j) * W + cx + k}) > 0;
        bool slim = false; for (auto &k : necks) slim |= k.first == pin.net && dist(pin, k.second) < EPS;
        if (!in && !slim) continue;
        const double far = x.half + 2.5; vector<const Item *> by;
        for (auto &o : items) if (o.net != pin.net || o.clr < 0) if (o.kind != FILL && o.mask >> l & 1 && !(o.clr < 0 && !(o.net & 1)))
            if (o.lo.x < x.mid.x + far + 1 && o.hi.x > x.mid.x - far - 1 && o.lo.y < x.mid.y + far + 1 && o.hi.y > x.mid.y - far - 1) by.push_back(&o);
        if (x.wide >= 2) {                      // the pad under a chip: no way out but down, which is how those are cooled anyway
            near(pin, 0, [&](int c, double) { P q = at(c); const int e = effAt(netCls[pin.net], L, c); const Eff &C = effs[e]; const double hole = C.vr + max(0.0, H2H - (C.vr - C.drill / 2));
                if (C.no) return;
                for (size_t j = 0, k = pin.p.size() - 1; j < pin.p.size(); k = j++) if (dseg(pin.p[j], pin.p[k], q) < C.vr) return;
                for (size_t j = 0; j < had; j++) { auto &o = items[j]; if (j == i || o.kind == FILL || q.x < o.lo.x - 2 || q.x > o.hi.x + 2 || q.y < o.lo.y - 2 || q.y > o.hi.y + 2) continue;
                    double d = dist(o, q); if (o.clr < 0 ? o.net & 2 && d < C.vr : (o.net != pin.net && d < max(need(o, e, o.clr) + C.vr, o.opening ? 0 : C.drill / 2 + HOLE) + M) || ((o.pad || o.kind == VIA) && d < hole)) return; }
                hardV[netCls[pin.net]][c] = pin.net; below = true; });
            continue;
        }
        // Where a neighbour's mask opening lies over this very pin there is no mask between them to respect.
        map<const Item *, double> room; for (auto *o : by) { double gap = 1e9; if (o->kind == POLY && o->clr >= 0) { for (P q : pin.p) gap = min(gap, dist(*o, q)); for (P q : o->p) gap = min(gap, dist(pin, q)); }
            room[o] = o->clr < 0 ? -1 : gap < o->clr ? o->bare : o->clr; }
        Net n; n.id = pin.net; Lead got; double best = 1e9; int own_ = 0;
        for (int cl : {netCls[pin.net], cls[netCls[pin.net]].alt}) { if (cl < 0 || best < 1e9) continue;
            const int least = cls[cl].alt >= 0 ? cls[cl].alt : cl, mine = effAt(cl, l, max(0, min(H - 1, cy)) * W + max(0, min(W - 1, cx))); const Eff &C = effs[mine]; n.c = cl;
            if (C.no) continue;
            const set<int> *sure = nullptr; if (place.size()) sure = &holdsIn[place[l][max(0, min(H - 1, cy)) * W + max(0, min(W - 1, cx))]];
            auto clear = [&](P a, P b) { int k = max(1, (int)ceil(hypot(b.x - a.x, b.y - a.y) / 0.01));
                for (int j = 0; j <= k; j++) { P q{a.x + (b.x - a.x) * j / k, a.y + (b.y - a.y) * j / k}; int e = mine;
                    if (place.size()) { int c = max(0, min(H - 1, (int)lround((q.y - Y0) / G))) * W + max(0, min(W - 1, (int)lround((q.x - X0) / G))); e = effAt(cl, l, c); if (sure && sure->count(place[l][c])) e = mine; else if (effs[e].no || effs[effAt(least, l, c)].hw > C.hw + EPS) return false; }
                    for (auto *o : by) if (dist(*o, q) < C.hw + (o->clr < 0 ? 0 : max(need(*o, mine, room[o]), need(*o, e, room[o])) + TIGHT)) return false; }
                return true; };
            for (double least : {1.2, 0.0}) if (least == 0 ? best == 1e9 && in : slim) for (int inward = 0; inward < 2 && best == 1e9; inward++) for (int way = 0; way < (x.half * 2 > 1.2 * x.wide ? 2 : 4); way++) {
                const P u = way == 0 ? x.u : way == 1 ? P{-x.u.x, -x.u.y} : way == 2 ? P{-x.u.y, x.u.x} : P{x.u.y, -x.u.x};
                if ((pin.part.x < 1e8 && (pin.part.x - x.mid.x) * u.x + (pin.part.y - x.mid.y) * u.y > x.half) != (inward > 0)) continue;       // under its own part only for want of another way
                const double half = way < 2 ? x.half : x.wide / 2, last = max(half, C.hw) - 0.01;
                double from = 0; auto on_ = [&](double s) { P q{x.mid.x + u.x * s, x.mid.y + u.y * s}; return clear(q, q); };
                while (from <= last && !on_(from)) from += 0.01;        // a wide track need not end in the middle of a small pad: covering the middle will do
                if (from > last) continue;
                vector<pair<double, int>> on; int R = (int)ceil(far / G) + 1;      // grid points along the line ahead
                for (int j = max(0, cy - R); j <= min(H - 1, cy + R); j++) for (int k = max(0, cx - R); k <= min(W - 1, cx + R); k++) { P q = at(j * W + k); double s = (q.x - x.mid.x) * u.x + (q.y - x.mid.y) * u.y, t = fabs((q.y - x.mid.y) * u.x - (q.x - x.mid.x) * u.y);
                    if (t < G * 0.75 && s - t >= half + least && s < far) on.push_back({s + t, j * W + k}); }
                sort(on.begin(), on.end()); double ok = from; const P a{x.mid.x + u.x * from, x.mid.y + u.y * from};
                for (auto [s, k] : on) { if (s >= best) break;
                    if (hard[cl * L + l][k] && hard[cl * L + l][k] != pin.net) continue;
                    P q = at(k); double al = (q.x - x.mid.x) * u.x + (q.y - x.mid.y) * u.y, t = fabs((q.y - x.mid.y) * u.x - (q.x - x.mid.x) * u.y); P e{x.mid.x + u.x * (al - t), x.mid.y + u.y * (al - t)}; if (al - t < from) continue;
                    if (al - t > ok) { if (!clear({x.mid.x + u.x * ok, x.mid.y + u.y * ok}, e)) break; ok = al - t; }
                    if (t > EPS && sure && place[l][k] != place[l][max(0, min(H - 1, cy)) * W + max(0, min(W - 1, cx))]) e = a;      // a jog out there would be judged by itself: one straight piece
                    if (t > EPS && !clear(e, q)) continue;
                    if (t > EPS && e.x == a.x && e.y == a.y) e = q;
                    n.comps = {{l * N + k}}; if (shutIn(S, n, cl, 0)) continue;
                    uint8_t back = 0; for (int g = 0; g < 8; g++) if (-(u.x * DX[g] + u.y * DY[g]) / hypot(DX[g], DY[g]) > 0.92) back |= 1 << g;
                    best = s; own_ = mine; items[i].mute = least > 0; got = {pin.net, l, l * N + k, C.hw, a, e, q, back, from > half - 0.02}; break;
                }
            }
        }
        if (best == 1e9) continue;
        Item it; it.kind = SEG; it.net = pin.net; it.mask = pin.mask; it.r = got.hw; it.clr = 0; it.pad = false; it.back = (uint8_t)got.pin;
        if (place.size()) it.gaps = rows.size(), rows.emplace_back(gap.begin() + own_ * NE, gap.begin() + (own_ + 1) * NE);
        it.p = {got.a, got.b}; it.end = hypot(got.c.x - got.b.x, got.c.y - got.b.y) > EPS ? -2 : got.end; bounds(it); wall(it); items.push_back(it);
        if (it.end == -2) { it.p = {got.b, got.c}; it.end = got.end; bounds(it); wall(it); items.push_back(it); }
        got.pin = i; leads.push_back(got);
    }
    return below || !leads.empty();
}

// Differential pairs. The two nets run as one fat track, a net of its own that is argued out with all the others. Only its ends
// are fixed beforehand: from there on route() takes each of the two nets to its own pins. At the very end the fat track is split.
struct Shape {                                  // sizes in cells, for a heading along the grid and one across it
    double s, clr, ul[2]; int off[2], node[2], back[2], flare[2], keep[2], bend; bool canVia;      // s: from the middle to either track; off: to the vias; node: to where the nets take over, `back` further on; flare: straight before a via; keep: fixed at the ends
    Shape(const Pair &q) { const Class &F = cls[q.fat]; s = (q.w + q.gap) / 2; clr = F.clr; ul[0] = G; ul[1] = G * sqrt(2.0);
        const double dv = max({s, F.vr + clr / 2 + M, (F.drill + H2H) / 2 + M, F.vr + clr + q.w / 2 - s + M}), dn = max({s, q.w + clr - s + M, (q.w + clr) / 2 + M});
        bend = max(1, (int)ceil(2 * s * tan(atan(1.0) / 2) / G - EPS));
        for (int d = 0; d < 2; d++) { off[d] = (int)ceil(dv / ul[d] - EPS); node[d] = (int)ceil(dn / ul[d] - EPS); back[d] = max(1, (int)ceil((node[d] * ul[d] - s) / ul[d] - EPS));
            flare[d] = (int)ceil((off[d] * ul[d] - s) / ul[d] - EPS) + (bend + 1) / 2; keep[d] = (int)ceil((F.hw + clr + max(cls[netCls[q.p]].hw, cls[netCls[q.n]].hw)) / ul[d]) + 1; }
        canVia = max(flare[0], flare[1]) < 30; }
    bool fits() const { return max({bend, keep[0], keep[1]}) < 30; }
};
struct Port { int l, k, g, side; float cost; P a, b; bool swap; };      // where the two begin to run side by side; swap: the wrong way round for the pins, one has to hop over the other
struct Link { int pair, id; Port s, t; int job; bool live = true; }; vector<Link> links;
vector<vector<int32_t>> clean, cleanV;           // `hard` and `hardV` without the ends of the pairs
vector<char> single, twin;                      // classes needed for nets, and for pairs
struct Trunk { int net, layer; double w; P a, b; double drill; };       // layer -1: via
struct Near {                                   // fixed copper by place
    static constexpr double B = 2; map<pair<int, int>, vector<int>> at; size_t had = 0;
    void more() { for (; had < items.size(); had++) { auto &o = items[had]; if (o.kind == FILL) continue;
        for (int x = (int)floor((o.lo.x - 1) / B); x <= (int)floor((o.hi.x + 1) / B); x++) for (int y = (int)floor((o.lo.y - 1) / B); y <= (int)floor((o.hi.y + 1) / B); y++) at[{x, y}].push_back(had); } }
    // May a track of net go straight from a to b? friend_: the other half, whose tracks (not pads) may be closer.
    bool clear(int net, int friend_, int l, P a, P b, double hw, double clr) const {
        const double len = hypot(b.x - a.x, b.y - a.y);
        for (double s = 0;;) { const P q{a.x + (len > 0 ? (b.x - a.x) * s / len : 0), a.y + (len > 0 ? (b.y - a.y) * s / len : 0)}; double room = 0.8;
            auto v = at.find({(int)floor(q.x / B), (int)floor(q.y / B)});
            if (v != at.end()) for (int i : v->second) { auto &o = items[i]; if (!(o.mask >> l & 1) || (o.clr >= 0 && o.net == net) || (o.clr < 0 && !(o.net & 1)) || (o.trunk && o.net == friend_)) continue;
                const double d = dist(o, q) - hw - (o.clr < 0 ? 0 : max(o.clr, clr)); if (d < TIGHT) return false; room = min(room, d); }
            if (s >= len) return true;
            s = min(len, s + max(0.01, room)); } }
} fixed_;
int leftOf(int c, int g, int k) { return c + k * (DX[g] * W - DY[g]); }      // k cells to the left of the heading
P unit(int g) { const double m = hypot(DX[g], DY[g]); return {DX[g] / m, DY[g] / m}; }
// Cells of a track from its via in towards the line it keeps beside the other. along: 1 with the heading, -1 against it; sg: 1 if it is the one on the left.
vector<int> stub(const Shape &z, int k, int g, int sg, int along) {
    const int d = g > 3; int x = along * DX[g] + sg * DY[g], y = along * DY[g] - sg * DX[g]; if (d) x /= 2, y /= 2;
    vector<int> v; const int n = (int)ceil((z.off[d] * z.ul[d] - z.s) / (d ? G / sqrt(2.0) : G) - EPS); for (int i = 0, c = leftOf(k, g, sg * z.off[d]); i <= n; i++) v.push_back(c + i * (y * W + x));
    return v; }

thread_local set<int> barred;                   // no layer change here: the pair would come back past its own vias
bool findWay(const Pair &q, int id, const vector<Port> &start, const vector<Port> &goal, bool fixed, double pres, bool block, double greed, double around, int most_, vector<array<int, 4>> &way) {
    const Shape z(q); const int cp = q.leg[0], cn = q.leg[1]; const auto &occ = in_use->occ, &occV = in_use->occV; const auto &hist = in_use->hist; const auto &histV = in_use->histV;
    const int rim = max({z.off[0], z.off[1], z.node[0], z.node[1]}) + max(z.back[0], z.back[1]) + 2;
    array<int, 4> box{W, H, -1, -1}, in_; for (auto &t : goal) { const int x = t.k % W, y = t.k / W; box = {min(box[0], x), min(box[1], y), max(box[2], x), max(box[3], y)}; }
    in_ = box; for (auto &t : start) { const int x = t.k % W, y = t.k / W; in_ = {min(in_[0], x), min(in_[1], y), max(in_[2], x), max(in_[3], y)}; }
    { const int m = around > 0 ? (int)(around / G) : W + H; in_ = {max(rim + 1, in_[0] - m), max(rim + 1, in_[1] - m), min(W - 2 - rim, in_[2] + m), min(H - 2 - rim, in_[3] + m)}; }
    auto in = [&](int c) { const int x = c % W, y = c / W; return x >= in_[0] && y >= in_[1] && x <= in_[2] && y <= in_[3]; };
    auto free_ = [&](int l, int k) { const int h = hard[q.fat * L + l][k]; return (!h || h == id) && !(block && occ[q.fat * L + l][k]); };
    vector<float> toll(soft.size() + 1, 0); for (size_t i = 0; i < soft.size(); i++) if (!soft[i].own.count(q.p) && !soft[i].own.count(q.n)) toll[i + 1] = soft[i].cost;
    auto hopVia = [&](int a, int b) { return z.canVia && !(hardV[cp][a] && hardV[cp][a] != q.p) && !(hardV[cn][b] && hardV[cn][b] != q.n) && !(block && (occV[cp][a] || occV[cn][b])); };
    auto cost = [&](int l, int k, int g) { const float base = (g > 3 ? 1.4142f : 1) * layerCost[l]; float w = base * (1 + hist[l][k]) * (1 + (float)pres * occ[q.fat * L + l][k]); if (!guard.empty()) w += base * toll[guard[l][k]]; return w; };
    // How far it is to the goal from every point if only it could turn on the spot. With that to go by the search below hardly strays.
    const int x0 = in_[0], y0 = in_[1], rw = in_[2] - x0 + 1, rh = in_[3] - y0 + 1; if (rw < 2 || rh < 2) return false;
    auto cell = [&](int l, int k) { return ((size_t)l * rh + k / W - y0) * rw + k % W - x0; };
    vector<float> rest((size_t)L * rw * rh, 1e18f); float seen = 0;
    {   priority_queue<pair<float, long long>, vector<pair<float, long long>>, greater<>> far; vector<char> want((size_t)L * rw * rh, 0); int left = 0; float last = 1e18f;
        for (auto &t : start) if (in(t.k) && !want[cell(t.l, t.k)]) want[cell(t.l, t.k)] = 1, left++;
        auto put = [&](int l, int k, float d) { float &v = rest[cell(l, k)]; if (d < v) v = d, far.push({d, (long long)l * N + k}); };
        for (auto &t : goal) if (in(t.k)) put(t.l, t.k, t.cost);
        while (!far.empty()) { const auto [d, u] = far.top(); far.pop(); const int l = u / N, k = u % N; if (d > rest[cell(l, k)]) continue;
            seen = d; if (d > last) break;
            if (want[cell(l, k)]) { want[cell(l, k)] = 0; last = min(last, d + 60 + d * 0.3f); if (!--left) break; }
            float w[8]; for (int g = 0; g < 2; g++) w[g * 4] = cost(l, k, g * 4);
            for (int g = 0; g < 8; g++) { const int v = k - DY[g] * W - DX[g]; if (in(v) && free_(l, v)) put(l, v, d + w[g > 3 ? 4 : 0]); }
            if (z.canVia && !barred.count(k)) for (int o = 0; o < L; o++) if (o != l && routable[o] && free_(o, k)) put(o, k, d + (float)(PVIAS * VIACOST)); }
        if (last > 1e17f) return false; }
    // Do the two get from the pins to there? out: 1 leaving, -1 arriving.
    auto fan = [&](const Port &t, int out) { if (fixed) return true;
        const int d = t.g > 3, c = t.k - out * z.back[d] * (DY[t.g] * W + DX[t.g]); const P u = unit(t.g), m = at(t.k);
        for (int h = 0; h < 2; h++) { const int net = h ? q.n : q.p, cl = netCls[net], sg = (h ? -1 : 1) * t.side, k = leftOf(c, t.g, sg * z.node[d]), hd = hard[cl * L + t.l][k]; if (hd && hd != net) return false;
            const P e = at(k), f{m.x - sg * z.s * u.y, m.y + sg * z.s * u.x};
            if ((!t.swap && !fixed_.clear(net, 0, t.l, h ? t.b : t.a, e, min(cls[cl].hw, q.w / 2), 0)) || !fixed_.clear(net, 0, t.l, e, f, q.w / 2, z.clr)) return false; }
        return true; };
    // The two spread out to their vias and come together again.
    auto spread = [&](int l, int k, int g, int sd, int dir) { const int d = g > 3; const double f = z.off[d] * z.ul[d] - z.s; const P u = unit(g), m = at(k);
        for (int h = 0; h < 2; h++) { const int sg = (h ? -1 : 1) * sd; const P v = at(leftOf(k, g, sg * z.off[d])), e{m.x + dir * u.x * f - sg * z.s * u.y, m.y + dir * u.y * f + sg * z.s * u.x}; if (!fixed_.clear(h ? q.n : q.p, h ? q.p : q.n, l, v, e, q.w / 2, z.clr)) return false; }
        return true; };
    // What the tracks at a via meet, or -1 for no way.
    auto met = [&](int l, int k, int g, int sd, int along) { float w = 0; for (int h = 0; h < 2; h++) for (int c : stub(z, k, g, (h ? -1 : 1) * sd, along)) { const int o = occ[(h ? cn : cp) * L + l][c]; if (block && o) return -1.f; w += hist[l][c] + (float)pres * o; } return w; };
    auto spot = [&](int l, int k, int g, int sd) { return (((long long)l * N + k) * 8 + g) * 2 + (sd > 0); };
    struct St { float g; int up, at, l, k; int8_t dir, side, run; bool via; int port; }; vector<St> st;
    vector<pair<long long, int>> table(1 << 14, {-1, 0}); size_t used = 0;      // where in `best`
    auto find_ = [&](long long key) { const size_t m = table.size() - 1; size_t i = (size_t)(key * 0x9E3779B97F4A7C15ULL >> 20) & m; while (table[i].first >= 0 && table[i].first != key) i = (i + 1) & m; return i; };
    auto grow = [&] { vector<pair<long long, int>> was(table.size() * 2, {-1, 0}); swap(was, table); for (auto &e : was) if (e.first >= 0) table[find_(e.first)] = e; };
    unordered_map<long long, int> ends; for (size_t i = 0; i < goal.size(); i++) { auto &t = goal[i]; auto [e, fresh] = ends.insert({spot(t.l, t.k, t.g, t.side), (int)i}); if (!fresh && t.cost < goal[e->second].cost) e->second = i; }
    priority_queue<pair<float, int>, vector<pair<float, int>>, greater<>> open;
    auto ahead_ = [&](int l, int k) { return (float)greed * min(rest[cell(l, k)], seen); };
    const int most = max({z.bend, z.flare[0], z.flare[1], z.keep[0], z.keep[1]});
    // For each place, heading and side the best cost by how long it has run straight. A longer run at no more cost can do all a shorter one can.
    const int low = min({0, z.bend - z.flare[0], z.bend - z.flare[1], z.bend - z.keep[0], z.bend - z.keep[1]}), runs = most - low + 1; vector<float> best;
    auto beaten = [&](int b, int run, float g, bool same) { const float *v = &best[(size_t)b * runs]; for (int i = run - low + !same; i < runs; i++) if (v[i] <= g) return true; return false; };
    auto add = [&](float g, int up, int l, int k, int dir, int sd, int run, bool via, int port) {
        const long long key = spot(l, k, dir, sd); size_t i = find_(key);
        if (table[i].first < 0) { table[i] = {key, (int)used}; best.resize((used + 1) * runs, 1e18f); if (++used * 2 > table.size()) { grow(); i = find_(key); } }
        const int b = table[i].second; if (beaten(b, run, g, true)) return;
        best[(size_t)b * runs + run - low] = g; st.push_back({g, up, b, l, k, (int8_t)dir, (int8_t)sd, (int8_t)run, via, port}); open.push({g + ahead_(l, k), (int)st.size() - 1}); };
    for (size_t i = 0; i < start.size(); i++) if (in(start[i].k)) add(start[i].cost, -1, start[i].l, start[i].k, start[i].g, start[i].side, fixed ? most : z.bend - z.keep[start[i].g > 3], false, i);
    vector<signed char> good0(start.size(), -1), good1(goal.size(), -1);
    for (int popped = 0; !open.empty() && popped < most_; popped++) {
        const int u = open.top().second; open.pop(); const St t = st[u]; if (best[(size_t)t.at * runs + t.run - low] < t.g || beaten(t.at, t.run, t.g, false)) continue;
        const int d = t.dir > 3;
        if (t.port >= 0) { auto &ok = good0[t.port]; if (ok < 0) ok = fan(start[t.port], 1); if (!ok) continue; }
        if (t.via && !(spread(st[t.up].l, t.k, st[t.up].dir, st[t.up].side, -1) && spread(t.l, t.k, t.dir, t.side, 1))) continue;
        if (fixed || t.run >= z.keep[d]) { auto e = ends.find(spot(t.l, t.k, t.dir, t.side)); if (e != ends.end()) { auto &ok = good1[e->second]; if (ok < 0) ok = fan(goal[e->second], -1);
            if (ok) { way.clear(); for (int x = u; x >= 0; x = st[x].up) way.push_back({st[x].l, st[x].k, st[x].dir, st[x].side}); reverse(way.begin(), way.end()); return true; } } }
        for (int g = 0; g < 8; g++) { const double c = (DX[g] * DX[t.dir] + DY[g] * DY[t.dir]) / hypot(DX[g], DY[g]) / hypot(DX[t.dir], DY[t.dir]); const bool turn = g != t.dir; if (turn && (c < 0.5 || t.run < z.bend)) continue;
            const int k = t.k + DY[g] * W + DX[g]; if (!in(k) || !free_(t.l, k)) continue;
            add(t.g + cost(t.l, k, g) + (turn ? 2 : 0), u, t.l, k, g, t.side, turn ? 1 : min(most, t.run + 1), false, -1); }
        if (!z.canVia || t.run < z.flare[d] || (!barred.empty() && barred.count(t.k))) continue;
        const int a = leftOf(t.k, t.dir, t.side * z.off[d]), b = leftOf(t.k, t.dir, -t.side * z.off[d]); if (!hopVia(a, b)) continue;
        const float here = met(t.l, t.k, t.dir, t.side, -1); if (here < 0) continue;
        const float cost = (float)(PVIAS * VIACOST) * (1 + (histV[a] + histV[b]) / 2) * (1 + (float)pres * (occV[cp][a] + occV[cn][b])) + here; const int run = min(0, z.bend - z.flare[d]);
        for (int l = 0; l < L; l++) if (l != t.l && routable[l] && free_(l, t.k)) {       // on, or back below itself: that swaps the sides
            const float on = met(l, t.k, t.dir, t.side, 1), under = met(l, t.k, t.dir, t.side, -1);
            if (on >= 0) add(t.g + cost + on, u, l, t.k, t.dir, t.side, run, true, -1);
            if (under >= 0) add(t.g + cost + under, u, l, t.k, BACKWARDS[t.dir], -t.side, run, true, -1); }
    }
    return false;
}
// The search looks at other copper only. Where the way found comes too close to a via of its own, that spot is out and it looks again.
bool pairWay(const Pair &q, int id, const vector<Port> &start, const vector<Port> &goal, bool fixed, double pres, bool block, double greed, double around, int most, vector<array<int, 4>> &way) {
    bool ok = false; barred.clear();
    for (int go = 0; go < 8 && !ok; go++) {
        if (!findWay(q, id, start, goal, fixed, pres, block, greed, around, most, way)) break;
        vector<Trunk> two; split(q, way, two); ok = true;
        for (auto &v : two) if (v.layer < 0) for (auto &t : two) { if (t.net == v.net) continue;
            const double d = t.layer < 0 ? hypot(t.a.x - v.a.x, t.a.y - v.a.y) - t.w / 2 : dseg(t.a, t.b, v.a) - t.w / 2;
            if (d > v.w / 2 + cls[q.fat].clr - 0.001) continue;
            ok = false; int best = -1; double near_ = 1e9; for (size_t i = 1; i < way.size(); i++) if (way[i][0] != way[i - 1][0]) { const P c = at(way[i][1]); const double e = hypot(c.x - v.a.x, c.y - v.a.y); if (e < near_) near_ = e, best = way[i][1]; }
            if (best >= 0) for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++) barred.insert(best + y * W + x); } }
    barred.clear(); return ok;
}
void routeLink(Net &n, double pres, bool fresh, bool block, double greed) {
    if (n.link < 0) { n.paths.clear(); n.bad.clear(); n.missing = 0; return; }
    if (fresh || any_of(n.bad.begin(), n.bad.end(), [](char b) { return b; })) n.paths.clear();
    n.bad.clear(); n.missing = 0; if (!n.paths.empty()) return;
    const Link &a = links[n.link]; const Pair &q = pairs[a.pair]; const vector<Port> s{a.s}, t{a.t};
    greed = PGREED;
    if (!pairWay(q, a.id, s, t, true, pres, block, greed, AROUND, 400000, n.way) && (!pres || !pairWay(q, a.id, s, t, true, pres, block, greed, 0, 400000, n.way))) { n.missing = 1; return; }
    const Shape z(q); Path all; all.fat = true; for (auto &v : n.way) all.push_back(v[0] * N + v[1]);
    n.paths.push_back(all);
    for (size_t i = 1; i < n.way.size(); i++) { const auto &u = n.way[i - 1], &v = n.way[i]; if (u[0] == v[0]) continue;
        for (int h = 0; h < 2; h++) { const int sg = h ? -1 : 1; Path p; p.cl = q.leg[h]; auto one = stub(z, u[1], u[2], sg * u[3], -1), two = stub(z, v[1], v[2], sg * v[3], 1);
            for (size_t k = one.size(); k-- > 0;) p.push_back(u[0] * N + one[k]);
            for (int k : two) p.push_back(v[0] * N + k);
            n.paths.push_back(p); } }
}
// Two tracks out of one. Returns the length they run side by side.
double split(const Pair &q, const vector<array<int, 4>> &v, vector<Trunk> &out) {
    const Shape z(q); const Class &F = cls[q.fat]; const int n = v.size(); double len = 0;
    for (int h = 0; h < 2; h++) { const int net = h ? q.n : q.p; int sg = (h ? -1 : 1) * v[0][3], l = v[0][0];
        auto put = [&](int l, P a, P b) { if (hypot(a.x - b.x, a.y - b.y) > EPS) out.push_back({net, l, q.w, a, b, 0}); };
        auto beside = [&](int k, int g, double along) { const P u = unit(g), m = at(k); return P{m.x + u.x * along - sg * z.s * u.y, m.y + u.y * along + sg * z.s * u.x}; };
        auto foot = [&](int i, int way) { const int g = v[i][2], d = g > 3; return at(leftOf(v[i][1] - way * z.back[d] * (DY[g] * W + DX[g]), g, sg * z.node[d])); };
        P from = beside(v[0][1], v[0][2], 0); put(l, foot(0, 1), from);
        for (int i = 1; i < n; i++) { const auto &a = v[i - 1], &b = v[i];
            if (a[0] != b[0]) { const int g = a[2], d = g > 3; const double f = z.off[d] * z.ul[d] - z.s; const P e = beside(b[1], g, -f), c = at(leftOf(b[1], g, sg * z.off[d]));
                put(l, from, e); put(l, e, c); out.push_back({net, -1, F.vr * 2, c, c, F.drill});
                l = b[0]; sg = (h ? -1 : 1) * b[3]; from = beside(b[1], b[2], f); put(l, c, from); continue; }
            if (a[2] != b[2]) { const P u = unit(a[2]), w = unit(b[2]), m = at(a[1]); const double t = sg * z.s / (1 + u.x * w.x + u.y * w.y); const P e{m.x - t * (u.y + w.y), m.y + t * (u.x + w.x)}; put(l, from, e); from = e; }
            if (!h) len += hypot(at(b[1]).x - at(a[1]).x, at(b[1]).y - at(a[1]).y); }
        const P e = beside(v[n - 1][1], v[n - 1][2], 0); put(l, from, e); put(l, e, foot(n - 1, -1)); }
    return len;
}
vector<array<int, 4>> portWay(const Port &t, int out, int cells) { vector<array<int, 4>> v; for (int i = 0; i <= cells; i++) v.push_back({t.l, t.k + out * i * (DY[t.g] * W + DX[t.g]), t.g, t.side}); if (out < 0) reverse(v.begin(), v.end()); return v; }

// The end of a pair: the copper of its two nets to all others, but not in the way of the pair itself.
void wallEnd(Item it) { const auto was = needed; needed = single; wall(it); needed = twin; it.net = links[it.tie].id; wall(it); needed = was; }
// Finds the pairs of pins to be joined and fixes where the two nets of each come together and part again.
struct Ends { P a, b; int mask, group; };       // a pin of the one and a pin of the other beside it
// Ends of pairs, link * 2 + end, from which this net does not reach a pin.
set<int> hanging(const Net &n) {
    set<int> out; if (n.link != -1 || n.toPour) return out;
    for (size_t i = 0; i < links.size(); i++) if (links[i].live && (pairs[links[i].pair].p == n.id || pairs[links[i].pair].n == n.id)) out.insert(i * 2), out.insert(i * 2 + 1);
    if (out.empty()) return out;
    map<int, int> up; auto top = [&](int k) { for (auto f = up.find(k); f != up.end() && f->second != k; f = up.find(k)) k = f->second; return k; };
    for (auto &c : n.comps) for (int k : c) up[top(k)] = top(c[0]);
    for (auto &q : n.paths) for (int k : q) up[top(k)] = top(q[0]);
    set<int> pins; for (auto &c : n.comps) if (c.size() > 1 || !feet.count(c[0])) pins.insert(top(c[0]));
    for (auto &c : n.comps) for (int k : c) if (auto f = feet.find(k); f != feet.end() && pins.count(top(k))) out.erase(f->second);
    return out;
}
// The middle of a pair, from just inside its two ends.
Net middle(int i) {
    const Link &a = links[i]; const Shape z(pairs[a.pair]); Net n; n.id = a.id; n.c = pairs[a.pair].fat; n.link = i;
    n.comps = {{a.s.l * N + a.s.k}, {a.t.l * N + a.t.k}}; return n;
}
// The same with nothing but the pair on the board: do its two nets get out of each other's way?
set<int> clash(Search &S, const vector<Net> &nets, int i) {
    const Link &a = links[i]; Net m = middle(i); route(S, m, 0, true); if (m.missing) return {i * 2, i * 2 + 1};
    stamp(m, 1);
    set<int> least; const int one[2] = {pairs[a.pair].p, pairs[a.pair].n};
    for (int h = 0; h < 2; h++) { Net x, y; for (auto &n : nets) if (n.link == -1 && !n.toPour) { if (n.id == one[h]) x = n; if (n.id == one[!h]) y = n; }
        route(S, x, 0, true, true); stamp(x, 1); route(S, y, 0, true, true); stamp(x, -1);
        auto v = hanging(x); v.merge(hanging(y)); if (!h || v.size() < least.size()) least = v;
        if (least.empty()) break; }
    stamp(m, -1); return least;
}
struct Job { int pair; vector<Ends> a, b; double far; vector<Port> not_[2]; }; vector<Job> jobs;      // not_: tried there, and the two nets were in each other's way
bool pairJobs() {
    if (pairs.empty() || joinMode) return false;
    for (size_t i = 0; i < pairs.size(); i++) { const Pair &q = pairs[i]; if (!Shape(q).fits()) continue; vector<P> pin[2]; vector<int> mask[2]; bool begun = false;
        for (auto &it : items) if (it.clr >= 0 && (it.net == q.p || it.net == q.n)) { const int h = it.net == q.n; begun |= (it.kind == SEG || it.kind == VIA) && it.end == -1; if (!it.pad) continue;
            const P m = axis(it).mid; bool had = false; for (size_t k = 0; k < pin[h].size(); k++) if (hypot(pin[h][k].x - m.x, pin[h][k].y - m.y) < 0.01) had = true, mask[h][k] |= it.mask;
            if (!had) pin[h].push_back(m), mask[h].push_back(it.mask); }
        if (begun) continue;                    // laid by hand, at least in part
        vector<Ends> e; set<pair<int, int>> done;
        for (int h = 0; h < 2; h++) for (size_t j = 0; j < pin[h].size(); j++) { double best = 3; int o = -1; for (size_t k = 0; k < pin[!h].size(); k++) { const double d = hypot(pin[h][j].x - pin[!h][k].x, pin[h][j].y - pin[!h][k].y); if (d < best && mask[h][j] & mask[!h][k]) best = d, o = k; }
            if (o >= 0 && done.insert(h ? pair<int, int>{o, j} : pair<int, int>{j, o}).second) { const int a = h ? o : j, b = h ? j : o; e.push_back({pin[0][a], pin[1][b], mask[0][a] & mask[1][b], (int)e.size()}); } }
        auto away = [](const Ends &a, const Ends &b) { return hypot(a.a.x + a.b.x - b.a.x - b.b.x, a.a.y + a.b.y - b.a.y - b.b.y) / 2; };
        for (size_t a = 0; a < e.size(); a++) for (size_t b = 0; b < a; b++) if (away(e[a], e[b]) < 3 && e[a].group != e[b].group) { const int x = e[a].group, y = e[b].group; for (auto &t : e) if (t.group == x) t.group = y; }
        map<int, vector<Ends>> g; for (auto &t : e) g[t.group].push_back(t);
        vector<vector<Ends>> v; for (auto &t : g) v.push_back(t.second);
        vector<char> in(v.size(), 0); if (!v.empty()) in[0] = 1;      // the shortest tree
        for (size_t k = 1; k < v.size(); k++) { double best = 1e9; int x = -1, y = -1; for (size_t a = 0; a < v.size(); a++) for (size_t b = 0; b < v.size(); b++) if (in[a] && !in[b]) for (auto &s : v[a]) for (auto &t : v[b]) if (away(s, t) < best) best = away(s, t), x = a, y = b;
            in[y] = 1; if (best > 3) jobs.push_back({(int)i, v[x], v[y], best, {}}); } }
    if (jobs.empty()) return false;
    vector<char> was = needed; fill(needed.begin(), needed.end(), 0); for (auto &j : jobs) needed[pairs[j.pair].fat] = 1;
    vector<char> fat = needed; auto &occ = shared.occ, &occV = shared.occV;
    for (int m = FAT; m < NC; m++) if (fat[m]) { hardV[m].assign(N, 0); occV[m].assign(N, 0); for (int l = 0; l < L; l++) hard[m * L + l].assign(N, 0), occ[m * L + l].assign(N, 0); }
    const double near0 = reach, near1 = edgeReach; measure(FAT, NC); drawItems(); drawEdge(); reach = max(reach, near0); edgeReach = max(edgeReach, near1);
    stable_sort(jobs.begin(), jobs.end(), [](const Job &a, const Job &b) { return a.far < b.far; });
    fixed_.more(); clean = hard; cleanV = hardV; single = was; twin = fat;
    for (int m = FAT; m < NC; m++) needed[m] = fat[m];
    for (int m = 0; m < FAT; m++) needed[m] = was[m];
    return true;
}
// Lays them all, each by itself, and fixes where it begins and ends.
bool layPairs(double secs) {
    const auto t0 = chrono::steady_clock::now(); auto late = [&] { return chrono::duration<double>(chrono::steady_clock::now() - t0).count() > secs; };
    int lost = 0; const auto both = needed; needed = twin;
    for (auto &j : jobs) { const Pair &q = pairs[j.pair]; const Class &F = cls[q.fat]; const Shape z(q); const int rim = max({z.off[0], z.off[1], z.node[0], z.node[1]}) + max(z.back[0], z.back[1]) + 2;
        auto ports = [&](const vector<Ends> &v, int out) { vector<Port> r;
            for (auto &e : v) { const P m{(e.a.x + e.b.x) / 2, (e.a.y + e.b.y) / 2}; const double ab = hypot(e.a.x - e.b.x, e.a.y - e.b.y), R = min(4.0, ab + F.hw + 1.5); if (ab < EPS) continue;
                const int cx = lround((m.x - X0) / G), cy = lround((m.y - Y0) / G), n = (int)ceil(R / G);
                for (int y = max(rim, cy - n); y <= min(H - 1 - rim, cy + n); y++) for (int x = max(rim, cx - n); x <= min(W - 1 - rim, cx + n); x++) { const int k = y * W + x; const P c = at(k); const double d = hypot(c.x - m.x, c.y - m.y); if (d > R) continue;
                    for (int g = 0; g < 8; g++) { const P u = unit(g); const double vx = (e.a.x - e.b.x) / ab, vy = (e.a.y - e.b.y) / ab;
                        if (fabs(u.x * vx + u.y * vy) > 0.4 || out * ((c.x - m.x) * u.x + (c.y - m.y) * u.y) < 0.9 * d) continue;
                        for (int l = 0; l < L; l++) if (e.mask >> l & 1 && routable[l] && !hard[q.fat * L + l][k]) r.push_back({l, k, g, u.x * vy - u.y * vx > 0 ? 1 : -1, (float)(1.5 * d / G), e.a, e.b, false}); } } }
            for (auto &t : r) for (auto &o : j.not_[out < 0]) if (o.l == t.l && hypot(o.k % W - t.k % W, o.k / W - t.k / W) * G < 0.5) t.cost += (float)(2 * VIACOST);
            if (out < 0) for (size_t i = 0, n = r.size(); i < n; i++) { r.push_back(r[i]); r.back().side *= -1; r.back().swap = true; r.back().cost += (float)(HOP * VIACOST); }
            return r; };
        const auto a = ports(j.a, 1), b = ports(j.b, -1); vector<array<int, 4>> way; const int id = 1000000 + links.size();
        if (late() || a.empty() || b.empty() || !pairWay(q, id, a, b, false, 0, false, PGREED, 0, 600000, way)) { lost++; continue; }
        const int n = way.size(), k0 = z.keep[way[0][2] > 3], k1 = z.keep[way[n - 1][2] > 3]; if (n < k0 + k1 + 3) { lost++; continue; }
        auto port = [&](const array<int, 4> &v) { return Port{v[0], v[1], v[2], v[3], 0, {}, {}, false}; };
        links.push_back({j.pair, id, port(way[0]), port(way[n - 1]), (int)(&j - &jobs[0])});
        for (int e = 0; e < 2; e++) { const Port &t = e ? links.back().t : links.back().s; const int out = e ? -1 : 1, keep = e ? k1 : k0, d = t.g > 3; vector<Trunk> v; split(q, portWay(t, out, keep), v);
            for (auto &s : v) { const int sg = (s.net == q.n ? -1 : 1) * t.side, end = leftOf(t.k - out * z.back[d] * (DY[t.g] * W + DX[t.g]), t.g, sg * z.node[d]); const P f = at(end);
                const bool foot = hypot(s.a.x - f.x, s.a.y - f.y) < EPS || hypot(s.b.x - f.x, s.b.y - f.y) < EPS;
                if (!foot && hypot(s.a.x - s.b.x, s.a.y - s.b.y) < keep * z.ul[d] - EPS) continue;      // the foot of the far end, where there is none
                Item it; it.kind = SEG; it.net = s.net; it.mask = 1 << t.l; it.r = q.w / 2; it.clr = 0; it.pad = false; it.trunk = true; it.tie = links.size() - 1; it.p = {s.a, s.b}; it.end = foot ? t.l * N + end : -2;
                if (foot) { const P o = hypot(s.a.x - f.x, s.a.y - f.y) < EPS ? s.b : s.a; const double m = hypot(o.x - f.x, o.y - f.y); for (int g = 0; g < 8; g++) if (((o.x - f.x) * DX[g] + (o.y - f.y) * DY[g]) / m / hypot(DX[g], DY[g]) > 0.92) it.back |= 1 << g; }
                if (foot) feet[it.end] = it.tie * 2 + e;
                bounds(it); items.push_back(it); wallEnd(it); } }
        fixed_.more(); }
    needed = both;
    printf("PAIRS %d %d\n", (int)jobs.size() - lost, (int)jobs.size());
    return !links.empty();
}

// Group each net's copper into pieces that already touch, and list what is left to join.
vector<Net> collect() {
    vector<Net> nets; laid.assign(L, {}); inPour.clear();
    map<int, vector<int>> byNet; for (int i = 0; i < (int)items.size(); i++) if (items[i].clr >= 0 && items[i].net > 0 && !items[i].opening) byNet[items[i].net].push_back(i);
    for (auto &[id, ix] : byNet) {
        if (!netCls.count(id)) continue;        // not asked for
        bool poured = pour.count(id);
        vector<int> par(ix.size()); for (size_t i = 0; i < par.size(); i++) par[i] = i;
        auto root = [&](int a) { while (par[a] != a) a = par[a] = par[par[a]]; return a; };
        const double B = 1.0; unordered_map<long long, vector<int>> bucket;      // 1 mm squares
        auto key = [&](double x, double y) { return (long long)floor(x / B) * 1000003LL + (long long)floor(y / B); };
        vector<vector<int>> label(L);
        for (size_t i = 0; i < ix.size(); i++) { Item &it = items[ix[i]];
            if (it.kind == FILL) { for (int l = 0; l < L; l++) if (it.mask >> l & 1) { if (label[l].empty()) label[l].assign(N, -1); raster(it.p, [&](int c) { label[l][c] = i; }); } continue; }
            for (double x = floor(it.lo.x / B) * B; x <= it.hi.x; x += B) for (double y = floor(it.lo.y / B) * B; y <= it.hi.y; y += B) bucket[key(x + B / 2, y + B / 2)].push_back(i); }
        for (size_t i = 0; i < ix.size(); i++) {
            Item &a = items[ix[i]]; vector<P> pts = a.p;
            if (a.kind == POLY) { P c{0, 0}; for (P q : a.p) c.x += q.x / a.p.size(), c.y += q.y / a.p.size(); pts.push_back(c); }
            if (a.kind == SEG) for (int k = 1; k < 20; k++) pts.push_back({a.p[0].x + (a.p[1].x - a.p[0].x) * k / 20, a.p[0].y + (a.p[1].y - a.p[0].y) * k / 20});
            for (P q : pts) {
                auto b = bucket.find(key(q.x, q.y));
                if (b != bucket.end()) for (int j : b->second) if ((int)i != j && a.mask & items[ix[j]].mask && root(i) != root(j) && dist(items[ix[j]], q) < (items[ix[j]].kind == POLY && a.r > 0 ? a.r - 0.01 : 0.001)) par[root(i)] = root(j);
                if (a.kind != FILL) for (int l = 0; l < L; l++) if (a.mask >> l & 1 && !label[l].empty()) {
                    int x = lround((q.x - X0) / G), y = lround((q.y - Y0) / G); if (x < 0 || y < 0 || x >= W || y >= H) continue;
                    int o = label[l][y * W + x]; if (o >= 0) par[root(i)] = root(o); }
            }
        }
        int nc = netCls[id];
        map<int, Piece> g;
        for (size_t i = 0; i < ix.size(); i++) {
            Item &it = items[ix[i]]; Piece &pc = g[root(i)]; pc.layers |= it.mask; if (it.pad || it.trunk) pc.pads++;
            auto add = [&](int c) { for (int l = 0; l < L; l++) if (it.mask >> l & 1 && routable[l]) pc.nodes.push_back(l * N + c); };
            if (it.kind == FILL) {              // of a large one every third point will do to aim at
                pc.fill = true; size_t all = 0; raster(it.p, [&](int) { all++; });
                raster(it.p, [&](int c) { if (all < 1500 || (c % W % 3 == 0 && c / W % 3 == 0)) add(c); }); continue; }
            if (it.kind == SEG && it.clr >= 0 && it.end != -1) { if (it.end >= 0) { pc.nodes.push_back(it.end); int l = it.end / N; if (laid[l].empty()) laid[l].assign(N, 0); laid[l][it.end % N] |= it.back; } continue; }
            if (it.mute) continue;
            size_t was = pc.nodes.size(); double best = 1e9; int bc = -1; uint8_t ways = 0;
            if (it.kind == SEG) { double x = it.p[1].x - it.p[0].x, y = it.p[1].y - it.p[0].y, m = hypot(x, y); for (int g = 0; g < 8; g++) if (m > 0 && fabs(x * DX[g] + y * DY[g]) / m / hypot(DX[g], DY[g]) > 0.95) ways |= 1 << g; }
            near(it, G, [&](int c, double d) {
                P q = at(c); double e = it.kind == SEG ? dseg(it.p[0], it.p[1], q) : it.kind == VIA ? hypot(it.p[0].x - q.x, it.p[0].y - q.y) : d;
                if (e < best) best = e, bc = c;
                if (it.kind == POLY ? d == 0 : e < min(it.r * 0.8, G * 0.75)) { add(c); if (ways) for (int l = 0; l < L; l++) if (it.mask >> l & 1) { if (laid[l].empty()) laid[l].assign(N, 0); laid[l][c] |= ways; } } });
            if (pc.nodes.size() == was && bc >= 0) add(bc);     // smaller than the grid
        }
        if (poured && !joinMode) {              // the pour joins these; pads it cannot reach on their own layer get a via
            int layers = 0; for (uint16_t v : pour[id]) layers |= v;
            for (auto &[r, pc] : g) { (void)r; inPour[id].push_back(pc); }
            for (auto &[r, pc] : g) {
                (void)r; if (!pc.pads || __builtin_popcount(pc.layers) > 1 || !(layers & ~pc.layers)) continue;
                Net n; n.id = id; n.c = nc; n.toPour = layers & ~pc.layers; n.comps = {pc.nodes}; nets.push_back(n); }
            continue;
        }
        Net n; n.id = id; n.c = nc;
        for (auto &[r, pc] : g) { (void)r; if ((pc.pads || (joinMode && pc.fill)) && !pc.nodes.empty()) n.comps.push_back(pc.nodes); }
        if (n.comps.size() < 2) continue;
        sort(n.comps.begin(), n.comps.end(), [](auto &a, auto &b) { return a.size() < b.size(); });
        nets.push_back(n);
    }
    // The longest first: they take the main roads, the short ones find their way among them.
    map<int, int> size; for (auto &n : nets) { int x0 = W, x1 = 0, y0 = H, y1 = 0; for (auto &c : n.comps) for (int k : c) { int x = k % N % W, y = k % N / W; x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y); } size[n.id] = n.toPour ? 0 : x1 - x0 + y1 - y0; }
    stable_sort(nets.begin(), nets.end(), [&](const Net &a, const Net &b) { return size[a.id] > size[b.id]; });
    return nets;
}

// Tracks cut a pour into pieces. Work out where the pour will really flow and return, per net, the pieces still to be joined.
vector<Net> pourGaps(vector<Net> &nets) {
    vector<Net> out; auto &occ = shared.occ;
    for (auto &[id, pieces] : inPour) {
        const auto &pr = pour[id]; const int c = netCls[id]; auto &flow = flows[id]; flow.assign(N, 0);
        for (auto &n : nets) if (n.id == id) stamp(n, -1);
        vector<int> par; auto root = [&](int a) { while (par[a] != a) a = par[a] = par[par[a]]; return a; };
        auto join = [&](int a, int b) { par[root(a)] = root(b); };
        vector<vector<int>> comp(L); vector<vector<int>> cells; vector<int> plane(L, -1);
        const auto wider = disc(pourGap[id] + EPS * 2, 0, 0);
        for (int l = 0; l < L; l++) {
            if (!routable[l]) { for (int k = 0; k < N; k++) flow[k] |= pr[k] & 1 << l; plane[l] = par.size(); par.push_back(par.size()); cells.emplace_back(); continue; }
            const auto &hd = hard[c * L + l]; const auto &oc = occ[c * L + l];
            vector<uint8_t> shut(N, 0);
            for (int k = 0; k < N; k++) if ((hd[k] && hd[k] != id) || oc[k]) {
                shut[k] = 1;
                int x = k % W, y = k / W; bool rim = false;
                for (int g = 0; g < 4; g++) { int X = x + DX[g], Y = y + DY[g]; if (X >= 0 && Y >= 0 && X < W && Y < H) { int q = Y * W + X; rim |= !((hd[q] && hd[q] != id) || oc[q]); } }
                if (rim && pourGap[id] > 0) for (Off o : wider) { int X = x + o.dx, Y = y + o.dy; if (X >= 0 && Y >= 0 && X < W && Y < H) shut[Y * W + X] = 1; }
            }
            comp[l].assign(N, -1);
            for (int k = 0; k < N; k++) if (comp[l][k] < 0 && !shut[k] && pr[k] >> l & 1) {
                int me = par.size(); par.push_back(me); vector<int> todo{k}; comp[l][k] = me;
                for (size_t i = 0; i < todo.size(); i++) { int x = todo[i] % W, y = todo[i] / W;
                    for (int g = 0; g < 4; g++) { int X = x + DX[g], Y = y + DY[g]; if (X < 0 || Y < 0 || X >= W || Y >= H) continue; int q = Y * W + X;
                        if (comp[l][q] < 0 && !shut[q] && pr[q] >> l & 1) comp[l][q] = me, todo.push_back(q); } }
                for (int &q : todo) flow[q] |= 1 << l, q += l * N;
                cells.push_back(todo);
            }
        }
        unordered_map<int, int> at_; vector<const vector<int> *> nodes; vector<int> ids; vector<char> pad;
        auto add = [&](const vector<int> &v, int layers, bool isPad) {
            int me = par.size(); par.push_back(me); nodes.push_back(&v); ids.push_back(me); pad.push_back(isPad);
            for (size_t i = 0; i < v.size(); i++) { int l = v[i] / N, k = v[i] % N;
                if (comp[l].size() && comp[l][k] >= 0) join(me, comp[l][k]);
                auto [it, fresh] = at_.insert({v[i], me}); if (!fresh) join(me, it->second);
                bool hole = isPad || layers ? true : i + 1 < v.size() && v[i + 1] / N != l;
                if (hole) for (int o = 0; o < L; o++) if (plane[o] >= 0 && pr[k] >> o & 1 && (!layers || layers >> o & 1)) join(me, plane[o]);
            }
        };
        for (auto &pc : pieces) if (!pc.nodes.empty()) add(pc.nodes, pc.layers, pc.pads > 0);
        for (auto &n : nets) if (n.id == id) for (auto &p : n.paths) add(p, 0, false);
        map<int, vector<int>> group; set<int> real;
        for (size_t i = 0; i < ids.size(); i++) { int q = root(ids[i]); if (pad[i]) real.insert(q); auto &v = group[q]; v.insert(v.end(), nodes[i]->begin(), nodes[i]->end()); }
        if (real.size() > 1) {
            for (size_t i = 0; i < cells.size(); i++) { int q = root(i); if (!real.count(q)) continue; auto &v = group[q];
                for (int k : cells[i]) if (cells[i].size() < 1500 || (k % N % W % 3 == 0 && k % N / W % 3 == 0)) v.push_back(k); }
            Net n; n.id = id; n.c = c; n.extra = true; n.neck = cls[c].alt >= 0;
            for (int q : real) n.comps.push_back(group[q]);
            sort(n.comps.begin(), n.comps.end(), [](auto &a, auto &b) { return a.size() < b.size(); });
            out.push_back(n);
        }
        for (auto &n : nets) if (n.id == id) stamp(n, 1);
    }
    return out;
}

// The return current changes layers beside the signal: a ground via within reach of every via of another net, where there is room.
// One that serves several is worth more than one that is near.
vector<pair<int, int>> stitch(vector<Net> &nets, int &lone, int &bare) {
    vector<pair<int, int>> out; lone = bare = 0; auto &occV = shared.occV; if (ground.empty()) return out;
    pourGaps(nets);
    const int id = *ground.begin(), c = netCls[id]; const Class &C = cls[c]; const auto &flow = flows[id];
    const double apart = max(2 * C.vr, C.drill + H2H) / G;
    // 1.2 mm, or half as far again as two vias of this size can be apart at the closest.
    vector<double> reach(NC); for (int m = 0; m < NC; m++) reach[m] = max(1.2, 1.5 * (C.vr + cls[m].vr + max(C.clr, cls[m].clr))) / G;
    // Ground vias keep a track width clear of RF tracks.
    vector<const Item *> line; vector<Item> laid_;
    for (auto &n : nets) if (rf.count(n.id)) for (auto &p : n.paths) for (size_t i = 0; i + 1 < p.size(); i++) if (p[i] / N == p[i + 1] / N) {
        size_t j = i + 1; const int d = p[j] - p[i]; while (j + 1 < p.size() && p[j + 1] - p[j] == d) j++;
        Item it{}; it.kind = SEG; it.net = n.id; it.p = {at(p[i] % N), at(p[j] % N)}; it.r = effs[effAt(n.c, p[i] / N, p[i] % N)].hw; bounds(it); laid_.push_back(it); i = j - 1; }
    for (auto &it : laid_) line.push_back(&it);
    for (auto &it : items) if (it.kind == SEG && rf.count(it.net) && it.clr >= 0) line.push_back(&it);
    auto clear = [&](P q) { for (auto *o : line) if (dseg(o->p[0], o->p[1], q) < o->r * 3 + C.vr - EPS) return false; return true; };
    vector<int> has, want; vector<double> far;
    for (auto &it : items) if (it.net == id && it.clr >= 0 && (it.kind == VIA || (it.pad && __builtin_popcount(it.mask) > 1))) has.push_back(max(0, min(H - 1, (int)lround(((it.lo.y + it.hi.y) / 2 - Y0) / G))) * W + max(0, min(W - 1, (int)lround(((it.lo.x + it.hi.x) / 2 - X0) / G))));
    for (auto &n : nets) for (auto &p : n.paths) for (size_t i = 0; i + 1 < p.size() && !p.fat; i++) if (p[i] / N != p[i + 1] / N) { if (n.id == id) has.push_back(p[i] % N); else want.push_back(p[i] % N), far.push_back(reach[p.cl >= 0 ? p.cl : n.c]); }
    auto away = [&](int a, int b) { return hypot(a % W - b % W, a / W - b / W); };
    vector<char> ok(want.size(), 0);
    auto serve = [&](int k) { for (size_t i = 0; i < want.size(); i++) if (away(want[i], k) <= far[i]) ok[i] = 1; };
    for (int k : has) serve(k);
    for (size_t i = 0; i < want.size(); i++) { if (ok[i]) continue;
        double top = 0; int spot = -1; const int x = want[i] % W, y = want[i] / W, R = (int)far[i];
        for (int Y = max(0, y - R); Y <= min(H - 1, y + R); Y++) for (int X = max(0, x - R); X <= min(W - 1, x + R); X++) {
            int k = Y * W + X; double d = away(k, want[i]);
            if (d > far[i] || (hardV[c][k] && hardV[c][k] != id) || occV[c][k] || __builtin_popcount(flow[k]) < 2) continue;
            bool no = false; for (int l = 0; l < L && !guard.empty(); l++) no |= guard[l][k] && !soft[guard[l][k] - 1].own.count(id);
            for (size_t j = 0; j < out.size() && !no; j++) no = away(out[j].second, k) < apart;
            if (no || !clear(at(k))) continue;
            double v = 2 - d / far[i]; for (size_t j = 0; j < want.size(); j++) if (!ok[j] && j != i && away(want[j], k) <= far[j]) v += 1;
            if (v > top) top = v, spot = k; }
        if (spot < 0) lone++; else out.push_back({id, spot}), serve(spot); }
    if (fence <= 0) return out;
    // Along both sides of the RF tracks.
    struct Post { P q, a, u; double w; int side; }; vector<Post> posts;
    const double step = fence / 2;
    for (auto *it : line) { P a = it->p[0], b = it->p[1]; const double len = hypot(b.x - a.x, b.y - a.y); if (len < 0.3) continue;
        const P u{(b.x - a.x) / len, (b.y - a.y) / len}; const double off = it->r * 3 + C.vr + G;
        for (int k = 0, m = max(1, (int)ceil(len / step)); k <= m; k++) for (int side : {-1, 1}) {
            Post t{{a.x + u.x * len * k / m - u.y * off * side, a.y + u.y * len * k / m + u.x * off * side}, a, u, it->r, side}; bool near_ = false;
            for (auto &o : posts) near_ |= hypot(o.q.x - t.q.x, o.q.y - t.q.y) < step / 2;
            for (auto *o : line) near_ |= dseg(o->p[0], o->p[1], t.q) < o->r * 2;       // the inside of a bend
            if (!near_) posts.push_back(t); } }
    auto by = [&](const Post &t, P q) { const double s = ((q.y - t.a.y) * t.u.x - (q.x - t.a.x) * t.u.y) * t.side; return s > 0 && s < t.w * 3 + C.vr + 2 && hypot(q.x - t.q.x, q.y - t.q.y) <= step; };
    vector<char> done(posts.size(), 0);
    auto guards = [&](int k) { for (size_t i = 0; i < posts.size(); i++) if (by(posts[i], at(k))) done[i] = 1; };
    for (int k : has) guards(k);
    for (auto &q : out) guards(q.second);
    for (size_t i = 0; i < posts.size(); i++) { if (done[i]) continue;
        double top = 0; int spot = -1; const int x = lround((posts[i].q.x - X0) / G), y = lround((posts[i].q.y - Y0) / G), R = (int)(step / G);
        for (int Y = max(0, y - R); Y <= min(H - 1, y + R); Y++) for (int X = max(0, x - R); X <= min(W - 1, x + R); X++) {
            const int k = Y * W + X; const P q = at(k);
            if ((hardV[c][k] && hardV[c][k] != id) || occV[c][k] || __builtin_popcount(flow[k]) < 2 || !by(posts[i], q)) continue;
            bool no = false; for (size_t j = 0; j < out.size() && !no; j++) no = away(out[j].second, k) < apart;
            if (no || !clear(q)) continue;
            double v = 2 - hypot(q.x - posts[i].q.x, q.y - posts[i].q.y) / step; for (size_t j = 0; j < posts.size(); j++) if (!done[j] && j != i && by(posts[j], q)) v += 0.5;
            if (v > top) top = v, spot = k; }
        if (spot < 0) bare++; else out.push_back({id, spot}), guards(spot); }
    return out;
}

int main(int argc, char **argv) {
    if (argc < 4) { cerr << "pathfinder-router IN OUT SECONDS [STOPFILE]\n"; return 2; }
    if (!load(argv[1])) { cerr << "cannot read " << argv[1] << "\n"; return 2; }
    const double limit = atof(argv[3]);
    needed.assign(NC, 0);
    {   auto few = collect(); if (joinMode && few.empty()) { ofstream o(argv[2]); printf("DONE 0 0 0 0 0\n"); return 0; }
        auto need = [&](int c) { needed[c] = 1; if (cls[c].alt >= 0) needed[cls[c].alt] = 1; };
        for (auto &n : few) need(n.c);
        for (auto &q : pour) if (netCls.count(q.first)) need(netCls[q.first]);
        for (auto &q : pairs) need(q.leg[0]), need(q.leg[1]);
        for (auto &q : necks) if (netCls.count(q.first)) need(netCls[q.first]); }
    walls(); auto &occ = shared.occ, &occV = shared.occV; auto &hist = shared.hist; auto &histV = shared.histV; auto &kin = shared.kin;
    vector<Net> nets = collect();
    { Search s; if (addLeads(s, nets)) nets = collect(); }
    if (!look && pairJobs()) { vector<Net> v; const auto bare = items; const auto by = fixed_; Search s;
        for (int go = 0; go < 6; go++) {        // where the two block each other at an end, try another spot
            if (go) items = bare, fixed_ = by, hard = clean, hardV = cleanV, links.clear(), feet.clear();
            layPairs(max(2.0, min(limit * 0.1, 30.0))); nets = collect(); int again = 0;
            const auto as = links;              // from here on the ends are those of the middle
            for (auto &a : links) { const Shape z(pairs[a.pair]); a.s.k += z.keep[a.s.g > 3] * (DY[a.s.g] * W + DX[a.s.g]); a.t.k -= z.keep[a.t.g > 3] * (DY[a.t.g] * W + DX[a.t.g]); }
            for (size_t i = 0; i < links.size(); i++) for (int e : clash(s, nets, i)) if (e / 2 == (int)i) jobs[as[i].job].not_[e % 2].push_back(e % 2 ? as[i].t : as[i].s), again++;
            printf("AGAIN %d\n", again); if (!again) break; }
        if (links.empty()) clean = {}, cleanV = {};
        for (size_t i = 0; i < links.size(); i++) v.push_back(middle(i));
        nets.insert(nets.begin(), v.begin(), v.end()); }
    for (auto &q : pour) { auto &k = kin[q.first]; k.assign(NC * L + NC, {}); for (int m = 0; m < NC; m++) if (needed[m]) { k[NC * L + m].assign(N, 0); for (int l = 0; l < L; l++) k[m * L + l].assign(N, 0); } }
    int joins = 0; for (auto &n : nets) if (n.link == -1) joins += n.toPour ? 1 : (int)n.comps.size() - 1;
    printf("START %d %d\n", (int)nets.size(), joins); fflush(stdout);
    auto t0 = chrono::steady_clock::now();
    auto el = [&] { return chrono::duration<double>(chrono::steady_clock::now() - t0).count(); };
    auto asked = [&] { return argc > 4 && ifstream(argv[4]).good(); };
    auto stop = [&] { return el() > limit || asked(); };
    struct Box { P lo{1e9, 1e9}, hi{-1e9, -1e9}; }; vector<Box> box;
    auto enlist = [&] { for (size_t i = box.size(); i < nets.size(); i++) { box.emplace_back(); if (thin.count(nets[i].id) && cls[nets[i].c].alt >= 0) nets[i].neck = true; for (auto &c : nets[i].comps) for (int k : c) { P q = at(k % N); Box &b = box[i]; b.lo = {min(b.lo.x, q.x - 1), min(b.lo.y, q.y - 1)}; b.hi = {max(b.hi.x, q.x + 1), max(b.hi.y, q.y + 1)}; } } };
    enlist();
    const int threads = cores(); vector<Search> search(threads);
    vector<set<int>> sealed(nets.size()); map<int, set<int>> shutPins;
    {   // Pins that cannot get out: a narrower track for the net if that helps, else leave them be.
        atomic<int> next{0};
        auto work = [&](int t) { for (int k; (k = next++) < (int)nets.size();) { Net &n = nets[k]; if (n.toPour || n.link != -1) continue;
            auto shut = [&](int cl) { vector<int> v; for (size_t i = 0; i < n.comps.size(); i++) if (shutIn(search[t], n, cl, i)) v.push_back(i); return v; };
            vector<int> v = shut(n.c); int alt = cls[n.c].alt;
            if (!v.empty() && alt >= 0) { auto w = shut(alt); if (w.size() < v.size()) n.neck = true, v = w; }
            for (size_t i : v) sealed[k].insert(n.comps[i].begin(), n.comps[i].end());
            for (size_t i = v.size(); i-- > 0;) n.comps.erase(n.comps.begin() + v[i]), n.lost++;
            if (n.comps.empty()) n.lost--;
        } };
        vector<thread> pool; for (int t = 1; t < threads; t++) pool.emplace_back(work, t);
        work(0); for (auto &t : pool) t.join();
        for (auto &n : nets) n.missing = n.lost;
        for (size_t i = 0; i < nets.size(); i++) if (!sealed[i].empty()) shutPins[nets[i].id] = sealed[i];
    }
    auto tell = [&](ofstream &o) { for (auto &it : items) if (it.pad && shutPins.count(it.net)) {
        P m = axis(it).mid; int c = (int)lround((m.y - Y0) / G) * W + (int)lround((m.x - X0) / G);
        for (int l = 0; l < L; l++) if (it.mask >> l & 1 && shutPins[it.net].count(l * N + c)) { o << "SHUT " << it.net << " " << m.x << " " << m.y << "\n"; break; } } };
    if (look) { ofstream o(argv[2]); o << fixed << setprecision(6); for (auto &n : nets) if (!n.missing) shutPins.erase(n.id); tell(o); return 0; }
    auto let_go = [&](const set<int> &loose) {
        set<int> two; for (int i : loose) { links[i].live = false; for (auto f = feet.begin(); f != feet.end();) f = f->second / 2 == i ? feet.erase(f) : next(f); two.insert(pairs[links[i].pair].p); two.insert(pairs[links[i].pair].n); for (auto &it : items) if (it.tie == i) it.tie = -1, it.trunk = false, it.clr = -1, it.net = 0; }
        hard = clean; hardV = cleanV; for (size_t i = 0; i < items.size(); i++) if (items[i].tie >= 0) wallEnd(items[i]);
        auto anew = collect();
        for (auto &n : nets) { if (n.link >= 0 && loose.count(n.link)) { stamp(n, -1); n.link = -2; n.paths.clear(); n.missing = n.lost = 0; }
            else if (two.count(n.id) && !n.toPour) { stamp(n, -1); n.paths.clear(); n.bad.clear(); n.lost = 0; n.moved = true; for (auto &m : anew) if (m.id == n.id) n.comps = m.comps; route(search[0], n, 0, true, true); stamp(n, 1); } }
    };
    if (!links.empty()) {                       // those that the ends of others have shut in
        set<int> loose; for (auto &n : nets) if (n.link >= 0) { if (!clash(search[0], nets, n.link).empty()) loose.insert(n.link); }
        if (!loose.empty()) let_go(loose);
        printf("SHUT PAIRS %d\n", (int)loose.size()); }
    int round = 0; bool calm = false; double local = 0, short_ = 0;     // calm: in no hurry; local: only a part of the board is argued out again, until then
    auto negotiate = [&](double pres, vector<char> redo) {
    long long bestScore = -1; int since = 0, patience = (int)KICK; vector<Net> best = nets;      // since: round of the last improvement
    const double t0 = el(); double better = t0; long long goal_ = -1; int stood = 0;

    for (int it = 0; !nets.empty(); it++, round++) {
        bool cut = false;
        // Up to eight nets at once. They do not see each other, so after the opening rounds only ones well apart.
        vector<int> todo; for (size_t i = 0; i < nets.size(); i++) if (redo[i]) todo.push_back(i);
        while (!todo.empty()) {
            vector<int> batch, rest;
            for (int i : todo) {
                bool ok = batch.size() < 8;
                if (round > BLIND) for (int j : batch) ok = ok && (box[i].hi.x < box[j].lo.x || box[j].hi.x < box[i].lo.x || box[i].hi.y < box[j].lo.y || box[j].hi.y < box[i].lo.y);
                (ok ? batch : rest).push_back(i);
            }
            todo = rest;
            for (int i : batch) stamp(nets[i], -1);
            atomic<int> next{0};
            auto work = [&](int t) { for (int k; (k = next++) < (int)batch.size();) {
                Net &n = nets[batch[k]]; route(search[t], n, pres, n.fights % 5 == 0);      // now and then the whole net, to get out of a rut
                if (n.missing > n.lost && cls[n.c].alt >= 0 && !n.neck) {       // too wide to get out of its pads: try narrower there
                    Net m = n; m.neck = true; route(search[t], m, pres, true); if (m.missing < n.missing) n = m; }
            } };
            vector<thread> pool; for (int t = 1; t < min(threads, (int)batch.size()); t++) pool.emplace_back(work, t);
            work(0); for (auto &t : pool) t.join();
            for (int i : batch) stamp(nets[i], 1), nets[i].moved = true;
            if (it > 0 ? stop() : asked()) { cut = true; break; }
        }
        int cn = 0, miss = 0; long long cells = 0;
        for (size_t i = 0; i < nets.size(); i++) { int c = conflicts(nets[i], true, 1); redo[i] = c > 0 || round < 1; nets[i].fights = c ? nets[i].fights + 1 : 0; cn += c > 0; cells += c; miss += nets[i].missing; }
        long long score = (cn + 2LL * miss) * 1000000 + cells;
        if (bestScore < 0 || score < bestScore) bestScore = score, best = nets, since = it;
        if (goal_ < 0 || score < goal_ * GAIN) goal_ = score, better = el(), stood = it;      // when it was last clearly better
        printf("ROUND %d %d %d %.1f\n", round, cn, miss, el()); fflush(stdout);
        if (!cn || cut || stop()) break;
        if (joinMode && it - stood >= 100 && el() - better > max(1.5, (el() - t0) * 0.5)) break;
        if (!joinMode && (el() > (local ? local : limit * SHARE) || (it - stood >= (calm ? CROUNDS : ROUNDS) && el() - better > max(local ? 1 : WAIT, (el() - t0) * (!calm ? WPART : goal_ < 6000000 ? CPART / 2 : CPART))))) break;     // no better for half the time: leave the rest to finish()
        pres = min(pres * (calm ? CGROW : PGROW), PMAX);
        if (it - since >= patience) {                 // the same few nets going round in circles: move their neighbours too
            since = it; pres = 1; patience *= 2;
            vector<P> hot; for (auto &n : nets) for (size_t j = 0; j < n.bad.size(); j++) if (n.bad[j]) for (size_t k = 0; k < n.paths[j].size(); k++) { int v = n.paths[j][k]; if (occ[clsAt(n, n.paths[j], k) * L + v / N][v % N] > 1) hot.push_back(at(v % N)); }
            for (size_t i = 0; i < nets.size(); i++) for (auto &p : nets[i].paths) for (size_t k = 0; k < p.size() && !(redo[i] && !nets[i].fights); k += 4) { P q = at(p[k] % N);
                for (P w : hot) if (fabs(q.x - w.x) < 2 && fabs(q.y - w.y) < 2) { redo[i] = 1; nets[i].fights = 0; break; } }
        }
        for (int l = 0; l < L; l++) for (int c = 0; c < N; c++) hist[l][c] = bias[l][c] + (hist[l][c] - bias[l][c]) * (float)FADE;
        for (float &h : histV) h *= (float)FADE;
    }
    nets = best; round++;
    };
    auto fresh = [&] { for (auto &m : occ) fill(m.begin(), m.end(), 0); for (auto &m : occV) fill(m.begin(), m.end(), 0); for (auto &q : kin) for (auto &m : q.second) fill(m.begin(), m.end(), 0); };
    auto settle = [&] {
    fresh(); hist = bias; fill(histV.begin(), histV.end(), 0);
    for (auto &n : nets) stamp(n, 1);
    vector<Box> reach_(nets.size());            // where the tracks really are
    for (size_t i = 0; i < nets.size(); i++) for (auto &p : nets[i].paths) for (int k : p) { const P q = at(k % N); Box &b = reach_[i]; b.lo = {min(b.lo.x, q.x), min(b.lo.y, q.y)}; b.hi = {max(b.hi.x, q.x), max(b.hi.y, q.y)}; }
    // Nets still in each other's way: lift the worst until the rest are clear, then fit what goes round.
    vector<int> lifted, clash_(nets.size(), -1);
    const double wide = max(2.0, 2 * reach); auto meet = [&](size_t a, size_t b) { return (reach_[a].lo.x < reach_[b].hi.x + wide && reach_[b].lo.x < reach_[a].hi.x + wide && reach_[a].lo.y < reach_[b].hi.y + wide && reach_[b].lo.y < reach_[a].hi.y + wide); };
    for (;;) { int w = -1, wc = 0; for (size_t i = 0; i < nets.size(); i++) { if (nets[i].paths.empty()) continue; int &c = clash_[i]; if (c < 0) { c = conflicts(nets[i], false, 1); if (c && nets[i].extra) c += 1000000; } if (c > wc) wc = c, w = i; }
        if (w < 0) break;
        for (size_t i = 0; i < nets.size(); i++) if (meet(i, w)) clash_[i] = -1;      // only those near it can have changed
        stamp(nets[w], -1); nets[w].paths.clear(); lifted.push_back(w); }
    const double t2 = el();
    stable_partition(lifted.begin(), lifted.end(), [&](int i) { return !nets[i].extra; });
    for (int w : lifted) { if (el() - t2 > 5 + min(limit, 120.0) * 0.1) { nets[w].missing = max<int>(1, nets[w].comps.size() - 1); continue; } route(search[0], nets[w], 0, true, true); stamp(nets[w], 1); }
    if (local) return;                          // more tries to come
    printf("TIDY\n"); fflush(stdout);
    // With the fight over, take each net up once more and lay it as short as it goes among the others.
    // The first round keeps close to where they are: quick, so that all get a turn even where a wider look takes long.
    double t1 = el();
    auto close = [&](size_t a, size_t b) { return a < box.size() && b < box.size() && box[a].lo.x < box[b].hi.x + 2 && box[b].lo.x < box[a].hi.x + 2 && box[a].lo.y < box[b].hi.y + 2 && box[b].lo.y < box[a].hi.y + 2; };
    auto &lane = search[0].lane; const int side = (int)ceil(LANE / G);
    vector<char> was(nets.size(), 1), now;
    for (int k = 0; k < 4; k++, was = now) { now.assign(nets.size(), 0); for (auto &n : nets) {
        if (el() - t1 > 3 + min(limit, 120.0) * 0.1 || asked()) break;
        if (!n.moved) continue;
        const size_t me = &n - &nets[0]; bool again = false; for (size_t j = 0; j < nets.size() && !again; j++) again = (was[j] || now[j]) && (j == me || close(j, me));      // nothing new round it: it would come out the same
        if (!again) continue;
        if (!k) { lane.assign(N, 0); for (auto &p : n.paths) for (size_t i = 0; i < p.size(); i += i + side / 2 < p.size() ? side / 2 : 1) {
            int c = p[i] % N, x = c % W, y = c / W; for (int v = max(0, y - side); v <= min(H - 1, y + side); v++) fill(&lane[v * W + max(0, x - side)], &lane[v * W + min(W - 1, x + side)] + 1, 1); } }
        stamp(n, -1); Net old = n; route(search[0], n, 0, true, true); if (n.missing > old.missing) n = old;
        now[me] = k == 0 || n.paths != old.paths;
        stamp(n, 1); lane.clear();
    } }
    for (auto &n : nets) n.moved = false;
    };
    // The last few: push one through, lift only what it crosses, put that back another way. Keep the change if the board is no worse.
    // Every thread tries on a copy of its own. The first to join one more hands its board to the others.
    auto pairsLeft = [&] { return any_of(nets.begin(), nets.end(), [](const Net &n) { return n.link >= 0; }); };
    auto finish = [&](double until) {
        bool extras = false; for (auto &n : nets) extras |= n.extra;
        const int slack = extras ? 1 : 10;
        auto real = [&](const Net &n) { return (n.missing - n.lost) * (n.extra ? 1 : 10); };
        auto count = [&] { int k = 0; for (auto &n : nets) k += n.missing - n.lost; return k; };
        int left = 0; for (auto &n : nets) left += real(n);
        auto open = [&](const vector<Net> &v) { vector<int> o; for (size_t i = 0; i < v.size(); i++) if (real(v[i]) > 0 && (!extras || v[i].extra)) o.push_back(i); return o; };      // joining a pour, the other nets have had their turn
        if (open(nets).empty()) return;
        printf("FINISH %d\n", count()); fflush(stdout);
        const double each = (double)N * (std::count(needed.begin(), needed.end(), 1) * (L + 1.0) * (1 + kin.size()) + 4 * L + 4);      // bytes in a copy of the maps
        const int hands = max(1, min(threads, (int)(1.2e9 / each)));
        for (auto &n : nets) if (n.missing > n.lost && cls[n.c].alt >= 0) n.neck = true;       // better narrow in places than open
        const double last = until; auto wait = [&] { return min(last, el() + (local ? short_ : extras ? max(12.0, el() * 0.15) : max(pairsLeft() || !(calm || joinMode) ? min(FWAIT, 8.0) : FWAIT, el() * 0.25))); };      // only while it gets anywhere
        until = wait();
        for (unsigned go = 0; !open(nets).empty() && el() < until && !asked(); go++) {
            vector<Maps> maps(hands); vector<vector<Net>> board(hands); vector<int> got(hands, left); atomic<int> winner{-1};
            auto work = [&](int t) {
                maps[t] = shared; board[t] = nets; in_use = &maps[t];
                auto &nets = board[t]; int &now = got[t]; mt19937 rnd((unsigned)SEED * 1009 + go * 31 + t); Search &S = search[t];
                while (winner < 0 && el() < until && !asked()) {
                    const vector<int> todo = open(nets); if (todo.empty()) break;
                    int w = todo[rnd() % todo.size()];
                    vector<pair<int, Net>> undo{{w, nets[w]}};
                    Net &n = nets[w];
                    stamp(n, -1); n.bad.clear();
                    if (rnd() % 4 == 0) n.paths.clear();
                    route(S, n, 0.5 * (1 << rnd() % 6), false);
                    conflicts(n, true); n.bad.clear();              // where it had to cross gets dearer
                    stamp(n, 1);
                    vector<int> hit;
                    for (size_t i = 0; i < nets.size(); i++) if ((int)i != w && conflicts(nets[i], false, 1)) hit.push_back(i);
                    shuffle(hit.begin(), hit.end(), rnd);
                    for (int i : hit) { undo.push_back({i, nets[i]}); prune(nets[i]); nets[i].bad.clear(); restamp(undo.back().second, nets[i]); }
                    int more = real(n) - real(undo[0].second); const int most = rnd() % 40 == 0 ? slack : 0; size_t back = 1;
                    for (; back < undo.size() && more <= most; back++) {       // no use going on once it is worse than before
                        Net &h = nets[undo[back].first]; stamp(h, -1); route(S, h, 0, false, true, QUICK); stamp(h, 1); more += real(h) - real(undo[back].second); }
                    if (more > most) {
                        for (auto &u : undo) restamp(nets[u.first], u.second), nets[u.first] = u.second, nets[u.first].bad.clear();
                        continue;
                    }
                    for (auto &u : undo) nets[u.first].moved = true;
                    now += more;
                    if (now < left) { int none = -1; winner.compare_exchange_strong(none, t); }
                }
                in_use = &shared;
            };
            vector<thread> pool; for (int t = 1; t < hands; t++) pool.emplace_back(work, t);
            work(0); for (auto &t : pool) t.join();
            if (winner < 0) break;
            left = got[winner]; nets = move(board[winner]); shared = move(maps[winner]);
            printf("LEFT %d %.1f\n", count(), el()); fflush(stdout);
            until = wait();
        }
        settle();
    };
    auto open_up = [&](bool on) { for (int l = 0; l < L; l++) if (spare[l]) routable[l] = on; };
    const bool more_room = !joinMode && count(spare.begin(), spare.end(), true);
    open_up(false);
    negotiate(PRES0, vector<char>(nets.size(), 1));
    settle();
    if (!joinMode) finish(more_room ? min(limit, el() + max(3.0, el() * 0.25)) : limit);
    // Still some open, and time left: take up what lies round one or two of them and argue that out afresh. As good as before
    // will do as well: many small steps get out of a corner that no single one does.
    auto stir = [&](double secs, double patience) {
        auto open = [&] { int k = 0; for (auto &n : nets) if (!n.extra) k += n.missing - n.lost; return k; };
        mt19937 rnd((unsigned)SEED * 77); int had = open(); const int first = had; if (!had || joinMode) return;
        const double end = min(limit, el() + secs); double better = el(); int idle = 0;
        for (int go = 0; had && el() < end && !stop() && (idle < TRIES || el() - better < max(SWAIT, el() * 0.25)); go++, idle++) {
            const auto old = nets; vector<char> redo(nets.size(), 0); vector<vector<uint8_t>> hot(L, vector<uint8_t>(N, 0)); const int R = (int)(1.0 * (1 + go % 3) / G);
            vector<char> now_(nets.size(), 0); { vector<int> v; for (size_t i = 0; i < nets.size(); i++) if (nets[i].missing > nets[i].lost) v.push_back(i); shuffle(v.begin(), v.end(), rnd); for (size_t i = 0; i < v.size() && (go % 2 == 0 || i < 2); i++) now_[v[i]] = 1; }
            for (size_t i = 0; i < nets.size(); i++) if (now_[i]) { redo[i] = 1; Net m = nets[i]; stamp(nets[i], -1); route(search[0], m, 0.3 * (1 << rnd() % 4), false); stamp(nets[i], 1);
                for (auto &p : m.paths) for (size_t k = 0; k < p.size(); k += max(1, R / 2)) { const int x = p[k] % N % W, y = p[k] % N / W; for (int v = max(0, y - R); v <= min(H - 1, y + R); v++) fill(&hot[p[k] / N][v * W + max(0, x - R)], &hot[p[k] / N][v * W + min(W - 1, x + R)] + 1, 1); } }
            for (size_t i = 0; i < nets.size(); i++) for (auto &p : nets[i].paths) for (size_t k = 0; k < p.size() && !redo[i]; k++) redo[i] = hot[p[k] / N][p[k] % N];
            const int many = count(redo.begin(), redo.end(), 1);
            for (int l = 0; l < L; l++) for (int y = 0; y < H; y += 8) for (int x = 0; x < W; x += 8) { const float f = rnd() % 100 / 250.f; for (int v = y; v < min(H, y + 8); v++) for (int u = x; u < min(W, x + 8); u++) hist[l][v * W + u] = bias[l][v * W + u] + f; }
            for (size_t i = 0; i < nets.size(); i++) if (redo[i]) { stamp(nets[i], -1); nets[i].paths.clear(); nets[i].bad.clear(); nets[i].fights = 0; nets[i].moved = true; nets[i].missing = nets[i].lost; }
            local = end; short_ = patience; negotiate(PRES0, redo); settle(); finish(end); local = 0;
            const int now = open(); if (now < had) printf("STIR %d %d %d %.1f\n", many, had, now, el()); fflush(stdout);
            if (now > had) { nets = old; fresh(); for (auto &n : nets) stamp(n, 1); } else { if (now < had) better = el(), idle = -1; had = now; } }
        if (had < first) settle();
    };
    if (!links.empty()) stir(max(5.0, el() * 0.5), LWAIT);
    // A pair that costs a connection is not worth it: its two nets go one by one then.
    for (int go = 0; go < 4 && !joinMode && !links.empty() && !stop(); go++) {
        set<int> open; for (auto &n : nets) if (n.missing > n.lost) open.insert(n.id);
        set<int> loose; for (auto &n : nets) if (n.link >= 0 && (n.missing || open.count(pairs[links[n.link].pair].p) || open.count(pairs[links[n.link].pair].n))) loose.insert(n.link);
        for (auto &n : nets) for (int e : hanging(n)) loose.insert(e / 2);
        vector<int> stands;                     // the pairs that nets still open would have to cross
        for (auto &n : nets) if (n.link == -1 && !n.extra && n.missing > n.lost) { Net m = n; stamp(n, -1); route(search[0], m, 2, false); vector<set<int>> on(L); for (auto &p : m.paths) for (int v : p) on[v / N].insert(v % N);
            stamp(n, 1); const double r = cls[n.c].hw + cls[n.c].clr;
            for (auto &a : nets) if (a.link >= 0 && !loose.count(a.link)) { const Pair &q = pairs[links[a.link].pair]; const int R = (int)ceil((r + cls[q.fat].hw) / G); bool hit = false;
                for (auto &p : a.paths) for (size_t i = 0; i < p.size() && !hit; i += 2) { const int l = p[i] / N, k = p[i] % N; if (on[l].empty()) continue;
                    for (int y = -R; y <= R && !hit; y++) { auto t = on[l].lower_bound(k + y * W - R); hit = t != on[l].end() && *t <= k + y * W + R; } }
                if (hit) stands.push_back(a.link); } }
        loose.insert(stands.begin(), stands.end());
        if (loose.empty() && any_of(nets.begin(), nets.end(), [](const Net &n) { return !n.extra && n.missing > n.lost; })) for (auto &n : nets) if (n.link >= 0) loose.insert(n.link);
        if (loose.empty()) break;
        let_go(loose);
        printf("LOOSE %d\n", (int)loose.size()); fflush(stdout);
        finish(limit);
        if (!pairsLeft() && !stop() && any_of(nets.begin(), nets.end(), [](const Net &n) { return n.missing > n.lost; })) { fresh(); hist = bias; negotiate(PRES0, vector<char>(nets.size(), 1)); settle(); finish(limit); } }
    // Still some open: from the start again, in no hurry. A crowded board may go most of the time without getting anywhere and then come right.
    if (auto open = [&] { int k = 0; for (auto &n : nets) k += n.missing - n.lost; return k; }; !joinMode && open() && !stop()) {
        const auto old = nets; const int had = open(); printf("CALM %d %.1f\n", had, el()); fflush(stdout);
        for (auto &n : nets) { n.paths.clear(); n.bad.clear(); n.fights = 0; n.missing = n.lost; n.moved = true; }
        fresh(); hist = bias; fill(histV.begin(), histV.end(), 0); round = 0; calm = true;
        negotiate(PRES0, vector<char>(nets.size(), 1)); settle(); finish(limit);
        if (open() > had) { nets = old; fresh(); for (auto &n : nets) stamp(n, 1); } }
    calm = true;
    clean = {}, cleanV = {};
    auto lacking = [&] { int k = 0; for (auto &n : nets) k += n.missing; return k; };
    if (int k = more_room && !stop() ? lacking() : 0) {     // argue it out again with the extra room
        printf("SPARE %d\n", k); auto old = nets; open_up(true); fresh(); for (auto &n : nets) stamp(n, 1);
        negotiate(PRES0, vector<char>(nets.size(), 1)); settle();
        if (lacking() > k) { nets = old; fresh(); for (auto &n : nets) stamp(n, 1); }
        finish(limit); }
    stir((limit - el()) / (pour.empty() ? 1 : 2), SPATIENCE);       // the pours need some of the time too
    auto gaps = [](const vector<Net> &v) { int k = 0; for (auto &n : v) k += n.comps.size() - 1; return k; };
    auto more = pourGaps(nets); int open = gaps(more);
    auto signals = [](const vector<Net> &v) { int k = 0; for (auto &n : v) if (!n.extra) k += n.missing; return k; };
    // Join up what the tracks have cut off, while they can still give way: all at once, then those that are left one by one. A track that
    // gives way may slip round the end of the new piece and cut it off again, so each time round they have to reach further into the rest.
    mt19937 dice((unsigned)SEED * 7);
    auto join = [&](const vector<Net> &v, bool level = false) {
        const auto old = nets; const size_t had = nets.size(); const int was = signals(nets);
        for (auto &n : nets) if (n.extra) n.lost = n.missing;       // counted afresh in `more`
        nets.insert(nets.end(), v.begin(), v.end());
        for (size_t i = had; i < nets.size(); i++) route(search[0], nets[i], 0, true, true), stamp(nets[i], 1);
        finish(limit);
        auto now = pourGaps(nets); const int left = gaps(now);
        if (signals(nets) <= was && left < open + level) { open = left; more = now; return true; }
        nets = old; fresh(); for (auto &n : nets) stamp(n, 1);
        return false; };
    if (open) printf("POUR %d\n", open), fflush(stdout);
    const size_t uncut = nets.size(); short_ = 2 * LWAIT; local = limit;
    while (open && !stop() && join(more)) printf("POUR %d\n", open), fflush(stdout);
    const double t3 = el(), t4 = min(limit, t3 + max(3.0, t3)); short_ = PWAIT; local = t4; int tries = 0;
    auto reachOut = [&](int k, double far, bool level) {      // the k-th piece, to somewhere at least that far off
        Net one; for (auto &n : more) if (one.comps.empty()) { if (k < (int)n.comps.size() - 1) { one = n; one.comps = {n.comps[k], n.comps.back()}; } k -= n.comps.size() - 1; }
        P lo{1e9, 1e9}, hi{-1e9, -1e9}; for (int c : one.comps[0]) { const P q = at(c % N); lo = {min(lo.x, q.x), min(lo.y, q.y)}; hi = {max(hi.x, q.x), max(hi.y, q.y)}; }
        vector<int> off; for (int c : one.comps[1]) { const P q = at(c % N); if (far == 0 || q.x < lo.x - far || q.x > hi.x + far || q.y < lo.y - far || q.y > hi.y + far) off.push_back(c); }
        if (off.empty()) return false;
        const int had = open; tries++; one.comps[1] = off; join({one}, level); if (open < had) printf("POUR %d %.1f\n", open, far), fflush(stdout);
        return open < had; };
    for (double far = 0; open && far <= 10; far += 1.5) for (int k = 0; k < open && el() < t4 && !stop();) if (!reachOut(k, far, false)) k++;
    for (double last = el(); open && el() < t4 && el() - last < max(2.5, t3 * 0.3) && !stop();) if (reachOut(dice() % open, dice() % 100 * 0.15, true)) last = el();
    local = 0; if (tries) printf("TRIED %d %.1f\n", tries, el() - t3);
    if (nets.size() != uncut) { auto old = nets; settle(); if (gaps(pourGaps(nets)) > open) { nets = old; fresh(); for (auto &n : nets) stamp(n, 1); } }
    for (auto &n : nets) if (n.comps.size() && inPour.count(n.id) && !n.toPour) n.missing = 0;
    // Nothing leaves here too close to another net: better a gap in the list than a fault on the board.
    auto drop = [&](Net &n) { if (n.link != -1) { n.paths.clear(); n.bad.clear(); n.missing = 1; return 1; } int k = 0; for (size_t j = n.paths.size(); j-- > 0;) if (n.bad[j]) n.paths.erase(n.paths.begin() + j), k++; n.missing += k; n.bad.clear(); return k; };
    for (auto &n : nets) if (conflicts(n, false, 1)) {
        stamp(n, -1); int k = drop(n); Net less = n;
        route(search[0], n, 0, false, true); stamp(n, 1);           // it may go round
        if (n.missing > less.missing || conflicts(n, false, 1)) { stamp(n, -1); n = less; stamp(n, 1); }
        printf("DROPPED %d %d %d\n", n.id, k, k - (less.missing - n.missing)); }
    vector<char> narrowed(nets.size(), 0);
    for (size_t i = 0; i < nets.size(); i++) for (auto &p : nets[i].paths) for (size_t f = 0; f < p.slim.size();) {       // no short wide beads between two necks
        size_t e = f; while (e < p.slim.size() && p.slim[e] == p.slim[f]) e++;
        if (p.slim[f]) narrowed[i] = 1; else if (f > 0 && e < p.slim.size() && (e - f) * G < 0.4) fill(p.slim.begin() + f, p.slim.begin() + e, 1);
        f = e; }
    ofstream o(argv[2]); o << fixed << setprecision(6);
    double len = 0; int vias = 0, miss = 0;
    map<int, set<int>> drills; map<int, map<pair<int, int>, double>> lines;      // by net: a poured one comes in several parts
    map<pair<int, int>, double> coupled;
    for (auto &n : nets) if (n.link >= 0) { const Link &a = links[n.link]; const Pair &q = pairs[a.pair]; const Shape z(q); if (n.missing || n.paths.empty()) { miss++; o << "MISSING " << q.p << " 1\nMISSING " << q.n << " 1\n"; continue; }
        const int k0 = z.keep[a.s.g > 3], k1 = z.keep[a.t.g > 3]; Port s = a.s, t = a.t; s.k -= k0 * (DY[s.g] * W + DX[s.g]); t.k += k1 * (DY[t.g] * W + DX[t.g]);
        auto v = portWay(s, 1, k0 - 1), e = portWay(t, -1, k1 - 1); v.insert(v.end(), n.way.begin(), n.way.end()); v.insert(v.end(), e.begin(), e.end());
        vector<Trunk> two; coupled[{q.p, q.n}] += split(q, v, two);
        for (auto &t : two) if (t.layer < 0) o << "PVIA " << t.net << " " << t.a.x << " " << t.a.y << " " << t.w << " " << t.drill << "\n", vias++;
            else o << "PSEG " << t.net << " " << t.layer << " " << t.a.x << " " << t.a.y << " " << t.b.x << " " << t.b.y << " " << t.w << "\n", len += hypot(t.a.x - t.b.x, t.a.y - t.b.y); }
    for (size_t i = 0; i < nets.size(); i++) {
        if (nets[i].link != -1) continue;
        const Net &n = nets[i]; auto &drilled = drills[n.id]; auto &drawn = lines[n.id];     // branches can meet at one via on different layers, or share a stretch
        for (auto &p : n.paths) for (size_t i = 0; i + 1 < p.size();) {
            P a = at(p[i] % N); int l = p[i] / N;
            if (p[i + 1] / N != l) { if (!drilled.insert(p[i] % N).second) { i++; continue; } const Eff &C = effs[effAt(n.c, L, p[i] % N)]; o << "VIA " << n.id << " " << a.x << " " << a.y << " " << C.vr * 2 << " " << C.drill << "\n"; vias++; i++; continue; }
            auto hw = [&](size_t k) { return min(effs[effAt(clsAt(n, p, k), l, p[k] % N)].hw, effs[effAt(clsAt(n, p, k + 1), l, p[k + 1] % N)].hw); };
            // Which rules a step comes under: at a border the side that is sure, the points on the doubtful side obey both.
            auto rule = [&](size_t k) { int a = p[k] % N, b = p[k + 1] % N, e = effAt(n.c, l, a), f = effAt(n.c, l, b); if (e == f) return e; int x = doubt[place[l][a]], y = doubt[place[l][b]]; return x < y ? e : y < x ? f : -1 - (int)k; };
            auto there = [&](size_t k) { auto q = drawn.find(minmax(p[k], p[k + 1])); return q != drawn.end() && q->second > hw(k) - EPS; };
            if (there(i)) { i++; continue; }
            int d = p[i + 1] - p[i]; size_t j = i + 1; while (j + 1 < p.size() && p[j + 1] - p[j] == d && hw(j) == hw(i) && rule(j) == rule(i) && !there(j)) j++;      // a rule can judge a whole piece by where one end of it is
            P b = at(p[j] % N); o << "SEG " << n.id << " " << l << " " << a.x << " " << a.y << " " << b.x << " " << b.y << " " << hw(i) * 2 << "\n"; len += hypot(a.x - b.x, a.y - b.y);
            for (; i < j; i++) { double &w = drawn[minmax(p[i], p[i + 1])]; w = max(w, hw(i)); }
        }
        if (n.missing) { miss += n.missing; o << "MISSING " << n.id << " " << n.missing << "\n"; }
        if (narrowed[i]) o << "NARROW " << n.id << "\n";
    }
    for (auto &d : leads) {                     // only those that lead somewhere
        bool used = false; for (auto &n : nets) if (n.id == d.net) for (auto &p : n.paths) used |= find(p.begin(), p.end(), d.end) != p.end();
        for (size_t j = 0; j < items.size() && !used; j++) { auto &o = items[j]; used = (int)j != d.pin && o.net == d.net && o.clr >= 0 && !o.opening && o.kind != FILL && o.mask >> d.layer & 1 && o.end != d.end
            && !(o.end == -2 && hypot(o.p[0].x - d.a.x, o.p[0].y - d.a.y) < EPS) && dist(o, d.c) < 0.001; }
        if (!used) continue;
        if (d.beside) o << "LAND " << d.net << " " << d.a.x << " " << d.a.y << "\n";
        if (hypot(d.b.x - d.a.x, d.b.y - d.a.y) > EPS) o << "SEG " << d.net << " " << d.layer << " " << d.a.x << " " << d.a.y << " " << d.b.x << " " << d.b.y << " " << d.hw * 2 << "\n";
        if (hypot(d.b.x - d.c.x, d.b.y - d.c.y) > EPS) o << "SEG " << d.net << " " << d.layer << " " << d.b.x << " " << d.b.y << " " << d.c.x << " " << d.c.y << " " << d.hw * 2 << "\n";
        len += hypot(d.a.x - d.b.x, d.a.y - d.b.y) + hypot(d.b.x - d.c.x, d.b.y - d.c.y);
    }
    for (auto &q : pairs) o << "PAIR " << q.p << " " << q.n << " " << coupled[{q.p, q.n}] << "\n";
    tell(o);
    if (!joinMode) { int lone, bare; auto s = stitch(nets, lone, bare); for (auto &q : s) { P a = at(q.second); const Eff &C = effs[effAt(netCls[q.first], L, q.second)]; o << "STITCH " << q.first << " " << a.x << " " << a.y << " " << C.vr * 2 << " " << C.drill << "\n"; }
        if (lone) o << "LONE " << lone << "\n";
        if (bare) o << "BARE " << bare << "\n"; }
    if (!joinMode && open) o << "CUT " << open << "\n";
    printf("DONE %d %d %.0f %d %.1f\n", joins - miss - open, joins, len, vias, el());      // cut off pieces of a pour count as well
}
