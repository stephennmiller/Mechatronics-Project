// Two-layer grid router for the shield, run by make_route.py. Nets that clash are ripped up and rerouted at a rising price.
// stdin:  outline/keep-out boxes, pads, nets.   stdout: "W net layer width x0 y0 x1 y1" and "V net x y", layer 0 = top.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <string>
#include <vector>
using namespace std;
const double S = 0.1, VIA = 0.85, EDGE = 0.6, VIA_COST = 4;
const int ROUNDS = 120, W = 687, H = 535, N = W * H;
struct Pad { int net; double x0, y0, x1, y1; int through, round; };
struct Seg { double x0, y0, x1, y1; };
struct Net { string name; double width, gap; bool quiet, noisy; vector<int> pads; vector<vector<int>> paths; vector<char> ban, viaBan; };
vector<Pad> pads; vector<Net> nets; vector<Seg> edges; vector<array<double, 4>> holes, noVia;
double segDist(double x, double y, const Seg &s) {
    double dx = s.x1 - s.x0, dy = s.y1 - s.y0, l = dx * dx + dy * dy, t = l ? max(0., min(1., ((x - s.x0) * dx + (y - s.y0) * dy) / l)) : 0;
    return hypot(x - s.x0 - t * dx, y - s.y0 - t * dy);
}
double boxDist(double x, double y, double a, double b, double c, double d) { return hypot(max({0., a - x, x - c}), max({0., b - y, y - d})); }
double padDist(double x, double y, const Pad &p) {
    if (p.round) return max(0., hypot(x - (p.x0 + p.x1) / 2, y - (p.y0 + p.y1) / 2) - (p.x1 - p.x0) / 2);
    return boxDist(x, y, p.x0, p.y0, p.x1, p.y1);
}
int cell(double x, double y) { return lround(x / S) * H + lround(y / S); }
template <class F> void disc(int c, double r, F f) {
    static map<int, vector<pair<int, int>>> cache;    // radius in microns -> (dx, half height) per column
    auto &cols = cache[lround(r * 1000)]; int cx = c / H, cy = c % H, k = r / S + 1;
    if (cols.empty()) for (int u = -k; u <= k; u++) { int v = -1; while (hypot(u, v + 1) * S < r - 1e-9) v++; if (v >= 0) cols.push_back({u, v}); }
    for (auto [u, h] : cols) if (cx + u >= 0 && cx + u < W) for (int v = max(0, cy - h); v <= min(H - 1, cy + h); v++) f((cx + u) * H + v);
}
int main(int argc, char **argv) {    // argument: seed for the routing order
    mt19937 rng(argc > 1 ? atoi(argv[1]) : 0);
    string kind; int nPads = 0;
    while (cin >> kind) {
        if (kind == "edge") { Seg s; cin >> s.x0 >> s.y0 >> s.x1 >> s.y1; edges.push_back(s); }
        else if (kind == "hole" || kind == "novia") { array<double, 4> b; for (auto &v : b) cin >> v; (kind == "hole" ? holes : noVia).push_back(b); }
        else if (kind == "net") { Net n; cin >> n.name >> n.width >> n.gap >> n.quiet >> n.noisy; nets.push_back(n); }
        else { Pad p; cin >> p.net >> p.x0 >> p.y0 >> p.x1 >> p.y1 >> p.through >> p.round; if (p.net >= 0) nets[p.net].pads.push_back(nPads); pads.push_back(p); nPads++; }
    }
    vector<double> room(N, -1), history(2 * N, 0); vector<char> viaBan(N, 0);
    for (int c = 0; c < N; c++) {
        double x = c / H * S, y = c % H * S, d = 99; bool in = false;
        for (auto &s : edges) { d = min(d, segDist(x, y, s)); if ((s.y0 > y) != (s.y1 > y) && x < (s.x1 - s.x0) * (y - s.y0) / (s.y1 - s.y0) + s.x0) in = !in; }
        if (!in) continue;
        for (auto &h : holes) d = min(d, boxDist(x, y, h[0], h[1], h[2], h[3]));
        room[c] = d;
        for (auto &b : noVia) if (boxDist(x, y, b[0], b[1], b[2], b[3]) < VIA / 2 + 0.2) viaBan[c] = 1;
    }
    // blocked[k][c]: how many track cells of routed nets are too close to cell c for a net of the same kind as kinds[k]
    vector<pair<double, double>> kinds; vector<int> kindOf; vector<vector<uint16_t>> blocked, viaBlocked;
    for (auto &n : nets) {
        pair<double, double> k{n.width, n.gap}; auto it = find(kinds.begin(), kinds.end(), k); kindOf.push_back(it - kinds.begin());
        if (it == kinds.end()) kinds.push_back(k), blocked.emplace_back(2 * N, 0), viaBlocked.emplace_back(N, 0);
    }
    auto stamp = [&](const Net &o, int sign) {
        for (size_t k = 0; k < kinds.size(); k++) {
            double g = max(kinds[k].second, o.gap) > 0.4 ? 0.4 : 0.25, hw = kinds[k].first / 2; auto &b = blocked[k], &v = viaBlocked[k];
            for (auto &path : o.paths) for (size_t i = 0; i < path.size(); i++) {
                int l = path[i] / N * N, c = path[i] % N;
                disc(c, hw + o.width / 2 + g, [&](int q) { b[q + l] += sign; });
                disc(c, VIA / 2 + o.width / 2 + g, [&](int q) { v[q] += sign; });
                if (i && path[i - 1] / N * N != l) { disc(c, hw + VIA / 2 + g, [&](int q) { b[q] += sign, b[q + N] += sign; }); disc(c, VIA + g, [&](int q) { v[q] += sign; }); }
            }
        }
    };
    for (int id = 0; id < (int)nets.size(); id++) {
        Net &n = nets[id];
        double hw = n.width / 2; auto &ban = n.ban, &vb = n.viaBan; ban.assign(2 * N, 0); vb = viaBan;
        for (int c = 0; c < N; c++) { if (room[c] < hw + EDGE) ban[c] = ban[c + N] = 1; if (room[c] < VIA / 2 + EDGE) vb[c] = 1; }
        for (auto &p : pads) {
            double reach = 1.6;
            for (int u = max(0., (p.x0 - reach) / S); u < min<double>(W, (p.x1 + reach) / S + 1); u++)
                for (int v = max(0., (p.y0 - reach) / S); v < min<double>(H, (p.y1 + reach) / S + 1); v++) {
                    double d = padDist(u * S, v * S, p); int c = u * H + v;
                    if (d < VIA / 2 + 0.36) vb[c] = 1;
                    if (p.net != id && d < hw + n.gap) { ban[c] = 1; if (p.through) ban[c + N] = 1; }
                }
        }
    }
    bool polish = false; vector<float> soft(2 * N, 0);
    for (int round = 0; round < ROUNDS; round++) {
        double price = 0.5 * pow(1.15, min(round, 60)); int clashes = 0, failed = 0;
        vector<int> order(nets.size()); for (size_t i = 0; i < order.size(); i++) order[i] = i;
        shuffle(order.begin(), order.end(), rng);
        for (int id : order) {
            Net &n = nets[id];
            auto &ban = n.ban, &vb = n.viaBan; auto &near = blocked[kindOf[id]], &viaNear = viaBlocked[kindOf[id]];
            stamp(n, -1);
            // after the first round only nets that clash are rerouted
            bool dirty = round == 0 || polish || n.paths.size() + 1 < n.pads.size();
            for (auto &p : n.paths) for (size_t i = 0; i < p.size(); i++) if (near[p[i]] || (i && p[i - 1] / N != p[i] / N && viaNear[p[i] % N])) dirty = true;
            if (!dirty) { stamp(n, 1); continue; }
            n.paths.clear();
            fill(soft.begin(), soft.end(), 0);
            if (n.quiet || n.noisy) for (auto &o : nets) if (&o != &n) for (auto &path : o.paths) for (int p : path) {
                if ((n.quiet && o.noisy) || (n.noisy && o.quiet)) disc(p % N, 2.5, [&](int k) { soft[k] = soft[k + N] = 5; });
                if (n.quiet) disc(p % N, 0.4, [&](int k) { float &q = soft[k + (1 - p / N) * N]; q = max(q, 1.2f); });
            }
            auto stepCost = [&](int k) { return (near[k] ? 1 + price * (1 + history[k]) : 1 + soft[k]) * (k >= N ? 1.15 : 1); };
            vector<char> done(n.pads.size(), 0), tree(2 * N, 0); vector<int> seeds;
            auto addPad = [&](int i) { auto &p = pads[n.pads[i]]; int c = cell((p.x0 + p.x1) / 2, (p.y0 + p.y1) / 2); done[i] = 1;
                for (int l = 0; l <= p.through; l++) if (!tree[c + l * N]) tree[c + l * N] = 1, seeds.push_back(c + l * N); };
            addPad(0);
            for (size_t k = 1; k < n.pads.size(); k++) {
                vector<int> goal(2 * N, -1); int gx0 = W, gx1 = 0, gy0 = H, gy1 = 0;
                for (size_t i = 0; i < n.pads.size(); i++) if (!done[i]) { auto &p = pads[n.pads[i]]; int c = cell((p.x0 + p.x1) / 2, (p.y0 + p.y1) / 2); for (int l = 0; l <= p.through; l++) goal[c + l * N] = i; gx0 = min(gx0, c / H); gx1 = max(gx1, c / H); gy0 = min(gy0, c % H); gy1 = max(gy1, c % H); }
                auto ahead = [&](int c) { int x = c % N / H, y = c % H; double u = max({0, gx0 - x, x - gx1}), v = max({0, gy0 - y, y - gy1}); return (float)(S * 0.999 * (max(u, v) + 0.41421 * min(u, v))); };
                vector<float> dist(2 * N, 1e9); vector<char> shut(2 * N, 0); vector<int> prev(2 * N, -1); priority_queue<pair<float, int>, vector<pair<float, int>>, greater<>> q;
                for (int s : seeds) dist[s] = 0, q.push({ahead(s), s});
                int end = -1;
                while (!q.empty()) {
                    int c = q.top().second; q.pop(); if (shut[c]) continue; shut[c] = 1; float d = dist[c]; if (goal[c] >= 0) { end = c; break; }
                    int l = c / N, b = c % N, x = b / H, y = b % H, came = prev[c] >= 0 ? c - prev[c] : 0;
                    for (int u = -1; u <= 1; u++) for (int v = -1; v <= 1; v++) if ((u || v) && x + u >= 0 && x + u < W && y + v >= 0 && y + v < H) {
                        int t = c + u * H + v; if (ban[t]) continue;
                        double z = d + S * (u && v ? M_SQRT2 : 1) * stepCost(t); int turn = u * H + v;
                        if (came && abs(came) < N / 2 && turn != came) z += 0.15;
                        if (z < dist[t]) dist[t] = z, prev[t] = c, q.push({(float)z + ahead(t), t});
                    }
                    int t = b + (1 - l) * N;
                    if (!vb[b] && !ban[t]) { double z = d + VIA_COST + (viaNear[b] ? 5 * price : 0); if (z < dist[t]) dist[t] = z, prev[t] = c, q.push({(float)z + ahead(t), t}); }
                }
                if (end < 0) { failed++; if (round == ROUNDS - 1 || round == 0) { fprintf(stderr, "no path: %s\n", n.name.c_str()); } break; }
                int g = goal[end]; vector<int> path;
                for (int c = end; c >= 0; c = prev[c]) path.push_back(c);
                for (size_t i = 0; i < path.size(); i++) {
                    int c = path[i]; if (!tree[c]) tree[c] = 1, seeds.push_back(c);
                    if (near[c] || (i && path[i - 1] / N != c / N && viaNear[c % N])) clashes++, history[c] += 0.3;
                }
                n.paths.push_back(path); addPad(g);
            }
            stamp(n, 1);
        }
        if (round % 5 == 0 || (!clashes && !failed)) fprintf(stderr, "round %d: %d clashing cells, %d unreachable\n", round, clashes, failed);
        // one full pass after the first clean one shortens the detours; stop at the next clean pass
        if (!clashes && !failed) { if (polish) break; polish = true; } else polish = false;
        if (round == ROUNDS - 1) return 1;
    }
    for (auto &n : nets) {
        vector<char> joint(2 * N, 0); for (auto &p : n.paths) joint[p.front()] = joint[p.back()] = 1;
        for (auto &p : n.paths) for (size_t i = 1, from = 0; i < p.size(); i++) {
            int step = p[i] - p[i - 1];
            if (p[i] / N != p[i - 1] / N) { printf("V %s %.1f %.1f\n", n.name.c_str(), p[i] % N / H * S, p[i] % N % H * S); from = i; continue; }
            if (i + 1 == p.size() || p[i + 1] - p[i] != step || joint[p[i]]) {
                int a = p[from], b = p[i]; printf("W %s %d %g %.1f %.1f %.1f %.1f\n", n.name.c_str(), a / N, n.width, a % N / H * S, a % N % H * S, b % N / H * S, b % N % H * S); from = i; }
        }
    }
}
