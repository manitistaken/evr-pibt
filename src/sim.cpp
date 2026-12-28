// EVR-PIBT simulator: lifelong multi-agent path finding with PIBT and with EVR-PIBT.
//
//   Map            graph, distances, components left when a vertex is removed
//   blocking_count the count k of the paper: agents that must leave the part A before the top agent can pass
//   TopAgentRule   Algorithm 1: the round of the top agent (stage_go, stage_wait, stage_back)
//   pibt_top       PIBT for the top agent when no round is needed
//   lifelong       the simulation loop: priorities, top agent, PIBT for the others, checks, counters
//
// Names follow the paper: J junction, y_park parking vertex (y in the paper), W the way from the top agent to
// J and y_park, P the part of the graph behind y_park, O the other parts, k the blocking count, p the agents one round
// lets pass.
// PIBT: Okumura et al., "Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding", Artificial
// Intelligence 310, 2022 (our own implementation, no code copied).
//
// Usage:
//   sim --graph g.adj | --map rows.txt  --method pibt|evr-pibt|evr-pibt-several  --agents N --seed S --steps T
//       [--instance inst.txt] [--dist-mb MB] [--trace out.txt]
// evr-pibt-several (a round for every agent that needs one, not only the top agent) is NOT used in the paper.
// Output: one line of JSON on standard output (columns: data/README.md).
// Every step is checked: a shared vertex, a move without an edge or a swap ends the program with exit code 3.
#define _CRT_SECURE_NO_WARNINGS
#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "pyrandom.h"

static const int NONE = -1000000;     // "no count": the top agent does not separate the next vertex from the rest
static const uint16_t DINF = 65535;   // distance to an unreachable cell

// ---------------------------------------------------------------------------------------------------------------
// a set of vertices, one bit each
struct VertexSet {
    std::vector<uint64_t> w;
    VertexSet() {}
    explicit VertexSet(int n) : w((n + 63) / 64, 0) {}
    inline bool test(int i) const { return (w[i >> 6] >> (i & 63)) & 1ULL; }
    inline void set(int i) { w[i >> 6] |= (1ULL << (i & 63)); }
    inline void reset(int i) { w[i >> 6] &= ~(1ULL << (i & 63)); }
    VertexSet& operator|=(const VertexSet& o) { for (size_t i = 0; i < w.size(); i++) w[i] |= o.w[i]; return *this; }
    VertexSet& andnot(const VertexSet& o) { for (size_t i = 0; i < w.size(); i++) w[i] &= ~o.w[i]; return *this; }
    int count() const { int c = 0; for (auto x : w) c += std::popcount(x); return c; }
    bool operator==(const VertexSet& o) const { return w == o.w; }
};
// empty vertices of part, not counting b (mask: vertices of the other agents)
static int count_empty(const VertexSet& part, const VertexSet& mask, int b) {
    int c = 0;
    for (size_t i = 0; i < part.w.size(); i++) c += std::popcount(part.w[i] & ~mask.w[i]);
    if (b >= 0 && part.test(b) && !mask.test(b)) c--;
    return c;
}

// ---------------------------------------------------------------------------------------------------------------
// the graph
struct Map {
    int n = 0;
    std::vector<std::vector<int>> adj;
    std::vector<std::pair<int, int>> cells;
    std::vector<int> deg;
    std::vector<char> on_cycle;
    std::vector<double> rank;                    // fixed random numbers of the vertices (ties between rounds)
    std::vector<std::unique_ptr<std::vector<uint16_t>>> dcache;
    std::vector<std::unique_ptr<VertexSet>> ccache;     // (J, slot of y in adj[J]) -> part without J holding y
    std::vector<int> coff;                       // offset of cell J's slots in ccache (vertices may have any degree)
    // scratch for searches (stamped, so no clearing)
    mutable std::vector<int> prev, stamp;
    mutable int gen = 0;

    void finish() {
        n = (int)adj.size();
        deg.resize(n);
        for (int i = 0; i < n; i++) deg[i] = (int)adj[i].size();
        if (n >= 65535) throw std::runtime_error("map too large for 16-bit distances");
        dcache.resize(n);
        coff.assign(n + 1, 0);
        for (int i = 0; i < n; i++) coff[i + 1] = coff[i] + deg[i];
        ccache.resize((size_t)coff[n]);
        prev.assign(n, -1);
        stamp.assign(n, 0);
        bridges();
        PyRandom rr(188);
        rank.resize(n);
        for (int i = 0; i < n; i++) rank[i] = rr.random();
    }
    void bridges() {   // on_cycle = cells with an edge that is not a bridge (iterative Tarjan)
        on_cycle.assign(n, 0);
        std::vector<int> tin(n, -1), low(n, 0), par(n, -1), it(n, 0);
        int timer = 0;
        std::set<std::pair<int, int>> bridge;
        for (int s = 0; s < n; s++) {
            if (tin[s] >= 0) continue;
            std::vector<int> st{s};
            tin[s] = low[s] = timer++;
            while (!st.empty()) {
                int v = st.back();
                if (it[v] < (int)adj[v].size()) {
                    int to = adj[v][it[v]++];
                    if (to == par[v]) continue;
                    if (tin[to] >= 0) { low[v] = std::min(low[v], tin[to]); continue; }
                    par[to] = v;
                    tin[to] = low[to] = timer++;
                    st.push_back(to);
                } else {
                    st.pop_back();
                    if (par[v] >= 0) {
                        int p = par[v];
                        low[p] = std::min(low[p], low[v]);
                        if (low[v] > tin[p]) bridge.insert({std::min(p, v), std::max(p, v)});
                    }
                }
            }
        }
        for (int u = 0; u < n; u++)
            for (int v : adj[u])
                if (!bridge.count({std::min(u, v), std::max(u, v)})) on_cycle[u] = 1;
    }
    const uint16_t* dist(int g) {
        if (!dcache[g]) {
            auto d = std::make_unique<std::vector<uint16_t>>(n, DINF);
            (*d)[g] = 0;
            std::deque<int> q{g};
            while (!q.empty()) {
                int x = q.front(); q.pop_front();
                for (int y : adj[x])
                    if ((*d)[y] == DINF) { (*d)[y] = (*d)[x] + 1; q.push_back(y); }
            }
            dcache[g] = std::move(d);
            dcount++;
        }
        return dcache[g]->data();
    }
    // Free the distance tables of cells that are no goal now, once more than cap are held (memory only: a table
    // is a pure function of its goal, so moves do not change). Called only at the start of a step, when no pointer
    // into a table is held.
    size_t dcount = 0;
    void prune_dist(const std::vector<int>& goals, size_t cap) {
        if (cap == 0 || dcount <= cap) return;
        std::vector<char> keep(n, 0);
        for (int g : goals) keep[g] = 1;
        dcount = 0;
        for (int c = 0; c < n; c++) {
            if (!dcache[c]) continue;
            if (keep[c]) dcount++;
            else dcache[c].reset();
        }
    }
    int next_vertex(int b, int g) {
        const uint16_t* d = dist(g);
        int best = -1;
        for (int y : adj[b])
            if ((int)d[y] == (int)d[b] - 1 && (best < 0 || y < best)) best = y;
        return best;
    }
    std::vector<int> route(int b, int g) {
        std::vector<int> out{b};
        while (out.back() != g) out.push_back(next_vertex(out.back(), g));
        return out;
    }
    const VertexSet& comp(int J, int y) {
        int slot = -1;
        for (int i = 0; i < (int)adj[J].size(); i++) if (adj[J][i] == y) slot = i;
        if (slot < 0) throw std::runtime_error("comp: not a neighbour");
        size_t key = (size_t)coff[J] + slot;
        if (!ccache[key]) {
            auto m = std::make_unique<VertexSet>(n);
            ++gen;
            std::deque<int> q{y};
            stamp[y] = gen;
            m->set(y);
            while (!q.empty()) {
                int x = q.front(); q.pop_front();
                for (int z : adj[x])
                    if (z != J && stamp[z] != gen) { stamp[z] = gen; m->set(z); q.push_back(z); }
            }
            ccache[key] = std::move(m);
        }
        return *ccache[key];
    }
    // full_cycle: a full loop through b and its neighbour nx: [b, nx, ..., x], every cell occupied, x next to b
    std::vector<int> full_cycle(int b, int nx, const VertexSet& occ) {
        ++gen;
        stamp[nx] = gen; prev[nx] = -1;
        std::deque<int> q{nx};
        while (!q.empty()) {
            int u = q.front(); q.pop_front();
            for (int v : adj[u]) {
                if (v == b) {
                    if (u != nx) {
                        std::vector<int> path{u};
                        while (prev[path.back()] != -1) path.push_back(prev[path.back()]);
                        std::vector<int> out{b};
                        for (int i = (int)path.size() - 1; i >= 0; i--) out.push_back(path[i]);
                        return out;
                    }
                    continue;
                }
                if (stamp[v] == gen || !occ.test(v)) continue;
                stamp[v] = gen; prev[v] = u;
                q.push_back(v);
            }
        }
        return {};
    }
};

static Map map_from_adj(const std::vector<std::string>& lines) {   // first line n, then neighbours per vertex
    Map M;
    int n = std::stoi(lines.at(0));
    for (int i = 0; i < n; i++) {
        std::vector<int> a;
        std::istringstream ss(lines.at(i + 1));
        int x;
        while (ss >> x) a.push_back(x);
        M.adj.push_back(a);
        M.cells.push_back({i, 0});
    }
    M.finish();
    return M;
}

static Map map_from_rows(const std::vector<std::string>& rows) {
    Map M;
    std::map<std::pair<int, int>, int> ix;
    for (int r = 0; r < (int)rows.size(); r++)
        for (int c = 0; c < (int)rows[r].size(); c++)
            if (rows[r][c] == '.') { ix[{r, c}] = (int)M.cells.size(); M.cells.push_back({r, c}); }
    const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
    for (auto& rc : M.cells) {
        std::vector<int> a;
        for (int k = 0; k < 4; k++) {
            auto f = ix.find({rc.first + dr[k], rc.second + dc[k]});
            if (f != ix.end()) a.push_back(f->second);
        }
        M.adj.push_back(a);
    }
    M.finish();
    return M;
}

// ---------------------------------------------------------------------------------------------------------------
// push_chain: chain [source, ..., target] that moves the agent on target toward the nearest allowed empty cell, or {}
template <class Allowed, class Prefer>
static std::vector<int> push_chain(Map& M, const VertexSet& mask, int b, int target, Allowed allowed, Prefer prefer, bool has_prefer) {
    if (!mask.test(target)) return {};
    ++M.gen;
    M.stamp[target] = M.gen; M.prev[target] = -1;
    std::vector<int> best, frontier{target};
    while (!frontier.empty()) {
        std::vector<int> found, nxt;
        for (int x : frontier)
            for (int y : M.adj[x]) {
                if (M.stamp[y] == M.gen || y == b) continue;
                M.stamp[y] = M.gen; M.prev[y] = x;
                if (mask.test(y)) nxt.push_back(y);
                else if (allowed(y)) found.push_back(y);
            }
        if (!found.empty()) {
            if (has_prefer) {
                std::vector<int> pf;
                for (int c : found) if (prefer(c)) pf.push_back(c);
                if (!pf.empty()) { best = pf; break; }
                if (best.empty()) best = found;
                frontier = nxt;
                continue;
            }
            best = found;
            break;
        }
        frontier = nxt;
    }
    if (best.empty()) return {};
    int src = *std::min_element(best.begin(), best.end());
    std::vector<int> chain{src};
    while (M.prev[chain.back()] != -1) chain.push_back(M.prev[chain.back()]);
    return chain;
}
template <class Allowed>
static std::vector<int> push_chain(Map& M, const VertexSet& mask, int b, int target, Allowed allowed) {
    return push_chain(M, mask, b, target, allowed, [](int) { return false; }, false);
}

// k of the paper for the agent on b with next vertex nxt, or NONE when b does not cut nxt from the rest
static int blocking_count(Map& M, int b, const VertexSet& mask, int goal, int nxt) {
    const VertexSet& A = M.comp(b, nxt);
    for (int y : M.adj[b]) if (y != nxt && A.test(y)) return NONE;
    std::vector<int> R;
    auto r = M.route(nxt, goal);
    for (int c : r) {
        R.push_back(c);
        if (M.deg[c] >= 3 || M.on_cycle[c]) break;
    }
    int free_off = 0;
    for (size_t i = 0; i < A.w.size(); i++) free_off += std::popcount(A.w[i] & ~mask.w[i]);
    int on_route = 0;
    for (int c : R) {
        if (mask.test(c)) on_route++;
        else if (A.test(c)) free_off--;
    }
    return std::max(0, on_route - free_off);
}
// p of the paper for junction J and parking vertex y_park; needO: empty vertices O must hold before the top agent parks
struct Passing { int p, needO; VertexSet O_set; };
static Passing count_passing(Map& M, int b, const VertexSet& mask, int k, int J, const std::vector<int>& way,
                     const std::vector<int>& cands, int y_park) {
    const VertexSet& Pm = M.comp(J, y_park);
    if (Pm.test(b)) return {0, 0, VertexSet(M.n)};
    VertexSet O_set(M.n);
    for (int y : cands) if (!Pm.test(y)) O_set |= M.comp(J, y);
    O_set.andnot(Pm);
    int A = 0;
    for (size_t i = 1; i < way.size(); i++) if (mask.test(way[i])) A++;
    int EP = count_empty(Pm, mask, b), EO = count_empty(O_set, mask, b);
    int inP = 0;
    for (int y : cands) if (Pm.test(y)) inP++;
    if (inP >= 2) return {std::max(0, std::min(k, EP + EO - A)), 0, O_set};
    if (J == b) return {EP >= 1 ? std::max(0, std::min(k, EO)) : 0, 0, O_set};
    int p = std::max(0, std::min({k, O_set.count(), EP + EO - 1 - A}));
    return {p, p, O_set};
}
// move that brings an empty vertex of O next to J (Algorithm 1: Route from O to P)
static std::vector<int> empty_vertex_into_O(Map& M, const VertexSet& mask, int b, int J, const VertexSet& O_set) {
    ++M.gen;
    M.stamp[J] = M.gen; M.prev[J] = -1;
    std::deque<int> q{J};
    while (!q.empty()) {
        int x = q.front(); q.pop_front();
        for (int y : M.adj[x]) {
            if (M.stamp[y] == M.gen || y == b || !O_set.test(y)) continue;
            M.stamp[y] = M.gen; M.prev[y] = x;
            if (mask.test(y)) return {x, y};
            q.push_back(y);
        }
    }
    return {};
}
// calls f(J, way from b to J) for the junctions outside A, nearest first, until f returns true
template <class F>
static void junction_candidates(Map& M, int b, int nxt, F f) {
    if (M.deg[b] >= 3) if (f(b, std::vector<int>{b})) return;
    // separate scratch: f may run searches that use M.prev / M.stamp
    std::vector<int> prv(M.n, -2);
    prv[b] = -1;
    std::deque<int> q{b};
    while (!q.empty()) {
        int x = q.front(); q.pop_front();
        for (int y : M.adj[x]) {
            if (prv[y] != -2 || (x == b && y == nxt)) continue;
            prv[y] = x;
            if (M.deg[y] >= 3) {
                std::vector<int> path{y};
                while (prv[path.back()] != -1) path.push_back(prv[path.back()]);
                std::reverse(path.begin(), path.end());
                if (f(y, path)) return;
            }
            q.push_back(y);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// actions
enum Kind { K_NONE, K_STEP, K_CHAIN, K_CYCLE, K_PIBT, K_WAIT };
struct Action {
    Kind kind = K_NONE;
    std::vector<int> pl;                         // payload (step, chain, cycle)
    std::vector<std::pair<int, int>> mv;         // pibt moves
    std::string reason;
};
static std::vector<std::pair<int, int>> moves_of(const Action& a) {
    std::vector<std::pair<int, int>> out;
    if (a.kind == K_STEP) out.push_back({a.pl[1], a.pl[0]});
    else if (a.kind == K_CHAIN) for (size_t i = 1; i < a.pl.size(); i++) out.push_back({a.pl[i], a.pl[i - 1]});
    else if (a.kind == K_CYCLE) { size_t L = a.pl.size(); for (size_t i = 0; i < L; i++) out.push_back({a.pl[i], a.pl[(i + 1) % L]}); }
    else if (a.kind == K_PIBT) out = a.mv;
    return out;
}

// ---------------------------------------------------------------------------------------------------------------
// Algorithm 1: the round of a top agent
typedef std::map<std::string, long long> Counts;
enum Stage { GO, WAIT, BACK };
struct Plan {
    int J, y_park;               // junction and parking vertex
    int b0;                  // vertex where the round started
    int needO;               // empty vertices needed in O before the top agent parks
    int k0, p;               // k at the start; agents this round lets pass
    std::vector<int> W;      // way without b0: ..., J, y_park
    std::vector<int> way_b_to_J;   // way without y_park: b0, ..., J
    VertexSet W_set, P_set, O_only, O_set, land;   // W, P, O without P, O, vertices the passing agents may move to
    Stage stage = GO;
    bool loop = false;       // P contains two neighbours of J (J lies on a cycle)
    int passed_so_far = 0;          // agents that passed in this round
};
struct TopAgentRule {
    Map* M;
    std::unique_ptr<Plan> plan;
    Counts own;
    Counts* counts;                    // own, or one shared by the lower agents
    explicit TopAgentRule(Map* m) : M(m), counts(&own) {}
    void reset() { plan.reset(); own.clear(); counts = &own; }
    void fail(const std::string& what) { (*counts)["CHECK FAILED: " + what] += 1; }
    void count_event(const std::string& k) { (*counts)[k] += 1; }
    long long get(const std::string& k) const { auto f = counts->find(k); return f == counts->end() ? 0 : f->second; }

    // the action of the agent on b; mask holds the vertices of the other agents
    bool decide(int b, const VertexSet& mask, int goal, Action& out) {
        for (int i = 0; i < 8; i++) {
            bool got = plan ? in_round(b, mask, goal, out) : no_round(b, mask, goal, out);
            if (got) return true;
        }
        fail("no action after stage changes");
        out = Action(); out.kind = K_WAIT; out.reason = "stage loop";
        return true;
    }
    bool no_round(int b, const VertexSet& mask, int goal, Action& out) {
        VertexSet occ = mask; occ.set(b);
        int nxt = M->next_vertex(b, goal);
        if (!occ.test(nxt)) { out = Action(); out.kind = K_STEP; out.pl = {nxt, b}; return true; }
        int k = blocking_count(*M, b, mask, goal, nxt);
        bool kt = (k != NONE && k != 0);
        if (kt) {
            auto P = choose(b, mask, nxt, k);
            if (P) { plan = std::move(P); count_event("round started"); return false; }
            count_event("no junction with p >= 1: push first");
        }
        auto r = push_chain(*M, mask, b, nxt, [](int) { return true; });
        if (!r.empty()) { count_event("push"); out = Action(); out.kind = K_CHAIN; out.pl = r; out.pl.push_back(b); return true; }
        auto cyc = M->full_cycle(b, nxt, occ);
        if (!cyc.empty()) { count_event("rotation"); out = Action(); out.kind = K_CYCLE; out.pl = cyc; return true; }
        fail(std::string("no push, rotation or round") + (kt ? " (swap demanded)" : ""));
        out = Action(); out.kind = K_WAIT; out.reason = "no move";
        return true;
    }
    std::unique_ptr<Plan> make_plan(int b, int k, int J, const std::vector<int>& way, const std::vector<int>& cands,
                                    int by, int best_need, const VertexSet& best_O, int best_p) {
        auto P = std::make_unique<Plan>();
        int y_park = by;
        VertexSet esc(M->n);
        for (int y : cands) if (y != y_park) esc |= M->comp(J, y);
        P->J = J; P->y_park = y_park;
        P->W.assign(way.begin() + 1, way.end()); P->W.push_back(y_park);
        P->W_set = VertexSet(M->n); for (int c : P->W) P->W_set.set(c);
        P->P_set = M->comp(J, y_park);
        P->O_only = esc; P->O_only.andnot(P->P_set);
        P->stage = GO; P->b0 = b;
        P->needO = best_need; P->O_set = best_O;
        P->k0 = k; P->p = best_p;
        P->way_b_to_J.push_back(b); for (size_t j = 1; j < way.size(); j++) P->way_b_to_J.push_back(way[j]);
        int inP = 0; for (int y : cands) if (M->comp(J, y_park).test(y)) inP++;
        P->loop = inP >= 2;
        P->land = P->O_only; if (P->loop) P->land |= P->P_set;
        P->land.reset(y_park);
        return P;
    }
    // among the nearest junctions with p >= 1: the largest p, ties by the fixed random numbers of J, then of y_park
    std::unique_ptr<Plan> choose(int b, const VertexSet& mask, int nxt, int k) {
        bool have = false;
        int d0 = -1, best_i = -1, best_J = -1, by = -1, best_p = 0, best_need = 0;
        double best_tie_J = 0, best_tie_y = 0;
        std::vector<int> best_way, best_cands;
        VertexSet best_O;
        int i = -1;
        junction_candidates(*M, b, nxt, [&](int J, const std::vector<int>& way) {
            i++;
            if (d0 >= 0 && (int)way.size() > d0) return true;      // stop: candidates come by way length
            int back = (J == b) ? nxt : way[way.size() - 2];
            std::vector<int> cands;
            for (int y : M->adj[J]) if (y != back && !M->comp(J, y).test(b)) cands.push_back(y);
            for (int y : cands) {
                Passing c = count_passing(*M, b, mask, k, J, way, cands, y);
                if (c.p < 1) continue;
                double rJ = M->rank[J], ry = M->rank[y];
                bool better = !have || c.p > best_p || (c.p == best_p && (rJ < best_tie_J || (rJ == best_tie_J && ry < best_tie_y)));
                if (better) {
                    have = true; best_i = i; best_J = J; by = y; best_p = c.p; best_need = c.needO; best_O = c.O_set; best_tie_J = rJ; best_tie_y = ry;
                    best_way = way; best_cands = cands;
                }
                d0 = (int)way.size();
            }
            return false;
        });
        if (!have) return nullptr;
        count_event("round at junction #" + std::to_string(best_i));
        return make_plan(b, k, best_J, best_way, best_cands, by, best_need, best_O, best_p);
    }
    bool in_round(int b, const VertexSet& mask, int goal, Action& out) {
        if (plan->stage == GO) return stage_go(b, mask, goal, out);
        if (plan->stage == WAIT) return stage_wait(b, mask, goal, out);
        return stage_back(b, mask, goal, out);
    }
    static int index_of(const std::vector<int>& v, int x) {
        for (int i = 0; i < (int)v.size(); i++) if (v[i] == x) return i;
        return -1;
    }
    // stage GO: the top agent walks to J and parks on y_park; agents in its way are pushed aside
    bool stage_go(int b, const VertexSet& mask, int goal, Action& out) {
        Plan& P = *plan;
        int J = P.J, y_park = P.y_park;
        const std::vector<int>& W = P.W;
        if (b == y_park) { P.stage = WAIT; return false; }
        VertexSet occ = mask; occ.set(b);
        int wi = index_of(W, b);
        int i = wi >= 0 ? wi + 1 : 0;
        std::vector<int> rest(W.begin() + i, W.end());
        const VertexSet& O_set = P.O_set;
        int needO = P.needO;
        int shortf = needO ? std::max(0, needO - count_empty(O_set, mask, b)) : 0;
        const VertexSet& W_set = P.W_set; const VertexSet& esc = P.O_only; const VertexSet& pp = P.P_set;
        bool reserve_ok = count_empty(O_set, mask, b) > needO;
        VertexSet deep = pp; deep.reset(y_park);
        bool deeper = count_empty(deep, mask, b) > 0;
        auto ok_cell = [&](int c) { return c != y_park && (!O_set.test(c) || reserve_ok); };
        bool have_main = false;
        Action main;
        bool any_rest = false;
        for (int c : rest) if (mask.test(c)) { any_rest = true; break; }
        if (!any_rest) {
            if (rest[0] == J && shortf > 0) {
                have_main = false;
            } else {   // the agents behind the top agent follow it
                const std::vector<int>& way_b_to_J = P.way_b_to_J;
                int b0 = way_b_to_J[0];
                std::vector<int> behind;
                int ci = index_of(way_b_to_J, b);
                if (ci >= 0) for (int j = ci - 1; j >= 0; j--) behind.push_back(way_b_to_J[j]);
                std::vector<int> line;
                for (int c : behind) { if (mask.test(c)) line.push_back(c); else break; }
                std::vector<int> chain{rest[0], b};
                chain.insert(chain.end(), line.begin(), line.end());
                if (line.size() == behind.size() && b0 != goal) {
                    int n0 = M->next_vertex(b0, goal);
                    if (mask.test(n0)) {
                        int kn = blocking_count(*M, b0, mask, goal, n0);
                        if (kn == NONE) kn = 0;
                        if (P.k0 - kn < P.p) { chain.push_back(n0); count_event("train moves during the walk out"); }
                    }
                }
                have_main = true;
                if (chain.size() > 2) { main.kind = K_CHAIN; main.pl = chain; }
                else { main.kind = K_STEP; main.pl = {rest[0], b}; }
            }
        } else {
            std::vector<int> r;
            if (mask.test(y_park) && index_of(rest, y_park) >= 0) {
                r = push_chain(*M, mask, b, y_park, [&](int c) { return !W_set.test(c) && ok_cell(c); }, [&](int c) { return deep.test(c); }, true);
                if (r.empty()) r = push_chain(*M, mask, b, y_park, [&](int c) { return c == J; });
            }
            if (r.empty()) {
                int target = -1;
                for (int c : rest) if (mask.test(c)) { target = c; break; }
                int ti = index_of(W, target);
                std::unordered_map<int, int> Wi;
                for (int j = 0; j < (int)W.size(); j++) Wi[W[j]] = j;
                if (deeper) r = push_chain(*M, mask, b, target, [&](int c) { return deep.test(c); });
                if (r.empty() && deeper)
                    r = push_chain(*M, mask, b, target, [&](int c) { return c == y_park; });
                if (r.empty())
                    r = push_chain(*M, mask, b, target, [&](int c) { return ok_cell(c) && (!W_set.test(c) || Wi[c] > ti); },
                               [&](int c) { return esc.test(c) && !W_set.test(c); }, true);
            }
            if (r.empty() && mask.test(rest[0])) {
                auto cyc = M->full_cycle(b, rest[0], occ);
                if (!cyc.empty()) { count_event("park by rotation"); out = Action(); out.kind = K_CYCLE; out.pl = cyc; return true; }
            }
            if (r.empty()) { fail("go: cannot clear the way of the top agent"); out = Action(); out.kind = K_WAIT; out.reason = "go blocked"; return true; }
            have_main = true; main.kind = K_CHAIN; main.pl = r;
        }
        std::vector<int> route;
        if (shortf > 0 && index_of(rest, J) >= 0 && deeper && !mask.test(J)) route = empty_vertex_into_O(*M, mask, b, J, O_set);
        if (!have_main && route.empty()) {
            if (shortf > 0 && !deeper) fail("go: room for the train cannot be routed");
            out = Action(); out.kind = K_WAIT; out.reason = "waiting for the room";
            return true;
        }
        if (route.empty()) { out = main; return true; }
        if (!have_main) { count_event("route an empty cell into O"); out = Action(); out.kind = K_CHAIN; out.pl = route; return true; }
        auto mm = moves_of(main);
        for (auto& m : mm)
            if (m.first == route[0] || m.second == route[0] || m.first == route[1] || m.second == route[1]) { out = main; return true; }
        count_event("route an empty cell into O (alongside the walk)");
        out = Action(); out.kind = K_PIBT; out.mv = mm; out.mv.push_back({route[1], route[0]});
        return true;
    }

    // stage WAIT: the top agent stands on y_park while agents of A pass over J
    bool stage_wait(int b, const VertexSet& mask, int goal, Action& out) {
        Plan& P = *plan;
        const std::vector<int>& way_b_to_J = P.way_b_to_J;
        int J = P.J, b0 = way_b_to_J[0];
        int kn = (b0 != goal) ? blocking_count(*M, b0, mask, goal, M->next_vertex(b0, goal)) : 0;
        int passed = std::min(P.passed_so_far, P.k0 - (kn == NONE ? 0 : kn));
        std::vector<int> occupied_at;
        for (int i = 0; i < (int)way_b_to_J.size(); i++) if (mask.test(way_b_to_J[i])) occupied_at.push_back(i);
        if (occupied_at.empty()) {
            if (passed >= P.p || kn == 0) { P.stage = BACK; return false; }
            if (pull_next(mask, goal, out)) return true;
            fail("wait: no train agent can be pulled although fewer than p passed");
            P.stage = BACK;
            return false;
        }
        int f = *std::max_element(occupied_at.begin(), occupied_at.end());
        std::vector<int> line{way_b_to_J[f]};
        for (int j = f - 1; j >= 0; j--) { if (mask.test(way_b_to_J[j])) line.push_back(way_b_to_J[j]); else break; }
        if (way_b_to_J[f] == J) {
            const VertexSet& land = P.land;
            auto r = push_chain(*M, mask, b, J, [&](int c) { return land.test(c); });
            if (!r.empty()) {
                count_event("train agent passes");
                P.passed_so_far += 1;
                out = Action(); out.kind = K_CHAIN; out.pl = r;
                out.pl.insert(out.pl.end(), line.begin() + 1, line.end());
                return true;
            }
            if (P.loop) {
                VertexSet occ = mask; occ.set(b);
                auto cyc = M->full_cycle(b, J, occ);
                if (!cyc.empty()) { count_event("pass by rotation"); P.passed_so_far += 1; P.stage = BACK; out = Action(); out.kind = K_CYCLE; out.pl = cyc; return true; }
            }
            fail("wait: no room for the train agent on J");
            out = Action(); out.kind = K_WAIT; out.reason = "no room";
            return true;
        }
        out = Action(); out.kind = K_CHAIN; out.pl = {way_b_to_J[f + 1]};
        out.pl.insert(out.pl.end(), line.begin(), line.end());
        return true;
    }
    // W is empty and fewer than p agents passed: draw the next agent of A forward
    bool pull_next(const VertexSet& mask, int goal, Action& out) {
        int b0 = plan->way_b_to_J[0];
        int n0 = M->next_vertex(b0, goal);
        if (mask.test(n0)) { count_event("train agent pulled"); out = Action(); out.kind = K_CHAIN; out.pl = {b0, n0}; return true; }
        ++M->gen;
        M->stamp[n0] = M->gen;
        std::deque<int> q{n0};
        while (!q.empty()) {
            int x = q.front(); q.pop_front();
            for (int y : M->adj[x]) {
                if (y == b0 || M->stamp[y] == M->gen) continue;
                M->stamp[y] = M->gen;
                if (mask.test(y)) { count_event("train agent drawn forward"); out = Action(); out.kind = K_CHAIN; out.pl = {x, y}; return true; }
                q.push_back(y);
            }
        }
        return false;
    }
    // stage BACK: the top agent returns to b0
    bool stage_back(int b, const VertexSet& mask, int goal, Action& out) {
        Plan& P = *plan;
        std::vector<int> path(P.W.rbegin(), P.W.rend());
        path.push_back(P.way_b_to_J[0]);
        if (b == path.back()) {
            int b0 = b;
            int kn = (b0 != goal) ? blocking_count(*M, b0, mask, goal, M->next_vertex(b0, goal)) : 0;
            if (kn != NONE && kn > P.k0 - 1) fail("round ended with k not lower");
            count_event("round done");
            plan.reset();
            return false;
        }
        int pi = index_of(path, b);
        if (pi < 0) { fail("back: the top agent is off its path"); plan.reset(); return false; }
        int nx = path[pi + 1];
        if (mask.test(nx)) {
            auto r = push_chain(*M, mask, b, nx, [](int) { return true; });
            if (!r.empty()) {
                count_event("back: the top agent pushes an agent on its way back");
                out = Action(); out.kind = K_CHAIN; out.pl = r; out.pl.push_back(b);
                return true;
            }
            fail("back: path blocked");
            out = Action(); out.kind = K_WAIT; out.reason = "back blocked";
            return true;
        }
        out = Action(); out.kind = K_STEP; out.pl = {nx, b};
        return true;
    }
};

// ---------------------------------------------------------------------------------------------------------------
// PIBT pieces
// candidate cells sorted by (distance, random draw), draws taken in list order: [cur] + adj[cur]
static std::vector<int> pibt_cands(const Map& M, int cur, const uint16_t* f, PyRandom& rng) {
    std::vector<std::pair<std::pair<int, double>, int>> keyed;
    keyed.push_back({{f[cur], rng.random()}, cur});
    for (int c : M.adj[cur]) keyed.push_back({{f[c], rng.random()}, c});
    std::stable_sort(keyed.begin(), keyed.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<int> out;
    for (auto& k : keyed) out.push_back(k.second);
    return out;
}

// pibt_top: PIBT for the top agent alone (nothing reserved); returns moves {cell: cell}
static std::vector<std::pair<int, int>> pibt_top(Map& M, const std::vector<int>& pos, const std::vector<int>& occ,
                                                 const std::vector<const uint16_t*>& dist, int a, PyRandom& rng) {
    std::unordered_map<int, int> nxt;           // cell -> agent
    std::vector<std::pair<int, int>> assigned;  // agent -> cell, insertion order
    std::unordered_map<int, int> aidx;
    auto aget = [&](int x) { auto f = aidx.find(x); return f == aidx.end() ? -1 : assigned[f->second].second; };
    auto aset = [&](int x, int c) {
        auto f = aidx.find(x);
        if (f == aidx.end()) { aidx[x] = (int)assigned.size(); assigned.push_back({x, c}); }
        else assigned[f->second].second = c;
    };
    std::function<bool(int, int)> go = [&](int x, int pusher) -> bool {
        int cur = pos[x];
        const uint16_t* f = dist[x];
        auto cands = pibt_cands(M, cur, f, rng);
        for (int c : cands) {
            if (nxt.count(c)) continue;
            int o = occ[c];
            if (o >= 0 && o != x && aget(o) == cur) continue;
            if (pusher >= 0 && c == pos[pusher]) continue;
            nxt[c] = x;
            aset(x, c);
            if (o >= 0 && o != x && aget(o) == -1) {
                if (!go(o, x)) { aset(x, -1); continue; }
            }
            return true;
        }
        nxt[cur] = x;
        aset(x, cur);
        return false;
    };
    go(a, -1);
    std::vector<std::pair<int, int>> out;
    for (auto& xc : assigned)
        if (xc.second != -1) out.push_back({pos[xc.first], xc.second});
    return out;
}

// ---------------------------------------------------------------------------------------------------------------
// the simulation
struct Opts {
    bool rule = true;             // false: plain PIBT
    bool multi = false;           // several rounds at once (not used in the paper)
    size_t dist_cap = 0;          // distance tables held at most (0 = no cap)
    int agents = 0, seed = 0, steps = 0;
    bool has_inst = false;         // given starts and goal lists
    std::vector<int> inst_starts;
    std::vector<std::vector<int>> inst_goals;
    std::string trace;
};

static void add_counts(Counts& to, const Counts& from) { for (auto& kv : from) to[kv.first] += kv.second; }
static void json_counts(std::ostringstream& o, const Counts& c) {
    o << "{";
    bool first = true;
    for (auto& kv : c) {
        if (!first) o << ", ";
        first = false;
        o << "\"";
        for (char ch : kv.first) { if (ch == '"' || ch == '\\') o << '\\'; o << ch; }
        o << "\": " << kv.second;
    }
    o << "}";
}

static uint64_t hash_pos(const std::vector<int>& pos) {
    uint64_t h = 1469598103934665603ULL;
    for (int x : pos) { h ^= (uint64_t)(uint32_t)x; h *= 1099511628211ULL; }
    return h;
}

static long peak_kb() {                 // peak resident memory of this process (Linux), in kB
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line))
        if (line.rfind("VmHWM:", 0) == 0) return std::stol(line.substr(6));
    return -1;
}

static std::string lifelong(Map& M, const Opts& O) {
    const auto t_start = std::chrono::steady_clock::now();
    const int n = O.agents, steps = O.steps;
    const bool rule = O.rule;
    PyRandom rng((uint64_t)O.seed), goal_rng((uint64_t)(10000 + O.seed));
    std::vector<double> tie(n);
    for (int a = 0; a < n; a++) tie[a] = rng.random();
    std::vector<int> comp_id(M.n, 0);
    int cid = 0;
    for (int s = 0; s < M.n; s++) {
        if (comp_id[s]) continue;
        comp_id[s] = ++cid;
        std::deque<int> q{s};
        while (!q.empty()) {
            int x = q.front(); q.pop_front();
            for (int y : M.adj[x]) if (!comp_id[y]) { comp_id[y] = cid; q.push_back(y); }
        }
    }
    std::vector<int> pos = rng.sample_range(M.n, n);
    if (O.has_inst) pos = O.inst_starts;
    else {                                                                 // largest region only
        std::vector<int> csize(cid + 1, 0);
        for (int c = 0; c < M.n; c++) csize[comp_id[c]]++;
        int big = (int)(std::max_element(csize.begin(), csize.end()) - csize.begin());
        if (csize[big] < M.n) {
            std::vector<int> cells_big;
            for (int c = 0; c < M.n; c++) if (comp_id[c] == big) cells_big.push_back(c);
            if ((int)cells_big.size() < n) throw std::runtime_error("more agents than cells in the largest region");
            auto ix = rng.sample_range((int)cells_big.size(), n);
            for (int a = 0; a < n; a++) pos[a] = cells_big[ix[a]];
        }
    }
    std::vector<size_t> gnext(n, 0);
    long long list_restarts = 0;
    auto new_goal = [&](int a) {
        if (O.has_inst) {                                                  // the agent's next listed goal
            const auto& L = O.inst_goals[a];
            if (gnext[a] >= L.size()) { gnext[a] = 0; list_restarts++; }
            return L[gnext[a]++];
        }
        while (true) {
            int c = goal_rng.randrange(M.n);
            if (c != pos[a] && comp_id[c] == comp_id[pos[a]]) return c;
        }
    };
    std::vector<int> goal(n);
    for (int a = 0; a < n; a++) goal[a] = new_goal(a);
    std::vector<long long> age(n, 0), since(n, 0);
    std::vector<long long> agoals(n, 0), await_(n, 0);                     // per agent
    // measurements (no move changes)
    std::vector<long long> last_move(n, 0), standing_w(steps / 250 + 1, 0), starved_w(steps / 250 + 1, 0);
    std::map<long long, long long> turn_hist, trip_hist;
    std::vector<std::vector<long long>> long_turns;
    long long turn_d0 = 0;
    std::vector<int> occ(M.n, -1);
    for (int a = 0; a < n; a++) occ[pos[a]] = a;
    TopAgentRule top_rule(&M);
    // rounds of lower agents (evr-pibt-several only)
    std::map<int, std::unique_ptr<TopAgentRule>> lower_rules;      // iteration order does not affect moves
    std::map<int, std::set<int>> lcap;
    std::map<int, std::pair<long long, const Plan*>> lrid;
    Counts lower_use, lower_counts, use_total, probe;
    int top = -1;
    long long top_since = 0, arrivals = 0, max_wait = 0, turn_repeat = 0;
    std::vector<long long> turns;
    std::vector<long long> windows(steps / 250 + 1, 0);
    std::unordered_set<uint64_t> memory;
    bool turn_has_repeat = false;
    // state of the check on k
    bool seal_set = false;
    int s_top = 0, s_pos = 0, s_k = NONE, s_hop = -1, s_goal = 0;
    FILE* tr = O.trace.empty() ? nullptr : std::fopen(O.trace.c_str(), "w");
    auto trace_line = [&]() {
        if (!tr) return;
        std::fprintf(tr, "%d", top);
        for (int a = 0; a < n; a++) std::fprintf(tr, " %d", pos[a]);
        for (int a = 0; a < n; a++) std::fprintf(tr, " %d", goal[a]);
        std::fprintf(tr, "\n");
    };
    std::vector<int> claimed_by(M.n, -1);          // vertex -> agent claiming it for the next step, -1 = none
    std::vector<int> touched;
    std::vector<char> reserved(M.n, 0);
    std::vector<int> res_list;
    std::vector<int> lower_owner(M.n, -1);
    std::vector<int> lo_list;
    std::vector<int> assigned(n, -1);
    std::vector<int> mover_of(n, -2);        // -2 = none (PIBT); otherwise the agent whose action moved the agent
    std::vector<int> order(n);
    std::vector<int> yielders;
    std::vector<const uint16_t*> dist(n);
    auto claim = [&](int c, int a) { if (claimed_by[c] == -1) touched.push_back(c); claimed_by[c] = a; };
    auto reserve = [&](int c) { if (!reserved[c]) { reserved[c] = 1; res_list.push_back(c); } };
    auto corridor = [&](const Plan& P) {
        std::vector<int> c = P.W; c.push_back(P.J); c.push_back(P.y_park); c.push_back(P.b0);
        return c;
    };

    for (int t = 0; t < steps; t++) {
        M.prune_dist(goal, O.dist_cap);
        for (int a = 0; a < n; a++) dist[a] = M.dist(goal[a]);
        for (int a = 0; a < n; a++) order[a] = a;
        std::stable_sort(order.begin(), order.end(), [&](int x, int y) {
            if (age[x] != age[y]) return -age[x] < -age[y];
            return -tie[x] < -tie[y];
        });
        for (int c : touched) claimed_by[c] = -1;
        touched.clear();
        std::fill(assigned.begin(), assigned.end(), -1);
        for (int c : res_list) reserved[c] = 0;
        res_list.clear();
        for (int c : lo_list) lower_owner[c] = -1;
        lo_list.clear();
        std::fill(mover_of.begin(), mover_of.end(), -2);
        Action act;
        if (rule && top < 0) {
            top = order[0];
            top_since = t;
            turn_d0 = dist[top][pos[top]];
            std::unique_ptr<Plan> carried;
            if (lower_rules.count(top)) {
                if (lcap.count(top)) lower_counts["promoted mid-round (carried over)"] += 1;
                if (lower_rules[top]->plan) carried = std::move(lower_rules[top]->plan);
                lower_rules.erase(top);
            }
            lcap.erase(top);
            add_counts(use_total, top_rule.own);
            top_rule.reset();
            if (carried) { top_rule.plan = std::move(carried); top_rule.count_event("round carried over from a lower round"); }
            memory.clear();
            turn_has_repeat = false;
        }
        trace_line();
        VertexSet mask(M.n);
        if (rule) {
            uint64_t arr = hash_pos(pos);
            if (memory.count(arr) && !turn_has_repeat) { turn_has_repeat = true; turn_repeat++; }
            memory.insert(arr);
            for (int a = 0; a < n; a++) if (a != top) mask.set(pos[a]);
            // check: k of the top agent does not change outside a round
            int bb = pos[top], gg = goal[top];
            int k_now = (bb != gg) ? blocking_count(M, bb, mask, gg, M.next_vertex(bb, gg)) : NONE;
            if (seal_set && s_top == top && s_goal == gg && k_now != NONE && s_k != NONE) {
                bool moved_ok = bb == s_pos || (bb == s_hop && M.deg[bb] == 2 && !M.on_cycle[bb]);
                if (moved_ok) {
                    probe["checks of k outside a round"] += 1;
                    if (k_now != s_k) probe["CHECK FAILED: k changed with no round"] += 1;
                }
            }
            act = Action();
            if (!top_rule.plan && pos[top] != goal[top]) {
                int nx = M.next_vertex(pos[top], goal[top]);
                int kq = blocking_count(M, pos[top], mask, goal[top], nx);
                bool kqt = (kq != NONE && kq != 0);
                if (!(mask.test(nx) && kqt)) {
                    auto mv = pibt_top(M, pos, occ, dist, top, rng);
                    for (auto& m : mv)
                        if (m.first == pos[top]) {
                            if (dist[top][m.second] < dist[top][pos[top]]) { act.kind = K_PIBT; act.mv = mv; }
                            break;
                        }
                }
            }
            if (act.kind == K_NONE) top_rule.decide(pos[top], mask, goal[top], act);
            if (!top_rule.plan && (act.kind == K_STEP || act.kind == K_CHAIN || act.kind == K_WAIT)) {
                seal_set = true; s_top = top; s_pos = pos[top]; s_k = k_now;
                s_hop = (pos[top] != goal[top]) ? M.next_vertex(pos[top], goal[top]) : -1; s_goal = goal[top];
            } else seal_set = false;
            for (auto& m : moves_of(act)) {
                int a = occ[m.first];
                assigned[a] = m.second;
                claim(m.second, a);
                mover_of[a] = top;
            }
            if (assigned[top] == -1) { assigned[top] = pos[top]; claim(pos[top], top); }
            if (top_rule.plan) {                          // guard: the agent on J moves only by the top agent
                int oJ = occ[top_rule.plan->J];
                if (oJ >= 0 && oJ != top && assigned[oJ] == -1) { assigned[oJ] = top_rule.plan->J; claim(top_rule.plan->J, oJ); }
            }
            // guard: during a round no other agent enters the way of the top agent
            if (top_rule.plan) for (int c : corridor(*top_rule.plan)) reserve(c);
        }
        if (O.multi && rule) {
            VertexSet mask_all(M.n);
            for (int a = 0; a < n; a++) mask_all.set(pos[a]);
            long long acting = 0;
            yielders.clear();
            for (int a : order) {
                if (a == top) continue;
                int b = pos[a];
                auto it = lower_rules.find(a);
                TopAgentRule* c = (it != lower_rules.end()) ? it->second.get() : nullptr;
                std::unique_ptr<TopAgentRule> fresh;
                if (c && c->plan) {
                    if (assigned[a] != -1) {
                        lower_counts["round dropped: agent held by a higher agent"] += 1;
                        lower_rules.erase(a); lcap.erase(a);
                        continue;
                    }
                } else {
                    if (assigned[a] != -1 || b == goal[a]) continue;
                    const uint16_t* da = dist[a];
                    int nx = -1;
                    for (int y : M.adj[b]) if ((int)da[y] == (int)da[b] - 1 && (nx < 0 || y < nx)) nx = y;
                    if (occ[nx] < 0) continue;
                    VertexSet m2 = mask_all; m2.reset(b);
                    int kq = blocking_count(M, b, m2, goal[a], nx);
                    if (kq == NONE || kq == 0) continue;
                    lower_counts["swap demanded"] += 1;
                    fresh = std::make_unique<TopAgentRule>(&M);
                    fresh->counts = &lower_use;
                    c = fresh.get();
                }
                bool had = (bool)c->plan;
                VertexSet m2 = mask_all; m2.reset(b);
                Action la;
                c->decide(b, m2, goal[a], la);
                auto mv = moves_of(la);
                std::string why;
                if (la.kind == K_WAIT) why = "waits";
                else if (!had && c->plan) {
                    for (int x : corridor(*c->plan)) if (claimed_by[x] != -1 || reserved[x]) { why = "corridor meets a higher footprint"; break; }
                }
                if (why.empty())
                    for (auto& m : mv)
                        if (assigned[occ[m.first]] != -1 || claimed_by[m.second] != -1 || reserved[m.second]) {
                            why = "action meets a higher footprint"; break;
                        }
                if (!why.empty()) {
                    lower_counts["vetoed: " + why] += 1;
                    if (had || c->plan) lower_counts["round dropped: vetoed"] += 1;
                    lower_rules.erase(a); lcap.erase(a);
                    if (assigned[a] == -1) { yielders.push_back(a); lower_counts["yields (planned last, pushable)"] += 1; }
                    continue;
                }
                acting++;
                {
                    // a new round of this agent starts a new set of moved agents
                    long long rid_started = lower_use["round started"];
                    const Plan* rid_plan = c->plan.get();
                    auto& rid = lrid[a];
                    if (!rid_plan || rid.first != rid_started || rid.second != rid_plan) {
                        lcap[a] = std::set<int>();
                        rid = {rid_started, rid_plan};
                    }
                }
                for (auto& m : mv) {
                    int o = occ[m.first];
                    assigned[o] = m.second;
                    claim(m.second, o);
                    mover_of[o] = a;
                    if (c->plan && o != a) lcap[a].insert(o);
                }
                if (assigned[a] == -1) { assigned[a] = b; claim(b, a); }
                if (c->plan) {
                    for (int x : corridor(*c->plan)) {
                        reserve(x);
                        if (lower_owner[x] == -1) { lower_owner[x] = a; lo_list.push_back(x); }
                    }
                    lower_counts["lower corridor closed (agent-steps)"] += 1;
                    int Jl = c->plan->J, oJ = occ[Jl];      // guard: the agent on J waits
                    if (oJ >= 0 && assigned[oJ] == -1) { assigned[oJ] = Jl; claim(Jl, oJ); }
                    if (fresh) lower_rules[a] = std::move(fresh);
                } else {
                    lower_rules.erase(a); lcap.erase(a);
                }
            }
            lower_counts["lower agents acting (sum over steps)"] += acting;
            lower_counts["steps"] += 1;
        }
        // PIBT for everyone else
        std::function<bool(int, int)> pibt = [&](int a, int pusher) -> bool {
            int cur = pos[a];
            const uint16_t* f = dist[a];
            auto cands = pibt_cands(M, cur, f, rng);
            for (int c : cands) {
                if (claimed_by[c] != -1) continue;
                if (c != cur && reserved[c]) {
                    int ow = lower_owner[c];
                    if (ow >= 0) {
                        lower_counts["PIBT move refused by a lower corridor"] += 1;
                        if (f[c] < f[cur]) lower_counts["... of which a move closer to the agent's goal"] += 1;
                        if (age[a] > age[ow]) lower_counts["... of which the agent had waited longer than the lower agent"] += 1;
                    }
                    continue;
                }
                int o = occ[c];
                if (o >= 0 && o != a && assigned[o] == cur) continue;
                if (pusher >= 0 && c == pos[pusher]) continue;
                claim(c, a);
                assigned[a] = c;
                if (o >= 0 && o != a && assigned[o] == -1) {
                    if (!pibt(o, a)) { assigned[a] = -1; continue; }
                }
                return true;
            }
            claim(cur, a);
            assigned[a] = cur;
            return false;
        };
        if (!yielders.empty()) {
            std::vector<char> isy(n, 0);
            for (int a : yielders) isy[a] = 1;
            for (int a : order) if (!isy[a] && assigned[a] == -1) pibt(a, -1);
            for (int a : order) if (isy[a] && assigned[a] == -1) pibt(a, -1);
        } else {
            for (int a : order) if (assigned[a] == -1) pibt(a, -1);
        }
        // checks
        {
            std::vector<char> used(M.n, 0);
            for (int a = 0; a < n; a++) {
                if (assigned[a] < 0 || used[assigned[a]]) { std::fprintf(stderr, "two agents in one cell at step %d\n", t); std::exit(3); }
                used[assigned[a]] = 1;
                if (assigned[a] != pos[a] && std::find(M.adj[pos[a]].begin(), M.adj[pos[a]].end(), assigned[a]) == M.adj[pos[a]].end()) {
                    std::fprintf(stderr, "illegal move at step %d\n", t); std::exit(3);
                }
                if (assigned[a] != pos[a]) {
                    int o = occ[assigned[a]];
                    if (o >= 0 && o != a && assigned[o] == pos[a]) { std::fprintf(stderr, "swap at step %d\n", t); std::exit(3); }
                }
            }
        }
        if (O.multi && !lower_rules.empty()) {
            std::vector<int> drop;
            for (auto& kv : lower_rules) {
                int a = kv.first;
                if (!kv.second->plan) continue;
                bool bad = false;
                // broken if another agent moved into the way, moved this agent, or left J
                std::vector<int> cl = corridor(*kv.second->plan);
                for (int o = 0; o < n && !bad; o++) {
                    if (assigned[o] == pos[o] || mover_of[o] == a) continue;
                    if (o == a || std::find(cl.begin(), cl.end(), assigned[o]) != cl.end()) bad = true;
                    if (pos[o] == kv.second->plan->J) bad = true;
                }
                if (bad) { lower_counts["round dropped: a higher agent went through it"] += 1; drop.push_back(a); }
            }
            for (int a : drop) { lower_rules.erase(a); lcap.erase(a); }
        }
        for (int a = 0; a < n; a++) if (assigned[a] != pos[a]) last_move[a] = t + 1;
        for (int a = 0; a < n; a++) occ[pos[a]] = -1;
        pos = assigned;
        for (int a = 0; a < n; a++) occ[pos[a]] = a;
        for (int a = 0; a < n; a++) {
            age[a] += 1;
            if (pos[a] == goal[a]) {
                arrivals++;
                windows[t / 250] += 1;
                max_wait = std::max(max_wait, (long long)t + 1 - since[a]);
                agoals[a] += 1;
                await_[a] = std::max(await_[a], (long long)t + 1 - since[a]);
                trip_hist[(t + 1 - since[a]) / 10 * 10] += 1;
                since[a] = t + 1;
                age[a] = 0;
                goal[a] = new_goal(a);
                lower_rules.erase(a); lcap.erase(a);
                if (a == top) {
                    long long len = t + 1 - top_since;
                    turns.push_back(len);
                    turn_hist[len] += 1;
                    if (len >= 1000)
                        long_turns.push_back({len, turn_d0, top_rule.get("round done"),
                                              top_rule.get("no junction with p >= 1: push first"),
                                              top_rule.get("round carried over from a lower round"), (long long)t + 1});
                    top = -1;
                }
            }
        }
        if (t % 250 == 249) {                                              // the stuck area at the window's end
            long long st_ = 0, sv_ = 0;
            for (int a = 0; a < n; a++) {
                if (t + 1 - last_move[a] >= 100) st_++;
                if (t + 1 - since[a] >= 1000) sv_++;
            }
            standing_w[t / 250] = st_;
            starved_w[t / 250] = sv_;
        }
    }
    trace_line();
    if (tr) std::fclose(tr);
    long long open_turn = top >= 0 ? steps - top_since : 0;
    long long max_open = 0;
    for (int a = 0; a < n; a++) max_open = std::max(max_open, (long long)steps - since[a]);
    long long tmax = 0, tsum = 0;
    for (auto x : turns) { tmax = std::max(tmax, x); tsum += x; }
    Counts total = use_total;
    add_counts(total, top_rule.own);
    std::ostringstream o;
    o.precision(17);
    o << "{\"arrivals\": " << arrivals << ", \"per_step\": " << (double)arrivals / steps << ", \"max_wait_done\": " << max_wait
      << ", \"max_open_wait\": " << max_open << ", \"turns\": " << turns.size() << ", \"turn_max\": " << tmax
      << ", \"turn_mean\": " << (turns.empty() ? 0.0 : (double)tsum / turns.size()) << ", \"open_turn\": " << open_turn
      << ", \"turns_with_repeat\": " << turn_repeat << ", \"rule_use_total\": ";
    json_counts(o, total);
    o << ", \"probe\": ";
    json_counts(o, probe);
    o << ", \"lower_use\": ";
    json_counts(o, lower_use);
    o << ", \"lower\": ";
    json_counts(o, lower_counts);
    o << ", \"free\": " << M.n << ", \"windows\": [";
    for (int i = 0; i < steps / 250; i++) o << (i ? ", " : "") << windows[i];
    {
        long long never = 0;
        for (int a = 0; a < n; a++) if (since[a] == 0) never++;
        o << "], \"never_served\": " << never << ", \"agent_goals\": [";
        for (int a = 0; a < n; a++) o << (a ? "," : "") << agoals[a];
        o << "], \"agent_wait\": [";
        for (int a = 0; a < n; a++) o << (a ? "," : "") << std::max(await_[a], (long long)steps - since[a]);
        o << "], \"list_restarts\": " << list_restarts << ", \"standing\": [";
        for (int i = 0; i < steps / 250; i++) o << (i ? ", " : "") << standing_w[i];
        o << "], \"starved\": [";
        for (int i = 0; i < steps / 250; i++) o << (i ? ", " : "") << starved_w[i];
        o << "], \"turn_hist\": {";
        bool f1 = true;
        for (auto& kv : turn_hist) { o << (f1 ? "" : ", ") << "\"" << kv.first << "\": " << kv.second; f1 = false; }
        o << "}, \"trip_hist\": {";
        f1 = true;
        for (auto& kv : trip_hist) { o << (f1 ? "" : ", ") << "\"" << kv.first << "\": " << kv.second; f1 = false; }
        o << "}, \"long_turns\": [";
        for (size_t i = 0; i < long_turns.size(); i++) {
            o << (i ? ", " : "") << "[";
            for (size_t j = 0; j < long_turns[i].size(); j++) o << (j ? ", " : "") << long_turns[i][j];
            o << "]";
        }
    }
    o << "], \"peak_kb\": " << peak_kb() << ", \"sim_sec\": "
      << std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count() << "}";
    return o.str();
}


// ---------------------------------------------------------------------------------------------------------------
static std::vector<std::string> read_lines(const std::string& path) {
    std::ifstream in(path);
    std::vector<std::string> out;
    std::string s;
    while (std::getline(in, s)) { if (!s.empty() && s.back() == '\r') s.pop_back(); out.push_back(s); }
    return out;
}

int main(int argc, char** argv) {
    std::map<std::string, std::string> a;
    const std::set<std::string> known{"--graph", "--map", "--method", "--agents", "--seed", "--steps", "--instance",
                                      "--dist-mb", "--trace"};
    for (int i = 1; i < argc; i += 2) {
        if (!known.count(argv[i]) || i + 1 >= argc) { std::fprintf(stderr, "unknown or incomplete option %s\n", argv[i]); return 2; }
        a[argv[i]] = argv[i + 1];
    }
    if (a.count("--graph") + a.count("--map") != 1 || !a.count("--method") || !a.count("--agents") || !a.count("--seed")
        || !a.count("--steps")) {
        std::fprintf(stderr, "usage: sim --graph g.adj | --map rows.txt --method pibt|evr-pibt|evr-pibt-several --agents N "
                             "--seed S --steps T [--instance inst.txt] [--dist-mb MB] [--trace out.txt]\n");
        return 2;
    }
    Opts O;
    const std::string method = a["--method"];
    if (method != "pibt" && method != "evr-pibt" && method != "evr-pibt-several") {
        std::fprintf(stderr, "unknown method %s\n", method.c_str());
        return 2;
    }
    O.rule = method != "pibt";
    O.multi = method == "evr-pibt-several";
    O.agents = std::stoi(a["--agents"]);
    O.seed = std::stoi(a["--seed"]);
    O.steps = std::stoi(a["--steps"]);
    if (a.count("--trace")) O.trace = a["--trace"];
    const std::string file = a.count("--graph") ? a["--graph"] : a["--map"];
    const auto lines = read_lines(file);
    if (lines.empty()) { std::fprintf(stderr, "cannot read %s\n", file.c_str()); return 2; }
    Map M = a.count("--graph") ? map_from_adj(lines) : map_from_rows(lines);
    if (O.agents < 1 || O.agents > M.n) { std::fprintf(stderr, "%d agents on %d vertices\n", O.agents, M.n); return 2; }
    if (a.count("--dist-mb"))                      // memory for distance tables, in MB
        O.dist_cap = std::max((size_t)O.agents + 1000, (size_t)std::stoll(a["--dist-mb"]) * 1000000 / ((size_t)M.n * 2 + 64));
    if (a.count("--instance")) {                   // one line per agent: start g1 g2 ...
        for (auto& line : read_lines(a["--instance"])) {
            if (line.empty()) continue;
            std::istringstream ss(line);
            int x;
            ss >> x;
            O.inst_starts.push_back(x);
            std::vector<int> g;
            while (ss >> x) g.push_back(x);
            O.inst_goals.push_back(g);
        }
        if ((int)O.inst_starts.size() != O.agents) { std::fprintf(stderr, "instance has wrong agent count\n"); return 2; }
        O.has_inst = true;
    }
    std::printf("%s\n", lifelong(M, O).c_str());
    return 0;
}
