#include "algorithms.h"
#include <queue>
#include <vector>
#include <limits>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

using Clock = std::chrono::high_resolution_clock;
static double elapsed_ms2(Clock::time_point t0) {
    return std::chrono::duration<double,std::milli>(Clock::now()-t0).count();
}

// ── Bidirectional Dijkstra ────────────────────────────────────────────────────
// Two simultaneous Dijkstra searches from start and goal.
// Stops when a node is settled by both searches.
// Requires building a reverse graph internally for backward search.

PathResult BiDijkstra::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    if (start == goal)
        return {{start}, 0.0f, 1, 0.0, true};

    constexpr float INF = std::numeric_limits<float>::infinity();
    size_t N = g.num_nodes();

    // Build reverse adjacency (for backward search)
    std::vector<std::vector<Edge>> radj(N);
    for (NodeID u = 0; u < (NodeID)N; u++)
        for (auto& e : g.neighbors(u))
            radj[e.to].push_back({u, e.weight});

    std::vector<float>  df(N, INF), db(N, INF);
    std::vector<NodeID> pf(N, INVALID_NODE), pb(N, INVALID_NODE);
    std::vector<bool>   sf(N, false), sb(N, false);
    uint32_t visited = 0;

    using P = std::pair<float, NodeID>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> qf, qb;

    df[start] = 0; qf.push({0, start});
    db[goal]  = 0; qb.push({0, goal});

    float   best = INF;
    NodeID  meet = INVALID_NODE;

    auto relax_fwd = [&]() {
        if (qf.empty()) return;
        auto [d, u] = qf.top(); qf.pop();
        if (sf[u]) return;
        sf[u] = true; visited++;
        if (d > df[u]) return;
        for (auto& e : g.neighbors(u)) {
            float nd = df[u] + e.weight;
            if (nd < df[e.to]) {
                df[e.to] = nd; pf[e.to] = u;
                qf.push({nd, e.to});
            }
        }
        // Check meeting point
        if (sb[u] && df[u] + db[u] < best) {
            best = df[u] + db[u]; meet = u;
        }
    };

    auto relax_bwd = [&]() {
        if (qb.empty()) return;
        auto [d, u] = qb.top(); qb.pop();
        if (sb[u]) return;
        sb[u] = true; visited++;
        if (d > db[u]) return;
        for (auto& e : radj[u]) {
            float nd = db[u] + e.weight;
            if (nd < db[e.to]) {
                db[e.to] = nd; pb[e.to] = u;
                qb.push({nd, e.to});
            }
        }
        if (sf[u] && df[u] + db[u] < best) {
            best = df[u] + db[u]; meet = u;
        }
    };

    while (!qf.empty() || !qb.empty()) {
        // Alternate between forward and backward
        float top_f = qf.empty() ? INF : qf.top().first;
        float top_b = qb.empty() ? INF : qb.top().first;

        // Termination: both settled sides exceed best
        if (top_f + top_b >= best) break;

        if (top_f <= top_b) relax_fwd();
        else                relax_bwd();
    }

    if (meet == INVALID_NODE) return {{}, 0, visited, elapsed_ms2(t0), false};

    // Reconstruct: forward half start→meet, backward half meet→goal
    std::vector<NodeID> path;
    for (NodeID u = meet; u != start; u = pf[u]) {
        path.push_back(u);
        if (pf[u] == INVALID_NODE) return {{}, 0, visited, elapsed_ms2(t0), false};
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());

    for (NodeID u = pb[meet]; u != INVALID_NODE; u = pb[u]) {
        path.push_back(u);
        if (u == goal) break;
    }
    // Ensure goal is last
    if (path.back() != goal) path.push_back(goal);

    return { path, best, visited, elapsed_ms2(t0), true };
}

// ── Jump Point Search ─────────────────────────────────────────────────────────
// Harabor & Grastien (2011). Only for uniform-cost 8-directional grid graphs.
// Key idea: prune nodes that can be "reached optimally without visiting".

bool JPS::passable(int r, int c) const {
    if (r < 0 || r >= rows_ || c < 0 || c >= cols_) return false;
    return !walls_[r * cols_ + c];
}

// Jump in direction (dr,dc) from (r,c). Returns INVALID_NODE if no jump point.
NodeID JPS::jump(int r, int c, int dr, int dc) {
    int nr = r + dr, nc = c + dc;
    if (!passable(nr, nc)) return INVALID_NODE;

    NodeID nid = GridGraph::node_id(nr, nc, cols_);
    if (nid == goal_) return nid;

    // Check for forced neighbors
    if (dr != 0 && dc != 0) {
        // Diagonal move
        if ((passable(nr-dr, nc+dc) && !passable(nr-dr, nc)) ||
            (passable(nr+dr, nc-dc) && !passable(nr, nc-dc)))
            return nid;
        // Recurse horizontally and vertically
        if (jump(nr, nc, dr, 0) != INVALID_NODE ||
            jump(nr, nc, 0, dc) != INVALID_NODE)
            return nid;
    } else if (dr == 0) {
        // Horizontal
        if ((passable(nr+1, nc+dc) && !passable(nr+1, nc)) ||
            (passable(nr-1, nc+dc) && !passable(nr-1, nc)))
            return nid;
    } else {
        // Vertical
        if ((passable(nr+dr, nc+1) && !passable(nr, nc+1)) ||
            (passable(nr+dr, nc-1) && !passable(nr, nc-1)))
            return nid;
    }

    return jump(nr, nc, dr, dc);
}

std::vector<std::pair<int,int>> JPS::natural_neighbors(int r, int c,
                                                        int dr, int dc) {
    std::vector<std::pair<int,int>> nb;
    if (dr != 0 && dc != 0) {
        // Diagonal — natural neighbors: forward-vertical, forward-horizontal, diagonal
        if (passable(r+dr, c))    nb.push_back({r+dr, c});
        if (passable(r, c+dc))    nb.push_back({r, c+dc});
        if (passable(r+dr, c+dc)) nb.push_back({r+dr, c+dc});
    } else if (dr == 0) {
        if (passable(r, c+dc))    nb.push_back({r, c+dc});
    } else {
        if (passable(r+dr, c))    nb.push_back({r+dr, c});
    }
    return nb;
}

std::vector<std::pair<int,int>> JPS::forced_neighbors(int r, int c,
                                                       int dr, int dc) {
    std::vector<std::pair<int,int>> nb;
    if (dr != 0 && dc != 0) {
        if (!passable(r-dr, c) && passable(r-dr, c+dc)) nb.push_back({r-dr, c+dc});
        if (!passable(r, c-dc) && passable(r+dr, c-dc)) nb.push_back({r+dr, c-dc});
    } else if (dr == 0) {
        if (!passable(r+1, c) && passable(r+1, c+dc))   nb.push_back({r+1, c+dc});
        if (!passable(r-1, c) && passable(r-1, c+dc))   nb.push_back({r-1, c+dc});
    } else {
        if (!passable(r, c+1) && passable(r+dr, c+1))   nb.push_back({r+dr, c+1});
        if (!passable(r, c-1) && passable(r+dr, c-1))   nb.push_back({r+dr, c-1});
    }
    return nb;
}

std::vector<std::pair<int,int>> JPS::successors(int r, int c, int pr, int pc) {
    std::vector<std::pair<int,int>> result;
    int dr = 0, dc = 0;
    if (pr != -1) {
        dr = (r - pr == 0) ? 0 : (r - pr > 0 ? 1 : -1);
        dc = (c - pc == 0) ? 0 : (c - pc > 0 ? 1 : -1);
    }

    std::vector<std::pair<int,int>> neighbors;
    if (pr == -1) {
        // Start node — all passable neighbors
        const int dirs[][2] = {{-1,0},{1,0},{0,-1},{0,1},{-1,-1},{-1,1},{1,-1},{1,1}};
        for (auto& d : dirs)
            if (passable(r+d[0], c+d[1]))
                neighbors.push_back({r+d[0], c+d[1]});
    } else {
        for (auto& n : natural_neighbors(r,c,dr,dc)) neighbors.push_back(n);
        for (auto& n : forced_neighbors(r,c,dr,dc))  neighbors.push_back(n);
    }

    for (auto& [nr, nc] : neighbors) {
        int jdr = (nr-r==0)?0:(nr-r>0?1:-1);
        int jdc = (nc-c==0)?0:(nc-c>0?1:-1);
        NodeID jp = jump(r, c, jdr, jdc);
        if (jp != INVALID_NODE) {
            auto [jr,jc] = GridGraph::rc(jp, cols_);
            result.push_back({jr, jc});
        }
    }
    return result;
}

PathResult JPS::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    if (!g.is_grid)
        throw std::runtime_error("JPS requires a grid graph (is_grid == true)");

    rows_ = g.grid_rows;
    cols_ = g.grid_cols;
    g_    = &g;
    goal_ = goal;

    // Build wall map
    walls_.assign(rows_ * cols_, false);
    for (int r = 0; r < rows_; r++)
        for (int c = 0; c < cols_; c++) {
            NodeID id = GridGraph::node_id(r, c, cols_);
            // A node is a wall if it has no neighbors
            if (g.neighbors(id).empty()) walls_[r*cols_+c] = true;
        }

    constexpr float INF = std::numeric_limits<float>::infinity();
    size_t N = (size_t)(rows_ * cols_);

    std::vector<float>  dist(N, INF);
    std::vector<NodeID> parent(N, INVALID_NODE);
    std::vector<int>    par_r(N, -1), par_c(N, -1);
    uint32_t visited = 0;

    using P = std::pair<float, NodeID>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;
    std::vector<bool> closed(N, false);

    dist[start] = 0;
    pq.push({g.heuristic(start, goal, Heuristic::Euclidean), start});

    while (!pq.empty()) {
        auto [f, uid] = pq.top(); pq.pop();
        if (closed[uid]) continue;
        closed[uid] = true;
        visited++;
        if (uid == goal) break;

        auto [r, c] = GridGraph::rc(uid, cols_);
        int pr = par_r[uid], pc = par_c[uid];
        auto succs = successors(r, c, pr, pc);

        for (auto& [sr, sc] : succs) {
            NodeID sid = GridGraph::node_id(sr, sc, cols_);
            if (closed[sid]) continue;
            float d = dist[uid] + g.position(uid).dist(g.position(sid));
            if (d < dist[sid]) {
                dist[sid]   = d;
                parent[sid] = uid;
                par_r[sid]  = r;
                par_c[sid]  = c;
                float h = g.heuristic(sid, goal, Heuristic::Euclidean);
                pq.push({d + h, sid});
            }
        }
    }

    auto path = PathfinderBase::reconstruct(parent, start, goal);
    float cost = dist[goal] == INF ? 0.0f : dist[goal];
    return { path, cost, visited, elapsed_ms2(t0), !path.empty() };
}
