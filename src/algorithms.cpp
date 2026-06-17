#include "algorithms.h"
#include <queue>
#include <stack>
#include <vector>
#include <chrono>
#include <limits>
#include <algorithm>

using Clock = std::chrono::high_resolution_clock;
static double elapsed_ms(Clock::time_point t0) {
    return std::chrono::duration<double,std::milli>(Clock::now()-t0).count();
}

// ── Base ──────────────────────────────────────────────────────────────────────
std::vector<NodeID> PathfinderBase::reconstruct(
    const std::vector<NodeID>& parent, NodeID start, NodeID goal)
{
    std::vector<NodeID> path;
    NodeID cur = goal;
    while (cur != start) {
        path.push_back(cur);
        if (parent[cur] == INVALID_NODE) return {}; // no path
        cur = parent[cur];
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());
    return path;
}

// ── BFS ───────────────────────────────────────────────────────────────────────
PathResult BFS::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    size_t N = g.num_nodes();
    std::vector<NodeID> parent(N, INVALID_NODE);
    std::vector<bool>   visited(N, false);
    std::queue<NodeID>  q;
    uint32_t visited_count = 0;

    visited[start] = true;
    q.push(start);

    while (!q.empty()) {
        NodeID u = q.front(); q.pop();
        visited_count++;
        if (u == goal) break;
        for (auto& e : g.neighbors(u)) {
            if (!visited[e.to]) {
                visited[e.to]  = true;
                parent[e.to]   = u;
                q.push(e.to);
            }
        }
    }

    auto path = reconstruct(parent, start, goal);
    float cost = (float)(path.empty() ? 0 : path.size()-1);
    return { path, cost, visited_count, elapsed_ms(t0), !path.empty() };
}

// ── DFS ───────────────────────────────────────────────────────────────────────
PathResult DFS::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    size_t N = g.num_nodes();
    std::vector<NodeID> parent(N, INVALID_NODE);
    std::vector<bool>   visited(N, false);
    std::stack<NodeID>  stk;
    uint32_t visited_count = 0;
    bool found = false;

    stk.push(start);
    while (!stk.empty() && !found) {
        NodeID u = stk.top(); stk.pop();
        if (visited[u]) continue;
        visited[u] = true;
        visited_count++;
        if (u == goal) { found = true; break; }
        for (auto& e : g.neighbors(u)) {
            if (!visited[e.to]) {
                parent[e.to] = u;
                stk.push(e.to);
            }
        }
    }

    auto path = found ? reconstruct(parent, start, goal) : std::vector<NodeID>{};
    float cost = 0;
    for (size_t i = 1; i < path.size(); i++) {
        for (auto& e : g.neighbors(path[i-1]))
            if (e.to == path[i]) { cost += e.weight; break; }
    }
    return { path, cost, visited_count, elapsed_ms(t0), !path.empty() };
}

// ── Dijkstra ──────────────────────────────────────────────────────────────────
PathResult Dijkstra::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    constexpr float INF = std::numeric_limits<float>::infinity();
    size_t N = g.num_nodes();

    std::vector<float>  dist(N, INF);
    std::vector<NodeID> parent(N, INVALID_NODE);
    uint32_t visited_count = 0;

    // min-heap: (dist, node)
    using P = std::pair<float, NodeID>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    dist[start] = 0.0f;
    pq.push({0.0f, start});

    while (!pq.empty()) {
        auto [d, u] = pq.top(); pq.pop();
        if (d > dist[u]) continue;  // stale entry
        visited_count++;
        if (u == goal) break;
        for (auto& e : g.neighbors(u)) {
            float nd = dist[u] + e.weight;
            if (nd < dist[e.to]) {
                dist[e.to]   = nd;
                parent[e.to] = u;
                pq.push({nd, e.to});
            }
        }
    }

    auto path = reconstruct(parent, start, goal);
    float cost = dist[goal] == INF ? 0.0f : dist[goal];
    return { path, cost, visited_count, elapsed_ms(t0), !path.empty() };
}

// ── A* ────────────────────────────────────────────────────────────────────────
PathResult AStar::find(const Graph& g, NodeID start, NodeID goal) {
    auto t0 = Clock::now();
    constexpr float INF = std::numeric_limits<float>::infinity();
    size_t N = g.num_nodes();

    std::vector<float>  g_cost(N, INF);  // cost from start
    std::vector<float>  f_cost(N, INF);  // g + h
    std::vector<NodeID> parent(N, INVALID_NODE);
    uint32_t visited_count = 0;

    using P = std::pair<float, NodeID>;
    std::priority_queue<P, std::vector<P>, std::greater<P>> pq;

    g_cost[start] = 0.0f;
    f_cost[start] = g.heuristic(start, goal, heuristic_);
    pq.push({f_cost[start], start});

    std::vector<bool> closed(N, false);

    while (!pq.empty()) {
        auto [f, u] = pq.top(); pq.pop();
        if (closed[u]) continue;
        closed[u] = true;
        visited_count++;
        if (u == goal) break;
        for (auto& e : g.neighbors(u)) {
            if (closed[e.to]) continue;
            float ng = g_cost[u] + e.weight;
            if (ng < g_cost[e.to]) {
                g_cost[e.to]  = ng;
                f_cost[e.to]  = ng + g.heuristic(e.to, goal, heuristic_);
                parent[e.to]  = u;
                pq.push({f_cost[e.to], e.to});
            }
        }
    }

    auto path = reconstruct(parent, start, goal);
    float cost = g_cost[goal] == INF ? 0.0f : g_cost[goal];
    return { path, cost, visited_count, elapsed_ms(t0), !path.empty() };
}
