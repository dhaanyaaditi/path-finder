#pragma once
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <functional>
#include <limits>

// ── Node ID ──────────────────────────────────────────────────────────────────
using NodeID = uint32_t;
constexpr NodeID INVALID_NODE = std::numeric_limits<NodeID>::max();

// ── 2D coordinate (grid or geographic) ───────────────────────────────────────
struct Vec2 {
    float x, y;
    float dist(const Vec2& o) const {
        float dx = x - o.x, dy = y - o.y;
        return std::sqrt(dx*dx + dy*dy);
    }
    float dist_manhattan(const Vec2& o) const {
        return std::abs(x - o.x) + std::abs(y - o.y);
    }
    bool operator==(const Vec2& o) const { return x == o.x && y == o.y; }
};

// ── Edge ─────────────────────────────────────────────────────────────────────
struct Edge {
    NodeID to;
    float  weight;   // distance in grid units or metres for OSM
};

// ── Path result ───────────────────────────────────────────────────────────────
struct PathResult {
    std::vector<NodeID> path;       // node IDs from start to goal
    float               cost;       // total path cost
    uint32_t            nodes_visited;
    double              time_ms;    // wall-clock time
    bool                found;

    bool empty() const { return path.empty(); }
};

// ── Algorithm enum ────────────────────────────────────────────────────────────
enum class Algorithm {
    BFS,
    DFS,
    Dijkstra,
    AStar,
    BiDijkstra,   // bidirectional Dijkstra
    JPS,          // Jump Point Search (uniform-cost grids only)
};

inline std::string algo_name(Algorithm a) {
    switch (a) {
        case Algorithm::BFS:         return "BFS";
        case Algorithm::DFS:         return "DFS";
        case Algorithm::Dijkstra:    return "Dijkstra";
        case Algorithm::AStar:       return "A*";
        case Algorithm::BiDijkstra:  return "Bidirectional Dijkstra";
        case Algorithm::JPS:         return "Jump Point Search";
    }
    return "?";
}

// ── Heuristic type ────────────────────────────────────────────────────────────
enum class Heuristic { Euclidean, Manhattan, Zero };
