#pragma once
#include "common.h"
#include "graph.h"

// ── Base interface ────────────────────────────────────────────────────────────
class PathfinderBase {
public:
    virtual ~PathfinderBase() = default;
    virtual PathResult find(const Graph& g, NodeID start, NodeID goal) = 0;
    virtual Algorithm  algo() const = 0;

protected:
    // Reconstruct path from parent map
    static std::vector<NodeID> reconstruct(
        const std::vector<NodeID>& parent, NodeID start, NodeID goal);
};

// ── BFS ───────────────────────────────────────────────────────────────────────
// Unweighted shortest path (min hops). Ignores edge weights.
class BFS : public PathfinderBase {
public:
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::BFS; }
};

// ── DFS ───────────────────────────────────────────────────────────────────────
// Explores deep first. NOT optimal — shows contrast with BFS/Dijkstra.
class DFS : public PathfinderBase {
public:
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::DFS; }
};

// ── Dijkstra ──────────────────────────────────────────────────────────────────
// Optimal weighted shortest path. Uses a binary min-heap.
class Dijkstra : public PathfinderBase {
public:
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::Dijkstra; }
};

// ── A* ────────────────────────────────────────────────────────────────────────
// Dijkstra + heuristic. Optimal when heuristic is admissible.
class AStar : public PathfinderBase {
public:
    explicit AStar(Heuristic h = Heuristic::Euclidean) : heuristic_(h) {}
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::AStar; }
private:
    Heuristic heuristic_;
};

// ── Bidirectional Dijkstra ────────────────────────────────────────────────────
// Searches from both ends simultaneously; meets in the middle.
// Typically visits ~sqrt(N) fewer nodes than Dijkstra on open graphs.
class BiDijkstra : public PathfinderBase {
public:
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::BiDijkstra; }
};

// ── Jump Point Search ─────────────────────────────────────────────────────────
// A* on uniform-cost grids with "jump" pruning — skips redundant nodes.
// 10-20x fewer nodes visited than A* on open grid maps.
// Only valid on uniform-cost grids (is_grid == true).
class JPS : public PathfinderBase {
public:
    PathResult find(const Graph& g, NodeID start, NodeID goal) override;
    Algorithm  algo() const override { return Algorithm::JPS; }

private:
    int rows_{0}, cols_{0};
    const Graph* g_{nullptr};
    NodeID goal_{INVALID_NODE};
    std::vector<bool> walls_;

    bool passable(int r, int c) const;
    NodeID jump(int r, int c, int dr, int dc);
    std::vector<std::pair<int,int>> successors(int r, int c,
                                                int pr, int pc);
    std::vector<std::pair<int,int>> natural_neighbors(int r, int c,
                                                       int dr, int dc);
    std::vector<std::pair<int,int>> forced_neighbors(int r, int c,
                                                      int dr, int dc);
};
