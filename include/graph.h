#pragma once
#include "common.h"
#include <unordered_map>
#include <vector>
#include <string>
#include <optional>

// ── Graph ─────────────────────────────────────────────────────────────────────
// Directed weighted graph with optional 2D positions (for heuristics).
// Supports both grid-based and arbitrary (OSM) graphs.
class Graph {
public:
    // Add a node; returns its NodeID
    NodeID add_node(Vec2 pos = {0,0});

    // Add directed edge u→v with given weight
    void add_edge(NodeID u, NodeID v, float weight);

    // Add undirected edge (adds both directions)
    void add_undirected_edge(NodeID u, NodeID v, float weight);

    // Accessors
    const std::vector<Edge>& neighbors(NodeID u) const;
    Vec2  position(NodeID u) const;
    size_t num_nodes() const { return adj_.size(); }
    size_t num_edges() const { return edge_count_; }
    bool   has_node(NodeID u) const { return u < adj_.size(); }

    // Heuristic distance between two nodes (for A*)
    float heuristic(NodeID u, NodeID v, Heuristic h) const;

    // Clear everything
    void clear();

    // Metadata (e.g. grid dimensions for JPS)
    int grid_rows{0}, grid_cols{0};
    bool is_grid{false};

private:
    std::vector<std::vector<Edge>> adj_;
    std::vector<Vec2>              pos_;
    size_t                         edge_count_{0};
};

// ── Grid builder ──────────────────────────────────────────────────────────────
// Builds a 2D grid graph from a char map.
// '.' = passable, '#' = wall, 'S' = start, 'G' = goal
struct GridMap {
    std::vector<std::string> cells;
    int rows() const { return (int)cells.size(); }
    int cols() const { return cells.empty() ? 0 : (int)cells[0].size(); }

    char at(int r, int c) const {
        if (r < 0 || r >= rows() || c < 0 || c >= cols()) return '#';
        return cells[r][c];
    }
    bool passable(int r, int c) const {
        char ch = at(r, c);
        return ch == '.' || ch == 'S' || ch == 'G';
    }
};

// Convert a GridMap to a Graph; also finds start/goal NodeIDs
struct GridGraph {
    Graph   graph;
    NodeID  start{INVALID_NODE};
    NodeID  goal{INVALID_NODE};

    // node_id(r,c) = r*cols + c
    static NodeID node_id(int r, int c, int cols) {
        return (NodeID)(r * cols + c);
    }
    static std::pair<int,int> rc(NodeID id, int cols) {
        return { (int)(id / cols), (int)(id % cols) };
    }
};

GridGraph build_grid_graph(const GridMap& map, bool allow_diagonals = true);

// Generate a random GridMap
GridMap random_grid(int rows, int cols, float wall_prob = 0.25f,
                    unsigned seed = 42);

// Load GridMap from a text file
GridMap load_grid_file(const std::string& path);
