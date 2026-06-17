#include "graph.h"
#include <stdexcept>
#include <fstream>
#include <sstream>
#include <random>
#include <cmath>
#include <algorithm>

// ── Graph ─────────────────────────────────────────────────────────────────────
NodeID Graph::add_node(Vec2 p) {
    NodeID id = (NodeID)adj_.size();
    adj_.emplace_back();
    pos_.push_back(p);
    return id;
}

void Graph::add_edge(NodeID u, NodeID v, float w) {
    adj_[u].push_back({v, w});
    edge_count_++;
}

void Graph::add_undirected_edge(NodeID u, NodeID v, float w) {
    add_edge(u, v, w);
    add_edge(v, u, w);
}

const std::vector<Edge>& Graph::neighbors(NodeID u) const {
    return adj_[u];
}

Vec2 Graph::position(NodeID u) const {
    return pos_[u];
}

float Graph::heuristic(NodeID u, NodeID v, Heuristic h) const {
    switch (h) {
        case Heuristic::Euclidean: return pos_[u].dist(pos_[v]);
        case Heuristic::Manhattan: return pos_[u].dist_manhattan(pos_[v]);
        case Heuristic::Zero:      return 0.0f;
    }
    return 0.0f;
}

void Graph::clear() {
    adj_.clear();
    pos_.clear();
    edge_count_ = 0;
    grid_rows = grid_cols = 0;
    is_grid = false;
}

// ── Grid builder ──────────────────────────────────────────────────────────────
GridGraph build_grid_graph(const GridMap& map, bool allow_diagonals) {
    GridGraph gg;
    Graph& g = gg.graph;
    int R = map.rows(), C = map.cols();

    g.grid_rows = R;
    g.grid_cols = C;
    g.is_grid   = true;

    // Pre-allocate all nodes
    for (int r = 0; r < R; r++)
        for (int c = 0; c < C; c++) {
            NodeID id = g.add_node({(float)c, (float)r});
            if (map.at(r,c) == 'S') gg.start = id;
            if (map.at(r,c) == 'G') gg.goal  = id;
        }

    // 4-directional moves (always)
    const int dr4[] = {-1,1,0,0};
    const int dc4[] = {0,0,-1,1};

    // 8-directional diagonals
    const int dr8[] = {-1,-1,-1,0,0,1,1,1};
    const int dc8[] = {-1,0,1,-1,1,-1,0,1};

    auto add_if_passable = [&](int r, int c, int nr, int nc, float w) {
        if (!map.passable(r,c) || !map.passable(nr,nc)) return;
        NodeID u = GridGraph::node_id(r,c,C);
        NodeID v = GridGraph::node_id(nr,nc,C);
        g.add_edge(u, v, w);
    };

    for (int r = 0; r < R; r++) {
        for (int c = 0; c < C; c++) {
            if (!map.passable(r,c)) continue;
            for (int d = 0; d < 4; d++)
                add_if_passable(r,c, r+dr4[d], c+dc4[d], 1.0f);
            if (allow_diagonals)
                for (int d = 0; d < 8; d++)
                    if (dr8[d] != 0 && dc8[d] != 0) // skip cardinal duplicates
                        add_if_passable(r,c, r+dr8[d], c+dc8[d], 1.4142f);
        }
    }
    return gg;
}

GridMap random_grid(int rows, int cols, float wall_prob, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> dist(0.0f, 1.0f);
    GridMap gm;
    gm.cells.resize(rows, std::string(cols, '.'));
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < cols; c++)
            if (dist(rng) < wall_prob) gm.cells[r][c] = '#';
    // Ensure start and goal are clear
    gm.cells[0][0]           = 'S';
    gm.cells[rows-1][cols-1] = 'G';
    return gm;
}

GridMap load_grid_file(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Cannot open grid file: " + path);
    GridMap gm;
    std::string line;
    while (std::getline(f, line))
        if (!line.empty()) gm.cells.push_back(line);
    return gm;
}
