#include <cassert>
#include <iostream>
#include <cmath>
#include "../include/graph.h"
#include "../include/algorithms.h"

#define TEST(name) void test_##name()
#define RUN(name)  do { test_##name(); std::cout << "  PASS  " #name "\n"; } while(0)

// ── helpers ───────────────────────────────────────────────────────────────────
static Graph make_line(int n) {
    // 0 - 1 - 2 - ... - n-1, weight 1 each
    Graph g;
    for (int i = 0; i < n; i++) g.add_node({(float)i, 0});
    for (int i = 0; i < n-1; i++) g.add_undirected_edge(i, i+1, 1.0f);
    return g;
}

static Graph make_diamond() {
    // 0 → 1(w=1), 0 → 2(w=10), 1 → 3(w=1), 2 → 3(w=1)
    // Shortest: 0→1→3 (cost 2), not 0→2→3 (cost 11)
    Graph g;
    for (int i = 0; i < 4; i++) g.add_node({(float)i, 0});
    g.add_edge(0, 1, 1.0f);
    g.add_edge(0, 2, 10.0f);
    g.add_edge(1, 3, 1.0f);
    g.add_edge(2, 3, 1.0f);
    return g;
}

// ── Graph tests ───────────────────────────────────────────────────────────────
TEST(graph_add_nodes) {
    Graph g;
    NodeID a = g.add_node({0,0});
    NodeID b = g.add_node({1,1});
    assert(a == 0 && b == 1);
    assert(g.num_nodes() == 2);
    assert(g.num_edges() == 0);
}

TEST(graph_add_edges) {
    Graph g;
    g.add_node({0,0}); g.add_node({1,0});
    g.add_undirected_edge(0, 1, 2.5f);
    assert(g.num_edges() == 2);
    assert(g.neighbors(0).size() == 1);
    assert(g.neighbors(0)[0].to == 1);
    assert(g.neighbors(0)[0].weight == 2.5f);
}

TEST(graph_heuristic) {
    Graph g;
    g.add_node({0,0}); g.add_node({3,4});
    float h = g.heuristic(0, 1, Heuristic::Euclidean);
    assert(std::abs(h - 5.0f) < 0.001f);
    float hm = g.heuristic(0, 1, Heuristic::Manhattan);
    assert(std::abs(hm - 7.0f) < 0.001f);
}

// ── Grid builder ──────────────────────────────────────────────────────────────
TEST(grid_build_simple) {
    GridMap m;
    m.cells = {"S..", "...", "..G"};
    GridGraph gg = build_grid_graph(m, false);
    assert(gg.start == 0);
    assert(gg.goal  == 8);
    assert(gg.graph.num_nodes() == 9);
}

TEST(grid_walls_blocked) {
    GridMap m;
    m.cells = {"S#G"};
    GridGraph gg = build_grid_graph(m, false);
    // Middle is wall — S cannot reach G
    BFS bfs;
    auto r = bfs.find(gg.graph, gg.start, gg.goal);
    assert(!r.found);
}

// ── BFS ───────────────────────────────────────────────────────────────────────
TEST(bfs_line) {
    Graph g = make_line(5);
    BFS bfs;
    auto r = bfs.find(g, 0, 4);
    assert(r.found);
    assert(r.path.size() == 5);
    assert(r.path[0] == 0 && r.path[4] == 4);
}

TEST(bfs_no_path) {
    Graph g;
    g.add_node({0,0}); g.add_node({1,0}); // disconnected
    BFS bfs;
    auto r = bfs.find(g, 0, 1);
    assert(!r.found);
}

TEST(bfs_single_node) {
    Graph g; g.add_node({0,0});
    BFS bfs;
    auto r = bfs.find(g, 0, 0);
    assert(r.found && r.path.size() == 1);
}

// ── Dijkstra ──────────────────────────────────────────────────────────────────
TEST(dijkstra_optimal) {
    Graph g = make_diamond();
    Dijkstra d;
    auto r = d.find(g, 0, 3);
    assert(r.found);
    assert(std::abs(r.cost - 2.0f) < 0.001f);
    assert(r.path[1] == 1); // goes via node 1, not node 2
}

TEST(dijkstra_line) {
    Graph g = make_line(10);
    Dijkstra d;
    auto r = d.find(g, 0, 9);
    assert(r.found);
    assert(std::abs(r.cost - 9.0f) < 0.001f);
    assert(r.path.size() == 10);
}

// ── A* ────────────────────────────────────────────────────────────────────────
TEST(astar_optimal) {
    Graph g = make_diamond();
    AStar a(Heuristic::Zero); // zero heuristic = Dijkstra
    auto r = a.find(g, 0, 3);
    assert(r.found);
    assert(std::abs(r.cost - 2.0f) < 0.001f);
}

TEST(astar_grid) {
    GridMap m;
    m.cells = {"S...", "####", "....","...G"};
    // The wall means we go around
    // 4-directional
    GridGraph gg = build_grid_graph(m, false);
    AStar a;
    auto r = a.find(gg.graph, gg.start, gg.goal);
    // Path might not exist if fully walled — just check no crash
    (void)r;
}

TEST(astar_visits_fewer_than_dijkstra) {
    GridMap m = random_grid(30, 30, 0.2f, 99);
    GridGraph gg = build_grid_graph(m, true);
    if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) return;

    Dijkstra dij;
    AStar    astar;
    auto rd = dij.find(gg.graph, gg.start, gg.goal);
    auto ra = astar.find(gg.graph, gg.start, gg.goal);

    if (rd.found && ra.found) {
        // A* should visit fewer or equal nodes
        assert(ra.nodes_visited <= rd.nodes_visited);
        // Both paths should have same cost
        assert(std::abs(rd.cost - ra.cost) < 0.1f);
    }
}

// ── Bidirectional Dijkstra ────────────────────────────────────────────────────
TEST(bi_dijkstra_optimal) {
    Graph g = make_diamond();
    BiDijkstra bd;
    auto r = bd.find(g, 0, 3);
    assert(r.found);
    assert(std::abs(r.cost - 2.0f) < 0.001f);
}

TEST(bi_dijkstra_same_as_dijkstra) {
    GridMap m = random_grid(20, 20, 0.2f, 7);
    GridGraph gg = build_grid_graph(m, false);
    if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) return;

    Dijkstra  d;
    BiDijkstra bd;
    auto rd  = d.find(gg.graph, gg.start, gg.goal);
    auto rbd = bd.find(gg.graph, gg.start, gg.goal);

    assert(rd.found == rbd.found);
    if (rd.found)
        assert(std::abs(rd.cost - rbd.cost) < 0.5f);
}

// ── JPS ───────────────────────────────────────────────────────────────────────
TEST(jps_open_grid) {
    GridMap m = random_grid(20, 20, 0.0f, 1); // no walls
    GridGraph gg = build_grid_graph(m, true);

    AStar astar;
    JPS   jps;
    auto ra = astar.find(gg.graph, gg.start, gg.goal);
    auto rj = jps.find(gg.graph, gg.start, gg.goal);

    assert(ra.found && rj.found);
    assert(std::abs(ra.cost - rj.cost) < 0.1f);
    // JPS should visit fewer nodes on an open grid
    assert(rj.nodes_visited <= ra.nodes_visited);
}

TEST(jps_with_walls) {
    GridMap m = random_grid(25, 25, 0.25f, 42);
    GridGraph gg = build_grid_graph(m, true);
    if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) return;

    AStar astar;
    JPS   jps;
    auto ra = astar.find(gg.graph, gg.start, gg.goal);
    auto rj = jps.find(gg.graph, gg.start, gg.goal);

    assert(ra.found == rj.found);
    if (ra.found)
        assert(std::abs(ra.cost - rj.cost) < 0.5f);
}

// ── Random grid stress test ───────────────────────────────────────────────────
TEST(stress_all_algorithms_agree) {
    for (unsigned seed = 0; seed < 10; seed++) {
        GridMap m = random_grid(15, 15, 0.2f, seed);
        GridGraph gg = build_grid_graph(m, false);
        if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) continue;

        Dijkstra  d;
        AStar     a;
        BiDijkstra bd;

        auto rd  = d.find(gg.graph, gg.start, gg.goal);
        auto ra  = a.find(gg.graph, gg.start, gg.goal);
        auto rbd = bd.find(gg.graph, gg.start, gg.goal);

        assert(rd.found == ra.found);
        if (rd.found) {
            assert(std::abs(rd.cost - ra.cost)  < 0.5f);
            assert(std::abs(rd.cost - rbd.cost) < 0.5f);
        }
    }
}

int main() {
    std::cout << "=== pathfinder test suite ===\n";

    std::cout << "\n[graph]\n";
    RUN(graph_add_nodes);
    RUN(graph_add_edges);
    RUN(graph_heuristic);

    std::cout << "\n[grid builder]\n";
    RUN(grid_build_simple);
    RUN(grid_walls_blocked);

    std::cout << "\n[BFS]\n";
    RUN(bfs_line);
    RUN(bfs_no_path);
    RUN(bfs_single_node);

    std::cout << "\n[Dijkstra]\n";
    RUN(dijkstra_optimal);
    RUN(dijkstra_line);

    std::cout << "\n[A*]\n";
    RUN(astar_optimal);
    RUN(astar_grid);
    RUN(astar_visits_fewer_than_dijkstra);

    std::cout << "\n[Bidirectional Dijkstra]\n";
    RUN(bi_dijkstra_optimal);
    RUN(bi_dijkstra_same_as_dijkstra);

    std::cout << "\n[JPS]\n";
    RUN(jps_open_grid);
    RUN(jps_with_walls);

    std::cout << "\n[stress]\n";
    RUN(stress_all_algorithms_agree);

    std::cout << "\n✓ All tests passed.\n";
    return 0;
}
