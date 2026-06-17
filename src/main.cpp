#include <iostream>
#include <string>
#include <memory>
#include <stdexcept>
#include "graph.h"
#include "algorithms.h"
#include "benchmark.h"
#include "visualiser.h"
#include "osm_parser.h"

static void print_usage() {
    std::cout << R"(
pathfinder — algorithm benchmark & visualiser

Usage:
  pathfinder grid   [OPTIONS]        Run on a random or file-based grid
  pathfinder osm    <file.osm>       Run on a real OpenStreetMap file
  pathfinder demo                    Quick demo on a 20x20 grid

Grid options:
  --rows N         Grid height (default 30)
  --cols N         Grid width  (default 30)
  --walls F        Wall probability 0..1 (default 0.25)
  --seed N         Random seed (default 42)
  --file PATH      Load grid from text file instead of random
  --algo NAME      Run a specific algo only (bfs|dfs|dijkstra|astar|bi|jps)
  --no-diag        4-directional movement only
  --bench          Benchmark mode: run all algos, export CSV
  --csv PATH       CSV output path (default bench/results.csv)
  --show-visited   Show visited nodes in visualisation
  --trials N       Benchmark trials per algorithm (default 5)

Examples:
  pathfinder demo
  pathfinder grid --rows 50 --cols 50 --walls 0.3 --bench
  pathfinder grid --file data/sample_grid.txt --algo astar
  pathfinder osm data/sample.osm --bench
)";
}

static std::unique_ptr<PathfinderBase> make_algo(const std::string& name) {
    if (name == "bfs")      return std::make_unique<BFS>();
    if (name == "dfs")      return std::make_unique<DFS>();
    if (name == "dijkstra") return std::make_unique<Dijkstra>();
    if (name == "astar")    return std::make_unique<AStar>(Heuristic::Euclidean);
    if (name == "bi")       return std::make_unique<BiDijkstra>();
    if (name == "jps")      return std::make_unique<JPS>();
    throw std::runtime_error("Unknown algorithm: " + name);
}

// ── demo ──────────────────────────────────────────────────────────────────────
static void run_demo() {
    std::cout << "=== pathfinder demo (20x20 grid) ===\n\n";

    GridMap map = random_grid(20, 20, 0.25f, 42);
    GridGraph gg = build_grid_graph(map, true);

    if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) {
        std::cout << "No start/goal found — regenerating.\n"; return;
    }

    std::vector<std::pair<std::string, std::unique_ptr<PathfinderBase>>> algos;
    algos.push_back({"BFS",       std::make_unique<BFS>()});
    algos.push_back({"Dijkstra",  std::make_unique<Dijkstra>()});
    algos.push_back({"A*",        std::make_unique<AStar>()});
    algos.push_back({"JPS",       std::make_unique<JPS>()});

    for (auto& [name, algo] : algos) {
        PathResult r = algo->find(gg.graph, gg.start, gg.goal);
        std::cout << name << "  →  "
                  << (r.found ? "path found" : "NO PATH")
                  << "  |  visited=" << r.nodes_visited
                  << "  cost=" << std::fixed << std::setprecision(1) << r.cost
                  << "  time=" << std::setprecision(3) << r.time_ms << "ms\n";
        if (r.found) Visualiser::render(map, r.path);
        std::cout << "\n";
    }

    Visualiser::legend();
}

// ── grid mode ─────────────────────────────────────────────────────────────────
static void run_grid(int argc, char* argv[]) {
    int rows = 30, cols = 30, trials = 5;
    float walls = 0.25f;
    unsigned seed = 42;
    std::string file_path, algo_str, csv_path = "bench/results.csv";
    bool bench = false, no_diag = false, show_visited = false;

    for (int i = 2; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            return (i+1 < argc) ? argv[++i] : "";
        };
        if (a == "--rows")         rows         = std::stoi(next());
        else if (a == "--cols")    cols         = std::stoi(next());
        else if (a == "--walls")   walls        = std::stof(next());
        else if (a == "--seed")    seed         = (unsigned)std::stoul(next());
        else if (a == "--file")    file_path    = next();
        else if (a == "--algo")    algo_str    = next();
        else if (a == "--csv")     csv_path     = next();
        else if (a == "--trials")  trials       = std::stoi(next());
        else if (a == "--bench")   bench        = true;
        else if (a == "--no-diag") no_diag      = true;
        else if (a == "--show-visited") show_visited = true;
    }

    GridMap map = file_path.empty()
                ? random_grid(rows, cols, walls, seed)
                : load_grid_file(file_path);

    GridGraph gg = build_grid_graph(map, !no_diag);
    std::cout << "Grid " << map.rows() << "x" << map.cols()
              << "  nodes=" << gg.graph.num_nodes()
              << "  edges=" << gg.graph.num_edges() << "\n";

    if (gg.start == INVALID_NODE || gg.goal == INVALID_NODE) {
        std::cerr << "Error: no S or G in grid.\n"; return;
    }

    if (bench) {
        auto results = Benchmark::run(gg.graph, gg.start, gg.goal,
                                      trials, /*jps=*/true);
        Benchmark::print(results);
        Benchmark::export_csv(results, csv_path, "grid_" + std::to_string(rows)
                              + "x" + std::to_string(cols));
        return;
    }

    auto algo = algo_str.empty()
              ? std::make_unique<AStar>(Heuristic::Euclidean)
              : make_algo(algo_str);

    auto r = algo->find(gg.graph, gg.start, gg.goal);
    std::cout << algo_name(algo->algo())
              << "  visited=" << r.nodes_visited
              << "  cost="    << r.cost
              << "  time="    << r.time_ms << "ms\n\n";

    Visualiser::render(map, r.path, r.path, show_visited);
    Visualiser::legend();
}

// ── OSM mode ─────────────────────────────────────────────────────────────────
static void run_osm(int argc, char* argv[]) {
    if (argc < 3) { std::cerr << "Usage: pathfinder osm <file.osm>\n"; return; }
    std::string path = argv[2];

    bool bench = false;
    std::string csv_path = "bench/results.csv";
    int trials = 5;
    for (int i = 3; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--bench") bench = true;
        else if (a == "--csv" && i+1 < argc) csv_path = argv[++i];
        else if (a == "--trials" && i+1 < argc) trials = std::stoi(argv[++i]);
    }

    OSMParser parser;
    auto res = parser.parse(path);
    std::cout << "OSM graph: " << res.graph.num_nodes() << " nodes, "
              << res.graph.num_edges() << " edges\n";

    if (res.start == INVALID_NODE || res.goal == INVALID_NODE) {
        std::cerr << "Error: could not determine start/goal.\n"; return;
    }

    if (bench) {
        auto results = Benchmark::run(res.graph, res.start, res.goal,
                                      trials, false);
        Benchmark::print(results);
        Benchmark::export_csv(results, csv_path, "osm_" + path);
    } else {
        AStar astar;
        auto r = astar.find(res.graph, res.start, res.goal);
        std::cout << "A*  visited=" << r.nodes_visited
                  << "  cost=" << r.cost << "m"
                  << "  time=" << r.time_ms << "ms\n";
        if (!r.found) std::cout << "No path found.\n";
    }
}

int main(int argc, char* argv[]) {
    if (argc < 2) { print_usage(); return 0; }
    std::string mode = argv[1];

    try {
        if      (mode == "demo") run_demo();
        else if (mode == "grid") run_grid(argc, argv);
        else if (mode == "osm")  run_osm(argc, argv);
        else { print_usage(); return 1; }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
