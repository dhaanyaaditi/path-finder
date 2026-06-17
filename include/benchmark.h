#pragma once
#include "algorithms.h"
#include <vector>
#include <string>
#include <memory>
#include <iostream>
#include <fstream>
#include <iomanip>

struct BenchResult {
    std::string algo_name;
    uint32_t    nodes_visited;
    double      time_ms;
    float       path_cost;
    size_t      path_length;
    bool        found;
};

class Benchmark {
public:
    // Run all algorithms on a graph, multiple trials
    static std::vector<BenchResult> run(
        const Graph& g, NodeID start, NodeID goal,
        int trials = 5, bool include_jps = false)
    {
        std::vector<std::unique_ptr<PathfinderBase>> algos;
        algos.push_back(std::make_unique<BFS>());
        algos.push_back(std::make_unique<DFS>());
        algos.push_back(std::make_unique<Dijkstra>());
        algos.push_back(std::make_unique<AStar>(Heuristic::Euclidean));
        algos.push_back(std::make_unique<BiDijkstra>());
        if (include_jps && g.is_grid)
            algos.push_back(std::make_unique<JPS>());

        std::vector<BenchResult> results;

        for (auto& algo : algos) {
            // Warmup
            algo->find(g, start, goal);

            // Average over trials
            double total_ms = 0;
            uint32_t total_visited = 0;
            PathResult last;
            for (int t = 0; t < trials; t++) {
                last = algo->find(g, start, goal);
                total_ms      += last.time_ms;
                total_visited += last.nodes_visited;
            }

            results.push_back({
                algo_name(algo->algo()),
                (uint32_t)(total_visited / trials),
                total_ms / trials,
                last.cost,
                last.path.size(),
                last.found
            });
        }
        return results;
    }

    // Pretty-print to stdout
    static void print(const std::vector<BenchResult>& results) {
        std::cout << "\n"
                  << std::left  << std::setw(26) << "Algorithm"
                  << std::right << std::setw(14) << "Nodes visited"
                  << std::setw(12) << "Time (ms)"
                  << std::setw(12) << "Path cost"
                  << std::setw(10) << "Path len"
                  << "\n";
        std::cout << std::string(74, '-') << "\n";
        for (auto& r : results) {
            std::cout << std::left  << std::setw(26) << r.algo_name
                      << std::right << std::setw(14) << r.nodes_visited
                      << std::setw(12) << std::fixed << std::setprecision(3) << r.time_ms
                      << std::setw(12) << std::setprecision(1) << r.path_cost
                      << std::setw(10) << r.path_length;
            if (!r.found) std::cout << "  [no path]";
            std::cout << "\n";
        }
        std::cout << "\n";
    }

    // Export to CSV for Python plotting
    static void export_csv(const std::vector<BenchResult>& results,
                           const std::string& path,
                           const std::string& graph_label) {
        std::ofstream f(path, std::ios::app);
        if (!f) { std::cerr << "Cannot write " << path << "\n"; return; }
        // Header row if file is empty
        f.seekp(0, std::ios::end);
        if (f.tellp() == 0)
            f << "graph,algorithm,nodes_visited,time_ms,path_cost,path_length,found\n";
        for (auto& r : results) {
            f << graph_label << ","
              << r.algo_name << ","
              << r.nodes_visited << ","
              << std::fixed << std::setprecision(4) << r.time_ms << ","
              << r.path_cost << ","
              << r.path_length << ","
              << (r.found ? 1 : 0) << "\n";
        }
        std::cout << "[bench] Results appended to " << path << "\n";
    }
};
