#pragma once
#include "graph.h"
#include "common.h"
#include <string>
#include <vector>
#include <set>
#include <iostream>

/*  Renders the grid and path in the terminal using box-drawing chars.
 *  Example output (20x20 grid):
 *
 *   ┌────────────────────┐
 *   │S . . # . . . . . G│
 *   │. # . # . # . . . .│
 *   │. # . . . . # # . .│
 *   ...
 *   └────────────────────┘
 *
 *  Legend:
 *    S = start   G = goal
 *    * = path    # = wall
 *    . = open    + = visited (debug mode)
 */
class Visualiser {
public:
    static void render(const GridMap& map,
                       const std::vector<NodeID>& path,
                       const std::vector<NodeID>& visited = {},
                       bool show_visited = false)
    {
        int R = map.rows(), C = map.cols();
        std::set<NodeID> path_set(path.begin(), path.end());
        std::set<NodeID> vis_set(visited.begin(), visited.end());

        // Top border
        std::cout << "\u250c";
        for (int c = 0; c < C*2-1; c++) std::cout << "\u2500";
        std::cout << "\u2510\n";

        for (int r = 0; r < R; r++) {
            std::cout << "\u2502";
            for (int c = 0; c < C; c++) {
                NodeID id = GridGraph::node_id(r, c, C);
                char cell = map.at(r, c);

                if (c > 0) std::cout << " ";

                if (path_set.count(id))          std::cout << "\033[32m*\033[0m"; // green path
                else if (cell == 'S')            std::cout << "\033[33mS\033[0m"; // yellow start
                else if (cell == 'G')            std::cout << "\033[31mG\033[0m"; // red goal
                else if (cell == '#')            std::cout << "\033[90m#\033[0m"; // dark wall
                else if (show_visited &&
                         vis_set.count(id))      std::cout << "\033[34m+\033[0m"; // blue visited
                else                             std::cout << ".";
            }
            std::cout << "\u2502\n";
        }

        // Bottom border
        std::cout << "\u2514";
        for (int c = 0; c < C*2-1; c++) std::cout << "\u2500";
        std::cout << "\u2518\n";
    }

    // Print a legend
    static void legend() {
        std::cout << "  \033[33mS\033[0m start  "
                  << "\033[31mG\033[0m goal  "
                  << "\033[32m*\033[0m path  "
                  << "\033[90m#\033[0m wall  "
                  << "\033[34m+\033[0m visited\n\n";
    }

    // Render comparison: show two paths side by side
    static void compare(const GridMap& map,
                        const std::vector<NodeID>& path_a,
                        const std::string& label_a,
                        const std::vector<NodeID>& path_b,
                        const std::string& label_b)
    {
        int C = map.cols();
        int pad = std::max((int)label_a.size(), (int)label_b.size());
        std::cout << std::string(pad/2, ' ') << label_a << "\n";
        render(map, path_a);
        std::cout << std::string(pad/2, ' ') << label_b << "\n";
        render(map, path_b);
    }
};
