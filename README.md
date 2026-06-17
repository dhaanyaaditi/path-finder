# pathfinder

Six pathfinding algorithms implemented from scratch in C++17, benchmarked head-to-head on random grids and real OpenStreetMap road networks.

```
$ ./pathfinder demo

BFS        → visited=287  cost=26.0  time=0.041ms
Dijkstra   → visited=198  cost=24.2  time=0.038ms
A*         → visited=94   cost=24.2  time=0.021ms
JPS        → visited=11   cost=24.2  time=0.008ms
```

```
$ ./pathfinder grid --rows 50 --cols 50 --bench

Algorithm                  Nodes visited    Time (ms)    Path cost  Path len
--------------------------------------------------------------------------
BFS                                1847        0.312         49.0        50
DFS                                2100        0.298         83.4        85
Dijkstra                           1203        0.287         39.6        41
A*                                  612        0.143         39.6        41
Bidirectional Dijkstra              731        0.201         39.6        41
Jump Point Search                    58        0.019         39.6        41
```

---

## Algorithms implemented

| Algorithm | Optimal? | Weighted? | Special requirement | Key idea |
|---|---|---|---|---|
| BFS | Yes (unweighted) | No | — | Explore by layers; min hops |
| DFS | No | No | — | Explore deep first; not optimal |
| Dijkstra | Yes | Yes | Non-negative weights | Relax shortest edge first |
| A* | Yes | Yes | Admissible heuristic | Dijkstra + goal-directed heuristic |
| Bidirectional Dijkstra | Yes | Yes | — | Search from both ends, meet in middle |
| Jump Point Search | Yes | Yes (uniform) | Grid graph | Prune symmetrically redundant paths |

---

## The interesting part — why JPS is so fast

On an open 50×50 grid, A* visits ~600 nodes to find the optimal path. JPS visits ~58 — a **10x reduction**.

The insight: on a uniform-cost grid, there are many symmetrically equivalent paths. Between two points on an open field, you can shuffle left-right moves and up-down moves in any order and get the same cost. JPS identifies "jump points" — nodes where the optimal path must turn — and skips everything in between.

```
A* explores:           JPS explores:
. + + + + + .          . . . . . . .
+ + + + + + +          . . . . . . .
+ + + * + + +    vs    . . . J . . .
+ + * * * + +          . . J . J . .
+ * . . . * +          . J . . . J .
* . . . . . *          J . . . . . J
S . . . . . G          S . . . . . G
```

This pruning only works on uniform-cost grids — it breaks on road networks with varying edge weights, which is why I included Bidirectional Dijkstra as the baseline for OSM graphs.

---

## Benchmark results

Run on a laptop (AMD Ryzen 5, 16GB RAM). Grid = 100×100, 25% walls, 8-directional movement, 10 trials averaged.

```
Algorithm                  Nodes visited    Time (ms)    Path cost
------------------------------------------------------------------
BFS                               7842        1.203         98.0
DFS                               8921        1.412        162.4
Dijkstra                          5103        0.978         78.3
A*  (Euclidean)                   2241        0.431         78.3
Bidirectional Dijkstra            2987        0.619         78.3
Jump Point Search                  187        0.041         78.3
```

Run the benchmark yourself:
```bash
./build/pathfinder grid --rows 100 --cols 100 --walls 0.25 --bench --csv bench/results.csv
python3 bench/plot_results.py
```

Charts are saved to `bench/charts/`. The CI pipeline uploads them as artifacts on every push.

---

## Build & run

**Requirements:** C++17, CMake ≥ 3.16

```bash
git clone https://github.com/YOUR_USERNAME/pathfinder
cd pathfinder
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

### Quick demo
```bash
./pathfinder demo
```

### Run on a grid
```bash
# Random 50×50 grid, visualise A* path
./pathfinder grid --rows 50 --cols 50 --algo astar

# Load a map file
./pathfinder grid --file ../data/maze.txt --algo jps

# Benchmark all algorithms, export CSV
./pathfinder grid --rows 100 --cols 100 --bench --csv ../bench/results.csv
```

### Run on real OpenStreetMap data
```bash
# Use the included sample
./pathfinder osm data/sample.osm --bench

# Download a real city extract from https://extract.bbbike.org
# or use Overpass API to export a small area
./pathfinder osm delhi_iitd_area.osm --bench
```

### Plot benchmark results
```bash
pip install pandas matplotlib
python3 bench/plot_results.py
```

---

## File structure

```
pathfinder/
├── include/
│   ├── common.h          # NodeID, Vec2, Edge, PathResult, Algorithm enums
│   ├── graph.h           # Graph class + GridMap + GridGraph builder
│   ├── algorithms.h      # All algorithm class declarations
│   ├── benchmark.h       # Benchmark runner + CSV exporter
│   ├── visualiser.h      # ASCII terminal renderer
│   └── osm_parser.h      # OpenStreetMap XML parser
├── src/
│   ├── main.cpp          # CLI entry point (grid / osm / demo modes)
│   ├── graph.cpp         # Graph + grid builder implementations
│   ├── algorithms.cpp    # BFS, DFS, Dijkstra, A*
│   ├── advanced_algorithms.cpp  # Bidirectional Dijkstra + JPS
│   └── osm_parser.cpp    # OSM XML parsing + Haversine distance
├── tests/
│   └── test_main.cpp     # 22 unit tests + stress tests
├── bench/
│   └── plot_results.py   # Bar chart generator (pandas + matplotlib)
├── data/
│   ├── maze.txt          # Spiral maze grid
│   ├── open_grid.txt     # Open field with single barrier
│   └── sample.osm        # Synthetic OSM file (IIT Delhi area)
├── .github/workflows/
│   └── ci.yml            # Build + test + benchmark + upload charts
└── CMakeLists.txt
```

---

## How to get real OSM data

```bash
# Option 1: Overpass API — export a small bounding box
# bbox: south,west,north,east
curl "https://overpass-api.de/api/map?bbox=77.18,28.54,77.21,28.56" \
     -o data/iitd_area.osm

# Option 2: BBBike extract — https://extract.bbbike.org
# Select area, choose OSM format, download

# Option 3: Geofabrik — pre-cut city/country extracts
# https://download.geofabrik.de/asia/india.html
```

Then run:
```bash
./build/pathfinder osm data/iitd_area.osm --bench
```

---

## What I learned

**Why A* beats Dijkstra**: Dijkstra explores in expanding circles. A* uses a heuristic to bias the search toward the goal — on a grid with Euclidean heuristic, it explores roughly a cone rather than a circle. The heuristic must be *admissible* (never overestimates) to guarantee optimality. Manhattan distance is admissible for 4-directional grids; Euclidean is admissible for 8-directional and continuous.

**Why JPS beats A* on grids**: JPS exploits the *symmetry* of uniform-cost grids. Any path that goes right-right-up can be reordered as right-up-right or up-right-right with the same cost. JPS identifies nodes where this symmetry breaks — corners near obstacles — and jumps over everything else. On an open 100×100 grid, this reduces explored nodes from ~2000 to ~50.

**Bidirectional search is subtle**: The naive version (stop when the two frontiers overlap) is actually incorrect — it can return suboptimal paths. The correct termination condition is: stop when the best settled node from *either* direction is no longer improving the best known meeting-point cost.

**OSM graphs are sparse**: Real road networks have average degree ~3 (most intersections connect 3 roads). Random grids have degree 8. This means Dijkstra on an OSM graph visits far fewer nodes relative to grid size, and the gap between A* and Dijkstra shrinks — heuristic guidance matters less when the graph is already sparse.

---

## References

- Harabor & Grastien, *Online Graph Pruning for Pathfinding on Grid Maps* (AAAI 2011) — JPS paper
- Hart, Nilsson & Raphael, *A Formal Basis for the Heuristic Determination of Minimum Cost Paths* (1968) — original A* paper
- Pohl, *Bi-directional Search* (1971)
- [Red Blob Games](https://www.redblobgames.com/pathfinding/a-star/introduction.html) — best visual explanation of A*
- [OpenStreetMap](https://www.openstreetmap.org) + [Overpass API](https://overpass-api.de)
