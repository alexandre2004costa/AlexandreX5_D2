# TSP Routing: Ocean Shipping & Urban Deliveries

A C++17 command-line tool that solves the Travelling Salesman Problem with four approaches:
an exact backtracking search, an MST-based approximation, simulated annealing and nearest neighbour.
It runs on graphs from 5 to 10,000 nodes.

<p align="center">
  <img src="docs/media/hero.gif" width="800" alt="Terminal demo: the four algorithms run on the stadiums graph. Backtracking finds 341, the triangular approximation 391.4, nearest neighbour 407.4 and simulated annealing 341.">
</p>

<p align="center"><sub>On the 11-node <i>stadiums</i> graph, simulated annealing matches the exact optimum (341) in about 0.02 s.
Backtracking needs about 0.8 s.</sub></p>

## About

Built for the second programming project of **Design of Algorithms (DA)** in the
Informatics and Computing Engineering bachelor's (L.EIC) at **FEUP**, University of Porto, in spring 2024.
We were a team of three: me and two classmates.

The brief: a shipping company and an urban-delivery service need the shortest closed route
that visits every location once and returns to the start. That is the TSP, which is NP-hard.
So the project compares an exact algorithm, which only works on small graphs, with
heuristics that scale to real-world graphs of thousands of nodes. It measures how close they get
to the best route and how fast they run.

## Features and usage

The program is menu-driven. You pick a dataset, then an algorithm. Each run prints the route,
its total distance and how long it took.

| Menu option | Algorithm | Notes |
|---|---|---|
| **2 – Backtracking** | Exact depth-first search over all tours, cutting branches that are already longer than the best tour | Optimal, but exponential. Only practical for the toy graphs |
| **3 – Triangular approximation** | Minimum spanning tree (Prim), then a preorder DFS walk of the tree | At most 2× the optimum when distances obey the triangle inequality |
| **4 – Other heuristics** | **Simulated annealing**: greedy starting tour, then random node swaps, sometimes accepting worse tours, with the temperature × 0.999 each step | Best tours of the heuristics on every fully connected graph |
| **5 – TSP in the real world** | Nearest neighbour from a **start node you choose**, backtracking at dead ends | For graphs that are not fully connected. Reports how many nodes it missed |

For fully connected and real-world graphs, the menu asks whether to load the node coordinates.
If you do and an edge is missing, the distance between two nodes is the
**Haversine** (great-circle) distance between their latitude and longitude.

Datasets offered by the menu:

- **Toy graphs:** `shipping` (14 nodes), `stadiums` (11), `tourism` (5 landmarks in Porto).
- **Fully connected graphs:** `edges_25` … `edges_900`.
- **Real-world graphs:** graphs 1 to 3, with about 1k, 5k and 10k nodes.

## Gallery

<table>
  <tr>
    <td width="50%"><img src="docs/media/screenshots/01-main-menu.png" alt="Main menu and toy-graph selection"></td>
    <td width="50%"><img src="docs/media/screenshots/02-algorithm-menu.png" alt="Algorithm menu"><br>
        <img src="docs/media/screenshots/03-backtracking-shipping.png" alt="Backtracking finds the optimal 86.7 tour on the shipping graph"></td>
  </tr>
  <tr>
    <td><img src="docs/media/screenshots/04-annealing-stadiums.png" alt="Simulated annealing reaches 341 on the stadiums graph"><br>
        <img src="docs/media/screenshots/05-nearest-neighbor-shipping.png" alt="Nearest neighbour from node 0 on the shipping graph, missing 3 nodes"></td>
    <td><img src="docs/media/diagrams/tourism-optimal-tour.png" alt="Optimal 2600 m tour through Carmo, Clérigos, Sé, Ponte D. Luís I and Bolsa"></td>
  </tr>
</table>

## Results

<img src="docs/media/diagrams/benchmark-fully-connected.png" width="900" alt="Two charts. Left: triangular approximation and nearest neighbour tours are 0.5–25% longer than simulated annealing. Right: annealing's running time grows to 1.1 s at 900 nodes, while the other two stay under 0.1 s.">

On fully connected graphs, **simulated annealing found the shortest tour every time**.
The MST approximation's tours were usually 6–11 % longer (3–25 % overall). The price is speed:
1.1 s at 900 nodes, against under 0.1 s for the other two.
On the toy graphs, annealing matched the exact backtracking optimum (2600 on tourism, 341 on stadiums).

<details>
<summary>Full numbers (from the team's presentation)</summary>

Tour length, with run time in seconds in brackets:

| Graph | Triangular approx. | Simulated annealing | Nearest neighbour |
|---|---|---|---|
| edges_25 | 361 276 (0) | **288 108** (0.07) | 300 952 (0) |
| edges_50 | 532 996 (0) | **478 524** (0.07) | 534 149 (0) |
| edges_75 | 624 037 (0) | **600 221** (0.08) | 613 487 (0) |
| edges_100 | 666 204 (0) | **604 397** (0.09) | 705 267 (0) |
| edges_200 | 892 867 (0) | **827 130** (0.13) | 848 895 (0) |
| edges_300 | 1.15 M (0) | **1.04 M** (0.19) | 1.10 M (0) |
| edges_400 | 1.32 M (0) | **1.28 M** (0.27) | 1.41 M (0) |
| edges_500 | 1.46 M (0.01) | **1.32 M** (0.38) | 1.37 M (0) |
| edges_600 | 1.61 M (0.02) | **1.48 M** (0.5) | 1.60 M (0.01) |
| edges_700 | 1.78 M (0.04) | **1.68 M** (0.7) | 1.72 M (0.02) |
| edges_800 | 1.88 M (0.05) | **1.72 M** (0.8) | 1.84 M (0.02) |
| edges_900 | 2.06 M (0.07) | **1.88 M** (1.1) | 1.89 M (0.03) |
| Real-world graph 1 (~1k nodes) | 1.10 M (0.08) | **970 709** (1.3) | 1.01 M (0.04) |
| Real-world graph 2 (~5k nodes) | 3.49 M (0.92) | – | – |
| Real-world graph 3 (~10k nodes) | 6.12 M (3) | – | – |

Times are from the 2024 test machine.

</details>

## Tech stack and technical highlights

- **C++17**, **CMake**, standard library only. Code comments are written for **Doxygen**.
- **Generic graph** (`Graph<T>`, `Vertex<T>`, `Edge<T>`): an `unordered_map` from id to vertex, plus adjacency lists.
  A mutable priority queue drives Prim's algorithm.
- **Simulated annealing**: the route starts as a greedy tour. Each step swaps two random stops and
  always accepts a shorter route. A longer one is accepted with probability `exp(-Δ/T)`, so the
  search can escape local minima early and settles as the temperature cools from 100 to 0.1.
- **Graphs that are not fully connected**: nearest neighbour keeps a stack of visited nodes and
  backtracks when it reaches a dead end. Where coordinates exist, missing edges use the Haversine distance.
- **Choosing the right tool**: the tables above show the trade-off. Backtracking is exact but
  exponential, the 2-approximation is instant but about 10 % worse, and annealing is best but slowest.

## Architecture

<img src="docs/media/diagrams/architecture.png" width="760" alt="Architecture: main.cpp and DisplayMenu call Data to load CSVs into Graph.h, and Menu runs the TSP algorithms using Graph.h and Haversine.">

```
├── main.cpp, DisplayMenu.*   text menus, timing and output
├── Data.*                    CSV loaders (edges, node coordinates) and dataset lookup
├── Menu.*                    the TSP algorithms
├── DataStructures/           Graph.h, MutablePriorityQueue.h, Harvesine.* (Haversine distance)
├── data/toy-graphs/          shipping.csv, stadiums.csv, tourism.csv
├── html/, latex/             generated Doxygen documentation
└── docs/                     presentation, media, portfolio metadata
```

## Build and run

You need a C++17 compiler and CMake ≥ 3.24. Tested on macOS (Apple clang) in 2026.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/Projeto2
```

Pick **1 → Toy-Graphs** to try it. The toy datasets are in the repo.

> **About the datasets:** the course's *fully connected* (`edges_25.csv` … `edges_900.csv`, `nodes.csv`) and
> *real-world* (`edges1-3.csv`, `nodes1-3.csv`) datasets were never committed, and they're no longer available.
> Choosing them prints a "could not open" message and goes back to the menu.
> If you have the files, put them in `data/fully-connected/` or `data/real-world/`, or in the folder you run the program from.

Known limitations of the original code:

- The printed path always ends in `0`, even when nearest neighbour starts from another node.
- The triangular approximation reuses state left over from earlier runs in the same session, so its result
  can differ between runs on the same graph (for example 391.4 or 368.9 on stadiums).

## Credits

Group project with Beatriz and Sofia, Group 3 of class 2L.EIC04. Effort was split evenly (34 / 33 / 33 %).

**My role (Alexandre Costa):**
- Nearest neighbour with backtracking for graphs that are not fully connected.
- The greedy starting tour used by simulated annealing.
- The triangular approximation, with Beatriz.
- The Haversine fallback for missing edges.
- Most of the integration and merging.

The simulated annealing approach, my greedy start combined with Sofia's random-swap annealing loop, is the part I'm proudest of.

Beatriz worked on the triangular approximation, the timing and menus, and the Doxygen documentation.
Sofia worked on backtracking, 2-opt, the random-swap annealing loop and the dataset menus.

## Links

- Presentation slides (Portuguese): [docs/presentation.pdf](docs/presentation.pdf)
- Demo clip: [docs/media/clips/demo-stadiums-28s.mp4](docs/media/clips/demo-stadiums-28s.mp4)
- API documentation (Doxygen): [html/index.html](html/index.html)
