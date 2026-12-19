# path_planning
An interactive tool to build grid maps and watch path planners (A*, BFS, ...) search them step by step.

## System Results
![alt text](https://github.com/NekSfyris/path_planning/blob/main/results/sim_example.gif)

## Install
Install the Simple DirectMedia Layer (SDL) library on Linux:
```
sudo apt-get update
sudo apt-get install libsdl2-2.0
sudo apt-get install libsdl2-dev
```
The control panel uses [Dear ImGui](https://github.com/ocornut/imgui). CMake downloads it automatically the first time you configure the project, so the first `cmake` needs an internet connection.

## Build
While being inside the project folder:
```
mkdir build
cd build
cmake ../ -DCMAKE_BUILD_TYPE=Release
make
```

## Run
```
cd build
./path_planning
```
Everything is set from the control panel on the left of the window.

### Control panel
| Section | What it does |
|---|---|
| 1. Planner | Pick the planner. Switching planner after a run re-runs it on the same map |
| 2. Run | Start / Pause / Resume, single Step, Reset, search speed (steps per frame), corner-cutting option, live statistics |
| 3. Edit map | Tools: Obstacle, Erase, Start, Goal. Rectangle or Freehand brush. Drag the green/red squares to move start/goal. Right mouse button always erases |
| 4. Maps | Load a map from the `maps/` folder (double-click or *Load selected*), save the current map, create a new empty map of any size |
| Results on this map | Table comparing every run on the current map (expanded cells, path length, path cost, time) |

### Keyboard shortcuts
Click the grid window first; shortcuts are ignored while typing in a text box.

| Key | Action |
|---|---|
| `Space` / `Enter` | Start / Pause / Resume |
| `Right arrow` | One planner step |
| `R` | Reset the search (keeps the map) |
| `1` ... `5` | Select planner |
| `O` `E` `S` `G` | Obstacle / Erase / Start / Goal tool |
| `+` (`=`) / `-` | Faster / slower |
| `Ctrl+S` | Save the map |

Colours: dark blue = frontier (to be expanded), light blue = expanded, orange = current node, olive = final path, green = start, red = goal.

## Planners
| Key | Planner | Finds | How it searches |
|---|---|---|---|
| `1` | A* | Shortest path (distance) | Lowest cost-so-far + estimated cost-to-goal first |
| `2` | BFS | Fewest moves | Layer by layer from the start (FIFO queue) |
| `3` | DFS | Any path (usually long) | Deepest cell first (LIFO stack), backtracks at dead ends |
| `4` | Dijkstra | Shortest path (distance) | Lowest cost-so-far first, no heuristic |
| `5` | D* Lite | Shortest path (distance) | Backwards from the goal; repairs its result when the map changes |

**D\* Lite replanning:** after a D* Lite run, draw/erase obstacles or drag the start. Instead of starting over, D* Lite repairs the previous search and only re-processes the affected cells; the run shows as "D* Lite (replan)" in the results table. Moving the goal starts a fresh search.

## Maps
Maps live in the `maps/` folder as text files in the [MovingAI benchmark](https://movingai.com/benchmarks/grids.html) `.map` format, so benchmark maps can be dropped in and loaded directly:
```
type octile
height 80
width 80
start 5 5      (optional, row col, written by this tool)
goal 65 65     (optional, row col, written by this tool)
map
....@@@.....   (one line per row: '.' free, '@' blocked)
```
Sizes from 2x2 up to 1024x1024 are supported. Maps without start/goal lines get them placed automatically on the first free cells (top-left and bottom-right).

Included maps: `two_blocks_80x80`, `wall_with_gap_80x80`, `bug_trap_80x80`, `rooms_80x80`, `maze_41x41`, `islands_120x120`.

## Adding a planner
1. Create `include/planners/X.h` and `src/planners/X.cpp` with a class deriving from `Planner` (`initPlanner`, `step`, `getFrontierNodes`, `getExpandedNodes`, `name`).
2. Add one line to the table in `src/planners/PlannerRegistry.cpp` (key, label, description, hotkey). It then appears in the control panel.
3. Add the `.cpp` to `planning_core` in `CMakeLists.txt`.
4. Add it to `compareAll()` in `tests/test_planners.cpp`.
5. Optional, for incremental planners: override `supportsReplanning()` and `replan()` (see `DStarLite`).

## Unit tests
All planners are checked on 300 random maps and on every map in `maps/` (valid paths, A* / Dijkstra / D* Lite give the same optimal cost, BFS and DFS never beat it, all agree when there is no path), D* Lite replanning is checked against a fresh A* after random map edits and start moves, and maps are checked for a save/load round trip:
```
cd build
make
ctest --output-on-failure
```

### SDL tests
Compile the code with C++ compiler:
```
g++ -o sdl_test1 sdl_test1.cpp -I/usr/include/SDL2 -lSDL2 -lSDL2_image
g++ -o sdl_test2 sdl_test2.cpp -I/usr/include/SDL2 -lSDL2
```

Then run the executable:
```
./sdl_test1
```
