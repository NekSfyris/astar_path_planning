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


### Keyboard shortcuts
Click the grid window first, shortcuts are ignored while typing in a text box.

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
| `5` | D* Lite | Shortest path (distance) | Backwards from the goal, repairs its result when the map changes |

**D\* Lite replanning:** after a D* Lite run, draw/erase obstacles or drag the start. Instead of starting over, D* Lite repairs the previous search and only re-processes the affected cells, the run shows as "D* Lite (replan)" in the results table. Moving the goal starts a fresh search.

## Maps
Maps live in the `maps/` folder as text files in the [MovingAI benchmark](https://movingai.com/benchmarks/grids.html) `.map` format, so benchmark maps can be dropped in and loaded directly.


## Unit tests
All planners are checked on 300 random maps and on every map in `maps/` (valid paths, A* / Dijkstra / D* Lite give the same optimal cost, BFS and DFS never beat it, all agree when there is no path), D* Lite replanning is checked against a fresh A* after random map edits and start moves, and maps are checked for a save/load round trip:
```
cd build
make
ctest --output-on-failure
```
s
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
