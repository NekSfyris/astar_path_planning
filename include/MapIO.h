#ifndef MAP_IO_H
#define MAP_IO_H

#include <string>
#include <vector>

#include "Grid.h"


// Map files use the MovingAI benchmark .map text format, so the public benchmark
// maps from movingai.com/benchmarks/grids.html load without any conversion.
//
//   type octile
//   height 80
//   width 80
//   start 5 5
//   goal 65 65
//   map
//   ....@@@.....
//
// Each row of the map is one line of text. The characters '.', 'G' and 'S' are free cells
// and anything else is an obstacle. The start and goal lines are optional and hold a row
// and a column. This tool writes them, while plain MovingAI files leave them out and the
// tool places start and goal by itself.

struct MapLoadResult {
    bool ok = false;
    bool hasStart = false;
    bool hasGoal = false;
    std::string error;
};

constexpr int MAP_MIN_SIZE = 2;
constexpr int MAP_MAX_SIZE = 1024;

// Load a map file into the grid and resize it. If loading fails the grid is left untouched.
MapLoadResult loadMap(const std::string& path, Grid& grid);

// Save the obstacles, start and goal of the grid to a map file. Returns false and fills error on failure.
bool saveMap(const std::string& path, const Grid& grid, std::string& error);

// Sorted file names of all .map files in a folder. The folder is created if it is missing.
std::vector<std::string> listMaps(const std::string& folder);

#endif
