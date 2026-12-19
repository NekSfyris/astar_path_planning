#include "MapIO.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;


static bool isFreeChar(char c)
{
    // in MovingAI maps '.' and 'G' are passable terrain and 'S' is swamp, which is also passable.
    // '@', 'O', 'T' and 'W' are obstacles
    return c == '.' || c == 'G' || c == 'S';
}

MapLoadResult loadMap(const std::string& path, Grid& grid)
{
    MapLoadResult result;

    std::ifstream file(path);
    if(!file)
    {
        result.error = "Cannot open " + path;
        return result;
    }

    int height = -1, width = -1;
    int startRow = -1, startCol = -1, goalRow = -1, goalCol = -1;

    // the header has one key and its values per line, up to the line that says map
    std::string line;
    bool foundMapKeyword = false;
    while(std::getline(file, line))
    {
        if(!line.empty() && line.back() == '\r')
            line.pop_back();

        std::istringstream ss(line);
        std::string key;
        if(!(ss >> key))
            continue; // empty line

        if(key == "map") { foundMapKeyword = true; break; }
        else if(key == "height") ss >> height;
        else if(key == "width") ss >> width;
        else if(key == "start") { if(ss >> startRow >> startCol) result.hasStart = true; }
        else if(key == "goal") { if(ss >> goalRow >> goalCol) result.hasGoal = true; }
        // "type" and unknown keys are ignored
    }

    if(!foundMapKeyword || height < 0 || width < 0)
    {
        result.error = "Not a valid .map file (missing height/width/map header)";
        return result;
    }
    if(height < MAP_MIN_SIZE || width < MAP_MIN_SIZE || height > MAP_MAX_SIZE || width > MAP_MAX_SIZE)
    {
        result.error = "Map size " + std::to_string(height) + "x" + std::to_string(width) +
                       " is outside the supported range " + std::to_string(MAP_MIN_SIZE) + "-" + std::to_string(MAP_MAX_SIZE);
        return result;
    }

    // the body has one line per map row
    std::vector<std::vector<bool>> cells(height, std::vector<bool>(width, false));
    for(int r = 0; r < height; r++)
    {
        if(!std::getline(file, line))
        {
            result.error = "Map ends early: expected " + std::to_string(height) + " rows, found " + std::to_string(r);
            return result;
        }
        if(!line.empty() && line.back() == '\r')
            line.pop_back();
        if(static_cast<int>(line.size()) < width)
        {
            result.error = "Row " + std::to_string(r) + " is shorter than the width " + std::to_string(width);
            return result;
        }
        for(int c = 0; c < width; c++)
            cells[r][c] = !isFreeChar(line[c]);
    }

    // start and goal only count if they are inside the map
    if(result.hasStart && !isValidCell(startRow, startCol, height, width)) result.hasStart = false;
    if(result.hasGoal && !isValidCell(goalRow, goalCol, height, width)) result.hasGoal = false;

    // everything parsed fine, so now the grid can be changed
    grid.resize(height, width);
    grid.cells = cells;
    if(result.hasStart)
    {
        grid.startCell = Cell(startRow, startCol, height, width);
        grid.setCellFree(startRow, startCol);
    }
    if(result.hasGoal)
    {
        grid.goalCell = Cell(goalRow, goalCol, height, width);
        grid.setCellFree(goalRow, goalCol);
    }

    result.ok = true;
    return result;
}

bool saveMap(const std::string& path, const Grid& grid, std::string& error)
{
    std::ofstream file(path);
    if(!file)
    {
        error = "Cannot write " + path;
        return false;
    }

    file << "type octile\n";
    file << "height " << grid.getNumRows() << "\n";
    file << "width " << grid.getNumColumns() << "\n";
    file << "start " << grid.startCell.row << " " << grid.startCell.col << "\n";
    file << "goal " << grid.goalCell.row << " " << grid.goalCell.col << "\n";
    file << "map\n";

    std::string row(grid.getNumColumns(), '.');
    for(int r = 0; r < grid.getNumRows(); r++)
    {
        for(int c = 0; c < grid.getNumColumns(); c++)
            row[c] = grid.cells[r][c] ? '@' : '.';
        file << row << "\n";
    }

    if(!file)
    {
        error = "Write failed for " + path;
        return false;
    }
    return true;
}

std::vector<std::string> listMaps(const std::string& folder)
{
    std::vector<std::string> names;

    std::error_code ec;
    fs::create_directories(folder, ec);

    for(const fs::directory_entry& entry : fs::directory_iterator(folder, ec))
    {
        if(entry.is_regular_file() && entry.path().extension() == ".map")
            names.push_back(entry.path().filename().string());
    }

    std::sort(names.begin(), names.end());
    return names;
}
