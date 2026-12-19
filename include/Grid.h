#ifndef GRID_H
#define GRID_H

#include <vector>
#include <memory>

#include "Cell.h"
#include "utils.h"


class Grid {
public:
    Grid(); // default constructor
    Grid(int numRows, int numColumns); // constructor with a custom grid size

    std::vector<std::vector<bool>> cells; // 2D grid, true = blocked
    int numRows;
    int numColumns;

    // start and goal Cell
    Cell startCell;
    Cell goalCell;

    // When this is false, which is the default, a diagonal move may not squeeze between
    // two obstacles that only touch at a corner or clip the corner of an obstacle.
    bool allowCornerCutting = false;

    std::vector<Node> getNeighborCells(std::shared_ptr<Node> node) const; // get all reachable neighbours of current node
    bool isCellBlocked(int row, int col) const; // check if a cell is blocked, cells outside the grid count as blocked
    void setCellBlocked(int row, int col); // set status of cell to blocked
    void setCellFree(int row, int col); // set status of cell to free
    void clearObstacles(); // make every cell free
    void resize(int newRows, int newColumns); // new empty grid of the given size
    int getNumRows() const; // get number of rows in 2D grid
    int getNumColumns() const; // get number of cols in 2D grid

private:

};

#endif
