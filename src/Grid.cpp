#include "Grid.h"


Grid::Grid() : numRows(80), numColumns(80)
{
    // Initialize the grid with the specified number of rows and columns
    cells.resize(numRows, std::vector<bool>(numColumns, false));
}


Grid::Grid(int numRows, int numColumns) : numRows(numRows), numColumns(numColumns)
{
    // Initialize the grid with the specified number of rows and columns
    cells.resize(numRows, std::vector<bool>(numColumns, false));
}


std::vector<Node> Grid::getNeighborCells(std::shared_ptr<Node> node) const
{
    std::vector<Node> neighbor_cells;
    neighbor_cells.reserve(8);
    const int curr_x = node->row;
    const int curr_y = node->col;

    // moves from the current node to its neighbours, the four straight ones and the four diagonals
    const int movements[8][2] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}, // up, down, left, right
                                 {-1, -1}, {1, -1}, {-1, 1}, {1, 1}}; // diagonals

    // for all neighbor movements
    for(int i = 0; i < 8; i++)
    {
        int dx = movements[i][0];
        int dy = movements[i][1];
        int newX = curr_x + dx;
        int newY = curr_y + dy;

        // new movement must be within the grid bounds and not blocked
        if(!isValidCell(newX, newY, numRows, numColumns) || isCellBlocked(newX, newY))
            continue;

        // a diagonal move needs both cells it passes next to be free, otherwise it cuts a corner
        if(!allowCornerCutting && dx != 0 && dy != 0)
        {
            if(isCellBlocked(curr_x + dx, curr_y) || isCellBlocked(curr_x, curr_y + dy))
                continue;
        }

        // The grid only reports which cells are reachable. Each planner computes its own
        // g and h costs for them, so they start at 0 here.
        neighbor_cells.push_back(Node(newX, newY, 0, 0, nullptr));
    }

    return neighbor_cells;
}



bool Grid::isCellBlocked(int row, int col) const
{
    // Check if the provided cell is within bounds
    if(isValidCell(row, col, numRows, numColumns))
    {
        return cells[row][col];
    }

    // out of grid cells are considered blocked
    return true;
}

void Grid::setCellBlocked(int row, int col)
{
    // Check if the provided cell is within bounds
    if(isValidCell(row, col, numRows, numColumns))
    {
        cells[row][col] = true;
    }
}

void Grid::setCellFree(int row, int col)
{
    if(isValidCell(row, col, numRows, numColumns))
    {
        cells[row][col] = false;
    }
}

void Grid::clearObstacles()
{
    cells.assign(numRows, std::vector<bool>(numColumns, false));
}

void Grid::resize(int newRows, int newColumns)
{
    numRows = newRows;
    numColumns = newColumns;
    cells.assign(numRows, std::vector<bool>(numColumns, false));
}

int Grid::getNumRows() const
{
    return numRows;
}

int Grid::getNumColumns() const
{
    return numColumns;
}
