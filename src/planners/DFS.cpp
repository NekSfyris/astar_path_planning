#include "planners/DFS.h"


void DFS::initPlanner(const Cell& start, const Cell& goal)
{
    reset();
    goalCell = goal;

    visited.assign(grid->getNumRows(), std::vector<bool>(grid->getNumColumns(), false));

    // g holds the number of moves from the start. It is only informative, DFS does not use it
    stack.push_back(std::make_shared<Node>(start.row, start.col, 0, 0, nullptr));
    state = EXPLORING;
}

void DFS::step()
{
    if(state != EXPLORING)
        return;

    // Take the newest node from the stack. A cell can be on the stack more than once, since
    // different neighbours may push it before it is expanded, so copies of cells that were
    // already expanded are skipped.
    while(!stack.empty() && visited[stack.back()->row][stack.back()->col])
        stack.pop_back();

    // the stack is empty, so every reachable cell was expanded without reaching the goal
    if(stack.empty())
    {
        state = NO_PATH;
        return;
    }

    currNode_ptr = stack.back();
    stack.pop_back();
    visited[currNode_ptr->row][currNode_ptr->col] = true;
    expanded.push_back(currNode_ptr);
    step_counter++;

    // goal test when the cell is expanded. The parent pointers then hold the
    // exact branch DFS followed from the start to here
    if(currNode_ptr->row == goalCell.row && currNode_ptr->col == goalCell.col)
    {
        goalNode_ptr = currNode_ptr;
        state = PATH_FOUND;
        return;
    }

    // Push unvisited neighbours in reverse order, so the first neighbour in the
    // grid's movement list ends on top of the stack and is explored next
    std::vector<Node> neighbors = grid->getNeighborCells(currNode_ptr);
    for(auto it = neighbors.rbegin(); it != neighbors.rend(); ++it)
    {
        if(visited[it->row][it->col])
            continue;
        stack.push_back(std::make_shared<Node>(it->row, it->col, currNode_ptr->g + 1, 0, currNode_ptr));
    }
}

std::vector<std::shared_ptr<Node>> DFS::getFrontierNodes() const
{
    // the stack can hold several copies of one cell, so each waiting cell is reported once
    std::vector<std::shared_ptr<Node>> frontier;
    if(visited.empty())
        return frontier;
    std::vector<std::vector<bool>> listed(visited.size(), std::vector<bool>(visited[0].size(), false));
    for(const std::shared_ptr<Node>& n : stack)
    {
        if(visited[n->row][n->col] || listed[n->row][n->col])
            continue;
        listed[n->row][n->col] = true;
        frontier.push_back(n);
    }
    return frontier;
}

void DFS::reset()
{
    Planner::reset();
    stack.clear();
    expanded.clear();
    visited.clear();
}
