#include "planners/BFS.h"


void BFS::initPlanner(const Cell& start, const Cell& goal)
{
    reset();
    goalCell = goal;

    discovered.assign(grid->getNumRows(), std::vector<bool>(grid->getNumColumns(), false));

    // g counts the moves from the start and h is always 0 since BFS has no heuristic
    std::shared_ptr<Node> startNode = std::make_shared<Node>(start.row, start.col, 0, 0, nullptr);
    discovered[start.row][start.col] = true;

    if(start.row == goal.row && start.col == goal.col)
    {
        goalNode_ptr = startNode;
        state = PATH_FOUND;
        return;
    }

    frontier.push_back(startNode);
    state = EXPLORING;
}

void BFS::step()
{
    if(state != EXPLORING)
        return;

    // queue exhausted: every reachable cell was expanded without meeting the goal
    if(frontier.empty())
    {
        state = NO_PATH;
        return;
    }

    // take the OLDEST discovered node (FIFO). This is the only line that
    // makes this BFS; popping from the back instead would make it a DFS.
    currNode_ptr = frontier.front();
    frontier.pop_front();
    expanded.push_back(currNode_ptr);

    for(const Node& neighbor : grid->getNeighborCells(currNode_ptr))
    {
        if(discovered[neighbor.row][neighbor.col])
            continue;
        discovered[neighbor.row][neighbor.col] = true;

        std::shared_ptr<Node> child = std::make_shared<Node>(neighbor.row, neighbor.col, currNode_ptr->g + 1, 0, currNode_ptr);

        // Goal test on discovery: in BFS the first time a cell is reached is
        // already through a fewest-moves route, so we can stop right here
        // instead of waiting a whole extra layer for it to be expanded.
        if(neighbor.row == goalCell.row && neighbor.col == goalCell.col)
        {
            goalNode_ptr = child;
            state = PATH_FOUND;
            step_counter++;
            return;
        }

        frontier.push_back(child);
    }

    step_counter++;
}

std::vector<std::shared_ptr<Node>> BFS::getFrontierNodes() const
{
    return std::vector<std::shared_ptr<Node>>(frontier.begin(), frontier.end());
}

std::vector<std::shared_ptr<Node>> BFS::getExpandedNodes() const
{
    return expanded;
}

void BFS::reset()
{
    Planner::reset();
    frontier.clear();
    expanded.clear();
    discovered.clear();
}
