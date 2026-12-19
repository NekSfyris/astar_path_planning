#include "planners/BFS.h"


void BFS::initPlanner(const Cell& start, const Cell& goal)
{
    reset();
    goalCell = goal;

    discovered.assign(grid->getNumRows(), std::vector<bool>(grid->getNumColumns(), false));

    // g holds the number of moves from the start. BFS uses no heuristic so h stays 0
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

    // the queue is empty, so every reachable cell was expanded without reaching the goal
    if(frontier.empty())
    {
        state = NO_PATH;
        return;
    }

    // take the oldest discovered node from the front of the queue. This is the only line that
    // makes this BFS, popping from the back instead would turn it into DFS.
    currNode_ptr = frontier.front();
    frontier.pop_front();
    expanded.push_back(currNode_ptr);

    for(const Node& neighbor : grid->getNeighborCells(currNode_ptr))
    {
        if(discovered[neighbor.row][neighbor.col])
            continue;
        discovered[neighbor.row][neighbor.col] = true;

        std::shared_ptr<Node> child = std::make_shared<Node>(neighbor.row, neighbor.col, currNode_ptr->g + 1, 0, currNode_ptr);

        // The goal test happens on discovery. In BFS the first time a cell is reached is already
        // through a route with the fewest moves, so the search can stop right here instead of
        // waiting a whole extra layer for the goal to be expanded.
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
