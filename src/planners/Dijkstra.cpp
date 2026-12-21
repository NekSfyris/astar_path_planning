#include "planners/Dijkstra.h"

#include <algorithm>


void Dijkstra::reset()
{
    Planner::reset();
    openHeap.clear();
    nodes.clear();
    status.clear();
    closedList.clear();
}

void Dijkstra::pushOpen(const std::shared_ptr<Node>& node, int index)
{
    openHeap.push_back({node->g, index});
    std::push_heap(openHeap.begin(), openHeap.end(), OpenEntryGreater());
}

void Dijkstra::initPlanner(const Cell& start, const Cell& goal)
{
    // clear any previous search
    reset();
    goalCell = goal;

    // one lookup slot per grid cell
    numColumns = grid->getNumColumns();
    const int numCells = grid->getNumRows() * numColumns;
    nodes.assign(numCells, nullptr);
    status.assign(numCells, UNSEEN);

    // the start goes into the open set with cost 0. There is no heuristic, so h stays 0 and f equals g
    std::shared_ptr<Node> startNode = std::make_shared<Node>(start.row, start.col, 0, 0, nullptr);
    const int startIndex = toIndex(start.row, start.col);
    nodes[startIndex] = startNode;
    status[startIndex] = OPEN;
    pushOpen(startNode, startIndex);

    state = EXPLORING;
}

void Dijkstra::step()
{
    if(state != EXPLORING)
        return;

    // Pop the open entry with the lowest cost. Entries that are no longer valid are stale and get
    // skipped. An entry is stale when its cell was closed already or a cheaper route was found
    // after the entry was pushed.
    bool found = false;
    OpenEntry best{};
    while(!openHeap.empty())
    {
        std::pop_heap(openHeap.begin(), openHeap.end(), OpenEntryGreater());
        best = openHeap.back();
        openHeap.pop_back();

        if(status[best.index] == OPEN && nodes[best.index]->g == best.g)
        {
            found = true;
            break;
        }
    }

    // the open set is empty, so every reachable cell was expanded without reaching the goal
    if(!found)
    {
        state = NO_PATH;
        return;
    }

    // close the current node, its cost from the start is now final
    currNode_ptr = nodes[best.index];
    status[best.index] = CLOSED;
    closedList.push_back(currNode_ptr);
    step_counter++;

    // the goal is only accepted when it leaves the open set, because only then is its cost final
    if(currNode_ptr->row == goalCell.row && currNode_ptr->col == goalCell.col)
    {
        goalNode_ptr = currNode_ptr;
        state = PATH_FOUND;
        return;
    }

    // relax every reachable neighbour
    for(const Node& neighbor : grid->getNeighborCells(currNode_ptr))
    {
        const int index = toIndex(neighbor.row, neighbor.col);

        if(status[index] == CLOSED)
            continue;

        // cost to reach the neighbour through the current node
        const int tentative_g_cost = currNode_ptr->g + calcCostEuclidean(currNode_ptr, neighbor);

        if(status[index] == UNSEEN)
        {
            // first time we reach this cell
            std::shared_ptr<Node> node = std::make_shared<Node>(neighbor.row, neighbor.col, tentative_g_cost, 0, currNode_ptr);
            node->f = node->g;

            nodes[index] = node;
            status[index] = OPEN;
            pushOpen(node, index);
        }
        else if(tentative_g_cost < nodes[index]->g)
        {
            // cheaper route to an open cell, so update it and push a fresh heap entry
            std::shared_ptr<Node>& node = nodes[index];
            node->g = tentative_g_cost;
            node->f = node->g;
            node->parent = currNode_ptr;
            pushOpen(node, index);
        }
    }
}

std::vector<std::shared_ptr<Node>> Dijkstra::getFrontierNodes() const
{
    // the heap may contain stale duplicates, so collect open cells from the lookup table
    std::vector<std::shared_ptr<Node>> frontier;
    for(size_t i = 0; i < status.size(); i++)
    {
        if(status[i] == OPEN)
            frontier.push_back(nodes[i]);
    }
    return frontier;
}
