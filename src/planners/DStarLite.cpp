#include "planners/DStarLite.h"

#include <algorithm>
#include <cstdlib>


// a + b without overflowing past "infinity"
static int addCost(int a, int b, int inf)
{
    if(a >= inf || b >= inf)
        return inf;
    return std::min(a + b, inf);
}

static int octile(int r0, int c0, int r1, int c1)
{
    const int dr = std::abs(r1 - r0);
    const int dc = std::abs(c1 - c0);
    return 10 * std::max(dr, dc) + 4 * std::min(dr, dc);
}


// Helpers

int DStarLite::heuristic(int index) const
{
    return octile(startCell.row, startCell.col, rowOf(index), colOf(index));
}

DStarLite::Key DStarLite::calculateKey(int index) const
{
    // The key is a pair. The first part is the smaller of g and rhs plus the heuristic from the
    // start plus km, and it works like f in A*. The second part is the smaller of g and rhs and breaks ties.
    const int m = std::min(g[index], rhs[index]);
    if(m >= INF)
        return {INF, INF};
    return {addCost(addCost(m, heuristic(index), INF), km, INF), m};
}

int DStarLite::edgeCost(int from, int to) const
{
    const bool diagonal = (rowOf(from) != rowOf(to)) && (colOf(from) != colOf(to));
    return diagonal ? 14 : 10;
}

std::vector<int> DStarLite::neighborsOf(int index) const
{
    std::vector<int> result;
    const int r = rowOf(index), c = colOf(index);

    // a blocked cell has no edges
    if(grid->isCellBlocked(r, c))
        return result;

    // same neighbour rules as every other planner for bounds, obstacles and corner cutting
    for(const Node& n : grid->getNeighborCells(std::make_shared<Node>(r, c, 0, 0, nullptr)))
        result.push_back(toIndex(n.row, n.col));
    return result;
}

void DStarLite::insert(int index)
{
    const Key key = calculateKey(index);
    inQueue[index] = 1;
    queuedKey[index] = key;
    heap.push_back({key, index});
    std::push_heap(heap.begin(), heap.end(), QueueEntryGreater());
}

DStarLite::Key DStarLite::topKey()
{
    // Removing or rekeying a cell only flips inQueue and queuedKey. Its old heap entries stay
    // behind and are thrown away here once they reach the top.
    while(!heap.empty())
    {
        const QueueEntry& top = heap.front();
        if(inQueue[top.index] && queuedKey[top.index] == top.key)
            return top.key;
        std::pop_heap(heap.begin(), heap.end(), QueueEntryGreater());
        heap.pop_back();
    }
    return {INF, INF};
}

void DStarLite::updateVertex(int index)
{
    // rhs is the best cost to a neighbour plus the g of that neighbour. The goal is fixed at 0
    if(index != goalIndex)
    {
        int best = INF;
        for(int n : neighborsOf(index))
            best = std::min(best, addCost(edgeCost(index, n), g[n], INF));
        rhs[index] = best;
    }

    // take it out of the queue, and put it back only if it is inconsistent
    inQueue[index] = 0;
    if(g[index] != rhs[index])
        insert(index);
}

bool DStarLite::searchDone()
{
    // ComputeShortestPath runs while something in the queue could still lower the
    // start's cost, or the start itself is inconsistent
    return !(topKey() < calculateKey(startIndex) || rhs[startIndex] != g[startIndex]);
}


// Planner interface

void DStarLite::reset()
{
    Planner::reset();
    g.clear();
    rhs.clear();
    inQueue.clear();
    queuedKey.clear();
    heap.clear();
    expanded.clear();
    km = 0;
    startIndex = goalIndex = -1;
}

void DStarLite::initPlanner(const Cell& start, const Cell& goal)
{
    reset();

    rows = grid->getNumRows();
    cols = grid->getNumColumns();
    const int numCells = rows * cols;
    g.assign(numCells, INF);
    rhs.assign(numCells, INF);
    inQueue.assign(numCells, 0);
    queuedKey.assign(numCells, Key{INF, INF});

    startCell = start;
    lastStart = start;
    goalCell = goal;
    startIndex = toIndex(start.row, start.col);
    goalIndex = toIndex(goal.row, goal.col);

    // the search starts at the goal. Its rhs is 0, so it is the only inconsistent cell
    rhs[goalIndex] = 0;
    insert(goalIndex);

    state = EXPLORING;
}

void DStarLite::step()
{
    if(state != EXPLORING)
        return;

    if(searchDone())
    {
        finishSearch();
        return;
    }

    // pop the cell with the smallest key. topKey has already dropped the stale entries
    std::pop_heap(heap.begin(), heap.end(), QueueEntryGreater());
    const QueueEntry entry = heap.back();
    heap.pop_back();
    const int u = entry.index;
    inQueue[u] = 0;
    step_counter++;

    const Key kOld = entry.key;
    const Key kNew = calculateKey(u);
    currNode_ptr = std::make_shared<Node>(rowOf(u), colOf(u), std::min(g[u], rhs[u]), 0, nullptr);

    if(kOld < kNew)
    {
        // the cell was queued before the start moved and km grew, so put it back with its current key
        insert(u);
    }
    else if(g[u] > rhs[u])
    {
        // Overconsistent, a cheaper route to the goal was found. Accept it just like an A* expansion
        // and let the neighbours recompute their rhs through this cell
        g[u] = rhs[u];
        expanded.push_back(currNode_ptr);
        for(int n : neighborsOf(u))
            updateVertex(n);
    }
    else
    {
        // Underconsistent, the old route got more expensive, for example because an obstacle appeared.
        // Forget it by setting g to infinity and let this cell and its neighbours find a new route
        g[u] = INF;
        expanded.push_back(currNode_ptr);
        for(int n : neighborsOf(u))
            updateVertex(n);
        updateVertex(u);
    }

    if(searchDone())
        finishSearch();
}

void DStarLite::finishSearch()
{
    if(g[startIndex] >= INF)
    {
        state = NO_PATH;
        return;
    }

    // Walk from the start to the neighbour with the lowest move cost plus cost to goal, again
    // and again until the goal. The path is built as a Node chain so that getPath of the base
    // class, which follows parent pointers, returns it in order.
    std::shared_ptr<Node> node = std::make_shared<Node>(startCell.row, startCell.col, g[startIndex], 0, nullptr);
    int current = startIndex;
    int guard = rows * cols;
    while(current != goalIndex && guard-- > 0)
    {
        int best = -1;
        int bestCost = INF;
        for(int n : neighborsOf(current))
        {
            const int c = addCost(edgeCost(current, n), g[n], INF);
            if(c < bestCost)
            {
                bestCost = c;
                best = n;
            }
        }
        if(best < 0)
            break;
        node = std::make_shared<Node>(rowOf(best), colOf(best), g[best], 0, node);
        current = best;
    }

    if(current != goalIndex)
    {
        state = NO_PATH;
        return;
    }

    goalNode_ptr = node;
    state = PATH_FOUND;
}

bool DStarLite::replan(const Cell& newStart, const std::vector<Cell>& changed)
{
    // nothing to repair if no search was ever run on this map
    if(g.empty() || grid->getNumRows() != rows || grid->getNumColumns() != cols)
        return false;

    // The robot moved, so the heuristic is now measured from a new start. Instead of rekeying the
    // whole queue, km is added to every new key and the keys stay comparable.
    if(newStart.row != startCell.row || newStart.col != startCell.col)
    {
        km += octile(lastStart.row, lastStart.col, newStart.row, newStart.col);
        lastStart = newStart;
        startCell = newStart;
        startIndex = toIndex(newStart.row, newStart.col);
    }

    // A blocked or freed cell changes its own edges and the edges of its 8 neighbours, including
    // the corner cutting ones, so all of them recompute their rhs
    for(const Cell& c : changed)
    {
        for(int dr = -1; dr <= 1; dr++)
        {
            for(int dc = -1; dc <= 1; dc++)
            {
                const int r = c.row + dr, col = c.col + dc;
                if(isValidCell(r, col, rows, cols))
                    updateVertex(toIndex(r, col));
            }
        }
    }

    // continue the same search, only the repair work is shown and counted
    expanded.clear();
    step_counter = 0;
    currNode_ptr = nullptr;
    goalNode_ptr = nullptr;
    state = EXPLORING;
    return true;
}

std::vector<std::shared_ptr<Node>> DStarLite::getFrontierNodes() const
{
    std::vector<std::shared_ptr<Node>> frontier;
    for(size_t i = 0; i < inQueue.size(); i++)
    {
        if(inQueue[i])
            frontier.push_back(std::make_shared<Node>(rowOf(static_cast<int>(i)), colOf(static_cast<int>(i)), 0, 0, nullptr));
    }
    return frontier;
}
