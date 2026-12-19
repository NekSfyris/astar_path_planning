#ifndef DSTAR_LITE_H
#define DSTAR_LITE_H

#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "planners/Planner.h"


// D* Lite by Koenig and Likhachev, 2002. It is an incremental version of A*.
//
// How it differs from A*
//  - It searches backwards, from the goal toward the start. g of a cell is the cost from
//    that cell to the goal, so when the robot at the start moves, the costs already
//    computed around the goal stay valid.
//  - Every cell keeps two values. g is the current estimate and rhs is a one step lookahead,
//    the best cost of a neighbour plus the cost to reach that neighbour. A cell is consistent
//    when g equals rhs, and only inconsistent cells are kept in the priority queue.
//  - When cells are blocked or freed, or the start moves, only the affected cells become
//    inconsistent. replan puts them in the queue and the search continues from where it
//    stopped. It repairs the old result instead of starting over, which is the whole point
//    of D* and D* Lite on a robot that discovers obstacles while it drives.
//
// Costs, heuristic and neighbours are the same as in A*, with 10 and 14 for moves, the octile
// distance and the getNeighborCells function of the grid, so on the same map it finds a path
// with the same optimal cost.
class DStarLite : public Planner {
public:
    explicit DStarLite(Grid* grid) : Planner(grid) {}

    std::string name() const override { return "D* Lite"; }
    void initPlanner(const Cell& start, const Cell& goal) override;
    void step() override; // one queue pop, which makes one cell consistent

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override; // cells in the queue
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return expanded; }

    void reset() override;

    bool supportsReplanning() const override { return true; }
    bool replan(const Cell& newStart, const std::vector<Cell>& changed) override;

private:
    using Key = std::pair<int, int>; // compared lexicographically, a smaller key means a higher priority
    static constexpr int INF = std::numeric_limits<int>::max() / 4;

    struct QueueEntry {
        Key key;
        int index;
    };
    struct QueueEntryGreater { // min-heap on the key
        bool operator()(const QueueEntry& a, const QueueEntry& b) const { return a.key > b.key; }
    };

    int toIndex(int row, int col) const { return row * cols + col; }
    int rowOf(int index) const { return index / cols; }
    int colOf(int index) const { return index % cols; }

    int heuristic(int index) const;          // octile distance from the start to the cell
    Key calculateKey(int index) const;
    void updateVertex(int index);            // recompute rhs and fix the cell's place in the queue
    void insert(int index);                  // insert or reinsert the cell with its current key
    Key topKey();                            // smallest valid key, stale entries are dropped on the way
    bool searchDone();                       // stop condition of ComputeShortestPath
    void finishSearch();                     // set PATH_FOUND or NO_PATH and build the path
    std::vector<int> neighborsOf(int index) const; // reachable neighbours, none if the cell itself is blocked
    int edgeCost(int from, int to) const;    // 10 for a straight step and 14 for a diagonal

    int rows = 0, cols = 0;
    int startIndex = -1, goalIndex = -1;
    Cell startCell;
    Cell lastStart;                          // start at the last replan, for the key modifier
    int km = 0;                              // key modifier that grows every time the start moves

    std::vector<int> g, rhs;                 // per cell
    std::vector<char> inQueue;               // marks the cells that are currently in the queue
    std::vector<Key> queuedKey;              // key each cell was queued with, used to spot stale entries
    std::vector<QueueEntry> heap;            // priority queue U as a binary heap with lazy deletion
    std::vector<std::shared_ptr<Node>> expanded; // cells processed in the current plan or replan, used for drawing
};

#endif
