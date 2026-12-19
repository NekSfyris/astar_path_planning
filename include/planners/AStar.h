#ifndef ASTAR_H
#define ASTAR_H

#include <cstdint>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// A* search. It always expands the open node with the lowest f = g + h, where g is the
// move cost so far with 10 for a straight step and 14 for a diagonal, and h is the octile
// distance to the goal. On an empty 8-connected grid h is the exact cost, so it never overestimates.
//
// The open set is a binary min-heap built with push_heap and pop_heap on a vector, so the
// best node comes out in logarithmic time. Lookup tables with one slot per grid cell tell in
// constant time whether a cell is unseen, open or closed and what its best g is.
// When a cheaper route to an open cell is found, a new heap entry is pushed and the old one
// is skipped later as stale. This lazy deletion is simpler and faster than searching the heap.
//
// The octile heuristic is consistent, so a closed cell can never be reached more cheaply later.
// Closed cells are final and are never reopened.
class AStar : public Planner {
public:
    explicit AStar(Grid* grid) : Planner(grid) {} // constructor

    std::string name() const override { return "A*"; }
    void initPlanner(const Cell& start, const Cell& goal) override; // initialize planner
    void step() override; // do one step of A*, which is one expansion

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override;
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return closedList; }

    void reset() override;

protected:
    // Dijkstra reuses this class with the heuristic switched off, so h is always 0
    AStar(Grid* grid, bool useHeuristic) : Planner(grid), useHeuristic(useHeuristic) {}

private:
    bool useHeuristic = true;

    // one entry of the open heap. g is stored to detect stale entries
    struct OpenEntry {
        int f;
        int h;
        int g;
        int index; // flat cell index = row * numColumns + col
    };

    // ordering for a min-heap. Lowest f comes first and ties go to the lowest h, the node closest to the goal
    struct OpenEntryGreater {
        bool operator()(const OpenEntry& a, const OpenEntry& b) const
        {
            if(a.f != b.f) return a.f > b.f;
            return a.h > b.h;
        }
    };

    enum CellStatus : uint8_t { UNSEEN = 0, OPEN = 1, CLOSED = 2 };

    int toIndex(int row, int col) const { return row * numColumns + col; }
    void pushOpen(const std::shared_ptr<Node>& node, int index);

    int numColumns = 0;

    std::vector<OpenEntry> openHeap;                    // open set stored as a binary heap
    std::vector<std::shared_ptr<Node>> nodes;           // node of each cell, nullptr if never reached
    std::vector<CellStatus> status;                     // unseen, open or closed state of each cell
    std::vector<std::shared_ptr<Node>> closedList;      // expanded nodes in expansion order, used for drawing
};

#endif
