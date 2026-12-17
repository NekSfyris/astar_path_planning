#ifndef ASTAR_H
#define ASTAR_H

#include <cstdint>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// A* search. Each step expands the open node with the lowest f = g + h.
// g is the travel cost so far, 10 for a straight move and 14 for a diagonal one.
// h is the octile distance to the goal. It is the exact cost on an empty 8-connected grid
// so it never overestimates.
//
// The open set is a binary min-heap kept in a vector, so getting the best node is O(log n).
// Lookup tables with one slot per cell tell in O(1) whether a cell is unseen, open or closed.
// When a cheaper route to an open cell shows up we push a new heap entry and skip the old one
// later when it is popped. This is simpler and faster than searching inside the heap.
//
// Because the heuristic is consistent a closed cell can never be reached more cheaply later,
// so closed cells are final and never reopened.
class AStar : public Planner {
public:
    explicit AStar(Grid* grid) : Planner(grid) {} // constructor

    std::string name() const override { return "A*"; }
    void initPlanner(const Cell& start, const Cell& goal) override; // initialize planner
    void step() override; // do one step (one expansion) of the A*

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override;
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return closedList; }

    void reset() override;

private:
    // one entry of the open heap. g is stored to detect stale entries
    struct OpenEntry {
        int f;
        int h;
        int g;
        int index; // flat cell index = row * numColumns + col
    };

    // ordering for a MIN-heap: lowest f first, ties broken by lowest h (closest to the goal)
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

    std::vector<OpenEntry> openHeap;                    // open set (binary heap)
    std::vector<std::shared_ptr<Node>> nodes;           // node of each cell, nullptr if never reached
    std::vector<CellStatus> status;                     // UNSEEN / OPEN / CLOSED per cell
    std::vector<std::shared_ptr<Node>> closedList;      // expanded nodes in expansion order (for drawing)
};

#endif
