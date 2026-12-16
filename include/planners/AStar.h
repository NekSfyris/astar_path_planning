#ifndef ASTAR_H
#define ASTAR_H

#include <cstdint>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// A* algorithm. Expands the open node with the lowest f = g + h
// G = Euclidean move cost so far (straight = 10, diagonal = 14)
// H = octile distance to the goal (exact cost on an empty 8-connected grid, so it never overestimates)
//
// Data structures:
//  - open set: binary min-heap (std::push_heap / std::pop_heap on a vector), O(log n) to get the best node
//  - per-cell lookup tables (one slot per grid cell), O(1) to know if a cell is unseen/open/closed and its best g
//  - when a cheaper route to an open cell is found, a new heap entry is pushed and the old one is skipped
//    later as "stale" (lazy deletion), which is simpler and faster than searching inside the heap
//
// The octile heuristic is consistent, so a closed cell can never be reached more cheaply later:
// closed cells are final and are never reopened.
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
