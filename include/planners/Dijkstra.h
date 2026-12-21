#ifndef DIJKSTRA_H
#define DIJKSTRA_H

#include <cstdint>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// Dijkstra's algorithm. It always expands the open node with the lowest cost from the start,
// where a straight step costs 10 and a diagonal 14. It uses no heuristic, so the search grows
// in rings of equal path cost around the start in every direction until the goal comes out of
// the open set. The path cost is optimal, the same as A*, but many more cells get expanded
// because nothing pulls the search toward the goal.
//
// The data structures follow the A* class so the two are easy to compare. The open set is a
// binary min-heap ordered by g, and lookup tables with one slot per grid cell tell whether a
// cell is unseen, open or closed. When a cheaper route to an open cell is found, a new heap
// entry is pushed and the old one is skipped later as stale.
//
// All move costs are positive, so once a cell leaves the open set its cost is final and it is
// never reopened.
class Dijkstra : public Planner {
public:
    explicit Dijkstra(Grid* grid) : Planner(grid) {}

    std::string name() const override { return "Dijkstra"; }
    void initPlanner(const Cell& start, const Cell& goal) override;
    void step() override; // one expansion

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override;
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return closedList; }

    void reset() override;

private:
    // one entry of the open heap. g is stored to detect stale entries
    struct OpenEntry {
        int g;
        int index; // flat cell index = row * numColumns + col
    };

    // ordering for a min-heap, the lowest cost from the start comes first
    struct OpenEntryGreater {
        bool operator()(const OpenEntry& a, const OpenEntry& b) const { return a.g > b.g; }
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
