#ifndef BFS_H
#define BFS_H

#include <deque>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// Breadth first search
//
// Expands cells in the order they were discovered using a FIFO queue, so the search grows
// as an even wave around the start. Every move counts as one hop on this 8-connected grid,
// so BFS returns the path with the fewest moves. That is not always the shortest path in
// distance, because a diagonal step costs 14 and a straight one 10.
// It ignores move costs and uses no heuristic.
class BFS : public Planner {
public:
    explicit BFS(Grid* grid) : Planner(grid) {}

    std::string name() const override { return "BFS"; }
    void initPlanner(const Cell& start, const Cell& goal) override;
    void step() override;

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override;
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override;

    void reset() override;

private:
    std::deque<std::shared_ptr<Node>> frontier;      // FIFO queue of discovered, not yet expanded nodes
    std::vector<std::shared_ptr<Node>> expanded;     // nodes already expanded, used for drawing
    std::vector<std::vector<bool>> discovered;       // constant time check whether a cell is already queued or expanded
};

#endif
