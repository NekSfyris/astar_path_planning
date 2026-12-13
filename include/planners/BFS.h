#ifndef BFS_H
#define BFS_H

#include <deque>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// Breadth-First Search.
//
// Expands cells in order of discovery (FIFO queue), so the search grows as a
// uniform "wave" around the start. On this 8-connected grid every move counts
// as one hop, so BFS returns the path with the FEWEST MOVES, which is not
// necessarily the shortest in distance (a diagonal costs 14, a straight 10).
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
    std::vector<std::shared_ptr<Node>> expanded;     // nodes already expanded (for drawing)
    std::vector<std::vector<bool>> discovered;       // O(1) check: cell already queued or expanded
};

#endif
