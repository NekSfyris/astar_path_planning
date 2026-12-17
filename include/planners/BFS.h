#ifndef BFS_H
#define BFS_H

#include <deque>
#include <memory>
#include <vector>

#include "planners/Planner.h"


// Breadth-first search. Cells are expanded in the order they were discovered,
// so the search spreads out evenly around the start. Every move counts as one hop,
// which means BFS finds the path with the fewest moves. That is not always the shortest
// one in distance since a diagonal move costs 14 and a straight one costs 10.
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
