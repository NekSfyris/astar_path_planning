#ifndef DFS_H
#define DFS_H

#include <memory>
#include <vector>

#include "planners/Planner.h"


// Depth first search
//
// Always expands the most recently discovered cell from a LIFO stack, so it runs down
// one corridor as far as it can and only backtracks at a dead end. It finds a path
// if one exists, but usually a long and winding one, since it has no costs, no heuristic
// and no optimality. Useful as a baseline and for exploring mazes or checking connectivity.
class DFS : public Planner {
public:
    explicit DFS(Grid* grid) : Planner(grid) {}

    std::string name() const override { return "DFS"; }
    void initPlanner(const Cell& start, const Cell& goal) override;
    void step() override;

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override; // unique cells waiting on the stack
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return expanded; }

    void reset() override;

private:
    std::vector<std::shared_ptr<Node>> stack;     // LIFO stack using push_back and pop_back
    std::vector<std::shared_ptr<Node>> expanded;  // cells already expanded, used for drawing
    std::vector<std::vector<bool>> visited;       // constant time check whether a cell is already expanded
};

#endif
