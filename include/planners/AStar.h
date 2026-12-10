#ifndef ASTAR_H
#define ASTAR_H

#include <memory>
#include <vector>

#include "planners/Planner.h"


// A* algorithm. Expands the open node with the lowest f = g + h
// G = Euclidean move cost so far, H = octile distance to the goal
// G score: This cost is typically determined by factors like terrain, movement cost, or other considerations specific to the application or map
// H score: The Heuristic cost typically involves distance metrics like the Manhattan distance or Euclidean distance from the current node to the goal one
class AStar : public Planner {
public:
    explicit AStar(Grid* grid) : Planner(grid) {} // constructor

    std::string name() const override { return "A*"; }
    void initPlanner(const Cell& start, const Cell& goal) override; // initialize planner
    void step() override; // do one step of the A*

    std::vector<std::shared_ptr<Node>> getFrontierNodes() const override { return openList; }
    std::vector<std::shared_ptr<Node>> getExpandedNodes() const override { return closedList; }

    void reset() override;

    // lists of Nodes for the planner
    std::vector<std::shared_ptr<Node>> openList;
    std::vector<std::shared_ptr<Node>> closedList;
};

#endif
