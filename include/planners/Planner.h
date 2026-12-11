#ifndef PLANNER_H
#define PLANNER_H

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Cell.h"
#include "Grid.h"
#include "utils.h"


// common interface for every grid planner (A*, BFS, DFS, Dijkstra, etc.).
class Planner {
public:
    explicit Planner(Grid* grid) : grid(grid) {}
    virtual ~Planner() = default;

    // main algorithm API that each planner implements individually
    virtual std::string name() const = 0; // shown in window title
    virtual void initPlanner(const Cell& start, const Cell& goal) = 0; // set up a new search
    virtual void step() = 0; // expand one node

    // visualization API
    // nodes waiting to be expanded
    virtual std::vector<std::shared_ptr<Node>> getFrontierNodes() const = 0;
    // nodes already expanded
    virtual std::vector<std::shared_ptr<Node>> getExpandedNodes() const = 0;
    // node expanded in the last step
    std::shared_ptr<Node> getCurrentNode() const { return currNode_ptr; }

    // for results
    std::vector<Cell> getPath(); // follows parent pointers back from the goal
    int getStepCount() const { return step_counter; }

    // clear the search so the planner can run again. We keeps the grid
    virtual void reset();

    // // for incremental planners (D*, D* Lite, LPA*): called when cells change after a search has started
    // virtual void onCellsChanged(const std::vector<Cell>& /*changed*/) {}

    // current state of the planner
    PlannerState state = INIT;

    // planner output states with messages
    const std::map<PlannerState, std::string> planner_output = {
        {INIT, "PLANNER INITIALIZED!"},
        {EXPLORING, "EXPLORING MAP!"},
        {NO_PATH, "NO PATH AVAILABLE TO GOAL! TERMINATING!"},
        {PATH_FOUND, "PATH WAS FOUND!"},
        {FINISH, "PATH PLANNING FINISHED! KEEP PLOTTING THE MAP!"}
    };
    std::string stateMessage() const { return planner_output.at(state); }

protected:
    Grid* grid; // pointer to the 2D grid
    Cell goalCell; // goal of the current search
    std::shared_ptr<Node> currNode_ptr = nullptr;
    std::shared_ptr<Node> goalNode_ptr = nullptr; // set by the planner when it reaches the goal
    int step_counter = 0; // how many steps the planner has run
    std::vector<Cell> path_to_goal; // final path
};

// compute length of a path in the same units as G cost from A* (straight = 10, diagonal = 14), so paths from different planners can be compared fairly
inline int pathCostEuclidean(const std::vector<Cell>& path)
{
    int cost = 0;
    for(size_t i = 1; i < path.size(); i++)
    {
        Node a(path[i-1].row, path[i-1].col, 0, 0);
        Node b(path[i].row, path[i].col, 0, 0);
        cost += calcCostEuclidean(a, b);
    }
    return cost;
}

#endif
