#ifndef PLANNER_H
#define PLANNER_H

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Cell.h"
#include "Grid.h"
#include "utils.h"


// common interface for every grid planner, such as A*, BFS, DFS and Dijkstra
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

    // clear the search so the planner can run again. The grid is kept
    virtual void reset();

    // incremental replanning for D* Lite
    // Planners that can repair an existing search instead of starting over return true here.
    virtual bool supportsReplanning() const { return false; }

    // Called after a search has run, when cells were blocked or freed or the start moved.
    // Returns true if the planner repairs its search, which sets the state back to EXPLORING so
    // that step continues. Returns false if the caller has to restart the search from scratch.
    virtual bool replan(const Cell& /*newStart*/, const std::vector<Cell>& /*changed*/) { return false; }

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

// length of a path in the same units as the A* g cost, 10 for a straight step and 14 for a
// diagonal, so paths from different planners can be compared fairly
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
