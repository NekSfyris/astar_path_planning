#include "planners/Planner.h"


std::vector<Cell> Planner::getPath()
{
    path_to_goal.clear();

    // walk back from the goal to the start through the parent pointers
    std::shared_ptr<Node> node = goalNode_ptr;
    while(node != nullptr)
    {
        path_to_goal.insert(path_to_goal.begin(), Cell(node->row, node->col, grid->getNumRows(), grid->getNumColumns()));
        node = node->parent;
    }

    return path_to_goal;
}

void Planner::reset()
{
    state = INIT;
    currNode_ptr = nullptr;
    goalNode_ptr = nullptr;
    step_counter = 0;
    path_to_goal.clear();
}
