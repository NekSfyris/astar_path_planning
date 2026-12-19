#include "planners/PlannerRegistry.h"

#include "planners/AStar.h"
#include "planners/BFS.h"
#include "planners/DFS.h"
#include "planners/Dijkstra.h"
#include "planners/DStarLite.h"


const std::vector<PlannerEntry>& plannerRegistry()
{
    static const std::vector<PlannerEntry> registry = {
        {"astar", "A*",  "Shortest path by distance. Uses a heuristic to search toward the goal.",
            '1', [](Grid* g) { return std::unique_ptr<Planner>(new AStar(g)); }},
        {"bfs",   "BFS", "Path with the fewest moves. Expands evenly in all directions, no heuristic.",
            '2', [](Grid* g) { return std::unique_ptr<Planner>(new BFS(g)); }},
        {"dfs",   "DFS", "Follows one branch as deep as it can, backtracks at dead ends. Finds a path, rarely a short one.",
            '3', [](Grid* g) { return std::unique_ptr<Planner>(new DFS(g)); }},
        {"dijkstra", "Dijkstra", "Shortest path by distance, like A* but without a heuristic: grows evenly by cost.",
            '4', [](Grid* g) { return std::unique_ptr<Planner>(new Dijkstra(g)); }},
        {"dstar_lite", "D* Lite", "Shortest path that repairs itself: after it finishes, edit the map or move the start to replan.",
            '5', [](Grid* g) { return std::unique_ptr<Planner>(new DStarLite(g)); }},
    };
    return registry;
}

const PlannerEntry* findPlannerByKey(const std::string& key)
{
    for(const PlannerEntry& entry : plannerRegistry())
        if(entry.key == key)
            return &entry;
    return nullptr;
}

const PlannerEntry* findPlannerByHotkey(char hotkey)
{
    for(const PlannerEntry& entry : plannerRegistry())
        if(entry.hotkey == hotkey)
            return &entry;
    return nullptr;
}
