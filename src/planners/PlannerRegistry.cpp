#include "planners/PlannerRegistry.h"

#include "planners/AStar.h"
#include "planners/BFS.h"


const std::vector<PlannerEntry>& plannerRegistry()
{
    static const std::vector<PlannerEntry> registry = {
        {"astar", '1', [](Grid* g) { return std::unique_ptr<Planner>(new AStar(g)); }},
        {"bfs",   '2', [](Grid* g) { return std::unique_ptr<Planner>(new BFS(g)); }},
        // {"dfs",      '3', [](Grid* g) { return std::unique_ptr<Planner>(new DFS(g)); }},
        // {"dijkstra", '4', [](Grid* g) { return std::unique_ptr<Planner>(new Dijkstra(g)); }},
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
