#ifndef PLANNER_REGISTRY_H
#define PLANNER_REGISTRY_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "planners/Planner.h"


// One entry per available planner
struct PlannerEntry {
    std::string key;           // short id, for example "astar", "bfs"
    std::string label;         // name shown in the GUI, for example "A*"
    std::string description;   // one-line explanation shown in the GUI
    char hotkey;               // number key that selects it in the visualizer, for example '1'
    std::function<std::unique_ptr<Planner>(Grid*)> create;
};

const std::vector<PlannerEntry>& plannerRegistry();

// nullptr if the key/hotkey is unknown
const PlannerEntry* findPlannerByKey(const std::string& key);
const PlannerEntry* findPlannerByHotkey(char hotkey);

#endif
