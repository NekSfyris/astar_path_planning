#ifndef DIJKSTRA_H
#define DIJKSTRA_H

#include "planners/AStar.h"


// Dijkstra's algorithm is A* with the heuristic switched off, so h is 0 and f equals g.
//
// It always expands the open cell with the lowest cost from the start, so the
// search grows in rings of equal path cost around the start, in every direction,
// until the goal is popped. Same optimal path cost as A*, but it expands many
// more cells because nothing pulls it toward the goal.
//
// Everything else is inherited unchanged from AStar, the binary heap open set, the lookup
// tables per cell and the lazy deletion of stale heap entries.
class Dijkstra : public AStar {
public:
    explicit Dijkstra(Grid* grid) : AStar(grid, false) {}

    std::string name() const override { return "Dijkstra"; }
};

#endif
