// Unit tests for all planners and for map loading. They need no test framework and run with
//   cd build && make && ctest --output-on-failure
// or by starting ./planner_tests directly.
//
// What the tests check
//  - Every path is valid. It starts at the start, ends at the goal, moves in 8-connected steps,
//    stays on free cells and never cuts a corner.
//  - A*, Dijkstra and D* Lite return the same optimal cost and BFS never uses more moves than A*.
//  - All planners agree on whether a path exists.
//  - D* Lite replanning after map edits and start moves gives the same cost as a fresh A* run.
//  - Maps survive a save and load round trip.

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "Grid.h"
#include "MapIO.h"
#include "planners/AStar.h"
#include "planners/BFS.h"
#include "planners/DFS.h"
#include "planners/Dijkstra.h"
#include "planners/DStarLite.h"

#ifndef MAPS_DIR
#define MAPS_DIR "maps"
#endif

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        checks++;                                                     \
        if(!(cond)) {                                                 \
            failures++;                                               \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__);         \
            std::printf(__VA_ARGS__);                                 \
            std::printf("\n");                                        \
        }                                                             \
    } while(0)


struct RunOutput {
    bool found = false;
    int cost = 0;
    size_t expanded = 0;
    std::vector<Cell> path;
};

static RunOutput finish(Planner& p)
{
    while(p.state == EXPLORING)
        p.step();
    RunOutput out;
    out.found = (p.state == PATH_FOUND);
    if(out.found)
    {
        out.path = p.getPath();
        out.cost = pathCostEuclidean(out.path);
    }
    out.expanded = p.getExpandedNodes().size();
    return out;
}

static RunOutput run(Planner& p, const Grid& g)
{
    p.initPlanner(g.startCell, g.goalCell);
    return finish(p);
}

static bool validPath(const Grid& g, const std::vector<Cell>& path, std::string& why)
{
    if(path.empty()) { why = "empty"; return false; }
    if(path.front().row != g.startCell.row || path.front().col != g.startCell.col) { why = "does not start at start"; return false; }
    if(path.back().row != g.goalCell.row || path.back().col != g.goalCell.col) { why = "does not end at goal"; return false; }
    for(size_t i = 0; i < path.size(); i++)
    {
        if(g.isCellBlocked(path[i].row, path[i].col)) { why = "goes through an obstacle"; return false; }
        if(i == 0) continue;
        const int dr = path[i].row - path[i-1].row, dc = path[i].col - path[i-1].col;
        if(std::abs(dr) > 1 || std::abs(dc) > 1 || (dr == 0 && dc == 0)) { why = "jumps between cells"; return false; }
        if(!g.allowCornerCutting && dr != 0 && dc != 0 &&
           (g.isCellBlocked(path[i-1].row + dr, path[i-1].col) || g.isCellBlocked(path[i-1].row, path[i-1].col + dc)))
        { why = "cuts a corner"; return false; }
    }
    return true;
}

// all five planners on one map
static void compareAll(const Grid& g, const std::string& label)
{
    Grid grid = g; // planners keep a pointer, keep the copy alive for the whole function
    AStar astar(&grid); BFS bfs(&grid); DFS dfs(&grid); Dijkstra dijkstra(&grid); DStarLite dstar(&grid);

    RunOutput a = run(astar, grid), b = run(bfs, grid), d = run(dfs, grid), dj = run(dijkstra, grid), ds = run(dstar, grid);

    CHECK(b.found == a.found && d.found == a.found && dj.found == a.found && ds.found == a.found,
          "%s: planners disagree on path existence (A*=%d BFS=%d DFS=%d Dij=%d D*=%d)", label.c_str(), a.found, b.found, d.found, dj.found, ds.found);
    if(!a.found)
        return;

    std::string why;
    CHECK(validPath(grid, a.path, why), "%s: A* path invalid (%s)", label.c_str(), why.c_str());
    CHECK(validPath(grid, b.path, why), "%s: BFS path invalid (%s)", label.c_str(), why.c_str());
    CHECK(validPath(grid, d.path, why), "%s: DFS path invalid (%s)", label.c_str(), why.c_str());
    CHECK(validPath(grid, dj.path, why), "%s: Dijkstra path invalid (%s)", label.c_str(), why.c_str());
    CHECK(validPath(grid, ds.path, why), "%s: D* Lite path invalid (%s)", label.c_str(), why.c_str());

    CHECK(dj.cost == a.cost, "%s: Dijkstra cost %d != A* cost %d", label.c_str(), dj.cost, a.cost);
    CHECK(ds.cost == a.cost, "%s: D* Lite cost %d != A* cost %d", label.c_str(), ds.cost, a.cost);
    CHECK(b.cost >= a.cost && d.cost >= a.cost, "%s: a non-optimal planner beat A* (BFS %d, DFS %d, A* %d)", label.c_str(), b.cost, d.cost, a.cost);
    CHECK(b.path.size() <= a.path.size(), "%s: BFS used more moves (%zu) than A* (%zu)", label.c_str(), b.path.size(), a.path.size());
    CHECK(dj.expanded >= a.expanded, "%s: Dijkstra expanded fewer cells than A*", label.c_str());
}

static Grid randomGrid(std::mt19937& rng, int rows, int cols, double density, bool cornerCutting)
{
    Grid g(rows, cols);
    g.allowCornerCutting = cornerCutting;
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for(int r = 0; r < rows; r++)
        for(int c = 0; c < cols; c++)
            if(u(rng) < density) g.setCellBlocked(r, c);

    std::uniform_int_distribution<int> rr(0, rows - 1), cc(0, cols - 1);
    int sr = rr(rng), sc = cc(rng), gr, gc;
    do { gr = rr(rng); gc = cc(rng); } while(gr == sr && gc == sc);
    g.setCellFree(sr, sc);
    g.setCellFree(gr, gc);
    g.startCell = Cell(sr, sc, rows, cols);
    g.goalCell = Cell(gr, gc, rows, cols);
    return g;
}


static void testRandomMaps()
{
    std::printf("random maps: all planners agree\n");
    std::mt19937 rng(1234);
    for(int t = 0; t < 300; t++)
    {
        std::uniform_int_distribution<int> size(5, 60);
        std::uniform_real_distribution<double> dens(0.0, 0.45);
        Grid g = randomGrid(rng, size(rng), size(rng), dens(rng), t % 2 == 0);
        compareAll(g, "random#" + std::to_string(t));
    }
}

static void testSampleMaps()
{
    std::printf("sample maps in %s\n", MAPS_DIR);
    const std::vector<std::string> names = listMaps(MAPS_DIR);
    CHECK(!names.empty(), "no maps found in %s", MAPS_DIR);
    for(const std::string& name : names)
    {
        Grid g;
        MapLoadResult res = loadMap(std::string(MAPS_DIR) + "/" + name, g);
        CHECK(res.ok, "%s failed to load: %s", name.c_str(), res.error.c_str());
        if(!res.ok) continue;

        Grid copy = g;
        AStar a(&copy);
        CHECK(run(a, copy).found, "%s: sample map has no path", name.c_str());
        compareAll(g, name);
    }
}

static void testNoPathAndTrivial()
{
    std::printf("goal walled off, start == goal\n");

    // goal enclosed by a ring of obstacles
    Grid g(20, 20);
    g.startCell = Cell(2, 2, 20, 20);
    g.goalCell = Cell(10, 10, 20, 20);
    for(int r = 8; r <= 12; r++)
        for(int c = 8; c <= 12; c++)
            if(r == 8 || r == 12 || c == 8 || c == 12) g.setCellBlocked(r, c);
    compareAll(g, "walled goal");
    AStar a(&g);
    CHECK(!run(a, g).found, "walled goal: A* found a path");

    // start and goal on the same cell give a one cell path for every planner
    Grid h(10, 10);
    h.startCell = Cell(4, 4, 10, 10);
    h.goalCell = Cell(4, 4, 10, 10);
    AStar a2(&h); BFS b2(&h); DFS d2(&h); Dijkstra dj2(&h); DStarLite ds2(&h);
    for(Planner* p : std::vector<Planner*>{&a2, &b2, &d2, &dj2, &ds2})
    {
        RunOutput o = run(*p, h);
        CHECK(o.found && o.path.size() == 1, "start == goal: %s returned %zu cells", p->name().c_str(), o.path.size());
    }
}

static void testDStarLiteReplanning()
{
    std::printf("D* Lite replanning == fresh A* after edits\n");
    std::mt19937 rng(99);
    size_t repairExpanded = 0, freshExpanded = 0;

    for(int t = 0; t < 120; t++)
    {
        Grid g = randomGrid(rng, 40, 40, 0.2, t % 2 == 0);
        DStarLite dstar(&g);
        RunOutput first = run(dstar, g);

        for(int round = 0; round < 12; round++)
        {
            std::vector<Cell> changed;
            std::uniform_int_distribution<int> any(0, 39);
            std::uniform_int_distribution<int> kind(0, 2);

            // edits block a few cells on the current path, toggle some random ones and maybe move the start
            std::vector<Cell> path = first.found ? dstar.getPath() : std::vector<Cell>();
            for(int k = 0; k < 3 && path.size() > 2; k++)
            {
                std::uniform_int_distribution<size_t> onPath(1, path.size() - 2);
                const Cell c = path[onPath(rng)];
                if(!g.isCellBlocked(c.row, c.col)) { g.setCellBlocked(c.row, c.col); changed.push_back(c); }
            }
            for(int k = 0; k < 4; k++)
            {
                const int r = any(rng), c = any(rng);
                if((r == g.startCell.row && c == g.startCell.col) || (r == g.goalCell.row && c == g.goalCell.col)) continue;
                g.cells[r][c] = !g.cells[r][c];
                changed.push_back(Cell(r, c, 40, 40));
            }
            if(kind(rng) == 0 && path.size() > 3)
            {
                // the robot drives a few cells along its path
                const Cell next = path[std::min<size_t>(3, path.size() - 2)];
                if(g.isCellBlocked(next.row, next.col)) // the start always stands on a free cell, as in the GUI
                {
                    g.setCellFree(next.row, next.col);
                    changed.push_back(next);
                }
                g.startCell = next;
            }

            CHECK(dstar.replan(g.startCell, changed), "replan refused");
            RunOutput repaired = finish(dstar);
            repairExpanded += repaired.expanded;

            AStar fresh(&g);
            RunOutput ref = run(fresh, g);
            freshExpanded += ref.expanded;

            CHECK(repaired.found == ref.found, "map %d round %d: D* Lite found=%d, fresh A* found=%d", t, round, repaired.found, ref.found);
            if(repaired.found && ref.found)
            {
                std::string why;
                CHECK(repaired.cost == ref.cost, "map %d round %d: replanned cost %d != fresh A* %d", t, round, repaired.cost, ref.cost);
                CHECK(validPath(g, repaired.path, why), "map %d round %d: replanned path invalid (%s)", t, round, why.c_str());
            }
            first = repaired;
        }
    }
    std::printf("  cells processed: D* Lite repairs %zu vs fresh A* runs %zu\n", repairExpanded, freshExpanded);
}

static void testMapRoundTrip()
{
    std::printf("map save/load round trip\n");
    std::mt19937 rng(5);
    Grid g = randomGrid(rng, 33, 47, 0.3, false);
    std::string error;
    const std::string path = "planner_tests_roundtrip.map";
    CHECK(saveMap(path, g, error), "save failed: %s", error.c_str());
    Grid h;
    MapLoadResult res = loadMap(path, h);
    CHECK(res.ok && res.hasStart && res.hasGoal, "reload failed: %s", res.error.c_str());
    CHECK(h.cells == g.cells, "obstacles changed after round trip");
    CHECK(h.startCell.row == g.startCell.row && h.startCell.col == g.startCell.col &&
          h.goalCell.row == g.goalCell.row && h.goalCell.col == g.goalCell.col, "start/goal changed after round trip");
    std::remove(path.c_str());
}

int main()
{
    testRandomMaps();
    testSampleMaps();
    testNoPathAndTrivial();
    testDStarLiteReplanning();
    testMapRoundTrip();

    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
