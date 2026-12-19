#ifndef APP_H
#define APP_H

#include <SDL.h>

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "Grid.h"
#include "planners/Planner.h"
#include "planners/PlannerRegistry.h"


// The interactive tool. It owns the grid, the active planner, the editing tools,
// the map browser and the control panel on the left, which is drawn with Dear ImGui.
//
// Every frame main.cpp calls handleEvent for each SDL event, then update, drawPanel and drawGrid.
class App {
public:
    App(SDL_Window* window, SDL_Renderer* renderer, const std::string& mapsDir);
    ~App();

    void handleEvent(const SDL_Event& event); // mouse and keyboard input on the grid, ImGui sees every event first
    void update();                            // advance the planner while running
    void drawPanel();                         // ImGui control panel, drawn between NewFrame and Render of the ImGui frame
    void drawGrid();                          // grid, search state, path, start and goal markers and the edit preview

    static constexpr int PANEL_WIDTH = 320;   // left panel width in pixels

private:
    // run state
    enum class RunMode { Editing, Running, Paused, Finished };
    enum class Tool { Obstacle, Erase, Start, Goal };
    enum class Brush { Rectangle, Freehand };
    enum class Drag { None, Rect, Paint, MoveStart, MoveGoal };
    enum class Pending { None, LoadSelected, NewMap };

    struct RunResult {
        std::string planner;
        bool found = false;
        int steps = 0;
        size_t expanded = 0;
        size_t pathCells = 0;
        int pathCost = 0;
        double ms = 0.0;
    };

    struct GridLayout {
        int x0 = 0, y0 = 0; // top-left pixel of the grid
        int cell = 1;       // cell size in pixels
    };

    // planner and run control
    void selectPlanner(const PlannerEntry* entry);
    void beginSearch();          // init the planner on the current map
    void toggleRun();            // start, pause or resume
    void stepOnce();             // single expansion, leaves the run paused
    void resetSearch();          // clear the search, keep the map
    void plannerStep();          // one planner step with timing and a check for the end of the run
    void finishRun();

    // map editing
    void applyMapEdits();        // handle the map changes of this frame. D* Lite repairs its search, other planners restart
    void setCell(int row, int col, bool blocked);
    void paintAt(int row, int col, bool blocked);
    void paintLine(int r0, int c0, int r1, int c1, bool blocked);
    void commitRect(bool blocked);
    void placeStart(int row, int col);
    void placeGoal(int row, int col);
    bool nearCell(int row, int col, const Cell& target) const;

    // maps
    void refreshMapList();
    void loadSelectedMap();
    void newMap(int rows, int cols);
    void saveCurrentMap(bool confirmedOverwrite);
    void requestAction(Pending action); // asks to discard unsaved changes first if needed
    void placeMissingStartGoal(bool hasStart, bool hasGoal);

    // helpers
    GridLayout layout() const;
    bool mouseToCell(int mx, int my, int& row, int& col) const;
    void addLog(const std::string& msg);
    void ensureTexture();

    // panel sections
    void panelPlanner();
    void panelRun();
    void panelEdit();
    void panelMaps();
    void panelResults();
    void panelLegend();
    void panelPopups();

    SDL_Window* window;
    SDL_Renderer* renderer;
    SDL_Texture* gridTexture = nullptr; // one pixel per cell, scaled up when drawn
    int textureRows = 0, textureCols = 0;
    std::vector<uint32_t> pixels;

    Grid grid;
    const PlannerEntry* plannerEntry = nullptr;
    std::unique_ptr<Planner> planner;

    RunMode mode = RunMode::Editing;
    int stepsPerFrame = 4;
    double runMs = 0.0;                 // planner CPU time of the current run
    std::vector<Cell> path;
    std::vector<RunResult> results;     // runs on the current map, cleared when the map changes
    bool replanning = false;            // current run is a D* Lite repair

    // map changes collected during the frame and handled in applyMapEdits
    std::vector<Cell> changedCells;
    bool startMoved = false;
    bool goalMoved = false;

    // editing
    Tool tool = Tool::Obstacle;
    Brush brush = Brush::Rectangle;
    int brushSize = 1;
    Drag drag = Drag::None;
    bool dragBlocks = true;             // true draws obstacles and false erases them during rectangle or paint drags
    int anchorRow = 0, anchorCol = 0;   // rectangle start
    int lastRow = 0, lastCol = 0;       // last painted or hovered cell
    int hoverRow = -1, hoverCol = -1;

    // maps
    std::string mapsDir;
    std::vector<std::string> mapFiles;
    int selectedMap = -1;
    std::string currentMapName = "untitled";
    bool mapDirty = false;
    char saveName[128] = "my_map";
    int newRows = 80, newCols = 80;
    Pending pending = Pending::None;
    bool openDiscardPopup = false;
    bool openOverwritePopup = false;

    std::deque<std::string> log;
    std::string windowTitle;
};

#endif
