#include "gui/App.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>

#include "imgui.h"
#include "MapIO.h"

namespace fs = std::filesystem;


// colours in 0xAARRGGBB format
static const uint32_t COL_FREE     = 0xFFFFFFFF; // white
static const uint32_t COL_BLOCKED  = 0xFF1E1E1E; // near black
static const uint32_t COL_FRONTIER = 0xFF287AA5; // dark blue
static const uint32_t COL_EXPANDED = 0xFFA2FFFA; // light blue
static const uint32_t COL_CURRENT  = 0xFFFF8C00; // orange
static const uint32_t COL_PATH     = 0xFFBEC800; // olive
static const uint32_t COL_START    = 0xFF00C800; // green
static const uint32_t COL_GOAL     = 0xFFE60000; // red

static ImVec4 toImVec4(uint32_t argb)
{
    return ImVec4(((argb >> 16) & 0xFF) / 255.0f, ((argb >> 8) & 0xFF) / 255.0f, (argb & 0xFF) / 255.0f, 1.0f);
}

static void setDrawColor(SDL_Renderer* r, uint32_t argb, Uint8 alpha = 255)
{
    SDL_SetRenderDrawColor(r, (argb >> 16) & 0xFF, (argb >> 8) & 0xFF, argb & 0xFF, alpha);
}


App::App(SDL_Window* window, SDL_Renderer* renderer, const std::string& mapsDir)
    : window(window), renderer(renderer), grid(80, 80), mapsDir(mapsDir)
{
    grid.startCell = Cell(5, 5, grid.numRows, grid.numColumns);
    grid.goalCell = Cell(65, 65, grid.numRows, grid.numColumns);

    selectPlanner(&plannerRegistry().front());
    refreshMapList();

    addLog("Draw obstacles, place start/goal, pick a planner, press Start.");
}

App::~App()
{
    if(gridTexture)
        SDL_DestroyTexture(gridTexture);
}

void App::addLog(const std::string& msg)
{
    log.push_back(msg);
    while(log.size() > 6)
        log.pop_front();
}


// Planner and run control

void App::selectPlanner(const PlannerEntry* entry)
{
    const bool wasSearching = (mode != RunMode::Editing);

    plannerEntry = entry;
    planner = plannerEntry->create(&grid);
    path.clear();
    mode = RunMode::Editing;

    // switching planner after a run re-runs immediately on the same map, for quick comparisons
    if(wasSearching)
    {
        addLog("Re-running with " + plannerEntry->label + ".");
        mode = RunMode::Running; // set this first because beginSearch may finish straight away
        beginSearch();
    }
}

void App::beginSearch()
{
    planner->reset();
    path.clear();
    runMs = 0.0;
    replanning = false;
    planner->initPlanner(grid.startCell, grid.goalCell);

    // some planners already finish during init, when start and goal are the same cell
    if(planner->state == PATH_FOUND || planner->state == NO_PATH)
        finishRun();
}

void App::toggleRun()
{
    switch(mode)
    {
        case RunMode::Editing:
        case RunMode::Finished:
            mode = RunMode::Running; // set this first because beginSearch may finish straight away
            beginSearch();
            break;
        case RunMode::Running:
            mode = RunMode::Paused;
            break;
        case RunMode::Paused:
            mode = RunMode::Running;
            break;
    }
}

void App::stepOnce()
{
    if(mode == RunMode::Editing || mode == RunMode::Finished)
    {
        mode = RunMode::Paused;
        beginSearch();
        return; // the first press only initialises, like the first frame of a run
    }
    mode = RunMode::Paused;
    plannerStep();
}

void App::resetSearch()
{
    planner->reset();
    path.clear();
    runMs = 0.0;
    replanning = false;
    mode = RunMode::Editing;
}

void App::plannerStep()
{
    if(planner->state != EXPLORING)
        return;

    auto t0 = std::chrono::steady_clock::now();
    planner->step();
    auto t1 = std::chrono::steady_clock::now();
    runMs += std::chrono::duration<double, std::milli>(t1 - t0).count();

    if(planner->state == PATH_FOUND || planner->state == NO_PATH)
        finishRun();
}

void App::finishRun()
{
    mode = RunMode::Finished;

    RunResult r;
    r.planner = plannerEntry->label + (replanning ? " (replan)" : "");
    replanning = false;
    r.found = (planner->state == PATH_FOUND);
    if(r.found)
        path = planner->getPath();
    r.steps = planner->getStepCount();
    r.expanded = planner->getExpandedNodes().size();
    r.pathCells = path.size();
    r.pathCost = pathCostEuclidean(path);
    r.ms = runMs;
    results.push_back(r);
    if(results.size() > 4)
        results.erase(results.begin());

    addLog(r.planner + (r.found ? ": path found." : ": no path to the goal."));
}

void App::update()
{
    applyMapEdits();

    if(mode != RunMode::Running)
        return;

    for(int s = 0; s < stepsPerFrame && mode == RunMode::Running; s++)
        plannerStep();
}


// Map editing

void App::applyMapEdits()
{
    // edits made during this frame's events are collected first and handled here once
    if(changedCells.empty() && !startMoved && !goalMoved)
        return;

    mapDirty = true;
    results.clear(); // old results belong to the old map

    if(mode != RunMode::Editing)
    {
        // incremental planners such as D* Lite repair their search. The goal is the root of
        // the D* Lite search, so moving the goal always needs a fresh search
        if(planner->supportsReplanning() && !goalMoved && planner->replan(grid.startCell, changedCells))
        {
            path.clear();
            runMs = 0.0;
            replanning = true;
            if(mode == RunMode::Finished)
                mode = RunMode::Running;
            addLog(plannerEntry->label + ": map changed, repairing the path.");
        }
        else
        {
            resetSearch();
            addLog("Map changed: search cleared.");
        }
    }

    changedCells.clear();
    startMoved = false;
    goalMoved = false;
}

void App::setCell(int row, int col, bool blocked)
{
    if(!isValidCell(row, col, grid.numRows, grid.numColumns))
        return;
    // never cover the start or goal with an obstacle
    if(blocked && ((row == grid.startCell.row && col == grid.startCell.col) ||
                   (row == grid.goalCell.row && col == grid.goalCell.col)))
        return;
    if(grid.cells[row][col] == blocked)
        return;
    grid.cells[row][col] = blocked;
    changedCells.push_back(Cell(row, col, grid.numRows, grid.numColumns));
}

void App::paintAt(int row, int col, bool blocked)
{
    // square brush of side brushSize centred on the cell
    const int lo = -(brushSize - 1) / 2;
    const int hi = brushSize / 2;
    for(int dr = lo; dr <= hi; dr++)
        for(int dc = lo; dc <= hi; dc++)
            setCell(row + dr, col + dc, blocked);
}

void App::paintLine(int r0, int c0, int r1, int c1, bool blocked)
{
    // fill the gap between two mouse samples so fast strokes stay continuous
    const int n = std::max(std::abs(r1 - r0), std::abs(c1 - c0));
    for(int i = 0; i <= n; i++)
    {
        const double t = (n == 0) ? 0.0 : static_cast<double>(i) / n;
        paintAt(static_cast<int>(std::lround(r0 + t * (r1 - r0))), static_cast<int>(std::lround(c0 + t * (c1 - c0))), blocked);
    }
}

void App::commitRect(bool blocked)
{
    const int r0 = std::min(anchorRow, lastRow), r1 = std::max(anchorRow, lastRow);
    const int c0 = std::min(anchorCol, lastCol), c1 = std::max(anchorCol, lastCol);
    for(int r = r0; r <= r1; r++)
        for(int c = c0; c <= c1; c++)
            setCell(r, c, blocked);
}

void App::placeStart(int row, int col)
{
    if(row == grid.goalCell.row && col == grid.goalCell.col)
        return;
    if(row == grid.startCell.row && col == grid.startCell.col)
        return;
    if(grid.cells[row][col])
    {
        grid.setCellFree(row, col); // the start never stands on an obstacle
        changedCells.push_back(Cell(row, col, grid.numRows, grid.numColumns));
    }
    grid.startCell = Cell(row, col, grid.numRows, grid.numColumns);
    startMoved = true;
}

void App::placeGoal(int row, int col)
{
    if(row == grid.startCell.row && col == grid.startCell.col)
        return;
    if(row == grid.goalCell.row && col == grid.goalCell.col)
        return;
    if(grid.cells[row][col])
    {
        grid.setCellFree(row, col);
        changedCells.push_back(Cell(row, col, grid.numRows, grid.numColumns));
    }
    grid.goalCell = Cell(row, col, grid.numRows, grid.numColumns);
    goalMoved = true;
}

bool App::nearCell(int row, int col, const Cell& target) const
{
    // on fine grids the markers are drawn bigger than a cell, so grab them with some tolerance
    const int cell = layout().cell;
    const int k = (cell >= 8) ? 0 : (8 + cell - 1) / cell / 2;
    return std::abs(row - target.row) <= k && std::abs(col - target.col) <= k;
}


// Input on the grid

App::GridLayout App::layout() const
{
    int w = 0, h = 0;
    SDL_GetRendererOutputSize(renderer, &w, &h);

    const int margin = 12;
    const int availW = std::max(1, w - PANEL_WIDTH - 2 * margin);
    const int availH = std::max(1, h - 2 * margin);

    GridLayout L;
    L.cell = std::max(1, std::min(availW / grid.numColumns, availH / grid.numRows));
    L.x0 = PANEL_WIDTH + margin + (availW - L.cell * grid.numColumns) / 2;
    L.y0 = margin + (availH - L.cell * grid.numRows) / 2;
    return L;
}

bool App::mouseToCell(int mx, int my, int& row, int& col) const
{
    const GridLayout L = layout();
    if(mx < L.x0 || my < L.y0)
        return false;
    col = (mx - L.x0) / L.cell;
    row = (my - L.y0) / L.cell;
    return isValidCell(row, col, grid.numRows, grid.numColumns);
}

void App::handleEvent(const SDL_Event& event)
{
    ImGuiIO& io = ImGui::GetIO();

    // mouse on the grid
    if(event.type == SDL_MOUSEMOTION)
    {
        int row, col;
        if(mouseToCell(event.motion.x, event.motion.y, row, col))
        {
            hoverRow = row;
            hoverCol = col;
        }
        else
        {
            hoverRow = hoverCol = -1;
        }

        if(drag == Drag::None)
            return;

        // clamp to the grid so dragging outside still behaves
        const GridLayout L = layout();
        row = std::clamp((event.motion.y - L.y0) / L.cell, 0, grid.numRows - 1);
        col = std::clamp((event.motion.x - L.x0) / L.cell, 0, grid.numColumns - 1);

        switch(drag)
        {
            case Drag::Rect:      lastRow = row; lastCol = col; break;
            case Drag::Paint:     paintLine(lastRow, lastCol, row, col, dragBlocks); lastRow = row; lastCol = col; break;
            case Drag::MoveStart: placeStart(row, col); break;
            case Drag::MoveGoal:  placeGoal(row, col); break;
            default: break;
        }
        return;
    }

    if(event.type == SDL_MOUSEBUTTONDOWN && !io.WantCaptureMouse)
    {
        int row, col;
        if(!mouseToCell(event.button.x, event.button.y, row, col))
            return;

        const bool right = (event.button.button == SDL_BUTTON_RIGHT);
        if(event.button.button != SDL_BUTTON_LEFT && !right)
            return;

        // grabbing the start/goal marker moves it, whatever the tool
        if(!right && nearCell(row, col, grid.startCell)) { drag = Drag::MoveStart; return; }
        if(!right && nearCell(row, col, grid.goalCell))  { drag = Drag::MoveGoal;  return; }

        if(!right && tool == Tool::Start) { placeStart(row, col); drag = Drag::MoveStart; return; }
        if(!right && tool == Tool::Goal)  { placeGoal(row, col);  drag = Drag::MoveGoal;  return; }

        // draw or erase obstacles. The right button always erases
        dragBlocks = !right && tool == Tool::Obstacle;
        anchorRow = lastRow = row;
        anchorCol = lastCol = col;
        if(brush == Brush::Rectangle)
        {
            drag = Drag::Rect;
        }
        else
        {
            drag = Drag::Paint;
            paintAt(row, col, dragBlocks);
        }
        return;
    }

    if(event.type == SDL_MOUSEBUTTONUP)
    {
        if(drag == Drag::Rect)
            commitRect(dragBlocks);
        drag = Drag::None;
        return;
    }

    // keyboard shortcuts
    // Shortcuts use physical key positions, the scancodes, so they work on any keyboard layout.
    // Ignored while typing in a text box of the panel.
    if(event.type == SDL_KEYDOWN && !event.key.repeat && !io.WantCaptureKeyboard)
    {
        const SDL_Scancode sc = event.key.keysym.scancode;
        const bool ctrl = (SDL_GetModState() & KMOD_CTRL) != 0;

        // planner hotkeys 1 to 9 on the top row or the numpad
        char hotkey = 0;
        if(sc >= SDL_SCANCODE_1 && sc <= SDL_SCANCODE_9) hotkey = static_cast<char>('1' + (sc - SDL_SCANCODE_1));
        if(sc >= SDL_SCANCODE_KP_1 && sc <= SDL_SCANCODE_KP_9) hotkey = static_cast<char>('1' + (sc - SDL_SCANCODE_KP_1));
        if(hotkey != 0)
        {
            if(const PlannerEntry* e = findPlannerByHotkey(hotkey))
                selectPlanner(e);
            return;
        }

        switch(sc)
        {
            case SDL_SCANCODE_SPACE:
            case SDL_SCANCODE_RETURN:
            case SDL_SCANCODE_KP_ENTER: toggleRun(); break;
            case SDL_SCANCODE_RIGHT:    stepOnce(); break;
            case SDL_SCANCODE_R:        resetSearch(); break;
            case SDL_SCANCODE_O:        tool = Tool::Obstacle; break;
            case SDL_SCANCODE_E:        tool = Tool::Erase; break;
            case SDL_SCANCODE_G:        tool = Tool::Goal; break;
            case SDL_SCANCODE_S:
                if(ctrl) saveCurrentMap(false);
                else tool = Tool::Start;
                break;
            case SDL_SCANCODE_EQUALS:
            case SDL_SCANCODE_KP_PLUS:  stepsPerFrame = std::min(stepsPerFrame * 2, 1024); break;
            case SDL_SCANCODE_MINUS:
            case SDL_SCANCODE_KP_MINUS: stepsPerFrame = std::max(stepsPerFrame / 2, 1); break;
            default: break;
        }
    }
}


// Maps

void App::refreshMapList()
{
    mapFiles = listMaps(mapsDir);
    selectedMap = -1;
    for(size_t i = 0; i < mapFiles.size(); i++)
        if(mapFiles[i] == currentMapName)
            selectedMap = static_cast<int>(i);
}

void App::requestAction(Pending action)
{
    pending = action;
    if(mapDirty)
    {
        openDiscardPopup = true; // ask first, the popup runs the action on "Discard"
        return;
    }
    if(action == Pending::LoadSelected) loadSelectedMap();
    if(action == Pending::NewMap) newMap(newRows, newCols);
    pending = Pending::None;
}

void App::placeMissingStartGoal(bool hasStart, bool hasGoal)
{
    // maps without start and goal lines, like the MovingAI benchmarks, get the first free cell
    // from the top left as start and the first one from the bottom right as goal
    if(!hasStart)
    {
        for(int i = 0; i < grid.numRows * grid.numColumns; i++)
        {
            int r = i / grid.numColumns, c = i % grid.numColumns;
            if(!grid.cells[r][c]) { grid.startCell = Cell(r, c, grid.numRows, grid.numColumns); break; }
        }
    }
    if(!hasGoal)
    {
        for(int i = grid.numRows * grid.numColumns - 1; i >= 0; i--)
        {
            int r = i / grid.numColumns, c = i % grid.numColumns;
            if(!grid.cells[r][c] && !(r == grid.startCell.row && c == grid.startCell.col))
            {
                grid.goalCell = Cell(r, c, grid.numRows, grid.numColumns);
                break;
            }
        }
    }
    // keep them clear even if the map had no free cell for them
    grid.setCellFree(grid.startCell.row, grid.startCell.col);
    grid.setCellFree(grid.goalCell.row, grid.goalCell.col);
}

void App::loadSelectedMap()
{
    if(selectedMap < 0 || selectedMap >= static_cast<int>(mapFiles.size()))
        return;

    const std::string name = mapFiles[selectedMap];
    const std::string path = (fs::path(mapsDir) / name).string();

    // load into a copy first so a bad file never breaks the current map
    Grid loaded = grid;
    MapLoadResult res = loadMap(path, loaded);
    if(!res.ok)
    {
        addLog("Load failed: " + res.error);
        return;
    }

    resetSearch();
    grid = loaded;
    changedCells.clear(); // edits to the old map are gone with it
    startMoved = goalMoved = false;
    // start and goal from the previous map may be outside the new one
    if(!res.hasStart && !isValidCell(grid.startCell.row, grid.startCell.col, grid.numRows, grid.numColumns)) grid.startCell = Cell();
    if(!res.hasGoal && !isValidCell(grid.goalCell.row, grid.goalCell.col, grid.numRows, grid.numColumns)) grid.goalCell = Cell();
    placeMissingStartGoal(res.hasStart, res.hasGoal);

    planner = plannerEntry->create(&grid);
    results.clear();
    currentMapName = name;
    mapDirty = false;
    std::snprintf(saveName, sizeof(saveName), "%s", fs::path(name).stem().string().c_str());
    addLog("Loaded " + name + " (" + std::to_string(grid.numRows) + "x" + std::to_string(grid.numColumns) + ").");
}

void App::newMap(int rows, int cols)
{
    changedCells.clear();
    startMoved = goalMoved = false;

    rows = std::clamp(rows, MAP_MIN_SIZE, MAP_MAX_SIZE);
    cols = std::clamp(cols, MAP_MIN_SIZE, MAP_MAX_SIZE);

    resetSearch();
    grid.resize(rows, cols);
    const int m = (std::min(rows, cols) > 10) ? 2 : 0;
    grid.startCell = Cell(m, m, rows, cols);
    grid.goalCell = Cell(rows - 1 - m, cols - 1 - m, rows, cols);

    planner = plannerEntry->create(&grid);
    results.clear();
    currentMapName = "untitled";
    selectedMap = -1;
    mapDirty = false;
    addLog("New empty map " + std::to_string(rows) + "x" + std::to_string(cols) + ".");
}

void App::saveCurrentMap(bool confirmedOverwrite)
{
    // keep the file name simple and portable with only letters, digits, '_' and '-'
    std::string name;
    for(const char* p = saveName; *p; p++)
    {
        const char ch = *p;
        if(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-') name += ch;
        else if(ch == ' ') name += '_';
    }
    if(name.empty())
    {
        addLog("Type a file name first.");
        return;
    }
    const std::string fileName = name + ".map";
    const std::string path = (fs::path(mapsDir) / fileName).string();

    // overwriting the open map is a normal save, but overwriting another file asks first
    if(!confirmedOverwrite && fileName != currentMapName && fs::exists(path))
    {
        openOverwritePopup = true;
        return;
    }

    std::error_code ec;
    fs::create_directories(mapsDir, ec);
    std::string error;
    if(!saveMap(path, grid, error))
    {
        addLog("Save failed: " + error);
        return;
    }

    currentMapName = fileName;
    mapDirty = false;
    refreshMapList();
    addLog("Saved " + fileName + ".");
}


// Drawing the grid

void App::ensureTexture()
{
    if(gridTexture && textureRows == grid.numRows && textureCols == grid.numColumns)
        return;
    if(gridTexture)
        SDL_DestroyTexture(gridTexture);

    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0"); // nearest neighbour scaling keeps the cells crisp
    gridTexture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING, grid.numColumns, grid.numRows);
    textureRows = grid.numRows;
    textureCols = grid.numColumns;
    pixels.assign(static_cast<size_t>(textureRows) * textureCols, COL_FREE);
}

void App::drawGrid()
{
    ensureTexture();
    const GridLayout L = layout();
    const int W = grid.numColumns;

    // first build one pixel per cell with the obstacles, then the search state and the path
    for(int r = 0; r < grid.numRows; r++)
        for(int c = 0; c < W; c++)
            pixels[r * W + c] = grid.cells[r][c] ? COL_BLOCKED : COL_FREE;

    if(mode != RunMode::Editing)
    {
        // search colours go only on free cells, because D* Lite also processes cells that just became obstacles
        for(const std::shared_ptr<Node>& n : planner->getExpandedNodes())
            if(!grid.cells[n->row][n->col]) pixels[n->row * W + n->col] = COL_EXPANDED;
        for(const std::shared_ptr<Node>& n : planner->getFrontierNodes())
            if(!grid.cells[n->row][n->col]) pixels[n->row * W + n->col] = COL_FRONTIER;
        if(std::shared_ptr<Node> cur = planner->getCurrentNode(); cur && mode != RunMode::Finished)
            pixels[cur->row * W + cur->col] = COL_CURRENT;
        for(const Cell& p : path) pixels[p.row * W + p.col] = COL_PATH;
    }

    // upload and draw the whole grid as one scaled texture, which stays fast even for 1024x1024 maps
    SDL_UpdateTexture(gridTexture, nullptr, pixels.data(), W * static_cast<int>(sizeof(uint32_t)));
    SDL_Rect dst = {L.x0, L.y0, L.cell * W, L.cell * grid.numRows};
    SDL_RenderCopy(renderer, gridTexture, nullptr, &dst);

    // grid lines, only when the cells are big enough to see them
    if(L.cell >= 6)
    {
        SDL_SetRenderDrawColor(renderer, 210, 210, 210, 255);
        for(int r = 0; r <= grid.numRows; r++)
            SDL_RenderDrawLine(renderer, dst.x, dst.y + r * L.cell, dst.x + dst.w, dst.y + r * L.cell);
        for(int c = 0; c <= W; c++)
            SDL_RenderDrawLine(renderer, dst.x + c * L.cell, dst.y, dst.x + c * L.cell, dst.y + dst.h);
    }
    SDL_SetRenderDrawColor(renderer, 120, 120, 120, 255);
    SDL_RenderDrawRect(renderer, &dst);

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);

    // rectangle preview while dragging
    if(drag == Drag::Rect)
    {
        const int r0 = std::min(anchorRow, lastRow), r1 = std::max(anchorRow, lastRow);
        const int c0 = std::min(anchorCol, lastCol), c1 = std::max(anchorCol, lastCol);
        SDL_Rect pr = {L.x0 + c0 * L.cell, L.y0 + r0 * L.cell, (c1 - c0 + 1) * L.cell, (r1 - r0 + 1) * L.cell};
        if(dragBlocks) SDL_SetRenderDrawColor(renderer, 30, 30, 30, 120);
        else SDL_SetRenderDrawColor(renderer, 230, 60, 60, 90);
        SDL_RenderFillRect(renderer, &pr);
        SDL_SetRenderDrawColor(renderer, dragBlocks ? 30 : 230, dragBlocks ? 30 : 60, dragBlocks ? 30 : 60, 255);
        SDL_RenderDrawRect(renderer, &pr);
    }

    // outline of the cell under the mouse
    if(hoverRow >= 0 && drag == Drag::None && !ImGui::GetIO().WantCaptureMouse)
    {
        const int size = (brush == Brush::Freehand && (tool == Tool::Obstacle || tool == Tool::Erase)) ? brushSize : 1;
        const int lo = -(size - 1) / 2;
        SDL_Rect hr = {L.x0 + (hoverCol + lo) * L.cell, L.y0 + (hoverRow + lo) * L.cell, size * L.cell, size * L.cell};
        SDL_SetRenderDrawColor(renderer, 255, 140, 0, 200);
        SDL_RenderDrawRect(renderer, &hr);
    }

    // start and goal markers, at least 8 px wide so they stay visible on big maps
    auto drawMarker = [&](const Cell& c, uint32_t color) {
        const int size = std::max(L.cell, 8);
        const int off = (size - L.cell) / 2;
        SDL_Rect m = {L.x0 + c.col * L.cell - off, L.y0 + c.row * L.cell - off, size, size};
        setDrawColor(renderer, color);
        SDL_RenderFillRect(renderer, &m);
        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
        SDL_RenderDrawRect(renderer, &m);
    };
    drawMarker(grid.startCell, COL_START);
    drawMarker(grid.goalCell, COL_GOAL);

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_NONE);
}


// Drawing the control panel

void App::drawPanel()
{
    int w = 0, h = 0;
    SDL_GetRendererOutputSize(renderer, &w, &h);

    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(static_cast<float>(PANEL_WIDTH), static_cast<float>(h)));
    ImGui::Begin("Path Planning", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse |
                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);

    panelPlanner();
    panelRun();
    panelEdit();
    panelMaps();
    panelResults();
    panelLegend();

    // latest message, hover over it to see the previous ones
    ImGui::Separator();
    if(!log.empty())
    {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.85f, 0.45f, 1.0f));
        ImGui::TextWrapped("%s", log.back().c_str());
        ImGui::PopStyleColor();
        if(log.size() > 1 && ImGui::BeginItemTooltip())
        {
            for(const std::string& m : log)
                ImGui::TextUnformatted(m.c_str());
            ImGui::EndTooltip();
        }
    }

    panelPopups();
    ImGui::End();

    // window title mirrors the important state
    std::string title = "Path Planning - " + plannerEntry->label + " - " + currentMapName + (mapDirty ? " *" : "");
    if(title != windowTitle)
    {
        windowTitle = title;
        SDL_SetWindowTitle(window, title.c_str());
    }
}

void App::panelPlanner()
{
    ImGui::SeparatorText("1. Planner");
    // radio buttons flow onto the next line when the row is full
    const ImGuiStyle& style = ImGui::GetStyle();
    const float avail = ImGui::GetContentRegionAvail().x;
    float lineWidth = 0.0f;
    for(const PlannerEntry& e : plannerRegistry())
    {
        std::string label = e.label + " [" + e.hotkey + "]";
        const float w = ImGui::GetFrameHeight() + style.ItemInnerSpacing.x + ImGui::CalcTextSize(label.c_str()).x;
        if(lineWidth > 0.0f && lineWidth + style.ItemSpacing.x + w <= avail)
        {
            ImGui::SameLine();
            lineWidth += style.ItemSpacing.x + w;
        }
        else
        {
            lineWidth = w;
        }
        if(ImGui::RadioButton(label.c_str(), plannerEntry == &e) && plannerEntry != &e)
            selectPlanner(&e);
    }
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.7f, 0.7f, 0.7f, 1.0f));
    ImGui::TextWrapped("%s", plannerEntry->description.c_str());
    ImGui::PopStyleColor();
}

void App::panelRun()
{
    ImGui::SeparatorText("2. Run");

    const float bw = (ImGui::GetContentRegionAvail().x - 2 * ImGui::GetStyle().ItemSpacing.x) / 3.0f;

    // the ##run suffix keeps the button ID unique, since the Start tool below uses the same label
    const char* runLabel = "Start##run";
    if(mode == RunMode::Running) runLabel = "Pause##run";
    else if(mode == RunMode::Paused) runLabel = "Resume##run";
    else if(mode == RunMode::Finished) runLabel = "Run again##run";

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.50f, 0.25f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.20f, 0.62f, 0.32f, 1.0f));
    if(ImGui::Button(runLabel, ImVec2(bw, 0))) toggleRun();
    ImGui::PopStyleColor(2);
    ImGui::SetItemTooltip("Space / Enter");

    ImGui::SameLine();
    ImGui::BeginDisabled(mode == RunMode::Running);
    if(ImGui::Button("Step", ImVec2(bw, 0))) stepOnce();
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("One expansion (Right arrow)");

    ImGui::SameLine();
    ImGui::BeginDisabled(mode == RunMode::Editing);
    if(ImGui::Button("Reset", ImVec2(bw, 0))) resetSearch();
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Clear the search, keep the map (R)");

    ImGui::SetNextItemWidth(-90);
    ImGui::SliderInt("Steps/frame", &stepsPerFrame, 1, 1024, "%d", ImGuiSliderFlags_Logarithmic);
    ImGui::SetItemTooltip("Search speed (+ / -)");

    bool cut = grid.allowCornerCutting;
    if(ImGui::Checkbox("Allow corner cutting", &cut))
    {
        grid.allowCornerCutting = cut;
        results.clear();
        if(mode != RunMode::Editing) resetSearch();
    }
    ImGui::SetItemTooltip("Allow diagonal moves between two obstacles that only touch at a corner");

    // status line
    ImVec4 color(0.75f, 0.75f, 0.75f, 1.0f);
    std::string status = "Editing: set up the map, then press Start";
    if(mode == RunMode::Running) { color = ImVec4(0.4f, 0.8f, 1.0f, 1.0f); status = "Searching..."; }
    if(mode == RunMode::Paused)  { color = ImVec4(1.0f, 0.8f, 0.3f, 1.0f); status = "Paused"; }
    if(mode == RunMode::Finished)
    {
        const bool found = !path.empty();
        color = found ? ImVec4(0.5f, 0.9f, 0.4f, 1.0f) : ImVec4(1.0f, 0.4f, 0.4f, 1.0f);
        status = found ? "Path found" : "No path to the goal";
    }
    ImGui::TextColored(color, "%s", status.c_str());

    // always two lines, so the controls below never jump when a run starts
    if(mode != RunMode::Editing)
        ImGui::Text("Steps %d   Frontier %zu   Expanded %zu",
                    planner->getStepCount(), planner->getFrontierNodes().size(), planner->getExpandedNodes().size());
    else
        ImGui::TextDisabled("Steps -   Frontier -   Expanded -");
    if(mode == RunMode::Finished && !path.empty())
        ImGui::Text("Path %zu cells   cost %d   (%.2f ms)", path.size(), pathCostEuclidean(path), runMs);
    else
        ImGui::TextDisabled("Path -");
}

void App::panelEdit()
{
    ImGui::SeparatorText("3. Edit map");

    auto toolButton = [&](const char* label, Tool t, const char* tip) {
        if(ImGui::RadioButton(label, tool == t)) tool = t;
        ImGui::SetItemTooltip("%s", tip);
    };
    toolButton("Obstacle", Tool::Obstacle, "Draw obstacles (O)");   ImGui::SameLine();
    toolButton("Erase", Tool::Erase, "Remove obstacles (E). Right-drag also erases"); ImGui::SameLine();
    toolButton("Start", Tool::Start, "Click to place the start (S)"); ImGui::SameLine();
    toolButton("Goal", Tool::Goal, "Click to place the goal (G)");

    const bool drawTool = (tool == Tool::Obstacle || tool == Tool::Erase);
    ImGui::BeginDisabled(!drawTool);
    if(ImGui::RadioButton("Rectangle", brush == Brush::Rectangle)) brush = Brush::Rectangle;
    ImGui::SameLine();
    if(ImGui::RadioButton("Freehand", brush == Brush::Freehand)) brush = Brush::Freehand;
    if(brush == Brush::Freehand)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-1);
        ImGui::SliderInt("##brush", &brushSize, 1, 9, "size %d");
    }
    ImGui::EndDisabled();

    if(ImGui::Button("Clear obstacles"))
    {
        for(int r = 0; r < grid.numRows; r++)
            for(int c = 0; c < grid.numColumns; c++)
                setCell(r, c, false);
    }
    ImGui::SameLine();
    ImGui::TextDisabled("(?)");
    ImGui::SetItemTooltip("Drag the green (start) and red (goal) squares to move them.\nRight mouse button always erases.");

    ImGui::Text("Start %d,%d  Goal %d,%d", grid.startCell.row, grid.startCell.col, grid.goalCell.row, grid.goalCell.col);
    if(hoverRow >= 0)
    {
        ImGui::SameLine();
        ImGui::TextDisabled("  Cursor %d,%d", hoverRow, hoverCol);
    }
}

void App::panelMaps()
{
    ImGui::SeparatorText("4. Maps");

    ImGui::Text("Current: %s%s  (%dx%d)", currentMapName.c_str(), mapDirty ? " *" : "", grid.numRows, grid.numColumns);

    // saved maps in the maps folder. A double click loads one
    if(ImGui::BeginListBox("##maps", ImVec2(-1, 5.25f * ImGui::GetTextLineHeightWithSpacing())))
    {
        for(int i = 0; i < static_cast<int>(mapFiles.size()); i++)
        {
            const bool selected = (i == selectedMap);
            if(ImGui::Selectable(mapFiles[i].c_str(), selected, ImGuiSelectableFlags_AllowDoubleClick))
            {
                selectedMap = i;
                if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    requestAction(Pending::LoadSelected);
            }
        }
        if(mapFiles.empty())
            ImGui::TextDisabled("No .map files in %s", mapsDir.c_str());
        ImGui::EndListBox();
    }

    const float bw = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2.0f;
    ImGui::BeginDisabled(selectedMap < 0);
    if(ImGui::Button("Load selected", ImVec2(bw, 0))) requestAction(Pending::LoadSelected);
    ImGui::EndDisabled();
    ImGui::SameLine();
    if(ImGui::Button("Refresh list", ImVec2(bw, 0))) refreshMapList();

    // save
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 70.0f);
    const bool enter = ImGui::InputText("##savename", saveName, sizeof(saveName), ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SetItemTooltip("File name, saved as <name>.map in the maps folder");
    ImGui::SameLine();
    if(ImGui::Button("Save", ImVec2(-1, 0)) || enter) saveCurrentMap(false);
    ImGui::SetItemTooltip("Ctrl+S");

    // new empty map
    ImGui::SetNextItemWidth(bw * 0.62f);
    ImGui::InputInt("##rows", &newRows, 0);
    ImGui::SameLine(); ImGui::TextUnformatted("x"); ImGui::SameLine();
    ImGui::SetNextItemWidth(bw * 0.62f);
    ImGui::InputInt("##cols", &newCols, 0);
    newRows = std::clamp(newRows, MAP_MIN_SIZE, MAP_MAX_SIZE);
    newCols = std::clamp(newCols, MAP_MIN_SIZE, MAP_MAX_SIZE);
    ImGui::SameLine();
    if(ImGui::Button("New map", ImVec2(-1, 0))) requestAction(Pending::NewMap);
    ImGui::SetItemTooltip("Empty map of rows x columns");
}

void App::panelResults()
{
    ImGui::SeparatorText("Results on this map");
    if(!results.empty())
    {
        ImGui::SameLine(ImGui::GetContentRegionMax().x - 42.0f);
        if(ImGui::SmallButton("Clear"))
            results.clear();
    }
    if(results.empty())
    {
        ImGui::TextDisabled("Run planners here to compare them.");
        return;
    }

    if(ImGui::BeginTable("results", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
    {
        ImGui::TableSetupColumn("Planner");
        ImGui::TableSetupColumn("Expanded");
        ImGui::TableSetupColumn("Cells");
        ImGui::TableSetupColumn("Cost");
        ImGui::TableSetupColumn("ms");
        ImGui::TableHeadersRow();
        for(const RunResult& r : results)
        {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(r.planner.c_str());
            ImGui::TableSetColumnIndex(1); ImGui::Text("%zu", r.expanded);
            if(r.found)
            {
                ImGui::TableSetColumnIndex(2); ImGui::Text("%zu", r.pathCells);
                ImGui::TableSetColumnIndex(3); ImGui::Text("%d", r.pathCost);
            }
            else
            {
                ImGui::TableSetColumnIndex(2); ImGui::TextDisabled("-");
                ImGui::TableSetColumnIndex(3); ImGui::TextDisabled("no path");
            }
            ImGui::TableSetColumnIndex(4); ImGui::Text("%.1f", r.ms);
        }
        ImGui::EndTable();
    }
}

void App::panelLegend()
{
    ImGui::SeparatorText("Legend");
    auto item = [](const char* id, uint32_t color, const char* text) {
        ImGui::ColorButton(id, toImVec4(color), ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker | ImGuiColorEditFlags_NoDragDrop, ImVec2(12, 12));
        ImGui::SameLine();
        ImGui::TextUnformatted(text);
    };
    const float col = ImGui::GetContentRegionAvail().x / 3.0f;
    item("##ls", COL_START, "Start");     ImGui::SameLine(col);
    item("##lg", COL_GOAL, "Goal");       ImGui::SameLine(2 * col);
    item("##lp", COL_PATH, "Path");
    item("##lf", COL_FRONTIER, "Frontier"); ImGui::SameLine(col);
    item("##le", COL_EXPANDED, "Expanded"); ImGui::SameLine(2 * col);
    item("##lc", COL_CURRENT, "Current");
}

void App::panelPopups()
{
    if(openDiscardPopup) { ImGui::OpenPopup("Unsaved changes"); openDiscardPopup = false; }
    if(openOverwritePopup) { ImGui::OpenPopup("Overwrite map?"); openOverwritePopup = false; }

    if(ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::Text("'%s' has unsaved changes.", currentMapName.c_str());
        ImGui::Text("Discard them?");
        if(ImGui::Button("Discard", ImVec2(110, 0)))
        {
            mapDirty = false;
            if(pending == Pending::LoadSelected) loadSelectedMap();
            if(pending == Pending::NewMap) newMap(newRows, newCols);
            pending = Pending::None;
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel", ImVec2(110, 0)))
        {
            pending = Pending::None;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if(ImGui::BeginPopupModal("Overwrite map?", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::Text("A map named '%s.map' already exists.", saveName);
        ImGui::Text("Replace it?");
        if(ImGui::Button("Overwrite", ImVec2(110, 0)))
        {
            saveCurrentMap(true);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if(ImGui::Button("Cancel", ImVec2(110, 0)))
            ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}
