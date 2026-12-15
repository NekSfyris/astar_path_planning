#include <SDL.h>

#include <algorithm>
#include <memory>
#include <string>

#include "Grid.h"
#include "Cell.h"
#include "utils.h"
#include "planners/Planner.h"
#include "planners/PlannerRegistry.h"


static void printControls()
{
    cout << endl << "#####-------------------------------------#####" << endl << endl;
    cout << "Keys work only while the GRID WINDOW has focus (click on it first), not the terminal." << endl;
    cout << "Draw obstacles with the mouse (click and drag)." << endl;
    cout << "Planners:";
    for(const PlannerEntry& entry : plannerRegistry())
        cout << "  [" << entry.hotkey << "] " << entry.key;
    cout << endl;
    cout << "ENTER/SPACE : start planning      C : clear obstacles (while editing)" << endl;
    cout << "+ / -       : faster / slower     R : back to obstacle editing" << endl;
    cout << "Pressing a planner key while planning re-runs it on the same map." << endl << endl;
}

// Physical number key (top row or numpad) to the hotkey character used in the PlannerRegistry.
// Scancodes are the physical key positions, so this works on any keyboard layout (e.g. Greek).
static char scancodeToHotkey(SDL_Scancode sc)
{
    if(sc >= SDL_SCANCODE_1 && sc <= SDL_SCANCODE_9)
        return static_cast<char>('1' + (sc - SDL_SCANCODE_1));
    if(sc >= SDL_SCANCODE_KP_1 && sc <= SDL_SCANCODE_KP_9)
        return static_cast<char>('1' + (sc - SDL_SCANCODE_KP_1));
    return 0;
}

static void updateTitle(SDL_Window* window, const Planner& planner, int stepsPerFrame)
{
    std::string title = "Path Planning Grid - " + planner.name() + "  |  " + std::to_string(stepsPerFrame) + " steps/frame";
    SDL_SetWindowTitle(window, title.c_str());
}


int main(int argc, char* argv[])
{

    // Get the planner the user pecified. Default is the first in the PlannerRegistry
    const PlannerEntry* plannerEntry = &plannerRegistry().front();
    if(argc > 1)
    {
        plannerEntry = findPlannerByKey(argv[1]);
        if(plannerEntry == nullptr)
        {
            cerr << "Unknown planner '" << argv[1] << "'. Available:";
            for(const PlannerEntry& entry : plannerRegistry())
                cerr << " " << entry.key;
            cerr << endl;
            return 1;
        }
    }

    // Initialize SDL
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        SDL_Log("SDL could not initialize! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }

    // Define window dimensions
    const int windowWidth = 800;
    const int windowHeight = 800;
    // create a window
    SDL_Window* window = SDL_CreateWindow("Path Planning Grid", SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED, windowWidth, windowHeight, SDL_WINDOW_SHOWN);
    if (window == nullptr) {
        SDL_Log("Window could not be created! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }

    // Create a renderer
    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);
    if (renderer == nullptr) {
        SDL_Log("Renderer could not be created! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }


    // Grid parameters
    int numRows = 80;
    int numColumns = 80;

    // Cell size to fill the window
    int cellSize = 800 / numColumns;

    int start_row = 5;
    int start_col = 5;
    int goal_row = 65;
    int goal_col = 65;


    // Initialize the planner objects
    // define your grid, start point, and goal point
    Grid grid(numRows, numColumns);
    grid.startCell = Cell(start_row, start_col, numRows, numColumns);
    grid.goalCell = Cell(goal_row, goal_col, numRows, numColumns);

    // Generic Planner interface
    std::unique_ptr<Planner> planner = plannerEntry->create(&grid);

    // Current state
    SDLState currentState = OBSTACLE_SELECTION;


    // Param initialization
    SDL_Event event;
    int startCellX = -1;
    int startCellY = -1;
    int endCellX = -1;
    int endCellY = -1;
    bool selecting = false; // flag for selecting multiple cells for obstacles
    bool quit = false; // flag to quit
    bool path_found = false; // flag to check if we need to paint the final path to goal

    std::vector<Cell> path_to_goal; // if we find a path to goal, store it here

    // Planner steps executed per rendered frame (+/- keys)
    int stepsPerFrame = 1;

    // Frame rate control
    const int FPS = 45;
    const int frameDelay = 1000 / FPS;
    Uint32 frameStart;

    // Throw away the current search and go back to INIT
    auto resetSearch = [&]() {
        planner->reset();
        path_to_goal.clear();
        path_found = false;
    };

    // Print user guide
    printControls();
    updateTitle(window, *planner, stepsPerFrame);

    // Main event loop
    while (!quit)
    {

        // Initial frame time
        frameStart = SDL_GetTicks();

        while(SDL_PollEvent(&event))
        {
            if(event.type == SDL_QUIT)
            {
                quit = true;
            }

            // Keyboard (any state). Held-down auto-repeat events are ignored
            if(event.type == SDL_KEYDOWN && !event.key.repeat)
            {
                // Physical key position, independent of the keyboard layout (Greek, English, ...)
                SDL_Scancode sc = event.key.keysym.scancode;

                // Planner selection keys ('1', '2', ...) on the top row or the numpad
                char hotkey = scancodeToHotkey(sc);
                const PlannerEntry* selected = (hotkey != 0) ? findPlannerByHotkey(hotkey) : nullptr;

                if(selected != nullptr)
                {
                    plannerEntry = selected;
                    planner = plannerEntry->create(&grid);
                    path_to_goal.clear();
                    path_found = false;
                    cout << ">> Selected planner: " << planner->name()
                         << (currentState == PATH_PLANNING ? " (re-running on the same map)" : " (press ENTER/SPACE to start)") << endl;
                }
                else if(sc == SDL_SCANCODE_RETURN || sc == SDL_SCANCODE_KP_ENTER || sc == SDL_SCANCODE_SPACE)
                {
                    if(currentState == OBSTACLE_SELECTION)
                    {
                        resetSearch();
                        currentState = PATH_PLANNING;
                        cout << ">> Planning started with " << planner->name() << endl;
                    }
                }
                else if(sc == SDL_SCANCODE_R)
                {
                    resetSearch();
                    currentState = OBSTACLE_SELECTION;
                    cout << ">> Back to obstacle editing. Press ENTER/SPACE to plan again." << endl;
                }
                else if(sc == SDL_SCANCODE_C)
                {
                    if(currentState == OBSTACLE_SELECTION)
                    {
                        grid.cells.assign(numRows, std::vector<bool>(numColumns, false));
                        cout << ">> Obstacles cleared." << endl;
                    }
                    else
                    {
                        cout << ">> C works only while editing. Press R first." << endl;
                    }
                }
                // '+' is Shift+'=' on most layouts, so the '=' key alone also speeds up
                else if(sc == SDL_SCANCODE_EQUALS || sc == SDL_SCANCODE_KP_PLUS)
                {
                    stepsPerFrame = std::min(stepsPerFrame * 2, 512);
                    cout << ">> Speed: " << stepsPerFrame << " steps/frame" << endl;
                }
                else if(sc == SDL_SCANCODE_MINUS || sc == SDL_SCANCODE_KP_MINUS)
                {
                    stepsPerFrame = std::max(stepsPerFrame / 2, 1);
                    cout << ">> Speed: " << stepsPerFrame << " steps/frame" << endl;
                }

                updateTitle(window, *planner, stepsPerFrame);
            }

            // Draw obstacles (only while editing)
            if(currentState == OBSTACLE_SELECTION)
            {
                if(event.type == SDL_MOUSEBUTTONDOWN)
                {
                    startCellX = event.button.x / cellSize;
                    startCellY = event.button.y / cellSize;
                    selecting = true;
                }
                else if(event.type == SDL_MOUSEBUTTONUP)
                {
                    endCellX = event.button.x / cellSize;
                    endCellY = event.button.y / cellSize;
                    selecting = false;


                    // Speciy the selected cells as blocked
                    for(int i = startCellX; i <= endCellX; i++)
                    {
                        for(int j = startCellY; j <= endCellY; j++)
                        {
                            grid.setCellBlocked(j, i);
                        }
                    }

                }
                else if(event.type == SDL_MOUSEMOTION && selecting)
                {
                    // Continuously update the ending cell's coordinates
                    endCellX = event.motion.x / cellSize;
                    endCellY = event.motion.y / cellSize;

                    // Update the grid based on the selection
                    for(int i = std::min(startCellX, endCellX); i <= std::max(startCellX, endCellX); i++)
                    {
                        for(int j = std::min(startCellY, endCellY); j <= std::max(startCellY, endCellY); j++)
                        {
                            // Update the grid with true for the selected cells
                            if (i >= 0 && i < numRows && j >= 0 && j < numColumns)
                            {
                                grid.cells[j][i] = true;
                            }
                        }
                    }
                }
            }
        }


        // Do the path planning. This state does not have any dependency on SDL events
        if(currentState == PATH_PLANNING)
        {
            for(int s = 0; s < stepsPerFrame; s++)
            {
                // Action based on state of the path planner
                if(planner->state == INIT)
                {
                    cout << planner->name() << ": " << planner->stateMessage() << endl;

                    // Initialize path planning
                    planner->initPlanner(grid.startCell, grid.goalCell);
                }
                else if(planner->state == EXPLORING)
                {
                    // Do one step of the planner
                    planner->step();
                }

                if(planner->state == NO_PATH || planner->state == PATH_FOUND)
                {
                    cout << planner->name() << ": " << planner->stateMessage() << endl;

                    if(planner->state == PATH_FOUND)
                    {
                        // Path found, store it
                        path_to_goal = planner->getPath();

                        // We use this to plot the path
                        path_found = true;
                    }

                    // Print this run's diagnostics
                    cout << "  steps (expansions): " << planner->getStepCount()
                         << " | expanded cells: " << planner->getExpandedNodes().size()
                         << " | path cells: " << path_to_goal.size()
                         << " | path cost (10/14 units): " << pathCostEuclidean(path_to_goal) << endl;

                    // Change state to the final one
                    planner->state = FINISH;
                }

                if(planner->state == FINISH)
                    break;
            }
        }



        // Draw background
        // Clear the renderer with a white background
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255); // White (R, G, B, A)
        SDL_RenderClear(renderer);

        // Render the grid
        SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255); // Black grid lines (R, G, B, A)

        // Draw horizontal grid lines
        for (int i = 0; i <= numRows; i++)
        {
            SDL_RenderDrawLine(renderer, 0, i * cellSize, numColumns * cellSize, i * cellSize);
        }

        // Draw vertical grid lines
        for (int j = 0; j <= numColumns; j++)
        {
            SDL_RenderDrawLine(renderer, j * cellSize, 0, j * cellSize, numRows * cellSize);
        }

        // Draw cells
        // blocked cells
        for(int i = 0; i < numRows; i++)
        {
            for (int j = 0; j < numColumns; j++)
            {
                if (grid.cells[i][j])
                {
                    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
                    SDL_Rect blockedCell = {j * cellSize, i * cellSize, cellSize, cellSize};
                    SDL_RenderFillRect(renderer, &blockedCell);
                }
            }
        }


        // Frontier cells waiting to be expanded
        SDL_SetRenderDrawColor(renderer, 40, 122, 165, 255); // Dark Blue (R, G, B, A)
        for(const std::shared_ptr<Node>& openNode : planner->getFrontierNodes())
        {
            SDL_Rect openCell = {(openNode->col) * cellSize, (openNode->row) * cellSize, cellSize, cellSize};
            SDL_RenderFillRect(renderer, &openCell);
        }


        // Expanded cells
        SDL_SetRenderDrawColor(renderer, 162, 255, 250, 255); // Light Blue (R, G, B, A)
        for(const std::shared_ptr<Node>& closedNode : planner->getExpandedNodes())
        {
            SDL_Rect closedCell = {(closedNode->col) * cellSize, (closedNode->row) * cellSize, cellSize, cellSize};
            SDL_RenderFillRect(renderer, &closedCell);
        }


        // Current cell (the one expanded in the last step)
        std::shared_ptr<Node> currNode = planner->getCurrentNode();
        if(currNode != nullptr && !path_found)
        {
            SDL_SetRenderDrawColor(renderer, 255, 140, 0, 255); // Orange (R, G, B, A)
            SDL_Rect currentCell = {(currNode->col) * cellSize, (currNode->row) * cellSize, cellSize, cellSize};
            SDL_RenderFillRect(renderer, &currentCell);
        }

        // If we found path, plot it
        if(path_found==true)
        {
            SDL_SetRenderDrawColor(renderer, 190, 200, 0, 255); // Olive (R, G, B, A)
            for(int i=0; i<path_to_goal.size(); i++)
            {
                SDL_Rect pathCell = {(path_to_goal[i].col) * cellSize, (path_to_goal[i].row) * cellSize, cellSize, cellSize};
                SDL_RenderFillRect(renderer, &pathCell);
            }
        }

        // Start cell
        SDL_SetRenderDrawColor(renderer, 0, 255, 0, 255); // Green (R, G, B, A)
        SDL_Rect startCell = {(start_col) * cellSize, (start_row) * cellSize, cellSize, cellSize};
        SDL_RenderFillRect(renderer, &startCell);

        // Goal cell
        SDL_SetRenderDrawColor(renderer, 255, 0, 0, 255); // Red (R, G, B, A)
        SDL_Rect goalCell = {(goal_col) * cellSize, (goal_row) * cellSize, cellSize, cellSize};
        SDL_RenderFillRect(renderer, &goalCell);


        // Frame rate control with defined FPS
        int frameTime = SDL_GetTicks() - frameStart;
        if(frameTime < frameDelay)
        {
            SDL_Delay(frameDelay - frameTime);
        }

        // Update the screen
        SDL_RenderPresent(renderer);

    }

    // Cleanup and quit
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}