#include <SDL.h>

#include <cstdio>
#include <filesystem>

#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"

#include "gui/App.h"

// CMake sets this to the maps folder of the project, so maps are found from any working folder
#ifndef MAPS_DIR
#define MAPS_DIR "maps"
#endif


// Bigger, smoother font than the ImGui default when a common system font exists
static void loadFont()
{
    const char* candidates[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    };
    ImGuiIO& io = ImGui::GetIO();
    for(const char* path : candidates)
    {
        if(std::filesystem::exists(path) && io.Fonts->AddFontFromFileTTF(path, 15.0f))
            return;
    }
    io.Fonts->AddFontDefault();
}


int main(int, char**)
{
    // Initialize SDL
    if(SDL_Init(SDL_INIT_VIDEO) < 0)
    {
        SDL_Log("SDL could not initialize! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }

    // the window has the control panel on the left and the grid on the right. It can be resized
    // and the grid rescales to fit
    SDL_Window* window = SDL_CreateWindow("Path Planning", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                          App::PANEL_WIDTH + 880, 880, SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);
    if(window == nullptr)
    {
        SDL_Log("Window could not be created! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }
    SDL_SetWindowMinimumSize(window, App::PANEL_WIDTH + 400, 600);

    // Renderer with vsync, so the loop does not spin faster than the screen
    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if(renderer == nullptr)
    {
        SDL_Log("Renderer could not be created! SDL_Error: %s\n", SDL_GetError());
        return 1;
    }

    // Dear ImGui setup for the control panel
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; // no imgui.ini files next to the executable
    ImGui::StyleColorsDark();
    ImGui::GetStyle().FrameRounding = 3.0f;
    ImGui::GetStyle().WindowRounding = 0.0f;
    loadFont();
    ImGui_ImplSDL2_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer2_Init(renderer);

    App app(window, renderer, MAPS_DIR);

    // frame rate cap, which also covers drivers without vsync
    const Uint32 frameDelay = 1000 / 60;

    bool quit = false;
    while(!quit)
    {
        const Uint32 frameStart = SDL_GetTicks();

        SDL_Event event;
        while(SDL_PollEvent(&event))
        {
            ImGui_ImplSDL2_ProcessEvent(&event); // the panel sees every event first
            if(event.type == SDL_QUIT)
                quit = true;
            if(event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_CLOSE && event.window.windowID == SDL_GetWindowID(window))
                quit = true;
            app.handleEvent(event);
        }

        // advance the planner
        app.update();

        // build the panel
        ImGui_ImplSDLRenderer2_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();
        app.drawPanel();
        ImGui::Render();

        // draw the background and the grid first, then the panel on top
        SDL_RenderSetScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
        SDL_SetRenderDrawColor(renderer, 236, 238, 241, 255);
        SDL_RenderClear(renderer);
        app.drawGrid();
        ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);
        SDL_RenderPresent(renderer);

        const Uint32 frameTime = SDL_GetTicks() - frameStart;
        if(frameTime < frameDelay)
            SDL_Delay(frameDelay - frameTime);
    }

    // Cleanup and quit
    ImGui_ImplSDLRenderer2_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImGui::DestroyContext();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
