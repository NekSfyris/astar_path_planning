cmake_minimum_required(VERSION 3.14)

project(path_planning)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(SDL2 REQUIRED)


# Core library: grid, maps and all planners (no SDL / GUI dependency)
add_library(planning_core STATIC
    src/Cell.cpp
    src/Grid.cpp
    src/MapIO.cpp
    src/planners/Planner.cpp
    src/planners/PlannerRegistry.cpp
    src/planners/AStar.cpp
    src/planners/BFS.cpp
    src/planners/DFS.cpp
    src/planners/DStarLite.cpp
    src/planners/Dijkstra.cpp
)
target_include_directories(planning_core PUBLIC include)


# Dear ImGui for the control panel, downloaded once at configure time (needs internet the first time)
include(FetchContent)
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.91.9b
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl2.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdlrenderer2.cpp
)
target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends ${SDL2_INCLUDE_DIRS})
target_link_libraries(imgui PUBLIC ${SDL2_LIBRARIES})


# Interactive tool
add_executable(${PROJECT_NAME}
    src/main.cpp
    src/gui/App.cpp
)
target_link_libraries(${PROJECT_NAME} PRIVATE planning_core imgui)
# maps/ folder of the project, so load/save works from any working directory
target_compile_definitions(${PROJECT_NAME} PRIVATE MAPS_DIR="${CMAKE_SOURCE_DIR}/maps")


# unit tests, run with ctest --output-on-failure after make
enable_testing()
add_executable(planner_tests tests/test_planners.cpp)
target_link_libraries(planner_tests PRIVATE planning_core)
target_compile_definitions(planner_tests PRIVATE MAPS_DIR="${CMAKE_SOURCE_DIR}/maps")
add_test(NAME planner_tests COMMAND planner_tests)