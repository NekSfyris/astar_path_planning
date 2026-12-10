cmake_minimum_required(VERSION 3.10)

project(path_planning)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#set(CMAKE_PREFIX_PATH "/usr")

find_package(SDL2 REQUIRED)

# Core library: grid + all planners
add_library(planning_core STATIC
    src/Cell.cpp
    src/Grid.cpp
    src/planners/Planner.cpp
    src/planners/PlannerRegistry.cpp
    src/planners/AStar.cpp
    src/planners/BFS.cpp
)
target_include_directories(planning_core PUBLIC include)

# Create the executable
add_executable(${PROJECT_NAME} src/main.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE ${SDL2_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PRIVATE planning_core ${SDL2_LIBRARIES})

# runs every planner on the same map
add_executable(planner_bench tools/planner_bench.cpp)
target_link_libraries(planner_bench PRIVATE planning_core)

# Set the output directory to the project root
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR})