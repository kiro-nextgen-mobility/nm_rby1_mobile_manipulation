# Project-owned minimal build wrapper; the upstream C++ source is unmodified.
# The original build definition is preserved as CMakeLists.upstream.txt.
cmake_minimum_required(VERSION 3.16)
project(nex1_global_path_planner LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(nlohmann_json REQUIRED)
add_library(nex1_global_path_planner_core
  src/global_path_planner.cpp
  src/map_loader.cpp
  src/usv_logic.cpp)
add_library(nex1_global_path_planner::core ALIAS nex1_global_path_planner_core)
target_include_directories(nex1_global_path_planner_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(nex1_global_path_planner_core PUBLIC ${OpenCV_LIBS}
  PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(nex1_global_path_planner_core PRIVATE NEX1_GLOBAL_CORE_ONLY=1)
