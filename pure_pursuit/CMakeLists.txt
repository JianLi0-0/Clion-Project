cmake_minimum_required(VERSION 3.31)
project(pure_pursuit)

set(CMAKE_CXX_STANDARD 17)

set(Python3_ROOT_DIR "/opt/miniconda3/envs/system")
set(Python3_EXECUTABLE "/opt/miniconda3/envs/system/bin/python3")

find_package(Python3 REQUIRED COMPONENTS
    Interpreter
    Development
    NumPy
)

add_executable(pure_pursuit main.cpp)

target_link_libraries(pure_pursuit PRIVATE
    Python3::Python
    Python3::Module
    Python3::NumPy
)
