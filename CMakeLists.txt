cmake_minimum_required(VERSION 3.16)
project(ur5e_kinematics_mujoco LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(mujoco REQUIRED)

add_executable(hello_ur5e src/hello_ur5e.cpp)
target_link_libraries(hello_ur5e PRIVATE mujoco::mujoco)