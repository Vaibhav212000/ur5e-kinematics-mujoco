cmake_minimum_required(VERSION 3.16)
project(ur5e_kinematics_mujoco LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(mujoco REQUIRED)

add_executable(hello_ur5e src/hello_ur5e.cpp)
target_link_libraries(hello_ur5e PRIVATE mujoco::mujoco)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(frames_demo src/frames_demo.cpp)
target_include_directories(frames_demo PRIVATE include)
target_link_libraries(frames_demo PRIVATE Eigen3::Eigen)

add_executable(fk_demo src/fk_demo.cpp)
target_include_directories(fk_demo PRIVATE include)
target_link_libraries(fk_demo PRIVATE Eigen3::Eigen)
