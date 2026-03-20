cmake_minimum_required(VERSION 3.10)
project(CameraCalibrationAR)

set(CMAKE_CXX_STANDARD 17)

find_package(OpenCV REQUIRED)
find_package(OpenGL REQUIRED)
find_package(glfw3  REQUIRED)   # sudo apt install libglfw3-dev libglu1-mesa-dev

include_directories(${OpenCV_INCLUDE_DIRS})

add_executable(ar_project
    main.cpp
    task1.cpp
    task2.cpp
    task3.cpp
    task4.cpp
    task5.cpp
    task6.cpp
    task7.cpp
    task8.cpp
)

target_link_libraries(ar_project
    ${OpenCV_LIBS}
    OpenGL::GL
    OpenGL::GLU
    glfw
)