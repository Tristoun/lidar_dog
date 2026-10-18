cmake_minimum_required(VERSION 3.16)
project(LidarMapViewer VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Network)

add_executable(lidar_viewer
    main.cpp
    MainWindow.h MainWindow.cpp
    MapView.h MapView.cpp
    OccupancyMap.h OccupancyMap.cpp
    RobotLink.h RobotLink.cpp
    LidarScan.h
    Pose2D.h
)

target_link_libraries(lidar_viewer PRIVATE Qt6::Widgets Qt6::Network)
