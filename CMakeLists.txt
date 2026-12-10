cmake_minimum_required(VERSION 3.16)
project(LidarMapViewer VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Network)

# Qt Creator does not source ROS. Jazzy's CMake files run a Python helper that
# imports ament_package, which lives in the distro's site-packages.
set(_ros_prefix "/opt/ros/jazzy")
if(EXISTS "${_ros_prefix}/share/rclcpp/cmake/rclcppConfig.cmake")
    list(APPEND CMAKE_PREFIX_PATH "${_ros_prefix}")
    string(FIND "$ENV{AMENT_PREFIX_PATH}" "${_ros_prefix}" _ros_ament_at)
    if(_ros_ament_at EQUAL -1)
        if("$ENV{AMENT_PREFIX_PATH}" STREQUAL "")
            set(ENV{AMENT_PREFIX_PATH} "${_ros_prefix}")
        else()
            set(ENV{AMENT_PREFIX_PATH} "${_ros_prefix}:$ENV{AMENT_PREFIX_PATH}")
        endif()
    endif()
    file(GLOB _ros_py_sites "${_ros_prefix}/lib/python3*/site-packages")
    foreach(_site ${_ros_py_sites})
        string(FIND "$ENV{PYTHONPATH}" "${_site}" _ros_py_at)
        if(_ros_py_at EQUAL -1)
            if("$ENV{PYTHONPATH}" STREQUAL "")
                set(ENV{PYTHONPATH} "${_site}")
            else()
                set(ENV{PYTHONPATH} "${_site}:$ENV{PYTHONPATH}")
            endif()
        endif()
    endforeach()
    find_package(rclcpp QUIET)
    find_package(nav_msgs QUIET)
endif()

add_executable(lidar_viewer
    main.cpp
    MainWindow.h MainWindow.cpp
    MapView.h MapView.cpp
    OccupancyMap.h OccupancyMap.cpp
    RobotLink.h RobotLink.cpp
    PathPublisher.h PathPublisher.cpp
    PatrolPath.h PatrolPath.cpp
    GeoTiles.h GeoTiles.cpp
    LidarScan.h
    ObstacleSnapshot.h
    DetectionSnapshot.h
    CollectionSnapshot.h
    RobotState.h
    Pose2D.h
)

target_link_libraries(lidar_viewer PRIVATE Qt6::Widgets Qt6::Network)

if(rclcpp_FOUND AND nav_msgs_FOUND)
    target_compile_definitions(lidar_viewer PRIVATE LIDAR_DOG_HAS_ROS2=1)
    target_link_libraries(lidar_viewer PRIVATE
        rclcpp::rclcpp
        nav_msgs::nav_msgs__rosidl_typesupport_cpp
    )
    set_target_properties(lidar_viewer PROPERTIES
        BUILD_RPATH "/opt/ros/jazzy/lib"
        INSTALL_RPATH "/opt/ros/jazzy/lib"
    )
    message(STATUS "ROS 2 Jazzy found: optional local nav_msgs/Path; robot path is UDP JSON")
else()
    message(STATUS "ROS 2 not found: UDP path send still works")
endif()
