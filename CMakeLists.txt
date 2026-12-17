cmake_minimum_required(VERSION 3.20)
project(mavlink_bridge)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ifc_msgs REQUIRED)
find_package(libmavconn REQUIRED)
find_package(mavlink REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(${PROJECT_NAME} src/main.cpp)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
    ${libmavconn_INCLUDE_DIRS}
    ${mavlink_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    ${libmavconn_LIBRARIES}
    ifc_msgs::ifc_msgs__rosidl_typesupport_cpp
    rclcpp::rclcpp
)

install(TARGETS ${PROJECT_NAME}
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    enable_testing()
    add_executable(mavlink_bridge_time_sync test/test_time_sync.cpp)
    target_include_directories(mavlink_bridge_time_sync PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    add_test(NAME mavlink_bridge_time_sync COMMAND mavlink_bridge_time_sync)
endif()

ament_export_dependencies(ifc_msgs libmavconn mavlink rclcpp)

ament_package()
