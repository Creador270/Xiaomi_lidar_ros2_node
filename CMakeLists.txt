cmake_minimum_required(VERSION 3.16)
project(XiaomiLidar_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)  # use the config file that Boost ships
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

find_library(GPIO_LIBRARY lgpio REQUIRED)
find_path(GPIO_INCLUDE_DIR lgpio.h REQUIRED)

# Everything that does not need ROS, so it can be unit tested on its own.
add_library(lidar_core STATIC
  src/lidar_protocol.cpp
  src/motor_controller.cpp
  src/Slidar.cpp
  src/sysfs_pwm.cpp
  src/pwm_gpio.cpp
)
target_include_directories(lidar_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(lidar_core PRIVATE ${GPIO_INCLUDE_DIR})
target_link_libraries(lidar_core PUBLIC Boost::headers Threads::Threads ${GPIO_LIBRARY})

add_executable(lidar_node src/main.cpp src/lidar_node.cpp)
target_link_libraries(lidar_node
  lidar_core rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

install(TARGETS lidar_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lidar_core test/test_lidar_core.cpp)
  target_link_libraries(test_lidar_core lidar_core)
endif()

ament_package()
