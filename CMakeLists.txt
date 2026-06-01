cmake_minimum_required(VERSION 3.8)
project(lds_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(lds_node src/lds_node.cpp)
target_include_directories(lds_node PRIVATE src)
ament_target_dependencies(lds_node rclcpp sensor_msgs)

# Optional: lgpio for driving host-spun LiDAR motors (LDS02RR, Delta-2A).
# Without it the node still builds and reads any already-spinning LiDAR.
find_library(LGPIO_LIB lgpio)
find_path(LGPIO_INCLUDE_DIR lgpio.h)
if(LGPIO_LIB AND LGPIO_INCLUDE_DIR)
  message(STATUS "lds_ros2: lgpio found - host-driven motor control enabled")
  target_compile_definitions(lds_node PRIVATE LDS_HAVE_LGPIO)
  target_include_directories(lds_node PRIVATE ${LGPIO_INCLUDE_DIR})
  target_link_libraries(lds_node ${LGPIO_LIB})
else()
  message(WARNING
    "lds_ros2: lgpio not found - building WITHOUT host-driven motor control. "
    "The LDROBOT LD14P (self-spinning) works; the Xiaomi LDS02RR and "
    "3irobotix Delta-2A need lgpio (apt install liblgpio-dev) to spin.")
endif()

install(TARGETS lds_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Hardware-free decoder + motor-frame test (plain C++, no ROS deps).
  add_executable(test_decoders test/test_decoders.cpp)
  target_include_directories(test_decoders PRIVATE src)
  add_test(NAME test_decoders COMMAND test_decoders)
endif()

ament_package()
