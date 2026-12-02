cmake_minimum_required(VERSION 3.8)
project(ika_kontrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(motor_test_node src/motor_test_node.cpp)
ament_target_dependencies(motor_test_node rclcpp geometry_msgs)

install(TARGETS
  motor_test_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
