cmake_minimum_required(VERSION 3.16)
project(franka_state_feedback)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(fer_model REQUIRED)
find_package(fer_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/JointSample.msg" DEPENDENCIES std_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(controller src/controller.cpp)
ament_target_dependencies(controller fer_msgs rclcpp sensor_msgs)
target_link_libraries(controller fer_model::fer_model)

add_executable(observer src/observer.cpp)
ament_target_dependencies(observer rclcpp sensor_msgs)
target_link_libraries(observer "${cpp_typesupport}")

install(TARGETS controller observer DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/simulator DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
