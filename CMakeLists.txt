cmake_minimum_required(VERSION 3.15)
project(rpp_ros2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python 2.8.8 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rpp_cpp REQUIRED)
find_package(rpp_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ComponentStatus.msg"
  "msg/SlotStatus.msg"
  "srv/ConfigureComponent.srv"
  "srv/ActivateComponent.srv"
  "srv/DeactivateComponent.srv"
  "srv/CleanupComponent.srv"
  "srv/LoadComponent.srv"
  "srv/UnloadComponent.srv"
  "srv/ReloadComponent.srv"
  "srv/SwitchComponents.srv"
  "srv/GetSlotStatus.srv"
  "srv/ListComponents.srv"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(rpp_ros2_adapter_runtime SHARED src/adapter_runtime.cpp src/transform_context.cpp)
add_library(rpp_ros2::adapter_runtime ALIAS rpp_ros2_adapter_runtime)
set_target_properties(rpp_ros2_adapter_runtime PROPERTIES EXPORT_NAME adapter_runtime)
target_compile_features(rpp_ros2_adapter_runtime PUBLIC cxx_std_17)
target_include_directories(rpp_ros2_adapter_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(rpp_ros2_adapter_runtime PUBLIC rclcpp::rclcpp Threads::Threads tf2_ros::tf2_ros)

# rosidl owns the target named rpp_ros2. This separate target installs no library.
add_library(rpp_ros2_helpers INTERFACE)
add_library(rpp_ros2::rpp_ros2 ALIAS rpp_ros2_helpers)
set_target_properties(rpp_ros2_helpers PROPERTIES EXPORT_NAME rpp_ros2)
target_compile_features(rpp_ros2_helpers INTERFACE cxx_std_17)
target_include_directories(rpp_ros2_helpers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rpp_ros2_helpers INTERFACE
  rpp_cpp::rpp_cpp
  rpp_interfaces::rpp_interfaces
  rclcpp::rclcpp
  "${cpp_typesupport_target}"
)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS rpp_ros2_helpers EXPORT export_${PROJECT_NAME})
install(TARGETS rpp_ros2_adapter_runtime EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
# Lyrical merges this source module with rosidl's generated msg/ and srv/ packages.
ament_python_install_package(${PROJECT_NAME})
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})
install(FILES plugins.json DESTINATION share/${PROJECT_NAME})
install(DIRECTORY plugins DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)

  ament_add_gtest(test_measurement_sources test/test_measurement_sources.cpp)
  target_include_directories(test_measurement_sources PRIVATE plugins/sources)
  target_link_libraries(test_measurement_sources
    rpp_ros2_helpers rpp_ros2_adapter_runtime rpp_interfaces::rpp_interfaces Eigen3::Eigen
    geometry_msgs::geometry_msgs nav_msgs::nav_msgs sensor_msgs::sensor_msgs
    tf2_geometry_msgs::tf2_geometry_msgs)

  ament_add_gtest(test_adapter_runtime test/test_adapter_runtime.cpp)
  target_link_libraries(test_adapter_runtime rpp_ros2_adapter_runtime)

  ament_add_gtest(test_slot_manager_ros_cpp test/test_slot_manager_ros.cpp)
  target_link_libraries(test_slot_manager_ros_cpp rpp_ros2_helpers rclcpp::rclcpp)

  # These tests instantiate many ROS and Eigen templates and do not benchmark optimized code.
  if(CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
    foreach(test_target test_measurement_sources test_slot_manager_ros_cpp)
      target_compile_options(${test_target} PRIVATE "$<$<CONFIG:Release>:-O1>")
    endforeach()
  endif()

  ament_add_pytest_test(test_slot_manager_ros test/test_slot_manager_ros.py)
  ament_add_pytest_test(test_component_lookup test/test_component_lookup.py)
  ament_add_pytest_test(test_plugin_discovery test/test_plugin_discovery.py)
endif()

ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  rpp_cpp rpp_interfaces rclcpp nav2_msgs std_msgs rosidl_default_runtime Threads tf2_ros)
ament_package()
