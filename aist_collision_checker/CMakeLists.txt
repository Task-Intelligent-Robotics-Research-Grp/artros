cmake_minimum_required(VERSION 3.20)
project(aist_collision_checker LANGUAGES CXX)

find_package(moveit_common REQUIRED)
moveit_package()

##################
#  Dependencies  #
##################
set(
  THIS_PACKAGE_INCLUDE_DEPENDS
    rclcpp
    rclcpp_components
    pluginlib
    realtime_tools
    moveit_core
    moveit_ros_planning
    # moveit_ros_planning_interface
    # moveit_msgs
    geometry_msgs
)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

###########
#  Build  #
###########
generate_parameter_library(
  ${PROJECT_NAME}_parameters
    src/collision_checker_parameters.yaml
)

add_library(
  ${PROJECT_NAME} SHARED
    src/collision_checker.cpp
)

# target_include_directories(
#   ${PROJECT_NAME} PUBLIC
#     $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#     $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
# )

target_link_libraries(
  ${PROJECT_NAME}
    ${PROJECT_NAME}_parameters
    rclcpp::rclcpp
    pluginlib::pluginlib
    realtime_tools::realtime_tools
#    moveit_core::moveit_core
#    moveit_ros_planning::moveit_ros_planning
#    moveit_ros_planning_interface::moveit_ros_planning_interface
#    ${moveit_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
)

ament_target_dependencies(
  ${PROJECT_NAME}
    ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

rclcpp_components_register_nodes(
  ${PROJECT_NAME}
    PLUGIN     ${PROJECT_NAME}::CollisionChecker
    EXECUTABLE collision_checker
)

#############
#  Install  #
#############
install(
  TARGETS  ${PROJECT_NAME} ${PROJECT_NAME}_parameters
  EXPORT   export_${PROJECT_NAME}
  ARCHIVE  DESTINATION lib
  LIBRARY  DESTINATION lib
  RUNTIME  DESTINATION bin
  INCLUDES DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()
