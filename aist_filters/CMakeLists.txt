cmake_minimum_required(VERSION 3.14.4)
project(aist_filters)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

#######################
#  Find dependencies  #
#######################
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Eigen3 REQUIRED)
find_package(eigen3_cmake_module REQUIRED)

###########
#  Build  #
###########
include_directories(
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_auto_add_library(
  ${PROJECT_NAME} SHARED
    src/butterworth_filter.cpp)

pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} ${PROJECT_NAME}_description.xml)

##########
#  Test  #
##########
# if(BUILD_TESTING)
#   find_package(ament_cmake_gtest REQUIRED)

#   ament_add_gtest(
#     butterworth_test
#       test/test_butterworth.cpp
#   )

#   target_link_libraries(
#     butterworth_test
#       butterworth
#   )
# endif()

#############
#  Install  #
#############
# install(
#   DIRECTORY   include/
#   DESTINATION include/${PROJECT_NAME}
# )

# install(
#   TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_parameters
#   EXPORT  export_${PROJECT_NAME}
#   ARCHIVE DESTINATION lib
#   LIBRARY DESTINATION lib
#   RUNTIME DESTINATION lib
# )

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
