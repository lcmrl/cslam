cmake_minimum_required(VERSION 3.16)
project(cslam_ros LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)

# ---------------------------------------------------------- C++ modules --
# The COLMAP-SLAM C++ modules are used in place from the repository's c++/
# folder (nothing is copied here): a change there is compiled by the next
# "colcon build". EXCLUDE_FROM_ALL builds only the libraries that the ROS nodes
# link, e.g.
#   target_link_libraries(my_node cslam_odometry_module)
# (targets: cslam_core, cslam_odometry_module, cslam_vloop_module,
#  cslam_pgo_module, cslam_reloc_module).
set(CSLAM_CPP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../c++" CACHE PATH "Folder of the COLMAP-SLAM C++ code")
get_filename_component(CSLAM_CPP_DIR "${CSLAM_CPP_DIR}" REALPATH)
if(NOT EXISTS "${CSLAM_CPP_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "COLMAP-SLAM C++ code not found in ${CSLAM_CPP_DIR}. "
                      "Set -DCSLAM_CPP_DIR=/path/to/cslam/c++")
endif()
add_subdirectory("${CSLAM_CPP_DIR}" cslam_cpp EXCLUDE_FROM_ALL)

# ---------------------------------------------------------------- install --
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/images_to_bag.py DESTINATION lib/${PROJECT_NAME})

ament_package()
