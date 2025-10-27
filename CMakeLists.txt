cmake_minimum_required(VERSION 3.0.2)
project(cube_size_detector)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)

## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
catkin_python_setup()

## Declare ROS messages, services and actions ##
## Generate messages in the 'msg' folder
# add_message_files(
#   FILES
#   Message1.msg
#   Message2.msg
# )

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
# generate_messages(
#   DEPENDENCIES
#   std_msgs  # Or other packages containing msgs
# )

## Declare ROS dynamic reconfigure parameters ##
## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add the following tags:
##     <build_depend>dynamic_reconfigure</build_depend>
##     <exec_depend>dynamic_reconfigure</exec_depend>
##   * uncomment this line in the CMakeLists.txt:
##     # find_package(dynamic_reconfigure REQUIRED)
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
## * uncomment the following line:
##   # generate_dynamic_reconfigure_options(
##   #   cfg/DynamicsReconfigure.cfg
##   )
## * uncomment next line in the dynamic reconfigure section
##   # add_dependencies(cube_size_detector_node python3)
## * In the cfg folder:
##   * add a file named DynamicsReconfigure.cfg with following content
##     #!/usr/bin/env python3
##
##     PACKAGE = "cube_size_detector"
##
##     from dynamic_reconfigure.parameter_generator_catkin import *
##
##     gen = ParameterGenerator()
##
##     # Add parameters here
##     # gen.add("param_name", type_t, level, "Description", default_value, min, max)
##
##     exit(gen.generate(PACKAGE, "cube_size_detector", "DynamicsReconfigure"))
##
## * In the launch file:
##   * add the following arguments
##     <arg name="dynamic_params" default="false" />
##     <param name="dynamic_params" value="$(arg dynamic_params)" />
##
##     and the following node if you want to enable dynamic reconfigure
##     <node name="dynamic_reconfigure_server" pkg="dynamic_reconfigure" type="reconfigure_server" />
##
##   * then launch the file with
##     roslaunch cube_size_detector example.launch dynamic_params:=true

## Uncomment next line in the dynamic reconfigure section
# generate_dynamic_reconfigure_options(
#   cfg/DynamicsReconfigure.cfg
# )

## catkin specific configuration ##
## The catkin_package macro generates cmake config files for the package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES cube_size_detector
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs
  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ library
# add_library(cube_size_detector
#   src/${PROJECT_NAME}/cube_size_detector.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(cube_size_detector ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
# add_executable(cube_size_detector_node src/cube_size_detector_node.cpp)

## Add cmake target dependencies of executable
## same as for the library above
# add_dependencies(cube_size_detector_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(cube_size_detector_node
#   ${catkin_LIBRARIES}
# )

#############
## Install ##
#############

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
install(PROGRAMS
  cube_detector_ros.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark executables and/or libraries for installation
# install(TARGETS cube_size_detector cube_size_detector_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_ARCHICE_DESTINATION}
#   COMPONENT ${PROJECT_NAME}
# )

## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

## Mark other files for installation (e.g. launch and bag files, etc.)
# install(FILES
#   # myfile1
#   # myfile2
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

## Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN "*.launch"
)

## Testing ##
##############

## Add gtest based cpp test target and link libraries
# if(CATKIN_ENABLE_TESTING)
#   find_package(rostest REQUIRED)
#   add_rostest_gtest(cube_size_detector-test test/test_cube_size_detector.cpp)
#   target_link_libraries(cube_size_detector-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# if(CATKIN_ENABLE_TESTING)
#   catkin_add_nosetests(tests)
# endif()

## Make scripts executable
file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/cube_detector_ros.py
     DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/
     FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
                       GROUP_READ GROUP_EXECUTE
                       WORLD_READ WORLD_EXECUTE
)

file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/merge_scans.py
     DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/
     FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
                       GROUP_READ GROUP_EXECUTE
                       WORLD_READ WORLD_EXECUTE
)