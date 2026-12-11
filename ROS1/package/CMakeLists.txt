cmake_minimum_required(VERSION 3.0.2)
project(drone_sorting)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  rospy
  std_msgs
  sensor_msgs
  message_filters
  nav_msgs
  tf2_msgs
)

# Enable the Python package defined in setup.py
catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    rospy
    std_msgs
    sensor_msgs
    message_filters
    nav_msgs
    tf2_msgs
)

# Opt-in study acceleration. The Python/NumPy path remains the default/reference.
find_package(PythonInterp 3 REQUIRED)
find_package(PythonLibs ${PYTHON_VERSION_MAJOR}.${PYTHON_VERSION_MINOR} REQUIRED)
execute_process(
  COMMAND ${PYTHON_EXECUTABLE} -c "import sysconfig; print(sysconfig.get_config_var('EXT_SUFFIX'))"
  OUTPUT_VARIABLE RAYTRACE_PYTHON_SUFFIX OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE RAYTRACE_SUFFIX_RESULT
)
if(NOT RAYTRACE_SUFFIX_RESULT EQUAL 0 OR NOT RAYTRACE_PYTHON_SUFFIX MATCHES "^\\.cpython-")
  message(FATAL_ERROR "Cannot determine the ROS Python extension ABI suffix")
endif()
add_library(_drone_sorting_raytrace MODULE src/depth_raytrace.c)
target_include_directories(_drone_sorting_raytrace PRIVATE ${PYTHON_INCLUDE_DIRS})
target_compile_options(_drone_sorting_raytrace PRIVATE -std=c99 -Wall -Wextra)
if(NOT CMAKE_BUILD_TYPE)
  # Catkin's unspecified build mode otherwise leaves this hot loop unoptimized.
  # Explicit Debug/Release modes retain the caller's compiler settings.
  target_compile_options(_drone_sorting_raytrace PRIVATE -O2)
endif()
target_link_libraries(_drone_sorting_raytrace ${PYTHON_LIBRARIES} m)
set_target_properties(_drone_sorting_raytrace PROPERTIES
  PREFIX ""
  SUFFIX "${RAYTRACE_PYTHON_SUFFIX}"
  LIBRARY_OUTPUT_DIRECTORY "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_PYTHON_DESTINATION}"
)
install(TARGETS _drone_sorting_raytrace LIBRARY DESTINATION ${CATKIN_GLOBAL_PYTHON_DESTINATION})
install(FILES python/_drone_sorting_raytrace.pyi DESTINATION ${CATKIN_GLOBAL_PYTHON_DESTINATION})

# ROS executable nodes
catkin_install_python(
  PROGRAMS
    nodes/unity_endpoint.py
    nodes/navigation_demo.py
    nodes/depth_mapping.py
    nodes/motion_controller.py
    nodes/physics_demo.py
    nodes/study_mapping.py
    nodes/study_detection.py
    nodes/perception.py
    nodes/mission.py
    nodes/dashboard.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install runtime configuration alongside launch files.
install(
  DIRECTORY launch config web
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
