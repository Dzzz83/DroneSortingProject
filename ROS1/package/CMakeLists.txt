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

# ROS executable nodes
catkin_install_python(
  PROGRAMS
    nodes/unity_endpoint.py
    nodes/navigation_demo.py
    nodes/depth_mapping.py
    nodes/motion_controller.py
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
