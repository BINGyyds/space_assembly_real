cmake_minimum_required(VERSION 3.0.2)
project(on_orbit_apps)

find_package(catkin REQUIRED COMPONENTS
  controller_manager_msgs
  franka_msgs
  geometry_msgs
  nav_msgs
  on_orbit_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
  visualization_msgs
)

catkin_package()

catkin_install_python(
  PROGRAMS
    scripts/clean_experiment_series.py
    scripts/experiment_data_logger.py
    scripts/joint_posture_demo.py
    scripts/planner_demo.py
    scripts/plot_experiment_publication.py
    scripts/runtime_visualizer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
