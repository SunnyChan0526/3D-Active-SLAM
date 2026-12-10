cmake_minimum_required(VERSION 3.10)
project(kr_ardupilot_bridge)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS scripts/ardupilot_bridge.py scripts/tracker_services.py
                               scripts/vins_body_odom.py scripts/fcu_odom_as_vins.py
                               scripts/planner_enable_on_arm.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
