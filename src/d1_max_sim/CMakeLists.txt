cmake_minimum_required(VERSION 3.8)
project(d1_max_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config worlds rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/leg_pose.py scripts/odom_to_tf.py scripts/clouds_to_scan.py
  scripts/teleop_key.py scripts/sim_model.py scripts/go.py scripts/surprise.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
