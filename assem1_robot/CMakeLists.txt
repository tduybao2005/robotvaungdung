cmake_minimum_required(VERSION 3.8)
project(assem1_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)

install(
  DIRECTORY config launch meshes urdf textures
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
install(PROGRAMS
  assem1_robot/dh_kinematics.py
  assem1_robot/ik_kinematics_node.py
  assem1_robot/trajectory_planner_node.py
  assem1_robot/joint_space_trajectory_node.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
  launch urdf meshes
  DESTINATION share/${PROJECT_NAME}
)
