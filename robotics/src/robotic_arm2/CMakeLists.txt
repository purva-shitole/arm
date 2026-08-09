cmake_minimum_required(VERSION 3.5)
project(robotic_arm2)

find_package(ament_cmake REQUIRED)
find_package(ros_gz_sim REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(xacro REQUIRED)

# Install all necessary directories in one block
# This ensures config/pet_bot_controllers.yaml is copied correctly
install(
  DIRECTORY launch urdf config meshes textures
  DESTINATION share/${PROJECT_NAME}
)

# Install the Python control script


ament_package()
