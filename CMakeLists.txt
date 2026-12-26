cmake_minimum_required(VERSION 3.8)
project(gello_tcb705)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf stl launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
