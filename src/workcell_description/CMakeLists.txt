cmake_minimum_required(VERSION 3.8)
project(workcell_description)

find_package(ament_cmake REQUIRED)
find_package(ur_description REQUIRED)

install(DIRECTORY config srdf urdf DESTINATION share/${PROJECT_NAME})

# UR's MoveIt launch file reads the arm's parameter files from the description package
# (config/<ur_type>/*.yaml). Install Universal Robots' own files there instead of copying them into src/.
install(DIRECTORY ${ur_description_DIR}/../config/ur5e DESTINATION share/${PROJECT_NAME}/config)
ament_package()
