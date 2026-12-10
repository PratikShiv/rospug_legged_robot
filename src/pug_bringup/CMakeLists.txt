cmake_minimum_required(VERSION 3.8)
project(pug_bringup)


# find dependencies
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config systemd DESTINATION share/${PROJECT_NAME})


ament_package()
