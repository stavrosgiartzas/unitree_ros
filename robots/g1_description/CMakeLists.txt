cmake_minimum_required(VERSION 3.16)
project(g1_description)

find_package(ament_cmake REQUIRED)

file(GLOB MODELS *.urdf *.xml)
install(FILES ${MODELS} DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes inspire_hand DESTINATION share/${PROJECT_NAME})

ament_package()
