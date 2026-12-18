cmake_minimum_required(VERSION 3.16)
project(dexterous_hand_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY dex1_1 dex2_5 dex3_1 dex5_1 dex5_s DESTINATION share/${PROJECT_NAME})

ament_package()
