# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

idf_component_register(
    SRCS "main.c" "espnow_link.c" "motor_l298n.c" "limit_switches.c"
    INCLUDE_DIRS "../include"
)
 