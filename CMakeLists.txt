cmake_minimum_required(VERSION 3.16)
project(xcar_localization C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

add_executable(xcar_localization
  src/xcar_localization.c
  src/wall_fusion.c
  src/wall_fusion_config.c
  src/wall_replay.c
)

# 将页面嵌入可执行文件，运行时只需要配置和采集数据。
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/replay.html)
file(READ src/replay.html page)
string(REPLACE "\\" "\\\\" page "${page}")
string(REPLACE "\"" "\\\"" page "${page}")
string(REPLACE "\n" "\\n\"\n\"" page "${page}")
string(REPLACE "@SOURCE@" "\";\nstatic const char PAGE_MID[] = \"" page "${page}")
string(REPLACE "/*METADATA*/" "\";\nstatic const char PAGE_TAIL[] = \"" page "${page}")
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/replay_page.h"
     CONTENT "static const char PAGE_HEAD[] = \"${page}\";\n")
target_include_directories(xcar_localization PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")

add_executable(wall_fusion_test EXCLUDE_FROM_ALL
  src/wall_fusion.c
  src/wall_fusion_config.c
  test/test_wall_fusion.c
)

add_executable(wall_replay_test EXCLUDE_FROM_ALL
  src/wall_fusion.c
  src/wall_fusion_config.c
  src/wall_replay.c
  test/test_wall_replay.c
)
target_compile_definitions(wall_replay_test PRIVATE
  GAP_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/imu_gap"
  REFERENCE_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/wheel_reference"
)

foreach(target xcar_localization wall_fusion_test wall_replay_test)
  target_include_directories(${target} PRIVATE include)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -O2)
  target_link_libraries(${target} PRIVATE m)
endforeach()
