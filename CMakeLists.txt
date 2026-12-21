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
target_include_directories(xcar_localization PRIVATE include)
target_compile_options(xcar_localization PRIVATE -Wall -Wextra -Werror -O2)
target_link_libraries(xcar_localization PRIVATE m)

add_executable(wall_fusion_test EXCLUDE_FROM_ALL
  src/wall_fusion.c
  src/wall_fusion_config.c
  test/test_wall_fusion.c
)
target_include_directories(wall_fusion_test PRIVATE include)
target_compile_options(wall_fusion_test PRIVATE -Wall -Wextra -Werror -O2)
target_link_libraries(wall_fusion_test PRIVATE m)
