cmake_minimum_required(VERSION 3.10)
project(minimap_emulator C)
set(CMAKE_C_STANDARD 99)

# Builds the emulator (sdl_demo) with the driver in ../../c. Needs SDL2 and SDL2_ttf.
#
# The navigation module is optional: without it the emulator has no GPS fixes and no drives.
option(MINIMAP_NAV "build the navigation module (minimap_nav.c)" ON)

set(DRIVER ${CMAKE_CURRENT_SOURCE_DIR}/../../c)
add_library(minimap STATIC ${DRIVER}/minimap.c ${DRIVER}/minimap_route.c)
target_include_directories(minimap PUBLIC ${DRIVER})
if(MINIMAP_NAV)
  target_sources(minimap PRIVATE ${DRIVER}/minimap_nav.c)
  target_compile_definitions(minimap PUBLIC MINIMAP_NAV=1)
endif()
if(NOT MSVC)
  target_compile_options(minimap PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(minimap PUBLIC m)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED sdl2 SDL2_ttf)
add_executable(sdl_demo sdl_demo.c)
target_include_directories(sdl_demo PRIVATE ${SDL2_INCLUDE_DIRS})
target_link_libraries(sdl_demo minimap ${SDL2_LIBRARIES})
