cmake_minimum_required(VERSION 3.16)
project(NavegacionUrbana LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(CGAL REQUIRED)

# Biblioteca con el núcleo (mapa, CDT, Voronoi restringido, A*, exportación SVG)
add_library(navcore
  src/city_map.cpp
  src/navigator.cpp
  src/svg_export.cpp)
target_include_directories(navcore PUBLIC include)
target_link_libraries(navcore PUBLIC CGAL::CGAL)

# Herramienta de línea de comandos (sin interfaz gráfica)
add_executable(nav_cli apps/nav_cli.cpp)
target_link_libraries(nav_cli PRIVATE navcore)

# Interfaz interactiva (opcional: requiere SFML 2.5 o 2.6)
find_package(SFML 2.5 COMPONENTS graphics window system QUIET)
if(SFML_FOUND)
  add_executable(nav_gui apps/nav_gui.cpp)
  target_link_libraries(nav_gui PRIVATE navcore sfml-graphics sfml-window sfml-system)
else()
  message(WARNING "SFML 2.x no encontrado: sólo se compilan nav_cli y las pruebas.")
endif()

# Pruebas
enable_testing()
add_executable(nav_tests tests/test_navigator.cpp)
target_link_libraries(nav_tests PRIVATE navcore)
target_compile_definitions(nav_tests PRIVATE DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
add_test(NAME nav_tests COMMAND nav_tests)
