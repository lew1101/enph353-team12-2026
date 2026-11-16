cmake_minimum_required(VERSION 3.18)
project(vehicle_localization LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(Eigen3 REQUIRED NO_MODULE)
find_program(UV_EXECUTABLE uv REQUIRED)

# -----------------------------
# Checked-in CasADi-generated sources, automatically refreshed through uv
# -----------------------------

set(GENERATED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/generated")
set(GENERATED_PRIVATE_DIR "${GENERATED_DIR}/private")
set(GENERATED_PUBLIC_ROOT "${GENERATED_DIR}/public")
set(GENERATED_PUBLIC_DIR "${GENERATED_PUBLIC_ROOT}/${PROJECT_NAME}")

set(GENERATED_SOURCES
  "${GENERATED_PRIVATE_DIR}/eskf_codegen.c"
  "${GENERATED_PRIVATE_DIR}/measurements_codegen.c"
)

set(GENERATED_HEADERS
  "${GENERATED_PRIVATE_DIR}/eskf_codegen.h"
  "${GENERATED_PRIVATE_DIR}/measurements_codegen.h"
  "${GENERATED_PUBLIC_DIR}/state_indices.h"
)

get_filename_component(WORKSPACE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
file(GLOB_RECURSE CODEGEN_INPUTS CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/codegen/*.py"
)
add_custom_command(
  OUTPUT ${GENERATED_SOURCES} ${GENERATED_HEADERS}
  COMMAND "${UV_EXECUTABLE}" run --frozen python -m codegen.generate
          --output-dir "${GENERATED_DIR}"
  DEPENDS ${CODEGEN_INPUTS}
          "${WORKSPACE_ROOT}/pyproject.toml"
          "${WORKSPACE_ROOT}/uv.lock"
          "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
  # uv discovers the workspace pyproject.toml/uv.lock in the parent directories.
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Regenerating checked-in CasADi sources with uv"
  VERBATIM
)
add_custom_target(eskf_codegen DEPENDS ${GENERATED_SOURCES} ${GENERATED_HEADERS})

# Keep tracked custom-command outputs when using the Makefile clean target.
set_directory_properties(PROPERTIES CLEAN_NO_CUSTOM TRUE)

add_custom_target(check_eskf_codegen
  COMMAND "${UV_EXECUTABLE}" run --frozen python -m codegen.generate --check
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Verifying generated sources against regeneration and Git HEAD"
  VERBATIM
)

# -----------------------------
# ESKF library
# -----------------------------

add_library(eskf STATIC
  src/eskf.cpp
  ${GENERATED_SOURCES}
)
add_dependencies(eskf eskf_codegen)

target_include_directories(eskf
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${GENERATED_PUBLIC_ROOT}>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    "${GENERATED_PRIVATE_DIR}"
)

target_link_libraries(eskf
  PUBLIC
    Eigen3::Eigen
)

# Preserve the exported target for downstream users of the former static library.
add_library(eskf_generated INTERFACE)
target_link_libraries(eskf_generated INTERFACE eskf)

# -----------------------------
# Installation
# -----------------------------

install(
  TARGETS eskf eskf_generated
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES "${GENERATED_PUBLIC_DIR}/state_indices.h"
  DESTINATION include/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

ament_package()
