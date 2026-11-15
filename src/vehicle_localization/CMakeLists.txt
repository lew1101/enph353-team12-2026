cmake_minimum_required(VERSION 3.16)
project(vehicle_localization LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# -----------------------------
# CasADi code generation
# -----------------------------

set(GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")

set(GENERATED_SOURCES
  "${GENERATED_DIR}/eskf_codegen.c"
  "${GENERATED_DIR}/measurements_codegen.c"
)

set(GENERATED_HEADERS
  "${GENERATED_DIR}/eskf_codegen.h"
  "${GENERATED_DIR}/measurements_codegen.h"
)

file(GLOB_RECURSE CODEGEN_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/codegen/*.py"
)

add_custom_command(
  OUTPUT ${GENERATED_SOURCES} ${GENERATED_HEADERS}

  COMMAND "${CMAKE_COMMAND}" -E make_directory "${GENERATED_DIR}"
  COMMAND "${Python3_EXECUTABLE}" -m codegen.generate
          --output-dir "${GENERATED_DIR}"

  DEPENDS ${CODEGEN_SOURCES}
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Generating CasADi C functions"
  VERBATIM
)

add_library(eskf_generated STATIC
  ${GENERATED_SOURCES}
)

target_include_directories(eskf_generated PRIVATE
  "${GENERATED_DIR}"
)

# -----------------------------
# ESKF library
# -----------------------------

add_library(eskf STATIC
  src/eskf.cpp
)

target_include_directories(eskf
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    "${GENERATED_DIR}"
)

target_link_libraries(eskf
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    eskf_generated
)

# Generated headers must exist before compiling the ESKF
add_dependencies(eskf eskf_generated)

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

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

ament_package()
