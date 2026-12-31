cmake_minimum_required(VERSION 3.22)
project(pybox2d VERSION 2026.0 LANGUAGES C CXX)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include(FetchContent)

set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_COMPILE_WARNING_AS_ERROR OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  box2d
  URL https://github.com/erincatto/box2d/archive/refs/tags/v3.2.0.tar.gz
  URL_HASH SHA256=ffec747b27a2267016f8d0240d658c82d187fb2271fa0f69fcbe53fbc067180d
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(box2d)

find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)

set(PYBOX2D_SOURCES
  src/pybox2d/_ext/module.c
  src/pybox2d/_ext/py_compat.c
  src/pybox2d/_ext/py_defs.c
  src/pybox2d/_ext/py_errors.c
  src/pybox2d/_ext/py_math.c
  src/pybox2d/_ext/py_world.c
  src/pybox2d/_ext/py_body.c
  src/pybox2d/_ext/py_shape.c
  src/pybox2d/_ext/py_joint.c
  src/pybox2d/_ext/py_geometry.c
  src/pybox2d/_ext/py_query.c
  src/pybox2d/_ext/py_events.c
)

Python_add_library(_pybox2d MODULE WITH_SOABI ${PYBOX2D_SOURCES})

target_link_libraries(_pybox2d PRIVATE box2d::box2d)
target_include_directories(_pybox2d PRIVATE src/pybox2d/_ext)
target_compile_features(_pybox2d PRIVATE c_std_17)

# Free-threaded CPython on Windows needs this define when compiling extensions.
if(WIN32 AND Python_GIL_DISABLED)
  target_compile_definitions(_pybox2d PRIVATE Py_GIL_DISABLED=1)
endif()

if(MSVC)
  target_compile_options(_pybox2d PRIVATE /W4)
else()
  target_compile_options(_pybox2d PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -Wno-cast-function-type)
endif()

option(PYBOX2D_ENABLE_CLANG_TIDY "Run clang-tidy on the extension" OFF)
if(PYBOX2D_ENABLE_CLANG_TIDY)
  find_program(PYBOX2D_CLANG_TIDY NAMES clang-tidy)
  if(PYBOX2D_CLANG_TIDY)
    set_target_properties(_pybox2d PROPERTIES C_CLANG_TIDY "${PYBOX2D_CLANG_TIDY}")
  else()
    message(WARNING "clang-tidy not found; skipping PYBOX2D_ENABLE_CLANG_TIDY")
  endif()
endif()

install(TARGETS _pybox2d DESTINATION pybox2d)
