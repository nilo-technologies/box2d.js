# Builds vendor/box2d as a subproject: Box2D's own top-level build adds -pthread for
# Emscripten, which the single-threaded box2d.js module must not have.
cmake_minimum_required(VERSION 3.22)
project(box2djs C)
set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX2D_VALIDATE OFF CACHE BOOL "" FORCE)
add_subdirectory(../vendor/box2d box2d)
# Box2D's assertions stay on in the release build: a failed one traps (src/bindings.cpp's
# onAssert) and the instance is retired, instead of going on with state it cannot trust.
target_compile_definitions(box2d PRIVATE B2_ENABLE_ASSERT)
# The pair filter of nilo_World_SetContactFilterModes: see pair_filter.h.
set_source_files_properties(
  ../vendor/box2d/src/broad_phase.c ../vendor/box2d/src/sensor.c ../vendor/box2d/src/solver.c
  TARGET_DIRECTORY box2d
  PROPERTIES COMPILE_OPTIONS "-include;${CMAKE_CURRENT_SOURCE_DIR}/pair_filter.h")
# nilo_World_ApplyBuoyancy and nilo_Body_ApplyBuoyancy read the world's own arrays: see buoyancy.c.
target_sources(box2d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/buoyancy.c)
target_include_directories(box2d PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../vendor/box2d/src)
