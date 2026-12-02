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
