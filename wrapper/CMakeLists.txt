cmake_minimum_required(VERSION 3.16)
project(BulletWrapper LANGUAGES CXX)

# =========================================================
# Compiler / runtime
# =========================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# /MD (DLL runtime), matcht je VS Release builds
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded")

# =========================================================
# Include directories (Bullet 1/2 en Bullet 3)
# =========================================================
# Bullet 1/2 headers (btBullet…)
include_directories(
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/src"
)

# Bullet 3 headers (b3…)
# include_directories(
#  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/src"
#  )


# =========================================================
# DLL target
# =========================================================
add_library(BulletWrapper SHARED BulletWrapper.cpp)

target_compile_definitions(BulletWrapper PRIVATE
  BT_USE_DOUBLE_PRECISION
  _CRT_SECURE_NO_WARNINGS
  NOMINMAX
)

# =========================================================
# Link libraries — volledig pad naar elke .lib
# =========================================================
# ---- Bullet 1/2 (zoals in je screenshots) ----
target_link_libraries(BulletWrapper PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletDynamics_vs2010_x64_release.lib"
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletCollision_vs2010_x64_release.lib"
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/LinearMath_vs2010_x64_release.lib"
  # Alleen als je SoftBody ook gebruikt in je wrapper; anders deze regel weglaten:
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletSoftBody_vs2010_x64_release.lib"
)

# ---- Bullet 3 (vul exact in zoals de .lib’s in jouw Release-map heten) ----
target_link_libraries(BulletWrapper PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Dynamics_vs2010_x64_release.lib"
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Collision_vs2010_x64_release.lib"
  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Common_vs2010_x64_release.lib"
  # Alleen nodig als je b3ConvexHullComputer/b3ConvexUtility gebruikt:
#  "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Geometry.lib"
)

# =========================================================
# Output-map en runtime-DLL’s kopiëren
# =========================================================
set_target_properties(BulletWrapper PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_BINARY_DIR}/bin"
  RUNTIME_OUTPUT_DIRECTORY_DEBUG   "${CMAKE_BINARY_DIR}/bin"
)

# Kopieer Bullet 3 DLL’s naast je wrapper (voorkomt “DLL not found”)
add_custom_command(TARGET BulletWrapper POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Dynamics_vs2010_x64_release.dll"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Collision_vs2010_x64_release.dll"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Common_vs2010_x64_release.dll"
#    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/Bullet3Geometry_vs2010_x64_release.dll"
    $<TARGET_FILE_DIR:BulletWrapper>
)

# (optioneel) Kopieer ook je Bullet 1/2 DLL’s mee als ze nodig zijn door BW_* exports:
add_custom_command(TARGET BulletWrapper POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletDynamics_vs2010_x64_release.dll"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletCollision_vs2010_x64_release.dll"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/LinearMath_vs2010_x64_release.dll"
    "${CMAKE_CURRENT_SOURCE_DIR}/Bullet3/bullet_bin/BulletSoftBody_vs2010_x64_release.dll"
    $<TARGET_FILE_DIR:BulletWrapper>
)