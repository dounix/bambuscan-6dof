cmake_minimum_required(VERSION 3.20)
project(bambuscan_6dof CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT WIN32)
  message(FATAL_ERROR "Use the MinGW-w64 cross toolchain (cmake/mingw-w64.cmake).")
endif()

set(TDXWARE_SDK_DIR "/sdk" CACHE PATH "3DxWare SDK root")
if(NOT EXISTS "${TDXWARE_SDK_DIR}/inc/SpaceMouse/CNavigation3D.hpp")
  message(FATAL_ERROR "3DxWare SDK not found at ${TDXWARE_SDK_DIR}")
endif()

add_compile_definitions(
  UNICODE
  _UNICODE
  WIN32_LEAN_AND_MEAN
  NOMINMAX
  _WIN32_WINNT=0x0A00
  WINVER=0x0A00
)
add_compile_options(-Wall -Wextra -Wno-unused-parameter -O2)

set(COMMON_SRC
  src/common/log.cpp
  src/common/win_util.cpp
)

# ---------------------------------------------------------------------------
# Injected 6DOF NavLib bridge DLL
# ---------------------------------------------------------------------------
add_library(bambuscan_6dof SHARED
  src/dll_main.cpp
  src/camera_math.cpp
  src/renderer_bridge.cpp
  src/navlib_controller.cpp
  ${COMMON_SRC}
)
target_include_directories(bambuscan_6dof PRIVATE
  src
  "${TDXWARE_SDK_DIR}/inc"
)
target_link_libraries(bambuscan_6dof PRIVATE
  "${TDXWARE_SDK_DIR}/lib/x64/TDxNavLib.lib"
  user32
  advapi32
)
target_link_options(bambuscan_6dof PRIVATE
  -static
  -static-libgcc
  -static-libstdc++
  -Wl,--enable-stdcall-fixup
)
set_target_properties(bambuscan_6dof PROPERTIES
  PREFIX ""
  OUTPUT_NAME "bambuscan_6dof"
)

# ---------------------------------------------------------------------------
# Injector / lifecycle loader
# ---------------------------------------------------------------------------
add_executable(bambuscan_loader
  src/loader/loader.cpp
  ${COMMON_SRC}
)
target_include_directories(bambuscan_loader PRIVATE src)
target_link_libraries(bambuscan_loader PRIVATE advapi32 user32)
target_link_options(bambuscan_loader PRIVATE
  -municode
  -static
  -static-libgcc
  -static-libstdc++
)
set_target_properties(bambuscan_loader PROPERTIES
  OUTPUT_NAME "bambuscan_6dof"
)

# ---------------------------------------------------------------------------
# Copy default config next to build outputs
# ---------------------------------------------------------------------------
add_custom_command(TARGET bambuscan_6dof POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${CMAKE_CURRENT_SOURCE_DIR}/config/bambuscan_6dof.ini"
    "$<TARGET_FILE_DIR:bambuscan_6dof>/bambuscan_6dof.ini"
)
