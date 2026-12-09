# CMake Toolchain File for QNX SDP 8.0 (x86_64 / QEMU & x86_64 targets)
# Usage:
#   Source QNX SDP 8.0 env first (qnxsdp-env.sh or qnxsdp-env.bat) so QNX_HOST and QNX_TARGET are set,
#   then configure with: cmake --preset qnx8-x86_64-release

set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

if(DEFINED ENV{QNX_HOST})
    file(TO_CMAKE_PATH "$ENV{QNX_HOST}" QNX_HOST)
else()
    message(FATAL_ERROR "QNX_HOST environment variable is not set. Source QNX SDP 8.0 qnxsdp-env first.")
endif()

if(DEFINED ENV{QNX_TARGET})
    file(TO_CMAKE_PATH "$ENV{QNX_TARGET}" QNX_TARGET)
else()
    message(FATAL_ERROR "QNX_TARGET environment variable is not set. Source QNX SDP 8.0 qnxsdp-env first.")
endif()

set(CMAKE_SYSROOT "${QNX_TARGET}")
set(CMAKE_FIND_ROOT_PATH "${QNX_TARGET}/x86_64")

if(CMAKE_HOST_WIN32)
    set(HOST_EXE_EXT ".exe")
else()
    set(HOST_EXE_EXT "")
endif()

set(CMAKE_C_COMPILER "${QNX_HOST}/usr/bin/qcc${HOST_EXE_EXT}")
set(CMAKE_CXX_COMPILER "${QNX_HOST}/usr/bin/q++${HOST_EXE_EXT}")
set(CMAKE_ASM_COMPILER "${QNX_HOST}/usr/bin/qcc${HOST_EXE_EXT}")
set(CMAKE_AR "${QNX_HOST}/usr/bin/ntox86_64-ar${HOST_EXE_EXT}" CACHE FILEPATH "QNX archiver")
set(CMAKE_RANLIB "${QNX_HOST}/usr/bin/ntox86_64-ranlib${HOST_EXE_EXT}" CACHE FILEPATH "QNX ranlib")

set(QNX_COMPILER_VARIANT "gcc_ntox86_64" CACHE STRING "QNX qcc/q++ compiler variant")
set(CMAKE_C_FLAGS_INIT "-V${QNX_COMPILER_VARIANT}")
set(CMAKE_CXX_FLAGS_INIT "-V${QNX_COMPILER_VARIANT}_cxx -Wc,-std=c++20 -D_QNX_SOURCE")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
