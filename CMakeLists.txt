#[[
Copyright 2021, Yang Luo"
This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.

@Author
Yang Luo, PHD
Shenyang Institute of Automation, Chinese Academy of Sciences.
email: luoyang@sia.cn

@Created on: 2021.12.06
@Last modified: 2023.04.10
]]

cmake_minimum_required(VERSION 3.15)
project(rocos_dualarm VERSION 3.2.0 DESCRIPTION "ROCOS dual-arm application" LANGUAGES CXX)
set(ROCOS_APP_VERSION_PRERELEASE "rc.24")
set(ROCOS_APP_VERSION_FULL "${PROJECT_VERSION}-${ROCOS_APP_VERSION_PRERELEASE}")
message(STATUS "ROCOS-App version: ${ROCOS_APP_VERSION_FULL} (dualarm)")
configure_file(include/ver.h.in ver.h @ONLY)

# This branch consumes the installed controller. Never include its legacy
# src/ or link an in-tree Robot, even if the checkout contains old files.
find_package(rocos_robot 4 CONFIG REQUIRED)
find_package(librocos CONFIG REQUIRED PATHS "${rocos_robot_LIBRARY_DIR}/cmake/librocos" NO_DEFAULT_PATH)
get_filename_component(_sdk "${librocos_DIR}" REALPATH)
get_filename_component(_expected "${rocos_robot_LIBRARY_DIR}/cmake/librocos" REALPATH)
if(NOT _sdk STREQUAL _expected)
    message(FATAL_ERROR "Use the controller and SDK from the same v4 prefix. Clear librocos_DIR.")
endif()
message(STATUS "Using ROCOS controller ${rocos_robot_VERSION_FULL} at ${rocos_robot_LIBRARY}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_INSTALL_RPATH "${rocos_robot_LIBRARY_DIR}")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(CTest)
add_subdirectory(dualarm)
add_subdirectory(examples/streaming)
