# SPDX-License-Identifier: MPL-2.0
cmake_minimum_required(VERSION 3.14.0)
project(xhci.usbhcd LANGUAGES C VERSION 1.0)

set(CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(CPM-init)
get_verstring(VERSTRING)

if(NOT AMIGAOS4)
    message(FATAL_ERROR "Select the PowerPC AmigaOS 4 toolchain for xhci.usbhcd")
endif()

if(NOT TARGET pcie)
    find_path(PCIE_INCLUDE_DIR interfaces/pcie.h)
    if(NOT PCIE_INCLUDE_DIR)
        message(FATAL_ERROR "Set PCIE_INCLUDE_DIR to the installed PPC pcie.library SDK include directory")
    endif()

    add_library(pcie INTERFACE)
    target_include_directories(pcie INTERFACE "${PCIE_INCLUDE_DIR}")
endif()

add_executable(xhci.usbhcd src/controller.c src/memory.c)
target_include_directories(xhci.usbhcd PRIVATE include/internal)
target_link_libraries(xhci.usbhcd PRIVATE pcie gcc)
target_compile_definitions(xhci.usbhcd PRIVATE VERSION_STRING="${VERSTRING}"
    LIBRARY_VERSION=${PROJECT_VERSION_MAJOR} LIBRARY_REVISION=${PROJECT_VERSION_MINOR})
target_compile_options(xhci.usbhcd PRIVATE -O2 -ffreestanding -fno-common -fno-pic -msdata=none
    -fno-unwind-tables -fno-asynchronous-unwind-tables -Wall -Wextra -Werror)
target_link_options(xhci.usbhcd PRIVATE -nostdlib -nostartfiles -Wl,--emit-relocs,-e,0
    -Wl,-T${CMAKE_CURRENT_SOURCE_DIR}/src/module.lds)
set_target_properties(xhci.usbhcd PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/module.lds)

install(TARGETS xhci.usbhcd RUNTIME DESTINATION Kickstart)
