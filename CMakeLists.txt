# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
# The .cti must be a single file: static libraries and, below, a static CRT.
if(CMAKE_HOST_WIN32 AND NOT DEFINED VCPKG_TARGET_TRIPLET)
  set(VCPKG_TARGET_TRIPLET x64-windows-static CACHE STRING "Triplet of the vcpkg libraries")
endif()
project(network_gentl_producer VERSION 0.1.0 LANGUAGES CXX)

option(RGBD_BUILD_TESTS "Build the native tests" ON)
option(RGBD_ASAN "Build with AddressSanitizer" OFF)
set(RGBD_GENTL_HEADER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/genicam"
  CACHE PATH "Directory containing the EMVA header GenTL_v1_6.h")

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
  message(FATAL_ERROR "Only 64-bit targets are supported.")
endif()
if(NOT EXISTS "${RGBD_GENTL_HEADER_DIR}/GenTL_v1_6.h")
  message(FATAL_ERROR
    "GenTL_v1_6.h not found in ${RGBD_GENTL_HEADER_DIR}.\n"
    "Get it from EMVA with:  cmake -P cmake/FetchGenTLHeader.cmake")
endif()

get_property(multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT multi_config AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
# Static CRT: the .cti is loaded by applications built with any toolset.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

if(MSVC)
  add_compile_options(/W4 /WX /utf-8 /permissive- /MP)
else()
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()
if(RGBD_ASAN)
  if(MSVC)
    add_compile_options(/fsanitize=address /Zi)
    add_link_options(/INCREMENTAL:NO /DEBUG)
  else()
    add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address)
  endif()
endif()

find_package(Threads REQUIRED)

# TurboJPEG, static if possible. The package of Debian has no CMake files.
find_package(libjpeg-turbo CONFIG QUIET)
if(TARGET libjpeg-turbo::turbojpeg-static)
  set(turbojpeg libjpeg-turbo::turbojpeg-static)
else()
  find_path(TurboJPEG_INCLUDE_DIR turbojpeg.h REQUIRED)
  find_library(TurboJPEG_LIBRARY NAMES libturbojpeg.a turbojpeg REQUIRED)
  add_library(turbojpeg_system INTERFACE)
  target_include_directories(turbojpeg_system SYSTEM INTERFACE "${TurboJPEG_INCLUDE_DIR}")
  target_link_libraries(turbojpeg_system INTERFACE "${TurboJPEG_LIBRARY}")
  set(turbojpeg turbojpeg_system)
endif()

set(xml_names remote_device system interface device datastream)
list(TRANSFORM xml_names REPLACE "(.+)" "${CMAKE_CURRENT_SOURCE_DIR}/xml/\\1.xml" OUTPUT_VARIABLE xml_files)
string(REPLACE ";" "," xml_names_arg "${xml_names}")
set(embedded_xml "${CMAKE_CURRENT_BINARY_DIR}/generated/EmbeddedXml.cpp")
add_custom_command(
  OUTPUT "${embedded_xml}"
  COMMAND "${CMAKE_COMMAND}" "-DOUTPUT=${embedded_xml}"
          "-DXML_DIR=${CMAKE_CURRENT_SOURCE_DIR}/xml" "-DNAMES=${xml_names_arg}"
          -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/EmbedXml.cmake"
  DEPENDS ${xml_files} cmake/EmbedXml.cmake
  VERBATIM)

# Everything below the GenTL layer, shared with the server and the tests.
add_library(rgbd_core STATIC
  src/backend/NetworkBackend.cpp
  src/backend/SimulatedBackend.cpp
  src/common/RegisterMap.cpp
  src/net/DeviceServer.cpp
  src/net/JpegDecoder.cpp
  src/net/Protocol.cpp
  src/net/Socket.cpp)
set_target_properties(rgbd_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rgbd_core PUBLIC src)
target_compile_definitions(rgbd_core PUBLIC RGBD_VERSION="${PROJECT_VERSION}")
target_link_libraries(rgbd_core PUBLIC Threads::Threads PRIVATE ${turbojpeg})
if(WIN32)
  target_compile_definitions(rgbd_core PUBLIC WIN32_LEAN_AND_MEAN NOMINMAX)
  target_link_libraries(rgbd_core PUBLIC ws2_32)
endif()

add_executable(network_sim_server tools/sim_server.cpp)
target_link_libraries(network_sim_server PRIVATE rgbd_core ${turbojpeg})

add_library(network_gentl_producer MODULE
  src/gentl/DataStreamModule.cpp
  src/gentl/DeviceModule.cpp
  src/gentl/Exports.cpp
  src/gentl/InterfaceModule.cpp
  src/gentl/Library.cpp
  src/gentl/Port.cpp
  src/gentl/SystemModule.cpp
  "${embedded_xml}")
target_include_directories(network_gentl_producer SYSTEM PRIVATE "${RGBD_GENTL_HEADER_DIR}")
target_link_libraries(network_gentl_producer PRIVATE rgbd_core ${CMAKE_DL_LIBS})
set_target_properties(network_gentl_producer PROPERTIES PREFIX "" SUFFIX ".cti")
if(WIN32)
  # The .def file is the only list of exports on Windows.
  target_sources(network_gentl_producer PRIVATE src/gentl/producer.def)
  target_compile_definitions(network_gentl_producer PRIVATE
    GCTLI_NO_DECLSPEC_STATEMENTS)
else()
  # Same policy as on Windows: a closed list of exports.
  # nodelete: Library::instance() is never destroyed, so the .cti stays mapped
  # after dlclose instead of leaking it at every load.
  set(version_script "${CMAKE_CURRENT_SOURCE_DIR}/src/gentl/producer.map")
  target_link_options(network_gentl_producer PRIVATE
    "-Wl,--version-script=${version_script}" -Wl,--no-undefined-version -Wl,-z,nodelete)
  set_target_properties(network_gentl_producer PROPERTIES LINK_DEPENDS "${version_script}")
endif()

if(RGBD_BUILD_TESTS)
  enable_testing()
  add_executable(test_c_api tests/native/test_c_api.cpp)
  target_include_directories(test_c_api SYSTEM PRIVATE "${RGBD_GENTL_HEADER_DIR}")
  target_link_libraries(test_c_api PRIVATE rgbd_core ${CMAKE_DL_LIBS})
  add_dependencies(test_c_api network_gentl_producer)
  add_test(NAME c_api COMMAND test_c_api "$<TARGET_FILE:network_gentl_producer>")
  add_test(NAME c_api_network COMMAND test_c_api "$<TARGET_FILE:network_gentl_producer>" network)
  set_tests_properties(c_api c_api_network PROPERTIES TIMEOUT 60)
endif()
