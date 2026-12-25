# SPDX-License-Identifier: Apache-2.0
#
# Extracts the unmodified EMVA GenTL 1.6 header from the official GenICam package.
#
#   cmake -P cmake/FetchGenTLHeader.cmake
#   cmake -DPACKAGE=C:/path/GenICam_Package_2026.07.zip -P cmake/FetchGenTLHeader.cmake
#
# The header is not stored in this repository; see README.md, "Licensing".
cmake_minimum_required(VERSION 3.20)

set(PACKAGE_URL "https://www.emva.org/wp-content/uploads/GenICam_Package_2026.07.zip")
set(PACKAGE_SHA256 e74b8d982c3e7697399b03c254b6e8c596eddf0279959eba7de18734e279b64f)
set(HEADER_SHA256 5b656a413f4cdc347e80494b87f94b09ac925e391a9022edb7f028d996e35e4e)

get_filename_component(root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(dest "${root}/third_party/genicam")
set(header "${dest}/GenTL_v1_6.h")
set(work "${dest}/.fetch")

if(EXISTS "${header}")
  file(SHA256 "${header}" actual)
  if(actual STREQUAL HEADER_SHA256)
    message(STATUS "GenTL header already present: ${header}")
    return()
  endif()
  message(FATAL_ERROR "${header} exists but is not the official EMVA file (SHA256 ${actual}).")
endif()

file(MAKE_DIRECTORY "${work}")
if(NOT PACKAGE)
  set(PACKAGE "${work}/package.zip")
  message(STATUS "Downloading ${PACKAGE_URL} (about 130 MB)")
  file(DOWNLOAD "${PACKAGE_URL}" "${PACKAGE}"
    EXPECTED_HASH SHA256=${PACKAGE_SHA256} TLS_VERIFY ON SHOW_PROGRESS)
endif()

file(ARCHIVE_EXTRACT INPUT "${PACKAGE}" DESTINATION "${work}" PATTERNS "GenTL/GenTL.h")
file(SHA256 "${work}/GenTL/GenTL.h" actual)
if(NOT actual STREQUAL HEADER_SHA256)
  message(FATAL_ERROR "Unexpected GenTL.h (SHA256 ${actual}).")
endif()

# Renamed only: the content stays byte for byte identical.
file(RENAME "${work}/GenTL/GenTL.h" "${header}")
file(REMOVE_RECURSE "${work}")
message(STATUS "GenTL header ready: ${header}")
