# SkySentinel QGC v5.0.8 Custom Plugin CMakeLists.txt
# Integrated via upstream/custom -> /data/workspace/SkySentinel/apps/qgc_gcs/custom

message(STATUS "QGC: Adding SkySentinel Custom Plugin")

if(NOT SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL)
    message(FATAL_ERROR "SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL must remain ON (Motion is the sole control authority)")
endif()

set_property(DIRECTORY ${CMAKE_SOURCE_DIR}
    APPEND PROPERTY COMPILE_DEFINITIONS
    QGC_CUSTOM_BUILD
    CUSTOMHEADER="SkySentinelCorePlugin.h"
    CUSTOMCLASS=SkySentinelCorePlugin
    SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL=1
)

include("${CMAKE_CURRENT_LIST_DIR}/SkySentinelCore.cmake")

# Pin mavlink/libevents & PX4/PX4-GPSDrivers to QGC v5.0.8-compatible commits so upstream's
# floating GIT_TAG main remains reproducible without mutating apps/qgc_gcs/upstream/.
if(COMMAND CPMAddPackage)
    CPMAddPackage(
        NAME libevents
        GITHUB_REPOSITORY mavlink/libevents
        GIT_TAG 077677a7d2f48f0af0eb8a4e4a7b6310956728bc
        SOURCE_SUBDIR libs/cpp
    )
    CPMAddPackage(
        NAME px4-gpsdrivers
        GITHUB_REPOSITORY PX4/PX4-GPSDrivers
        GIT_TAG 0b9695881bd1e8f830ab4538ab3acc0050019eba
        SOURCE_SUBDIR src
    )
endif()

list(APPEND CUSTOM_RESOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/custom.qrc
)
set(QGC_RESOURCES ${QGC_RESOURCES} ${CUSTOM_RESOURCES} CACHE STRING "Paths to .qrc Resources" FORCE)

set(QML_IMPORT_PATH ${QML_IMPORT_PATH} "${CMAKE_CURRENT_SOURCE_DIR}/res" CACHE STRING "Extra qml import paths" FORCE)

set(CUSTOM_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SkySentinelCorePlugin.h
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SkySentinelCorePlugin.cc
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SkySentinelOptions.h
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SkySentinelOptions.cc
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_LIBRARIES
    SkySentinelCore
    CACHE INTERNAL "" FORCE
)

set(CUSTOM_INCLUDE_DIRECTORIES
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../proto/include
    CACHE INTERNAL "" FORCE
)

# When APM plugin is disabled and the ArduPilot parameter submodule is not checked out,
# strip APMResources.qrc from the top-level target without mutating upstream/CMakeLists.txt.
function(_skysentinel_strip_unused_apm_qrc)
    set(_apm_pdef "${CMAKE_SOURCE_DIR}/src/FirmwarePlugin/APM/ArduPilot-Parameter-Repository/Copter-4.3/apm.pdef.xml")
    if(QGC_DISABLE_APM_PLUGIN AND NOT EXISTS "${_apm_pdef}" AND TARGET ${CMAKE_PROJECT_NAME})
        get_target_property(_srcs ${CMAKE_PROJECT_NAME} SOURCES)
        list(FILTER _srcs EXCLUDE REGEX "APMResources\\.qrc$")
        set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SOURCES "${_srcs}")
        message(STATUS "QGC (SkySentinel): Stripped unused APMResources.qrc (APM plugin disabled)")
    endif()
endfunction()

cmake_language(DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL _skysentinel_strip_unused_apm_qrc)
