# SkySentinel QGC v5.0.8 CustomOverrides.cmake
# Included by upstream/CMakeLists.txt before configuring QGC targets.

set(QGC_APP_NAME "SkySentinelGCS" CACHE STRING "Application name" FORCE)
set(QGC_ORG_NAME "SkySentinel" CACHE STRING "Organization name" FORCE)
set(QGC_ORG_DOMAIN "skysentinel.local" CACHE STRING "Organization domain" FORCE)

# Compile-time MAVLink write-control lock (fail-closed)
option(SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL "Disable direct QGC MAVLink write control" ON)
if(NOT SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL)
    message(FATAL_ERROR "SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL must remain ON")
endif()

# Disable unused ArduPilot stacks to speed up build and reduce surface area
set(QGC_DISABLE_APM_PLUGIN ON CACHE BOOL "Disable ArduPilot plugin" FORCE)
set(QGC_DISABLE_APM_PLUGIN_FACTORY ON CACHE BOOL "Disable ArduPilot plugin factory" FORCE)
set(QGC_DISABLE_APM_MAVLINK ON CACHE BOOL "Disable ArduPilot MAVLink" FORCE)
set(QGC_NO_SERIAL_LINK OFF CACHE BOOL "Keep QGC serial headers for QGCApplication.cc compatibility" FORCE)
