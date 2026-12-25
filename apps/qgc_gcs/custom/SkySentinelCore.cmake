# Reusable Qt6 static library containing SkySentinel GCS core modules.
# Linked by both the QGC custom plugin and standalone offline QtTest suites.

set(SKYSENTINEL_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/../proto/include")

add_library(SkySentinelCore STATIC
    "${CMAKE_CURRENT_LIST_DIR}/src/bridge/SkySentinelBridgeClient.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/bridge/SkySentinelBridgeClient.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/vehicle/SkySentinelVehicle.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/vehicle/SkySentinelVehicle.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/safety/SafetyGatedCommandController.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/safety/SafetyGatedCommandController.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/map/LocalEnuMapItem.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/map/LocalEnuMapItem.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/mission/InspectionMissionModel.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/mission/InspectionMissionModel.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/mission/ExplorationHandoverModel.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/mission/ExplorationHandoverModel.cc"
    "${CMAKE_CURRENT_LIST_DIR}/src/perception/PerceptionArchiveStore.h"
    "${CMAKE_CURRENT_LIST_DIR}/src/perception/PerceptionArchiveStore.cc"
)

set_target_properties(SkySentinelCore PROPERTIES
    AUTOMOC ON
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

target_compile_definitions(SkySentinelCore
    PUBLIC
        SKYSENTINEL_DISABLE_DIRECT_MAVLINK_CONTROL=1
)

target_include_directories(SkySentinelCore
    PUBLIC
        "${CMAKE_CURRENT_LIST_DIR}/src"
        "${SKYSENTINEL_PROTO_INCLUDE_DIR}"
)

target_link_libraries(SkySentinelCore
    PUBLIC
        Qt6::Core
        Qt6::Gui
        Qt6::Network
        Qt6::Quick
        Qt6::Sql
)
