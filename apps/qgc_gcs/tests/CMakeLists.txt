cmake_minimum_required(VERSION 3.22)
project(SkySentinelQgcTests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Core Gui Network Quick QuickControls2 Sql Test)

include("${CMAKE_CURRENT_LIST_DIR}/../custom/SkySentinelCore.cmake")

enable_testing()

function(add_skysentinel_test target_name source_file)
    add_executable(${target_name} ${source_file})
    target_link_libraries(${target_name} PRIVATE SkySentinelCore Qt6::QuickControls2 Qt6::Test)
    target_compile_definitions(${target_name} PRIVATE
        SKYSENTINEL_CUSTOM_RES_DIR="${CMAKE_CURRENT_LIST_DIR}/../custom/res"
    )
    add_test(NAME ${target_name} COMMAND ${target_name})
    set_tests_properties(${target_name} PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
endfunction()

add_skysentinel_test(test_safety_gate test_safety_gate.cc)
add_skysentinel_test(test_bridge_client test_bridge_client.cc)
add_skysentinel_test(test_local_enu_map test_local_enu_map.cc)
add_skysentinel_test(test_perception_archive test_perception_archive.cc)
add_skysentinel_test(test_mission_and_qml test_mission_and_qml.cc)
