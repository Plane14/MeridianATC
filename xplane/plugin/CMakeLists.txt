cmake_minimum_required(VERSION 3.20)
project(MeridianATC_XP VERSION 0.4.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(XPlaneSDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/lib/SDK" CACHE PATH "X-Plane SDK root")
option(MERIDIAN_BUILD_PLUGIN "Build the X-Plane plugin" ON)
include(CTest)

if(MERIDIAN_BUILD_PLUGIN)
    set(INCLUDE_FMOD_SOUND 1 CACHE STRING "FMOD enabled for spatial AI traffic sound" FORCE)
    if(MINGW)
        include(CheckCXXSourceCompiles)
        check_cxx_source_compiles("#include <thread>
            int main() { std::thread t([]{ }); t.join(); return 0; }"
            MINGW_NATIVE_STDTHREADS)
        if(MINGW_NATIVE_STDTHREADS)
            add_library(mingw_stdthreads INTERFACE)
        endif()
    endif()
    add_subdirectory(lib/XPMP2 EXCLUDE_FROM_ALL)
    target_compile_definitions(XPMP2 PUBLIC XPLM302=1 XPLM410=1 XPLM420=1 XPLM430=1)
    add_library(MeridianATC MODULE
        src/Plugin.cpp
        src/TelemetryBridge.cpp
        src/TcasObserver.cpp
        src/FmsWeatherGround.cpp
        src/Pushback.cpp
        src/TrafficRenderer.cpp
        src/CockpitWindow.cpp
    )
    target_include_directories(MeridianATC PRIVATE src lib "${XPlaneSDK_DIR}/CHeaders/XPLM")
    target_compile_definitions(MeridianATC PRIVATE MERIDIAN_XPMP2_VERSION="3.7.0" NOMINMAX WIN32_LEAN_AND_MEAN)
    target_link_libraries(MeridianATC PRIVATE XPMP2)
    if(WIN32)
        set(PLATFORM_DIR win_x64)
        target_link_libraries(MeridianATC PRIVATE "${XPlaneSDK_DIR}/Libraries/Win/XPLM_64.lib" ws2_32 wsock32 iphlpapi)
        if(INCLUDE_FMOD_SOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/lib/XPMP2/lib/fmod/fmod_vc.lib")
            target_link_libraries(MeridianATC PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/lib/XPMP2/lib/fmod/fmod_vc.lib")
        endif()
    elseif(APPLE)
        set(PLATFORM_DIR mac_x64)
        target_link_libraries(MeridianATC PRIVATE "${XPlaneSDK_DIR}/Libraries/Mac/XPLM.framework" "-framework IOKit" "-framework CoreFoundation")
        target_link_options(MeridianATC PRIVATE "-undefined" "dynamic_lookup")
    else()
        set(PLATFORM_DIR lin_x64)
        find_package(Threads REQUIRED)
        target_link_libraries(MeridianATC PRIVATE Threads::Threads ${CMAKE_DL_LIBS})
    endif()
    if(MSVC)
        target_compile_options(MeridianATC PRIVATE /W4 /EHsc)
    else()
        target_compile_options(MeridianATC PRIVATE -Wall -Wextra -Wpedantic -fvisibility=hidden)
    endif()
    set(PLUGIN_ROOT "${CMAKE_BINARY_DIR}/MeridianATC")
    file(GENERATE OUTPUT "${PLUGIN_ROOT}/version.json"
        CONTENT "{\"plugin\":\"MeridianATC-XP\",\"version\":\"${PROJECT_VERSION}\",\"protocol\":2,\"xpmp2\":\"3.7.0\"}\n")
    set_target_properties(MeridianATC PROPERTIES PREFIX "" SUFFIX ".xpl"
        LIBRARY_OUTPUT_DIRECTORY "${PLUGIN_ROOT}/${PLATFORM_DIR}"
        RUNTIME_OUTPUT_DIRECTORY "${PLUGIN_ROOT}/${PLATFORM_DIR}")
    foreach(CONFIG DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
        set_target_properties(MeridianATC PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_${CONFIG} "${PLUGIN_ROOT}/${PLATFORM_DIR}"
            RUNTIME_OUTPUT_DIRECTORY_${CONFIG} "${PLUGIN_ROOT}/${PLATFORM_DIR}")
    endforeach()
    add_custom_command(TARGET MeridianATC POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/lib/XPMP2/Resources" "${PLUGIN_ROOT}/Resources"
        COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/Resources" "${PLUGIN_ROOT}/Resources"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${PLUGIN_ROOT}/Licenses"
        COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/lib/SDK/license.txt" "${PLUGIN_ROOT}/Licenses/SDK.txt"
        COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/lib/json-LICENSE.MIT" "${PLUGIN_ROOT}/Licenses/json.txt"
        COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/lib/XPMP2/LICENSE" "${PLUGIN_ROOT}/Licenses/XPMP2.txt")
endif()

if(BUILD_TESTING)
    add_executable(meridian_protocol_tests tests/TrafficTests.cpp)
    target_include_directories(meridian_protocol_tests PRIVATE src lib)
    if(WIN32)
        target_compile_definitions(meridian_protocol_tests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
        target_link_libraries(meridian_protocol_tests PRIVATE ws2_32)
    endif()
    add_test(NAME traffic_protocol COMMAND meridian_protocol_tests)

    add_executable(meridian_pushback_tests tests/PushbackTests.cpp src/Pushback.cpp)
    target_include_directories(meridian_pushback_tests PRIVATE src lib "${XPlaneSDK_DIR}/CHeaders/XPLM")
    if(WIN32)
        # The test executable stubs the XPLM entry points itself. XPLM=1 keeps
        # the SDK headers from declaring those symbols dllimport, which would
        # otherwise make the stubs unlinkable on Windows.
        target_compile_definitions(meridian_pushback_tests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN IBM=1 APL=0 LIN=0 XPLM=1 XPLM200=1 XPLM210=1 XPLM300=1 XPLM301=1 XPLM302=1 XPLM400=1 XPLM410=1)
    elseif(APPLE)
        target_compile_definitions(meridian_pushback_tests PRIVATE IBM=0 APL=1 LIN=0 XPLM200=1 XPLM210=1 XPLM300=1 XPLM301=1 XPLM302=1 XPLM400=1 XPLM410=1)
    else()
        target_compile_definitions(meridian_pushback_tests PRIVATE IBM=0 APL=0 LIN=1 XPLM200=1 XPLM210=1 XPLM300=1 XPLM301=1 XPLM302=1 XPLM400=1 XPLM410=1)
    endif()
    add_test(NAME pushback_direct_start COMMAND meridian_pushback_tests)
endif()
