cmake_minimum_required(VERSION 3.16)

project(CTrajectory VERSION 0.7.0 LANGUAGES C)

include(CMakePackageConfigHelpers)
include(CTest)

option(CTRAJECTORY_BUILD_DEMO "Build the CTrajectory demo" ON)
set(CTRAJECTORY_MAX_DOF 16 CACHE STRING "Maximum number of degrees of freedom")
set(CTRAJECTORY_REAL_TYPE "FLOAT" CACHE STRING "Trajectory scalar type: FLOAT or DOUBLE")
set_property(CACHE CTRAJECTORY_REAL_TYPE PROPERTY STRINGS FLOAT DOUBLE)

string(TOUPPER "${CTRAJECTORY_REAL_TYPE}" CTRAJECTORY_REAL_TYPE_NORMALIZED)
if(CTRAJECTORY_REAL_TYPE_NORMALIZED STREQUAL "FLOAT")
    set(CTRAJECTORY_REAL_IS_FLOAT 1)
elseif(CTRAJECTORY_REAL_TYPE_NORMALIZED STREQUAL "DOUBLE")
    set(CTRAJECTORY_REAL_IS_FLOAT 0)
else()
    message(FATAL_ERROR "CTRAJECTORY_REAL_TYPE must be FLOAT or DOUBLE")
endif()

if(CTRAJECTORY_MAX_DOF LESS 1)
    message(FATAL_ERROR "CTRAJECTORY_MAX_DOF must be at least 1")
endif()

add_library(ctrajectory src/ctrajectory.c)
add_library(CTrajectory::ctrajectory ALIAS ctrajectory)

target_compile_features(ctrajectory PUBLIC c_std_99)
target_compile_definitions(ctrajectory PUBLIC
    CTRAJ_MAX_DOF=${CTRAJECTORY_MAX_DOF}
    CTRAJ_REAL_IS_FLOAT=${CTRAJECTORY_REAL_IS_FLOAT}
)
target_include_directories(ctrajectory
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

if(NOT MSVC)
    target_link_libraries(ctrajectory PUBLIC m)
endif()

set_target_properties(ctrajectory PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
)

if(CTRAJECTORY_BUILD_DEMO)
    add_executable(ctrajectory_demo demo/main.c)
    target_link_libraries(ctrajectory_demo PRIVATE ctrajectory)

    add_executable(ctrajectory_online_demo demo/online.c)
    target_link_libraries(ctrajectory_online_demo PRIVATE ctrajectory)

    add_executable(ctrajectory_velocity_demo demo/velocity.c)
    target_link_libraries(ctrajectory_velocity_demo PRIVATE ctrajectory)

    add_executable(ctrajectory_trapezoidal_demo demo/trapezoidal.c)
    target_link_libraries(ctrajectory_trapezoidal_demo PRIVATE ctrajectory)

    add_executable(ctrajectory_velocity_linear_demo demo/velocity_linear.c)
    target_link_libraries(ctrajectory_velocity_linear_demo PRIVATE ctrajectory)
endif()

if(BUILD_TESTING)
    add_executable(ctrajectory_test tests/test_ctrajectory.c)
    target_link_libraries(ctrajectory_test PRIVATE ctrajectory)
    add_test(NAME ctrajectory.unit COMMAND ctrajectory_test)
endif()

write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/CTrajectoryConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CTrajectoryConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/CTrajectoryConfig.cmake"
    INSTALL_DESTINATION lib/cmake/CTrajectory
)

install(TARGETS ctrajectory
    EXPORT CTrajectoryTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT CTrajectoryTargets
    FILE CTrajectoryTargets.cmake
    NAMESPACE CTrajectory::
    DESTINATION lib/cmake/CTrajectory
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/CTrajectoryConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/CTrajectoryConfigVersion.cmake"
    DESTINATION lib/cmake/CTrajectory
)
