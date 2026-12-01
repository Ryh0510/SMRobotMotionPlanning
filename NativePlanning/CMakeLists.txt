cmake_minimum_required(VERSION 3.20)
include("${SMROBOT_THIRDPARTY_ROOT}/FindIKGeo_3rdParty.cmake")
if(NOT TARGET tinyxml2::tinyxml2)
    add_subdirectory("${SMROBOT_THIRDPARTY_ROOT}/tinyxml2" "${CMAKE_BINARY_DIR}/thirdparty/tinyxml2")
endif()
find_package(Qt5 5.15 REQUIRED COMPONENTS Core)
find_package(OpenMP REQUIRED COMPONENTS CXX)
file(GLOB NATIVE_SOURCES CONFIGURE_DEPENDS
    MotionPlanningCore/src/*.cpp MotionPlanningIk/src/*.cpp
    MotionPlanningOmpl/src/*.cpp ProjectMotionPlanning/src/*.cpp)
add_library(RwsNativePlanning OBJECT ${NATIVE_SOURCES})
target_include_directories(RwsNativePlanning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ProjectMotionPlanning/src)
target_compile_features(RwsNativePlanning PUBLIC cxx_std_17)
target_compile_options(RwsNativePlanning PRIVATE $<$<CXX_COMPILER_ID:MSVC>:/utf-8>
    $<$<CXX_COMPILER_ID:MSVC>:/bigobj> $<$<CXX_COMPILER_ID:MSVC>:/MP3>)
target_link_libraries(RwsNativePlanning PUBLIC
    SMRobotCore::RobotCore SMRobotCore::RobotInstance SMRobotCore::Kinematics
    SMRobotCore::RobotTrajectoryCore SMRobotPlatform::SimulationProject
    SMRobotPlatform::SimulationRuntime SMRobotSpray::SprayFreeformTrajPlan
    SMRobotSpray::SprayTrajectoryCore nlohmann_json::nlohmann_json
    PRIVATE SMRobotCore::RobotIO SMRobotPlatform::AssetCore SMRobotMotionPlanning::PostModel
    IKGeo::ik_geo osqpstatic ompl::ompl tinyxml2::tinyxml2 OpenMP::OpenMP_CXX)
set_target_properties(RwsNativePlanning PROPERTIES FOLDER SMRobotMotionPlanning
    DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX} RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX})

foreach(config_ Debug Release RelWithDebInfo MinSizeRel)
    file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/${config_}/bin/data/cnt")
    foreach(asset_ calibrated_cnt_v3.bin geometric_cnt.bin)
        configure_file("ProjectMotionPlanning/calibration/${asset_}"
            "${CMAKE_BINARY_DIR}/${config_}/bin/data/cnt/${asset_}" COPYONLY)
    endforeach()
endforeach()

# Package the additional namespace in the existing planning component. Legacy
# entry points remain unchanged and no duplicate SDK component is introduced.
target_sources(ProjectMotionPlanning PRIVATE $<TARGET_OBJECTS:RwsNativePlanning>)
target_link_libraries(ProjectMotionPlanning PRIVATE
    IKGeo::ik_geo tinyxml2::tinyxml2 OpenMP::OpenMP_CXX SMRobotSpray::SprayTrajectoryCore
    SMRobotCore::RobotCore SMRobotCore::RobotInstance SMRobotCore::Kinematics
    SMRobotCore::RobotIO SMRobotPlatform::AssetCore SMRobotMotionPlanning::PostModel
    osqpstatic ompl::ompl)
target_include_directories(ProjectMotionPlanning PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
install(DIRECTORY include/ DESTINATION SMRobotMotionPlanning/include)

foreach(tool_ RwsBaffleInspect RwsModelKinematics RwsIkBenchmark RwsLocalSearchWorker RwsTrajectoryEvaluate)
    if(tool_ STREQUAL "RwsLocalSearchWorker")
        set(source_ LocalSearchWorker)
    else()
        set(source_ ${tool_})
    endif()
    if(TARGET ${tool_})
        string(REPLACE "Rws" "RwsNative" native_tool_ "${tool_}")
    else()
        set(native_tool_ ${tool_})
    endif()
    add_executable(${native_tool_} ProjectMotionPlanning/tools/${source_}.cpp)
    target_include_directories(${native_tool_} PRIVATE ProjectMotionPlanning/src)
    target_link_libraries(${native_tool_} PRIVATE SMRobotMotionPlanning::ProjectMotionPlanning SMRobotCore::RobotIO Qt5::Core)
    target_compile_features(${native_tool_} PRIVATE cxx_std_17)
    if(MSVC)
        target_compile_options(${native_tool_} PRIVATE /utf-8 /bigobj)
        target_link_options(${native_tool_} PRIVATE /STACK:16777216)
    endif()
    copy_runtime_dlls(${native_tool_})
endforeach()
option(BuildRwsNativePlanningTests "Build upstream native planning regressions" ${BuildTests})
if(BuildRwsNativePlanningTests AND BuildTests)
    rs2026_add_test_unit(regression)
endif()
