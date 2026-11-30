cmake_minimum_required(VERSION 3.20)

rs_example_category_enabled(_build_example Regression ${PACKAGE_NAME})
if(NOT _build_example)
    return()
endif()

set(EXAMPLE_TARGET_NAME ProjectMotionPlanning-Headless)

add_executable(${EXAMPLE_TARGET_NAME} main.cpp)

target_include_directories(${EXAMPLE_TARGET_NAME}
    PRIVATE
        $<BUILD_INTERFACE:${PROJECT_BINARY_DIR}/include>
)

target_link_libraries(${EXAMPLE_TARGET_NAME}
    PRIVATE
        ${PACKAGE_NAME}::ProjectMotionPlanning
        SMRobotCore::RobotRuntime
)

target_compile_features(${EXAMPLE_TARGET_NAME} PRIVATE cxx_std_17)

set_target_properties(${EXAMPLE_TARGET_NAME}
    PROPERTIES
        FOLDER "Regression/SMRobotMotionPlanning"
        DEBUG_POSTFIX ${CMAKE_DEBUG_POSTFIX}
        RELEASE_POSTFIX ${CMAKE_RELEASE_POSTFIX}
)

if(WIN32)
    set_property(TARGET ${EXAMPLE_TARGET_NAME} PROPERTY
        VS_DEBUGGER_ENVIRONMENT $<$<CONFIG:Debug>:${VSDebugEnvPath}>)
endif()

copy_runtime_dlls(${EXAMPLE_TARGET_NAME})

if(BuildTests)
    add_test(
        NAME ProjectMotionPlanningHeadless
        COMMAND $<TARGET_FILE:${EXAMPLE_TARGET_NAME}>
            --project ${CMAKE_SOURCE_DIR}/config/projects/420-red4600-tool.sys.json
    )
    set_tests_properties(ProjectMotionPlanningHeadless PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:${EXAMPLE_TARGET_NAME}>
    )
    add_test(
        NAME ProjectMotionPlanningImportHeadless
        COMMAND $<TARGET_FILE:${EXAMPLE_TARGET_NAME}>
            --project ${CMAKE_SOURCE_DIR}/config/projects/420-red4600-tool.sys.json
            --import-only
    )
    set_tests_properties(ProjectMotionPlanningImportHeadless PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:${EXAMPLE_TARGET_NAME}>
    )
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-ApfTests ApfLocalPlannerTests.cpp)
    target_link_libraries(ProjectMotionPlanning-ApfTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-ApfTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-ApfTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-ApfTests)
    add_test(NAME ProjectMotionPlanningApf COMMAND $<TARGET_FILE:ProjectMotionPlanning-ApfTests>)
    set_tests_properties(ProjectMotionPlanningApf PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-ApfTests>)
endif()

if(BuildTests)
    add_test(NAME ProjectMotionPlanningApfPeriodic
        COMMAND $<TARGET_FILE:ProjectMotionPlanning-Headless>
            --project ${CMAKE_SOURCE_DIR}/config/projects/ABB4600-burnner.sys.json
            --cdf-file ${CMAKE_CURRENT_SOURCE_DIR}/apf_periodic.txt --cdf-iterations 1)
    set_tests_properties(ProjectMotionPlanningApfPeriodic PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-Headless>)
endif()

if(BuildTests)
    add_test(NAME ProjectMotionPlanningApfWrap
        COMMAND $<TARGET_FILE:ProjectMotionPlanning-Headless>
            --project ${CMAKE_SOURCE_DIR}/config/projects/ABB4600-burnner.sys.json
            --cdf-file ${CMAKE_CURRENT_SOURCE_DIR}/apf_wrap_boundary.txt
            --cdf-max-correction 0.05 --verification-step 0.001)
    set_tests_properties(ProjectMotionPlanningApfWrap PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-Headless>)
endif()

if(BuildTests)
    add_executable(IkGraphTests LayeredIkGraphTests.cpp)
    target_link_libraries(IkGraphTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(IkGraphTests PRIVATE cxx_std_17)
    set_target_properties(IkGraphTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(IkGraphTests)
    add_test(NAME ProjectMotionPlanningLayeredIkGraph COMMAND $<TARGET_FILE:IkGraphTests>)
    set_tests_properties(ProjectMotionPlanningLayeredIkGraph PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:IkGraphTests>)
endif()

if(BuildTests)
    add_test(NAME ProjectMotionPlanningCdfQueries
        COMMAND $<TARGET_FILE:ProjectMotionPlanning-Headless>
            --project ${CMAKE_SOURCE_DIR}/config/projects/ABB4600-burnner.sys.json
            --cdf-file ${CMAKE_CURRENT_SOURCE_DIR}/apf_periodic.txt --cdf-query-check --verification-step 0.001)
    set_tests_properties(ProjectMotionPlanningCdfQueries PROPERTIES
        TIMEOUT 900
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-Headless>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-TrajectoryQualityTests TrajectoryQualityTests.cpp)
    target_link_libraries(ProjectMotionPlanning-TrajectoryQualityTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-TrajectoryQualityTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-TrajectoryQualityTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-TrajectoryQualityTests)
    add_test(NAME ProjectMotionPlanningTrajectoryQuality COMMAND $<TARGET_FILE:ProjectMotionPlanning-TrajectoryQualityTests>)
    set_tests_properties(ProjectMotionPlanningTrajectoryQuality PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-TrajectoryQualityTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-RapidExportTests RapidExportTests.cpp)
    target_link_libraries(ProjectMotionPlanning-RapidExportTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-RapidExportTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-RapidExportTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-RapidExportTests)
    add_test(NAME ProjectMotionPlanningRapidExport COMMAND $<TARGET_FILE:ProjectMotionPlanning-RapidExportTests>
        ${CMAKE_SOURCE_DIR}/config/projects/ABB4600-burnner.sys.json)
    set_tests_properties(ProjectMotionPlanningRapidExport PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        ENVIRONMENT "SMROBOT_DATA_ROOT=${SMROBOT_DATA_ROOT}"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-RapidExportTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-FanucExportTests FanucExportTests.cpp)
    target_link_libraries(ProjectMotionPlanning-FanucExportTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-FanucExportTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-FanucExportTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-FanucExportTests)
    add_test(NAME ProjectMotionPlanningFanucExport COMMAND $<TARGET_FILE:ProjectMotionPlanning-FanucExportTests>)
    add_test(NAME ProjectMotionPlanningCoordinatedPanda
        COMMAND $<TARGET_FILE:ProjectMotionPlanning-FanucExportTests>
            "${PROJECT_SOURCE_DIR}/data/robot/franka_panda_turntable/panda_with_turntable_stl.urdf")
    set_tests_properties(ProjectMotionPlanningCoordinatedPanda PROPERTIES
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-FanucExportTests>)
    set_tests_properties(ProjectMotionPlanningFanucExport PROPERTIES
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-FanucExportTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-ProcessPoseImportTests ProcessPoseImportTests.cpp)
    target_link_libraries(ProjectMotionPlanning-ProcessPoseImportTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-ProcessPoseImportTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-ProcessPoseImportTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-ProcessPoseImportTests)
    add_test(NAME ProjectMotionPlanningProcessPoseImport COMMAND $<TARGET_FILE:ProjectMotionPlanning-ProcessPoseImportTests>)
    set_tests_properties(ProjectMotionPlanningProcessPoseImport PROPERTIES
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-ProcessPoseImportTests>)
endif()

if(BuildTests)
    add_test(NAME GaApfCdfDetectorAndFailureGates COMMAND $<TARGET_FILE:GaApfCdfCheck>
        ${CMAKE_SOURCE_DIR}/config/projects/ABB4600-Aburnner.sys.json unused
        ${CMAKE_CURRENT_BINARY_DIR}/pipeline-checks-$<CONFIG>.json --checks)
    set_tests_properties(GaApfCdfDetectorAndFailureGates PROPERTIES
        WORKING_DIRECTORY $<TARGET_FILE_DIR:GaApfCdfCheck>)
endif()

# Explicit long-running verification driver; user supplies project/input paths.
add_executable(ProjectMotionPlanning-WholeTrajectoryCheck WholeTrajectoryCheck.cpp)
target_link_libraries(ProjectMotionPlanning-WholeTrajectoryCheck PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
target_compile_features(ProjectMotionPlanning-WholeTrajectoryCheck PRIVATE cxx_std_17)
set_target_properties(ProjectMotionPlanning-WholeTrajectoryCheck PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
copy_runtime_dlls(ProjectMotionPlanning-WholeTrajectoryCheck)

if(BuildTests)
    add_executable(ProjectMotionPlanning-XyzrTests XyzrKinematicsTests.cpp)
    target_link_libraries(ProjectMotionPlanning-XyzrTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-XyzrTests PRIVATE cxx_std_17)
    target_compile_definitions(ProjectMotionPlanning-XyzrTests PRIVATE XYZR_SOURCE_ROOT="${CMAKE_SOURCE_DIR}")
    set_target_properties(ProjectMotionPlanning-XyzrTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-XyzrTests)
    add_test(NAME ProjectMotionPlanningXyzr COMMAND $<TARGET_FILE:ProjectMotionPlanning-XyzrTests>)
    set_tests_properties(ProjectMotionPlanningXyzr PROPERTIES TIMEOUT 180
        LABELS "SMRobotMotionPlanning;ProjectMotionPlanning;Regression"
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-XyzrTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-FanucTests FanucKinematicsTests.cpp)
    target_link_libraries(ProjectMotionPlanning-FanucTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-FanucTests PRIVATE cxx_std_17)
    target_compile_definitions(ProjectMotionPlanning-FanucTests PRIVATE FANUC_SOURCE_ROOT="${CMAKE_SOURCE_DIR}")
    set_target_properties(ProjectMotionPlanning-FanucTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-FanucTests)
    add_test(NAME ProjectMotionPlanningFanuc COMMAND $<TARGET_FILE:ProjectMotionPlanning-FanucTests>)
    set_tests_properties(ProjectMotionPlanningFanuc PROPERTIES TIMEOUT 180
        WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-FanucTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-FanucImportTests FanucImportTests.cpp)
    target_link_libraries(ProjectMotionPlanning-FanucImportTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning nlohmann_json::nlohmann_json)
    target_compile_features(ProjectMotionPlanning-FanucImportTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-FanucImportTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-FanucImportTests)
    add_test(NAME ProjectMotionPlanningFanucImport COMMAND $<TARGET_FILE:ProjectMotionPlanning-FanucImportTests>)
    set_tests_properties(ProjectMotionPlanningFanucImport PROPERTIES WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-FanucImportTests>)
endif()

if(BuildTests)
    add_executable(ProjectMotionPlanning-SprayPoseConstraintTests SprayPoseConstraintTests.cpp)
    target_link_libraries(ProjectMotionPlanning-SprayPoseConstraintTests PRIVATE ${PACKAGE_NAME}::ProjectMotionPlanning)
    target_compile_features(ProjectMotionPlanning-SprayPoseConstraintTests PRIVATE cxx_std_17)
    set_target_properties(ProjectMotionPlanning-SprayPoseConstraintTests PROPERTIES FOLDER "Regression/SMRobotMotionPlanning")
    copy_runtime_dlls(ProjectMotionPlanning-SprayPoseConstraintTests)
    add_test(NAME ProjectMotionPlanningSprayPoseConstraint COMMAND $<TARGET_FILE:ProjectMotionPlanning-SprayPoseConstraintTests>)
    set_tests_properties(ProjectMotionPlanningSprayPoseConstraint PROPERTIES WORKING_DIRECTORY $<TARGET_FILE_DIR:ProjectMotionPlanning-SprayPoseConstraintTests>)
endif()
