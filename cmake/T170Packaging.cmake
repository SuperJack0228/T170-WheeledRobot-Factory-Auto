# Archive naming is shared with the real CPack relocation test.
macro(t170_configure_archive version)
    set(CPACK_PACKAGE_NAME "t170-factory")
    set(CPACK_PACKAGE_VERSION "${version}")
    set(CPACK_PACKAGE_FILE_NAME "t170-factory-${version}")
    set(CPACK_GENERATOR TGZ)
    set(CPACK_PACKAGE_CHECKSUM SHA256)
    set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)
    include(CPack)
endmacro()

# Installation rules are shared with the relocation test fixture.
function(t170_install_resources root)
    file(STRINGS "${root}/packaging/VERSION" resource_version LIMIT_COUNT 1)
    if(NOT Python3_EXECUTABLE)
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
    endif()
    set(config_templates "${CMAKE_CURRENT_BINARY_DIR}/package-config")
    execute_process(COMMAND "${Python3_EXECUTABLE}" "${root}/packaging/prepare_config.py"
        "${root}/config" "${config_templates}" RESULT_VARIABLE template_result)
    if(NOT template_result EQUAL 0)
        message(FATAL_ERROR "Cannot prepare pristine release config")
    endif()
    install(DIRECTORY "${root}/python/" DESTINATION python
        PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
    install(DIRECTORY "${root}/web_debug/" DESTINATION web_debug
        PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
    install(DIRECTORY "${config_templates}/" DESTINATION config)
    install(DIRECTORY "${config_templates}/" DESTINATION share/config-template)
    # A fresh package contains editable configuration beside the application,
    # but must not select the development robot before setup or config import.
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/package_deployment.yaml" "manifest: null\n")
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/package_deployment.yaml"
        DESTINATION config RENAME deployment.yaml)
    install(DIRECTORY "${root}/assets/" DESTINATION assets
        PATTERN "archive" EXCLUDE PATTERN "legacy" EXCLUDE)
    install(FILES "${root}/assets/models/runtime_manifest.json" DESTINATION assets/models RENAME manifest.json)
    install(DIRECTORY "${root}/deploy/" DESTINATION deploy USE_SOURCE_PERMISSIONS)
    install(PROGRAMS "${root}/tools/resolve_deployment.py" "${root}/tools/active_runtime.py"
        "${root}/tools/apply_config.py" "${root}/tools/setup_robot.py" "${root}/tools/upgrade_robot.py"
        "${root}/tools/verify_runtime.py" "${root}/tools/bootstrap_robot.py"
        "${root}/tools/apply_place_update.py" DESTINATION tools)
    install(FILES "${root}/packaging/runtime_requirements.json" DESTINATION .)
    install(FILES "${root}/docs/deployment/V1_QUICK_START.md" "${root}/docs/deployment/PACKAGE_UPGRADE.md"
        "${root}/docs/deployment/CONVEYOR_HEIGHT_BINDINGS.md"
        "${root}/docs/deployment/OFFSET_AUDIT_20261125.md"
        "${root}/docs/deployment/V1_RELEASE_AND_FIRST_DEPLOYMENT.md"
        "${root}/docs/deployment/V1_1_RELEASE.md"
        "${root}/docs/deployment/V1_1_PRE_RELEASE_REVIEW.md"
        "${root}/docs/deployment/DISPATCH_SDK_1_12_REVIEW.md"
        "${root}/docs/deployment/V1_1_1_RELEASE.md"
        "${root}/docs/deployment/V1_1_3_RELEASE.md"
        "${root}/docs/deployment/V1_2_0_RELEASE.md"
        "${root}/docs/deployment/V1_2_1_RELEASE.md"
        "${root}/docs/deployment/FIRST_ROBOT_SETUP.md"
        "${root}/docs/deployment/PLACE_PARAMETER_UPDATE_20261208.md"
        "${root}/docs/deployment/WEB_CONVEYOR_UPDATE_20261208.md"
        "${root}/docs/deployment/DISPATCH_DIGITAL_TWIN_20261203.md"
        "${root}/docs/PRODUCTION_RECOVERY_AND_MOTION_20261203.md"
        "${root}/packaging/RELEASE_NOTES_${resource_version}.md" DESTINATION docs)
endfunction()

if(T170_PACKAGING_RESOURCES_ONLY)
    return()
endif()

t170_install_resources("${PROJECT_SOURCE_DIR}")
install(TARGETS t170_factory t170_config_dump t170_waist_bootstrap RUNTIME DESTINATION bin)
set_target_properties(t170_config_dump PROPERTIES INSTALL_RPATH "$ORIGIN/../lib:${HUMAN_INTERACTION_ENV_ROOT}/lib")
install(FILES "${TI5_ARM_SOLVER_LIB}" "${UNITREE_MOTOR_LIB}" DESTINATION lib)
get_filename_component(serialport_runtime "${SERIALPORT_LIB}" REALPATH)
install(FILES "${serialport_runtime}" DESTINATION lib RENAME libserialport.so.0)
file(STRINGS "${PROJECT_SOURCE_DIR}/packaging/VERSION" T170_RELEASE_VERSION LIMIT_COUNT 1)
execute_process(COMMAND git rev-parse HEAD WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    OUTPUT_VARIABLE release_commit OUTPUT_STRIP_TRAILING_WHITESPACE)
file(WRITE "${CMAKE_BINARY_DIR}/release.json"
    "{\n  \"version\": \"${T170_RELEASE_VERSION}\",\n  \"git_commit\": \"${release_commit}\",\n  \"system\": \"${CMAKE_SYSTEM_NAME}\",\n  \"architecture\": \"${CMAKE_SYSTEM_PROCESSOR}\",\n  \"arm_sdk_platform\": \"${TI5_ARM_SDK_PLATFORM}\",\n  \"python_environment\": \"${HUMAN_INTERACTION_ENV_ROOT}\"\n}\n")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/packaging/record_environment.py"
    "${CMAKE_BINARY_DIR}/environment.lock.json" RESULT_VARIABLE lock_result)
if(NOT lock_result EQUAL 0)
    message(FATAL_ERROR "Cannot record release environment")
endif()
install(FILES "${CMAKE_BINARY_DIR}/release.json" "${CMAKE_BINARY_DIR}/environment.lock.json" DESTINATION .)
install(FILES "${CMAKE_BINARY_DIR}/runtime_files.json" DESTINATION . OPTIONAL)
t170_configure_archive("${T170_RELEASE_VERSION}")
