add_executable(
    limeLOsweep
    limeLOsweep.cpp)
set_target_properties(limeLOsweep PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
target_link_libraries(limeLOsweep PRIVATE cli-shared)
target_precompile_headers(limeLOsweep REUSE_FROM cli-shared)
target_include_directories(limeLOsweep PRIVATE "${CMAKE_CURRENT_LIST_DIR}/..")

add_executable(
    frontendDelayTest
    frontendDelayTest.cpp)
set_target_properties(frontendDelayTest PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
target_link_libraries(frontendDelayTest PRIVATE cli-shared)
target_precompile_headers(frontendDelayTest REUSE_FROM cli-shared)

add_executable(
    tddTest
    tddTest.cpp)
set_target_properties(tddTest PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
target_link_libraries(tddTest PRIVATE cli-shared)
target_precompile_headers(tddTest REUSE_FROM cli-shared)

add_executable(
    limeVCOcal
    limeVCOcal.cpp)
set_target_properties(limeVCOcal PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
target_link_libraries(limeVCOcal PRIVATE cli-shared lms7002m)
target_precompile_headers(limeVCOcal REUSE_FROM cli-shared)
target_include_directories(limeVCOcal PRIVATE "${CMAKE_CURRENT_LIST_DIR}/..")
