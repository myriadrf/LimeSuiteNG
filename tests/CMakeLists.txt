########################################################################
# GTest
########################################################################
include(CMakeDependentOption)
include(FeatureSummary)
include(FetchContent)
fetchcontent_declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG a7f443b80b105f940225332ed3c31f2790092f47 # latest main at the time of writing this
)

set(INSTALL_GMOCK OFF) # Don't install the GMock headers
set(INSTALL_GTEST OFF) # Don't install the GTest headers

if(MSVC)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
endif()

set(BUILD_SHARED_LIBS_ORIG ${BUILD_SHARED_LIBS})
# building gtest as static, so it woudn't need to be installed and could be embedeed into limesuiteng library
set(BUILD_SHARED_LIBS OFF)

fetchcontent_makeavailable(googletest)
set(BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS_ORIG})

# software unit tests
add_executable(
    gtest-runner
    TestRunner.cpp)
if(CMAKE_BINARY_DIR)
    set_target_properties(gtest-runner PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
endif()
target_link_libraries(gtest-runner PRIVATE limesuiteng)

# When building shared libs, the tests have to be built into the library to be able to access non exported symbols
if(BUILD_SHARED_LIBS)
    set_property(TARGET gtest PROPERTY POSITION_INDEPENDENT_CODE TRUE)
    set_property(TARGET gmock PROPERTY POSITION_INDEPENDENT_CODE TRUE)
    set(TESTS_CONTAINER_TARGET limesuiteng)
    target_compile_definitions(${TESTS_CONTAINER_TARGET} PRIVATE GTEST_LINKED_AS_SHARED_LIBRARY=0)
else()
    set(TESTS_CONTAINER_TARGET gtest-runner)
endif()

target_include_directories(${TESTS_CONTAINER_TARGET} PRIVATE ${PROJECT_SOURCE_DIR})
target_link_libraries(${TESTS_CONTAINER_TARGET} PUBLIC $<BUILD_INTERFACE:GTest::gtest> $<BUILD_INTERFACE:GTest::gmock>)
target_link_libraries(${TESTS_CONTAINER_TARGET} PRIVATE $<BUILD_INTERFACE:nlohmann_json>) # streaming/TRXProcessor_tests.cpp
target_sources(
    ${TESTS_CONTAINER_TARGET}
    PRIVATE TestEntry.cpp)

target_sources(
    ${TESTS_CONTAINER_TARGET}
    PRIVATE
        comms/SerialPort_tests.cpp
        comms/SPI_utilities_tests.cpp
        DSP/FFT_tests.cpp
        streaming/samplesConversion_tests.cpp
        streaming/Timespec_tests.cpp
        streaming/TRXLooper_tests.cpp
        streaming/TRXProcessor_tests.cpp
        # parsers/CoefficientFileParserTest.cpp
        protocols/BufferInterleavingTest.cpp
        protocols/LMS64CProtocol/ControlCommandBusyTest.cpp
        boards/DeviceHandle_tests.cpp
        boards/RFSOCDescriptor_tests.cpp
        boards/LMS7002M_SDRDevice_GFIR_tests.cpp
        boards/LimeRFE_tests.cpp
        boards/LimeRFE_board_tests.cpp
        boards/LimeRFE_8001P_tests.cpp
        chips/SC1905/SC1905_tests.cpp
        chips/LMS8001/LMS8001_tests.cpp
        boards/LMS7002M_MIMOPhaseDifference_tests.cpp
        chips/LMS7002M/LMS7002M_LPF_tests.cpp
        chips/LMS7002M/LMS7002M_Dependencies_tests.cpp
        chips/LMS7002M/TxIAMPGain_tests.cpp
        embedded/gfir_tests.cpp)

if(UNIX)
    target_sources(
        ${TESTS_CONTAINER_TARGET}
        PRIVATE
            boards/LimeSDR_Micro_NCO_tests.cpp
            chips/LA9310/IQStreamer_delay_tests.cpp
            chips/LA9310/M4_loader_tests.cpp
            chips/LA9310/RxAGC_tests.cpp
            chips/LA9310/vspa_loader_tests.cpp)
endif()

add_subdirectory(embedded/lms7002m)

########################################################################
# Tests requiring actual hardware to run on
add_executable(
    gtest-runner-hardware
    TestRunnerHardware.cpp)
target_include_directories(gtest-runner-hardware PRIVATE ${PROJECT_SOURCE_DIR})
target_sources(
    gtest-runner-hardware
    PRIVATE
        streaming/streaming.cpp
        streaming/RFStream_tests.cpp
        boards/LMS7002M_SDRDevice_Fixture.cpp
        boards/LMS7002M_MIMOPhaseAlignment_tests.cpp)
# The tests use the alignment steps directly, they are not exported from the shared library. It only uses the public
# SDRDevice API, so the runner can have its own copy.
if(BUILD_SHARED_LIBS)
    target_sources(
        gtest-runner-hardware
        PRIVATE ${PROJECT_SOURCE_DIR}/src/boards/LMS7002M_MIMOPhaseAlignment.cpp)
endif()

if(NOT MSVC)
    set_source_files_properties(streaming/streaming.cpp PROPERTIES COMPILE_FLAGS -Wno-deprecated-declarations)
endif()

target_compile_definitions(gtest-runner-hardware PRIVATE GTEST_LINKED_AS_SHARED_LIBRARY=0)
target_link_libraries(gtest-runner-hardware PRIVATE limesuiteng taywee-args cli-shared)
# With shared libs GTest is already embedded in (and exported from) the limesuiteng library, linking a second
# copy duplicates its global state, which is then destroyed twice at exit (pthread_key_delete fails)
if(NOT BUILD_SHARED_LIBS)
    target_link_libraries(gtest-runner-hardware PUBLIC $<BUILD_INTERFACE:GTest::gtest> $<BUILD_INTERFACE:GTest::gmock>)
endif()
if(CMAKE_BINARY_DIR)
    set_target_properties(gtest-runner-hardware PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
endif()

### Registers tests to be runnable using CTest
# include(CTest)
# include(GoogleTest)
# gtest_discover_tests(${TESTS_CONTAINER_TARGET})

# cmake_dependent_option(ENABLE_CODE_COVERAGE "Use gcov/lcov to generate a code coverage report" ON "ENABLE_UNIT_TESTS" OFF)
# if(CMAKE_BUILD_TYPE STREQUAL "Debug"
#    AND ENABLE_CODE_COVERAGE
#    AND (NOT MSVC))
#     include(CodeCoverage)
#     setup_target_for_coverage_lcov(
#         NAME ${LIME_TEST_SUITE_NAME}_coverage EXECUTABLE ${LIME_TEST_SUITE_NAME} EXCLUDE "/usr/*" "build/*" "external/*" "tests/*")
#     target_link_libraries(${LIME_TEST_SUITE_NAME} PUBLIC gcov)
# endif()

########################################################################
# limepcie driver dma-buf heap and outbound region test on an LA9310 device, it only needs the device and the limepcie
# kernel module loaded
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(
        gtest-la9310-dmaheap
        comms/LA9310_DMAHeap_tests.cpp)
    target_include_directories(gtest-la9310-dmaheap PRIVATE ${PROJECT_SOURCE_DIR})
    target_link_libraries(gtest-la9310-dmaheap PRIVATE $<BUILD_INTERFACE:GTest::gtest> $<BUILD_INTERFACE:GTest::gtest_main>)
    if(CMAKE_BINARY_DIR)
        set_target_properties(gtest-la9310-dmaheap PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    endif()
endif()
