cmake_minimum_required(VERSION 3.16)

project(SDRProject
    VERSION 0.1.0
    DESCRIPTION "Software Defined Radio Project"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(UHD_USE_STATIC_LIBS "Link against static UHD libraries" OFF)
option(BUILD_APPS "Build SDR applications" ON)
option(BUILD_TESTS "Build tests" ON)


if(CMAKE_SYSTEM_NAME STREQUAL "FreeBSD"
   AND CMAKE_CXX_COMPILER_ID STREQUAL "Clang")

    add_compile_options(-stdlib=libc++)
    add_link_options(-stdlib=libc++)

endif()

find_package(UHD 4.9.0 REQUIRED)
find_package(JPEG QUIET)

if(NOT JPEG_FOUND)
    message(FATAL_ERROR
        "JPEG development library not found!\n"
        "Ubuntu/Debian: sudo apt install libjpeg-dev\n"
        "Fedora: sudo dnf install libjpeg-turbo-devel"
    )
endif()

include(UHDMinDepVersions)

set(UHD_BOOST_REQUIRED_COMPONENTS
    program_options
)

include(UHDBoost)

find_package(Threads REQUIRED)

message(STATUS "UHD version: ${UHD_VERSION}")
message(STATUS "UHD libraries: ${UHD_LIBRARIES}")

add_library(project_warnings INTERFACE)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(project_warnings INTERFACE
        -Wall
        -Wextra
        -Wpedantic
    )
endif()

set(PROJECT_INCLUDE_DIR
    ${PROJECT_SOURCE_DIR}/include
)

# MAC layer
add_library(mac STATIC
    src/mac/packet.cpp
    src/mac/validation.cpp
)

target_include_directories(mac
    PUBLIC
        ${PROJECT_INCLUDE_DIR}
)

target_link_libraries(mac
    PRIVATE
        project_warnings
)

# PHY layer
add_library(phy STATIC
    src/phy/fec.cpp
    src/phy/modulator.cpp
    src/phy/synchronizer.cpp
    src/phy/filter.cpp
    src/phy/calibrate.cpp
)

target_include_directories(phy
    PUBLIC
        ${PROJECT_INCLUDE_DIR}
)

target_link_libraries(phy
    PRIVATE
        project_warnings
)

# Radio layer
add_library(radio STATIC
    src/radio/transmitter.cpp
    src/radio/receiver.cpp
)

target_include_directories(radio
    PUBLIC
        ${PROJECT_INCLUDE_DIR}
        ${UHD_INCLUDE_DIRS}
)

target_link_libraries(radio
    PUBLIC
        ${UHD_LIBRARIES}
        ${UHD_STATIC_LIB_LINK_FLAG}
        ${UHD_STATIC_LIB_DEPS}
        Boost::program_options
        Threads::Threads

    PRIVATE
        project_warnings
)

# Pipeline layer
add_library(pipeline STATIC
    src/pipeline/tx_pipeline.cpp
    src/pipeline/rx_pipeline.cpp
)

target_include_directories(pipeline
    PUBLIC
        ${PROJECT_INCLUDE_DIR}
)

target_link_libraries(pipeline
    PUBLIC
        mac
        phy
        JPEG::JPEG

    PRIVATE
        project_warnings
)

if(BUILD_APPS)
    add_executable(transmitter
        apps/transmitter_main.cpp
    )

    target_link_libraries(transmitter
        PRIVATE
            radio
            pipeline
            project_warnings
    )

    add_executable(receiver
        apps/receiver_main.cpp
    )

    target_link_libraries(receiver
        PRIVATE
            radio
            pipeline
            project_warnings
    )

    add_executable(txrx
        apps/txrx_main.cpp
    )

    target_link_libraries(txrx
        PRIVATE
            radio
            pipeline
            project_warnings
    )

    add_executable(rrc_coeffs
        tools/generate_rrc_coeffs.cpp
    )

    target_link_libraries(rrc_coeffs
        PRIVATE
            phy
            ${UHD_LIBRARIES}
            ${UHD_STATIC_LIB_LINK_FLAG}
            ${UHD_STATIC_LIB_DEPS}
            project_warnings
    )

    target_include_directories(rrc_coeffs
        PRIVATE
            ${UHD_INCLUDE_DIRS}
    )

    add_executable(rrc_response_sweep
        tools/rrc_response_sweep.cpp
    )

    target_link_libraries(rrc_response_sweep
        PRIVATE
            phy
            ${UHD_LIBRARIES}
            ${UHD_STATIC_LIB_LINK_FLAG}
            ${UHD_STATIC_LIB_DEPS}
            project_warnings
    )

    target_include_directories(rrc_response_sweep
        PRIVATE
            ${UHD_INCLUDE_DIRS}
    )

endif()

if(BUILD_TESTS)

    enable_testing()

    add_executable(tone_test
        tests/tone/mimo_tone_test.cpp
    )

    target_link_libraries(tone_test
        PRIVATE
            radio
            pipeline
            project_warnings
    )

    add_test(
        NAME tone_test
        COMMAND tone_test
    )

    add_executable(siso_tone_test
        tests/mixed/siso_tone_test.cpp
    )

    target_link_libraries(siso_tone_test
        PRIVATE
            radio
            phy
            project_warnings
    )

    add_executable(tx_usb_smoke_test
        tests/mixed/tx_usb_smoke_test.cpp
    )

    target_link_libraries(tx_usb_smoke_test
        PRIVATE
            radio
            project_warnings
    )

    set(SISO_TONE_FPGA_IMAGE "" CACHE FILEPATH
        "Optional FPGA image to load for the siso_tone CTest")
    set(SISO_TONE_TEST_ARGS --rrc-sweep-tx-rx --response-csv rrc_tx.csv)
    if(SISO_TONE_FPGA_IMAGE)
        list(APPEND SISO_TONE_TEST_ARGS --fpga "${SISO_TONE_FPGA_IMAGE}")
    endif()

    add_test(
        NAME siso_tone
        COMMAND siso_tone_test ${SISO_TONE_TEST_ARGS}
    )

    add_executable(mimo_tone_response_test
        tests/mixed/mimo_tone_response_test.cpp
    )

    target_link_libraries(mimo_tone_response_test
        PRIVATE
            radio
            phy
            project_warnings
    )

    set(MIMO_TONE_FPGA_IMAGE "" CACHE FILEPATH
        "Optional FPGA image to load for the mimo_tone_response CTest")
    set(MIMO_TONE_TEST_ARGS --rrc-sweep-tx-rx --response-csv mimo_rrc_response.csv)
    if(MIMO_TONE_FPGA_IMAGE)
        list(APPEND MIMO_TONE_TEST_ARGS --fpga "${MIMO_TONE_FPGA_IMAGE}")
    endif()

    add_test(
        NAME mimo_tone_response
        COMMAND mimo_tone_response_test ${MIMO_TONE_TEST_ARGS}
    )

    add_executable(tx_rx_rrc_test
        tests/mixed/tx_rx_rrc_test.cpp
    )

    target_link_libraries(tx_rx_rrc_test
        PRIVATE
            pipeline
            radio
            project_warnings
    )

    add_executable(rx_pipeline_filter_test
        tests/mixed/rx_pipeline_filter_test.cpp
    )

    target_link_libraries(rx_pipeline_filter_test
        PRIVATE
            pipeline
            radio
            project_warnings
    )

    add_test(
        NAME rx_pipeline_filter_test
        COMMAND rx_pipeline_filter_test
    )

    add_executable(fec_test
        tests/mixed/fec_test.cpp
    )

    target_link_libraries(fec_test
        PRIVATE
            phy
            project_warnings
    )

    add_test(
        NAME fec_test
        COMMAND fec_test
    )

    add_executable(modulator_soft_test
        tests/mixed/modulator_soft_test.cpp
    )

    target_link_libraries(modulator_soft_test
        PRIVATE
            phy
            project_warnings
    )

    add_test(
        NAME modulator_soft_test
        COMMAND modulator_soft_test
    )

    add_executable(siso
        tests/mixed/siso.cpp
    )

    target_link_libraries(siso
        PRIVATE
            radio
            pipeline
            project_warnings
    )

    add_executable(multi_functional_testing
        tests/mixed/multi_functional_testing.cpp
    )

    target_link_libraries(multi_functional_testing
        PRIVATE 
            phy
            radio
            pipeline
            project_warnings
    )

    add_executable(sync_cfo_test
        tests/mixed/sync_cfo_test.cpp
    )

    target_link_libraries(sync_cfo_test
        PRIVATE
            phy
            mac
            pipeline
            radio
            project_warnings

    )

    add_executable(calibration_channel_test
        tests/mixed/calibration_channel_test.cpp
    )



endif()
