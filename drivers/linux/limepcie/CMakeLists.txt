if(NOT DEFINED CMAKE_MINIMUM_REQUIRED_VERSION)
    cmake_minimum_required(VERSION 3.15)
endif()

include(FeatureSummary)
include(CMakeDependentOption)

# Read driver version from VERSION file
file(READ "${CMAKE_CURRENT_LIST_DIR}/VERSION" LIMEPCIE_VERSION_RAW)
string(STRIP "${LIMEPCIE_VERSION_RAW}" LIMEPCIE_VERSION)

project(
    limepcie
    VERSION ${LIMEPCIE_VERSION}
    DESCRIPTION "Linux kernel module for LimeSDR PCIe based devices"
    LANGUAGES C)
set(CMAKE_MODULE_PATH
    ${CMAKE_MODULE_PATH}
    "${CMAKE_CURRENT_LIST_DIR}/cmake"
    "${CMAKE_CURRENT_LIST_DIR}/../cmake")
checkdebianchangelogversion(${PROJECT_NAME}-dkms)
include(add_kernel_module)

# no-op when the drivers/linux level already resolved it, does the work when
# this directory is configured standalone
include(ResolveKernelRelease)
resolve_kernel_release()

find_package(LinuxKernelHeaders REQUIRED)

# Get Git changeset
include(GetGitRevisionDescription)
get_git_head_revision(GITREFSPEC GITHASH)
if(GITHASH)
    string(SUBSTRING "${GITHASH}" 0 8 GITHASH)
else(GITHASH)
    set(GITHASH "")
endif(GITHASH)

set(OBJECTS_DIR ${PROJECT_NAME}-${PROJECT_VERSION})
configure_file(version.h.in ${CMAKE_CURRENT_BINARY_DIR}/${OBJECTS_DIR}/version.h @ONLY)
configure_file(dkms.conf.in ${CMAKE_CURRENT_BINARY_DIR}/${OBJECTS_DIR}/dkms.conf @ONLY)

find_program(DKMS_EXECUTABLE NAMES dkms)
mark_as_advanced(DKMS_EXECUTABLE)

# sources must include header files with relative path, so they would be copied into system
set(LIMEPCIE_SOURCES
    limepcie.h
    core/limepcie_device.h
    core/limepcie_core.c
    core/limepcie_claim.h
    core/limepcie_claim.c
    core/limepcie_contig_heap.h
    core/limepcie_contig_heap.c
    core/limepcie_cdev.c
    core/limepcie_dma.h
    core/limepcie_dma.c
    core/limepcie_events.h
    core/limepcie_events.c
    core/limepcie_heap.h
    core/limepcie_heap.c
    core/limepcie_resource.h
    core/limepcie_resource.c
    core/limepcie_uart.h
    core/limepcie_uart.c
    # LitePCIe backend
    litepcie/litepcie.h
    litepcie/litepcie_ioctl.h
    litepcie/litepcie.c
    litepcie/limeuart.h
    litepcie/limeuart.c
    litepcie/boards.h
    litepcie/bsp/config.h
    litepcie/bsp/csr.h
    litepcie/bsp/soc.h
    # LA9310 backend
    la9310/la9310_base.h
    la9310/la9310_base.c
    la9310/la9310_events.h
    la9310/la9310_events.c
    la9310/la9310_ioctl.h
    la9310/la9310_ioctl.c
    la9310/la9310_pci.h
    la9310/la9310_pci.c
    la9310/la9310_uart.h
    la9310/la9310_uart.c
    la9310/bsp/la9310_pci_def.h
    la9310/bsp/la9310_host_if.h)

add_kernel_module(
    NAME
    limepcie
    VERSION
    ${PROJECT_VERSION}
    GITHASH
    ${GITHASH}
    SOURCES
    ${LIMEPCIE_SOURCES}
    CONFIGURED_FILES
    ${CMAKE_CURRENT_BINARY_DIR}/${OBJECTS_DIR}/version.h
    ${CMAKE_CURRENT_BINARY_DIR}/${OBJECTS_DIR}/dkms.conf)

option(LIMEPCIE_INSTALL "Install Linux LimePCIe kernel module" ON)
add_feature_info("LIMEPCIE_INSTALL" LIMEPCIE_INSTALL "Install limepcie kernel module to system")
if(NOT LIMEPCIE_INSTALL)
    return()
endif()

cmake_dependent_option(LIMEPCIE_DKMS "Use DKMS when installing the kernel module" ON "DKMS_EXECUTABLE;LIMEPCIE_INSTALL" OFF)
add_feature_info("LIMEPCIE_DKMS" LIMEPCIE_DKMS "Use DKMS system to build/install limepcie module")

option(LIMEPCIE_RELOAD_ON_INSTALL "After install reload kernel driver modules" ON)
add_feature_info("LIMEPCIE_RELOAD_ON_INSTALL" LIMEPCIE_RELOAD_ON_INSTALL "Reload limepcie kernel module after install")
# limepcie replaces the la9310_limesdr module (LimeSDR-Micro), which would otherwise keep the device bound
install_remove_kernel_modules(NAMES la9310_limesdr)
install_kernel_module(NAME limepcie DKMS ${LIMEPCIE_DKMS} RELOAD_MODULE ${LIMEPCIE_RELOAD_ON_INSTALL})
