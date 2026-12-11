configure_file(BoardSupportLoader.in.cpp ${CMAKE_CURRENT_BINARY_DIR}/BoardSupportLoader.cpp)
target_sources(
    limesuiteng
    PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/BoardSupportLoader.cpp)

target_sources(
    limesuiteng
    PRIVATE
        DeviceRegistry.cpp
        DeviceHandle.cpp
        LMS7002M_SDRDevice.cpp
        LMS7002M_MIMOPhaseAlignment.cpp
        GPIO.cpp
        OEMData.cpp
        CustomParameterTrimDAC.cpp)

add_subdirectory(LimeRFE)
add_subdirectory(LimeRFE_8001P)

if(LIMESUITENG_PCIE)
    target_sources(
        limesuiteng
        PRIVATE
            PCIeBoardFactory.cpp
            DeviceFactoryPCIe.cpp)
    add_subdirectory(LimeSDR_X3)
    add_subdirectory(LimeSDR_XTRX)
    add_subdirectory(MMX8)
    add_subdirectory(LimeSDR_Micro)
    add_subdirectory(sSDR)
endif()

if(LIMESUITENG_USB_FX3 OR LIMESUITENG_USB_FTDI)
    target_sources(
        limesuiteng
        PRIVATE USBDeviceFactory.cpp)
endif()

if(LIMESUITENG_USB_FX3)
    add_subdirectory(LimeSDR)
endif()

if(LIMESUITENG_USB_FTDI)
    add_subdirectory(LimeSDR_Mini)
    target_sources(
        limesuiteng
        PRIVATE DeviceFactoryFTDI.cpp)
endif()
