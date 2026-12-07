#include "DeviceFactoryPCIe.h"

#include <fcntl.h>

#include "limesuiteng/DeviceHandle.h"
#include "CommonFunctions.h"
#include "limesuiteng/Logger.h"
#include "comms/PCIe/LimePCIe.h"
#include "protocols/LMSBoards.h"
#include "protocols/LMS64C/SPI.h"
#include "comms/PCIe/LimePCIe_ControlCommandsPipe.h"

#include "boards/LimeSDR_XTRX/LimeSDR_XTRX.h"
#include "boards/sSDR/sSDR.h"
#include "boards/LimeSDR_X3/LimeSDR_X3.h"
#include "boards/MMX8/MM_X8.h"

#include <algorithm>

using namespace lime;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

void __loadDeviceFactoryPCIe(void) //TODO fixme replace with LoadLibrary/dlopen
{
    static DeviceFactoryPCIe limePCIeSupport; // self register on initialization
}

DeviceFactoryPCIe::DeviceFactoryPCIe()
    : DeviceRegistryEntry("LimePCIe"s)
{
}

std::vector<DeviceHandle> DeviceFactoryPCIe::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    DeviceHandle handle;
    handle.media = "PCIe"s;

    if (!hint.media.empty() && hint.media != handle.media)
        return handles;

    // generate handles by probing devices
    for (const std::string& devicePath : LimePCIe::GetPCIeDeviceList(LimePCIe::Backend::LitePCIe))
    {
        handle.addr = devicePath;

        std::shared_ptr<LimePCIe> pcidev = std::make_shared<LimePCIe>();
        if (pcidev->Open(handle.addr, O_RDWR) != OpStatus::Success)
            continue;

        // use GET_INFO command to recognize the device
        auto controlPipe = std::make_shared<LimePCIe_ControlCommandsPipe>(pcidev);
        LMS64CProtocol::FirmwareInfo fw{};
        int subDeviceIndex = 0;
        LMS64CProtocol::GetFirmwareInfo(*controlPipe, fw, subDeviceIndex);

        handle.name = GetDeviceName(static_cast<eLMS_DEV>(fw.deviceId));
        handle.serial = intToHex(fw.boardSerialNumber);

        // Add handle conditionally, filter by serial number
        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
    }
    return handles;
}

SDRDevice* DeviceFactoryPCIe::make(const DeviceHandle& handle)
{
    // Data transmission layer
    // Control and sample data share the device node's file descriptor, the boards read the number of DMA channels themselves
    std::shared_ptr<LimePCIe> controlPort = std::make_shared<LimePCIe>();

    OpStatus connectionStatus = controlPort->Open(handle.addr, O_RDWR);
    if (connectionStatus != OpStatus::Success)
    {
        lime::ReportError(connectionStatus, "Unable to connect to device using handle (%s)", handle.Serialize().c_str());
        return nullptr;
    }

    LMS64CProtocol::FirmwareInfo fw{};
    auto controlPipe = std::make_shared<LimePCIe_ControlCommandsPipe>(controlPort);
    LMS64CProtocol::GetFirmwareInfo(*controlPipe, fw, 0);

    switch (fw.deviceId)
    {
    case LMS_DEV_LIMESDR_XTRX: {
        auto route_lms7002m = std::make_shared<LMS64C_SPI>(
            controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
        auto route_fpga =
            std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);
        return new LimeSDR_XTRX(route_lms7002m, route_fpga, controlPort, controlPipe);
    }
    case LMS_DEV_EXTERNAL_SSDR: {
        auto route_lms7002m = std::make_shared<LMS64C_SPI>(
            controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
        auto route_fpga =
            std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);
        return new sSDR(route_lms7002m, route_fpga, controlPort, controlPipe);
    }
    case LMS_DEV_LIMESDR_X3:
        return new LimeSDR_X3(controlPipe, controlPort);
    case LMS_DEV_LIMESDR_MMX8: {
        return new LimeSDR_MMX8(controlPipe, controlPort);
    }
    default:
        lime::ReportError(OpStatus::InvalidValue, "Unrecognized device ID (%i)", fw.deviceId);
        return nullptr;
    }
}
