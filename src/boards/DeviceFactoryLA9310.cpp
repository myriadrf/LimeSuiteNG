#include "DeviceFactoryLA9310.h"

#include <fcntl.h>

#include "limesuiteng/DeviceHandle.h"
#include "CommonFunctions.h"
#include "limesuiteng/Logger.h"
#include "comms/PCIe/LimePCIe.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "protocols/LMSBoards.h"
#include "protocols/LMS64C/SPI.h"
#include "comms/PCIe/LA9310_ControlCommandsPipe.h"

#include "boards/LimeSDR_Micro/LimeSDR_Micro.h"
#include "chips/LA9310/LA9310.h"

#include <algorithm>

using namespace lime;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

void __loadDeviceFactoryLA9310(void) //TODO fixme replace with LoadLibrary/dlopen
{
    static DeviceFactoryLA9310 limeLA9310Support; // self register on initialization
}

DeviceFactoryLA9310::DeviceFactoryLA9310()
    : DeviceRegistryEntry("LimeLA9310"s)
{
}

std::vector<DeviceHandle> DeviceFactoryLA9310::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    DeviceHandle handle;
    handle.media = "PCIe"s;

    if (!hint.media.empty() && hint.media != handle.media)
        return handles;

    // generate handles by probing devices
    for (const std::string& devicePath : LimePCIe::GetPCIeDeviceList(LimePCIe::Backend::LA9310))
    {
        handle.addr = devicePath;

        std::shared_ptr<LA9310_PCIe> pcidev = std::make_shared<LA9310_PCIe>();
        if (pcidev->Open(handle.addr, O_RDWR) != OpStatus::Success)
            continue;

        handle.name = "LimeSDR-Micro"s;
        handle.serial.clear();
        // GET_INFO is served by the M4 firmware, which reports the lowest 64 bits of the OEM UUID.
        // If the M4 is not programmed yet, the serial stays unknown until the device is opened.
        if (LA9310(pcidev).IsM4CoreProgrammed())
        {
            LA9310_ControlCommandsPipe controlPipe(pcidev);
            LMS64CProtocol::FirmwareInfo fw{};
            if (LMS64CProtocol::GetFirmwareInfo(controlPipe, fw, 0) == OpStatus::Success)
                handle.serial = intToHex(fw.boardSerialNumber);
        }

        // Add handle conditionally, filter by serial number
        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
    }
    return handles;
}

SDRDevice* DeviceFactoryLA9310::make(const DeviceHandle& handle)
{
    // Data transmission layer
    std::shared_ptr<LA9310_PCIe> controlPort = std::make_shared<LA9310_PCIe>();

    OpStatus connectionStatus = controlPort->Open(handle.addr, O_RDWR);
    if (connectionStatus != OpStatus::Success)
    {
        lime::ReportError(connectionStatus, "Unable to connect to device using handle (%s)", handle.Serialize().c_str());
        return nullptr;
    }

    auto controlPipe = std::make_shared<LA9310_ControlCommandsPipe>(controlPort);

    auto route_lms7002m =
        std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);

    // auto route_i2c = std::make_shared<LMS64C_SPI>(
    //         controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);

    // The samples are streamed by LA9310_TRX through the same port
    return new LimeSDR_Micro(route_lms7002m, controlPipe, controlPort, 30.72e6);
}
