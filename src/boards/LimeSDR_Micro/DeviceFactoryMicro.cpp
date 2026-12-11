#include "boards/LimeSDR_Micro/LimeSDR_Micro.h"

#include "boards/PCIeBoardFactory.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "comms/PCIe/LA9310_ControlCommandsPipe.h"
#include "protocols/LMS64C/SPI.h"

using namespace lime;
using namespace std::literals::string_literals;

static SDRDevice* Make(const DeviceHandle& handle)
{
    auto port = OpenPCIeDevice<LA9310_PCIe>(handle);
    if (!port)
        return nullptr;

    auto controlPipe = std::make_shared<LA9310_ControlCommandsPipe>(port);
    auto route_lms7002m =
        std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);

    // The samples are streamed by LA9310_TRX through the same port
    return new LimeSDR_Micro(route_lms7002m, controlPipe, port, 30.72e6);
}

void __loadLimeSDR_Micro(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // Recognized by its own PCI ID. A LA9310 with NXP's PCI IDs is left to the LA9310 probing factory.
    // If the M4 firmware is not loaded yet, the serial number stays unknown until the device is made.
    static PCIeBoardFactory factory("LimeSDR-Micro"s,
        PCIeBoardDescriptor{ "LimeSDR-Micro"s, LimePCIe::Backend::LA9310, LMS_DEV_LIMESDR_MICRO, { { 0x2058, 0x001D } }, Make });
}
