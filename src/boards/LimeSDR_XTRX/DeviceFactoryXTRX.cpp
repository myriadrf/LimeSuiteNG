#include "boards/LimeSDR_XTRX/LimeSDR_XTRX.h"

#include "boards/PCIeBoardFactory.h"
#include "comms/PCIe/LimePCIe.h"
#include "comms/PCIe/LimePCIe_ControlCommandsPipe.h"
#include "protocols/LMS64C/SPI.h"

using namespace lime;

static SDRDevice* Make(const DeviceHandle& handle)
{
    auto port = OpenPCIeDevice<LimePCIe>(handle);
    if (!port)
        return nullptr;
    auto controlPipe = std::make_shared<LimePCIe_ControlCommandsPipe>(port);
    auto route_lms7002m =
        std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
    auto route_fpga =
        std::make_shared<LMS64C_SPI>(controlPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);
    return new LimeSDR_XTRX(route_lms7002m, route_fpga, port, controlPipe);
}

void __loadLimeSDR_XTRX(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // Recognized by its own PCI ID, generic FPGA IDs are left to the LitePCIe probing factory
    static PCIeBoardFactory factory("LimeSDR-XTRX",
        PCIeBoardDescriptor{ std::string{ GetDeviceName(LMS_DEV_LIMESDR_XTRX) },
            LimePCIe::Backend::LitePCIe,
            LMS_DEV_LIMESDR_XTRX,
            { { 0x2058, 0x001B } },
            Make });
}
