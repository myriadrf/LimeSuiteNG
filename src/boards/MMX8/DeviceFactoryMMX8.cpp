#include "boards/MMX8/MM_X8.h"

#include "boards/PCIeBoardFactory.h"
#include "comms/PCIe/LimePCIe.h"
#include "comms/PCIe/LimePCIe_ControlCommandsPipe.h"

using namespace lime;

static SDRDevice* Make(const DeviceHandle& handle)
{
    auto port = OpenPCIeDevice<LimePCIe>(handle);
    if (!port)
        return nullptr;
    auto controlPipe = std::make_shared<LimePCIe_ControlCommandsPipe>(port);
    return new LimeSDR_MMX8(controlPipe, port);
}

void __loadLimeSDR_MMX8(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // Recognized by its own PCI ID, generic FPGA IDs are left to the LitePCIe probing factory
    static PCIeBoardFactory factory("LimeSDR-MMX8",
        PCIeBoardDescriptor{ std::string{ GetDeviceName(LMS_DEV_LIMESDR_MMX8) },
            LimePCIe::Backend::LitePCIe,
            LMS_DEV_LIMESDR_MMX8,
            { { 0x2058, 0x001C } },
            Make });
}
