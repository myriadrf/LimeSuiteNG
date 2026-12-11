#include "boards/PCIeBoardFactory.h"

using namespace lime;
using namespace std::literals::string_literals;

// The boards register themselves with their own PCI IDs (see PCIeBoardFactory). The factories here take the
// devices that have a generic PCI ID and ask them which board they are.

void __loadDeviceFactoryLitePCIe(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // FPGA vendor IDs (Xilinx, Altera), any of the LitePCIe boards can use them
    static PCIeProbingFactory factory("LitePCIe"s, LimePCIe::Backend::LitePCIe);
}

void __loadDeviceFactoryLA9310(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // NXP's LA9310 IDs. The M4 firmware, which answers GET_INFO, is only loaded when the board is made,
    // so a device that does not answer is assumed to be the LimeSDR-Micro, the only LA9310 board.
    static PCIeProbingFactory factory("LA9310"s, LimePCIe::Backend::LA9310, LMS_DEV_LIMESDR_MICRO);
}
