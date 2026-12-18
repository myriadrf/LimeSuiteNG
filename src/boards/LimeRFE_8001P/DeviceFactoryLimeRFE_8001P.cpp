#include "LimeRFE_8001P.h"
#include "LimeRFE_8001P_Device.h"
#include "boards/LimeRFE/LimeRFESerialFactory.h"

using namespace lime;
using namespace std::literals::string_literals;

static SDRDevice* OpenSerial(const std::string& path)
{
    auto board = LimeRFE_8001P::OpenSerial(path);
    if (!board)
        return nullptr;
    return new LimeRFE_8001P_Device(std::move(board));
}

void __loadLimeRFE_8001P(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // Connected directly over USB (RP2040 CDC serial port)
    static LimeRFESerialFactory factory(
        "LimeRFE_8001P"s, LimeRFESerialBoardDescriptor{ "LimeRFE-8001P"s, LimeRFE_Product::LimeRFE_8001P, OpenSerial });
}
