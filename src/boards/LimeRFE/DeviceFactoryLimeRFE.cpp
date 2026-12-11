#include "LimeRFE.h"
#include "LimeRFE_Device.h"
#include "LimeRFESerialFactory.h"

using namespace lime;
using namespace std::literals::string_literals;

static SDRDevice* OpenSerial(const std::string& path)
{
    // The FT232R's USB IDs are the converter's generic ones, so the board is identified when it's opened
    auto board = LimeRFE::OpenSerial(path);
    if (!board)
        return nullptr;
    return new LimeRFE_Device(std::move(board));
}

void __loadLimeRFE(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // The original LimeRFE, connected directly over USB (FT232R serial port)
    static LimeRFESerialFactory factory(
        "LimeRFE"s, LimeRFESerialBoardDescriptor{ "LimeRFE"s, LimeRFE_Product::LimeRFE, OpenSerial });
}
