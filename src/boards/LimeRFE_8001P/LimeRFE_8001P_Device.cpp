#include "LimeRFE_8001P_Device.h"

#include "LimeRFE_8001P.h"
#include "DeviceTreeNode.h"
#include "comms/SPI/ISPI.h"
#include "limesuiteng/Logger.h"

using namespace std::literals::string_literals;

namespace lime {

namespace {
// SPI chip selects for SDRDevice::SPI()
constexpr uint32_t SPI_LMS8001_1 = 0;
constexpr uint32_t SPI_LMS8001_2 = 1;
} // namespace

LimeRFE_8001P_Device::LimeRFE_8001P_Device(std::unique_ptr<LimeRFE_8001P> board)
    : mBoard(std::move(board))
{
    mDescriptor.name = "LimeRFE-8001P"s;
    LimeRFE_8001P::BoardInfo info;
    if (mBoard->GetInfo(info) == OpStatus::Success)
    {
        mDescriptor.firmwareVersion = std::to_string(info.firmwareVersion);
        mDescriptor.hardwareVersion = std::to_string(info.hardwareVersion);
    }
    if (mBoard->HasSPIPeripherals())
        mDescriptor.spiSlaveIds = { { "LMS8001 #1"s, SPI_LMS8001_1 }, { "LMS8001 #2"s, SPI_LMS8001_2 } };

    mDescriptor.socTree = std::make_shared<DeviceTreeNode>(this, "SDRDevice"s, mDescriptor.name);
    mDescriptor.socTree->children.push_back(mBoard->CreateDeviceTreeNode());
}

LimeRFE_8001P_Device::~LimeRFE_8001P_Device() = default;

OpStatus LimeRFE_8001P_Device::Init()
{
    return mBoard->Reset();
}

OpStatus LimeRFE_8001P_Device::Reset()
{
    return mBoard->Reset();
}

OpStatus LimeRFE_8001P_Device::SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count)
{
    if (!mBoard->HasSPIPeripherals())
        return ReportError(OpStatus::NotSupported, "LimeRFE-8001P: SPI chips are not reachable"s);
    switch (chipSelect)
    {
    case SPI_LMS8001_1:
    case SPI_LMS8001_2:
        // The chip's own SPI bridge routes the board's SPI to the channel
        return mBoard->GetLMS8001_SPI(chipSelect)->Transact(MOSI, MISO, count);
    default:
        return ReportError(OpStatus::InvalidValue, "LimeRFE-8001P: invalid SPI chip select %u", chipSelect);
    }
}

OpStatus LimeRFE_8001P_Device::LoadConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->LoadConfig(filename);
}

OpStatus LimeRFE_8001P_Device::SaveConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->SaveConfig(filename);
}

} // namespace lime
