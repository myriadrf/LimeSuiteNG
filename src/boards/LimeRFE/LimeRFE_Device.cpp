#include "LimeRFE_Device.h"

#include "LimeRFE.h"
#include "DeviceTreeNode.h"

using namespace std::literals::string_literals;

namespace lime {

LimeRFE_Device::LimeRFE_Device(std::unique_ptr<LimeRFE> board)
    : mBoard(std::move(board))
{
    mDescriptor.name = "LimeRFE"s;
    LimeRFE::BoardInfo info;
    if (mBoard->GetInfo(info) == OpStatus::Success)
    {
        mDescriptor.firmwareVersion = std::to_string(info.firmwareVersion);
        mDescriptor.hardwareVersion = std::to_string(info.hardwareVersion);
    }
    mDescriptor.socTree = std::make_shared<DeviceTreeNode>(this, "SDRDevice"s, mDescriptor.name);
    mDescriptor.socTree->children.push_back(mBoard->CreateDeviceTreeNode());
}

LimeRFE_Device::~LimeRFE_Device() = default;

OpStatus LimeRFE_Device::Init()
{
    return mBoard->Reset();
}

OpStatus LimeRFE_Device::Reset()
{
    return mBoard->Reset();
}

double LimeRFE_Device::GetTemperature(uint8_t moduleIndex)
{
    double temperature = 0;
    mBoard->ReadTemperature(temperature);
    return temperature;
}

OpStatus LimeRFE_Device::LoadConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->LoadConfig(filename);
}

OpStatus LimeRFE_Device::SaveConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->SaveConfig(filename);
}

} // namespace lime
