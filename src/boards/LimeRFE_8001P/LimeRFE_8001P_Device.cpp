#include "LimeRFE_8001P_Device.h"

#include "LimeRFE_8001P.h"
#include "DeviceTreeNode.h"
#include "comms/SPI/ISPI.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/RFStream.h"

using namespace std::literals::string_literals;

namespace lime {

namespace {
// SPI chip selects for SDRDevice::SPI()
constexpr uint32_t SPI_LMS8001_1 = 0;
constexpr uint32_t SPI_LMS8001_2 = 1;

OpStatus NoRF()
{
    return OpStatus::NotSupported;
}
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

OpStatus LimeRFE_8001P_Device::Configure(const SDRConfig& config, uint8_t moduleIndex)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::GetGPSLock(GPS::Status* status)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::EnableChannel(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool enable)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetClockFreq(uint8_t clk_id, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetClockFreq(uint8_t clk_id, double freq, uint8_t channel)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double frequency)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetNCOFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double& phaseOffset)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetNCOFrequency(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double frequency, double phaseOffset)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetNCOOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
int LimeRFE_8001P_Device::GetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return -1;
}
OpStatus LimeRFE_8001P_Device::SetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel, int16_t index, bool downconv)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint32_t* rf_samplerate)
{
    if (rf_samplerate)
        *rf_samplerate = 0;
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetSampleRate(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, double sampleRate, uint8_t oversample)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::GetGain(uint8_t moduleIndex, TRXDir direction, uint8_t channel, eGainTypes gain, double& value)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::SetGain(uint8_t moduleIndex, TRXDir direction, uint8_t channel, eGainTypes gain, double value)
{
    return NoRF();
}
double LimeRFE_8001P_Device::GetLowPassFilter(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetLowPassFilter(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double lpf)
{
    return NoRF();
}
uint8_t LimeRFE_8001P_Device::GetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t path)
{
    return NoRF();
}
ChannelConfig::Direction::TestSignal LimeRFE_8001P_Device::GetTestSignal(uint8_t moduleIndex, TRXDir direction, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_8001P_Device::SetTestSignal(uint8_t moduleIndex,
    TRXDir direction,
    uint8_t channel,
    ChannelConfig::Direction::TestSignal signalConfiguration,
    int16_t dc_i,
    int16_t dc_q)
{
    return NoRF();
}
bool LimeRFE_8001P_Device::GetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return false;
}
OpStatus LimeRFE_8001P_Device::SetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool isAutomatic)
{
    return NoRF();
}
complex64f_t LimeRFE_8001P_Device::GetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_8001P_Device::SetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& offset)
{
    return NoRF();
}
complex64f_t LimeRFE_8001P_Device::GetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_8001P_Device::SetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& balance)
{
    return NoRF();
}
bool LimeRFE_8001P_Device::GetCGENLocked(uint8_t moduleIndex)
{
    return false;
}
double LimeRFE_8001P_Device::GetTemperature(uint8_t moduleIndex)
{
    return 0;
}
bool LimeRFE_8001P_Device::GetSXLocked(uint8_t moduleIndex, TRXDir trx)
{
    return false;
}
unsigned int LimeRFE_8001P_Device::ReadRegister(uint8_t moduleIndex, unsigned int address, bool useFPGA)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::WriteRegister(uint8_t moduleIndex, unsigned int address, unsigned int value, bool useFPGA)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::LoadConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->LoadConfig(filename);
}
OpStatus LimeRFE_8001P_Device::SaveConfig(uint8_t moduleIndex, const std::string& filename)
{
    return mBoard->SaveConfig(filename);
}
uint16_t LimeRFE_8001P_Device::GetParameter(uint8_t moduleIndex, uint8_t channel, const std::string& parameterKey)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetParameter(uint8_t moduleIndex, uint8_t channel, const std::string& parameterKey, uint16_t value)
{
    return NoRF();
}
uint16_t LimeRFE_8001P_Device::GetParameter(uint8_t moduleIndex, uint8_t channel, uint16_t address, uint8_t msb, uint8_t lsb)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetParameter(
    uint8_t moduleIndex, uint8_t channel, uint16_t address, uint8_t msb, uint8_t lsb, uint16_t value)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::Calibrate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double bandwidth)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::ConfigureGFIR(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, ChannelConfig::Direction::GFIRFilter settings)
{
    return NoRF();
}
std::vector<double> LimeRFE_8001P_Device::GetGFIRCoefficients(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID)
{
    return {};
}
OpStatus LimeRFE_8001P_Device::SetGFIRCoefficients(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, std::vector<double> coefficients)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::SetGFIR(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, bool enabled)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::Synchronize(bool toChip)
{
    return OpStatus::Success;
}
void LimeRFE_8001P_Device::EnableCache(bool enable)
{
}
uint64_t LimeRFE_8001P_Device::GetHardwareTimestamp(uint8_t moduleIndex)
{
    return 0;
}
OpStatus LimeRFE_8001P_Device::SetHardwareTimestamp(uint8_t moduleIndex, const uint64_t now)
{
    return NoRF();
}
OpStatus LimeRFE_8001P_Device::StreamSetup(const StreamConfig& config, uint8_t moduleIndex)
{
    return NoRF();
}
void LimeRFE_8001P_Device::StreamStart(uint8_t moduleIndex)
{
}
void LimeRFE_8001P_Device::StreamStop(uint8_t moduleIndex)
{
}
void LimeRFE_8001P_Device::StreamDestroy(uint8_t moduleIndex)
{
}
void LimeRFE_8001P_Device::StreamStatus(uint8_t moduleIndex, StreamStats* rx, StreamStats* tx)
{
}
std::unique_ptr<lime::RFStream> LimeRFE_8001P_Device::StreamCreate(const StreamConfig& config, uint8_t moduleIndex)
{
    return nullptr;
}
void* LimeRFE_8001P_Device::GetInternalChip(uint32_t index)
{
    return nullptr;
}

} // namespace lime
