#include "LimeRFE_SDRDevice.h"

#include "limesuiteng/RFStream.h"

namespace lime {

namespace {
OpStatus NoRF()
{
    return OpStatus::NotSupported;
}
} // namespace

OpStatus LimeRFE_SDRDevice::Init()
{
    return OpStatus::Success;
}
OpStatus LimeRFE_SDRDevice::Reset()
{
    return OpStatus::Success;
}
OpStatus LimeRFE_SDRDevice::SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::Configure(const SDRConfig& config, uint8_t moduleIndex)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::CustomParameterWrite(const std::vector<CustomParameterIO>& parameters)
{
    return OpStatus::NotSupported;
}
OpStatus LimeRFE_SDRDevice::CustomParameterRead(std::vector<CustomParameterIO>& parameters)
{
    return OpStatus::NotSupported;
}
OpStatus LimeRFE_SDRDevice::GetGPSLock(GPS::Status* status)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::EnableChannel(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool enable)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetClockFreq(uint8_t clk_id, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetClockFreq(uint8_t clk_id, double freq, uint8_t channel)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double frequency)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetNCOFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double& phaseOffset)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetNCOFrequency(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double frequency, double phaseOffset)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetNCOOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
int LimeRFE_SDRDevice::GetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return -1;
}
OpStatus LimeRFE_SDRDevice::SetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel, int16_t index, bool downconv)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint32_t* rf_samplerate)
{
    if (rf_samplerate)
        *rf_samplerate = 0;
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double sampleRate, uint8_t oversample)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::GetGain(uint8_t moduleIndex, TRXDir direction, uint8_t channel, eGainTypes gain, double& value)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::SetGain(uint8_t moduleIndex, TRXDir direction, uint8_t channel, eGainTypes gain, double value)
{
    return NoRF();
}
double LimeRFE_SDRDevice::GetLowPassFilter(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetLowPassFilter(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double lpf)
{
    return NoRF();
}
uint8_t LimeRFE_SDRDevice::GetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t path)
{
    return NoRF();
}
ChannelConfig::Direction::TestSignal LimeRFE_SDRDevice::GetTestSignal(uint8_t moduleIndex, TRXDir direction, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_SDRDevice::SetTestSignal(uint8_t moduleIndex,
    TRXDir direction,
    uint8_t channel,
    ChannelConfig::Direction::TestSignal signalConfiguration,
    int16_t dc_i,
    int16_t dc_q)
{
    return NoRF();
}
bool LimeRFE_SDRDevice::GetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return false;
}
OpStatus LimeRFE_SDRDevice::SetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool isAutomatic)
{
    return NoRF();
}
complex64f_t LimeRFE_SDRDevice::GetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_SDRDevice::SetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& offset)
{
    return NoRF();
}
complex64f_t LimeRFE_SDRDevice::GetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return {};
}
OpStatus LimeRFE_SDRDevice::SetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& balance)
{
    return NoRF();
}
bool LimeRFE_SDRDevice::GetCGENLocked(uint8_t moduleIndex)
{
    return false;
}
double LimeRFE_SDRDevice::GetTemperature(uint8_t moduleIndex)
{
    return 0;
}
bool LimeRFE_SDRDevice::GetSXLocked(uint8_t moduleIndex, TRXDir trx)
{
    return false;
}
unsigned int LimeRFE_SDRDevice::ReadRegister(uint8_t moduleIndex, unsigned int address, bool useFPGA)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::WriteRegister(uint8_t moduleIndex, unsigned int address, unsigned int value, bool useFPGA)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::LoadConfig(uint8_t moduleIndex, const std::string& filename)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::SaveConfig(uint8_t moduleIndex, const std::string& filename)
{
    return NoRF();
}
uint16_t LimeRFE_SDRDevice::GetParameter(uint8_t moduleIndex, uint8_t channel, const std::string& parameterKey)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetParameter(uint8_t moduleIndex, uint8_t channel, const std::string& parameterKey, uint16_t value)
{
    return NoRF();
}
uint16_t LimeRFE_SDRDevice::GetParameter(uint8_t moduleIndex, uint8_t channel, uint16_t address, uint8_t msb, uint8_t lsb)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetParameter(
    uint8_t moduleIndex, uint8_t channel, uint16_t address, uint8_t msb, uint8_t lsb, uint16_t value)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::Calibrate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double bandwidth)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::ConfigureGFIR(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, ChannelConfig::Direction::GFIRFilter settings)
{
    return NoRF();
}
std::vector<double> LimeRFE_SDRDevice::GetGFIRCoefficients(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID)
{
    return {};
}
OpStatus LimeRFE_SDRDevice::SetGFIRCoefficients(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, std::vector<double> coefficients)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::SetGFIR(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, bool enabled)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::Synchronize(bool toChip)
{
    return OpStatus::Success;
}
void LimeRFE_SDRDevice::EnableCache(bool enable)
{
}
uint64_t LimeRFE_SDRDevice::GetHardwareTimestamp(uint8_t moduleIndex)
{
    return 0;
}
OpStatus LimeRFE_SDRDevice::SetHardwareTimestamp(uint8_t moduleIndex, const uint64_t now)
{
    return NoRF();
}
OpStatus LimeRFE_SDRDevice::StreamSetup(const StreamConfig& config, uint8_t moduleIndex)
{
    return NoRF();
}
void LimeRFE_SDRDevice::StreamStart(uint8_t moduleIndex)
{
}
void LimeRFE_SDRDevice::StreamStop(uint8_t moduleIndex)
{
}
void LimeRFE_SDRDevice::StreamDestroy(uint8_t moduleIndex)
{
}
void LimeRFE_SDRDevice::StreamStatus(uint8_t moduleIndex, StreamStats* rx, StreamStats* tx)
{
}
std::unique_ptr<lime::RFStream> LimeRFE_SDRDevice::StreamCreate(const StreamConfig& config, uint8_t moduleIndex)
{
    return nullptr;
}
void* LimeRFE_SDRDevice::GetInternalChip(uint32_t index)
{
    return nullptr;
}

} // namespace lime
