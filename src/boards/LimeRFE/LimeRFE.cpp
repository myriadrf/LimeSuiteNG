#include "LimeRFE.h"

#include "LimeRFE_Identify.h"
#include "DeviceTreeNode.h"
#include "INI.h"
#include "limesuiteng/Logger.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>

using namespace std::literals::string_view_literals;

namespace lime {

namespace {

// MCU commands (LimeRFE firmware cmd.h)
constexpr uint8_t CMD_MODE = 0xD1;
constexpr uint8_t CMD_CONFIG = 0xD2;
constexpr uint8_t CMD_READ_ADC1 = 0xA1;
constexpr uint8_t CMD_READ_ADC2 = 0xA2;
constexpr uint8_t CMD_READ_TEMP = 0xA3;
constexpr uint8_t CMD_CONFGPIO = 0xB1;
constexpr uint8_t CMD_SETGPIO = 0xB2;
constexpr uint8_t CMD_GETGPIO = 0xB3;
constexpr uint8_t CMD_FAN = 0xC1;
constexpr uint8_t CMD_GET_INFO = 0xE1;
constexpr uint8_t CMD_RESET = 0xE2;
constexpr uint8_t CMD_GET_CONFIG = 0xE3;

constexpr std::string_view INI_BOARD_SECTION = "LimeRFE_Board_Settings"sv;
constexpr std::string_view INI_GUI_SECTION = "LimeRFE_GUI_Settings"sv;

constexpr std::array<LimeRFE::ChannelInfo, 16> channels{ {
    { LimeRFE::Channel::WB_1000, "Wideband 1 - 1000 MHz"sv, 1e6, 1000e6 },
    { LimeRFE::Channel::WB_4000, "Wideband 1000 - 4000 MHz"sv, 1000e6, 4000e6 },
    { LimeRFE::Channel::HAM_0030, "HAM 30 MHz"sv, 0, 30e6 },
    { LimeRFE::Channel::HAM_0070, "HAM 50 - 70 MHz"sv, 50e6, 70e6 },
    { LimeRFE::Channel::HAM_0145, "HAM 144 - 146 MHz"sv, 140e6, 150e6 },
    { LimeRFE::Channel::HAM_0220, "HAM 220 - 225 MHz"sv, 220e6, 225e6 },
    { LimeRFE::Channel::HAM_0435, "HAM 430 - 440 MHz"sv, 400e6, 450e6 },
    { LimeRFE::Channel::HAM_0920, "HAM 902 - 928 MHz"sv, 902e6, 928e6 },
    { LimeRFE::Channel::HAM_1280, "HAM 1240 - 1325 MHz"sv, 1220e6, 1420e6 },
    { LimeRFE::Channel::HAM_2400, "HAM 2300 - 2450 MHz"sv, 2300e6, 2500e6 },
    { LimeRFE::Channel::HAM_3500, "HAM 3300 - 3500 MHz"sv, 3300e6, 3700e6 },
    // Cellular: from the lowest uplink to the highest downlink frequency
    { LimeRFE::Channel::CELL_BAND01, "Cellular Band 1"sv, 1920e6, 2170e6 },
    { LimeRFE::Channel::CELL_BAND02, "Cellular Band 2"sv, 1850e6, 1990e6 },
    { LimeRFE::Channel::CELL_BAND03, "Cellular Band 3"sv, 1710e6, 1880e6 },
    { LimeRFE::Channel::CELL_BAND07, "Cellular Band 7"sv, 2500e6, 2690e6 },
    { LimeRFE::Channel::CELL_BAND38, "Cellular Band 38"sv, 2570e6, 2620e6 },
} };

// Power meter (ADL5513 detectors), as the legacy LimeSuite GUI computed it
constexpr double DETECTOR_SLOPE_V_PER_DB = 21e-3;
constexpr double DETECTOR_GAIN = 2;
constexpr double EXTERNAL_INTERCEPT_DBM = -87; // ADL5513 at 100 MHz
constexpr double EXTERNAL_CORRECTION_DB = 21;
constexpr double CELLULAR_INTERCEPT_DBM = -89; // ADL5513 at 2140 MHz
constexpr double CELLULAR_CORRECTION_DB = 25;

bool IsValidGPIOPin(uint8_t pin)
{
    return pin == 0 || pin == 1 || pin == 4 || pin == 5;
}

} // namespace

/*******************************************************************************
 * Channels
 ******************************************************************************/

const std::array<LimeRFE::ChannelInfo, 16>& LimeRFE::GetChannels()
{
    return channels;
}

const LimeRFE::ChannelInfo* LimeRFE::FindChannel(Channel id)
{
    auto it = std::find_if(channels.begin(), channels.end(), [id](const ChannelInfo& c) { return c.id == id; });
    return it != channels.end() ? &*it : nullptr;
}

bool LimeRFE::IsCellular(Channel id)
{
    return id >= Channel::CELL_BAND01 && id <= Channel::CELL_BAND38;
}

LimeRFE::ChannelGroup LimeRFE::GetChannelGroup(Channel id)
{
    if (IsCellular(id))
        return ChannelGroup::Cellular;
    if (id == Channel::WB_1000 || id == Channel::WB_4000)
        return ChannelGroup::Wideband;
    return ChannelGroup::HAM;
}

static bool IsLowRXChannel(LimeRFE::Channel id)
{
    using C = LimeRFE::Channel;
    return id == C::WB_1000 || id == C::HAM_0030 || id == C::HAM_0070 || id == C::HAM_0145 || id == C::HAM_0220 ||
           id == C::HAM_0435;
}

std::vector<LimeRFE::Port> LimeRFE::GetPorts(Channel id, bool tx)
{
    if (tx)
    {
        if (IsCellular(id))
            return { Port::TXRX };
        if (id == Channel::HAM_0030 || id == Channel::HAM_0070)
            return { Port::TXRX_30MHz };
        return { Port::TXRX, Port::TX };
    }
    if (IsLowRXChannel(id))
        return { Port::TXRX, Port::TXRX_30MHz };
    return { Port::TXRX };
}

bool LimeRFE::HasNotch(Channel id)
{
    return IsLowRXChannel(id);
}

LimeRFE::Channel LimeRFE::ChannelForFrequency(double frequency_Hz, bool tx, Port port)
{
    // The HAM channels first, then the wideband ones
    Channel band = Channel::WB_4000;
    for (Channel id : { Channel::HAM_0030,
             Channel::HAM_0070,
             Channel::HAM_0145,
             Channel::HAM_0220,
             Channel::HAM_0435,
             Channel::HAM_0920,
             Channel::HAM_1280,
             Channel::HAM_2400,
             Channel::HAM_3500,
             Channel::WB_1000,
             Channel::WB_4000 })
    {
        const ChannelInfo* c = FindChannel(id);
        if (frequency_Hz >= c->minFrequency_Hz && frequency_Hz <= c->maxFrequency_Hz)
        {
            band = id;
            break;
        }
    }

    if (tx)
    {
        // J5 only carries the HF and 70 MHz TX, J3/J4 don't carry them
        if (port == Port::TXRX_30MHz)
            return band == Channel::HAM_0070 ? Channel::HAM_0070 : Channel::HAM_0030;
        if (band == Channel::HAM_0030 || band == Channel::HAM_0070)
            return Channel::WB_1000;
        return band;
    }
    // J5 only carries the HAM channels up to 435 MHz
    const bool lowHam = band == Channel::HAM_0030 || band == Channel::HAM_0070 || band == Channel::HAM_0145 ||
                        band == Channel::HAM_0220 || band == Channel::HAM_0435;
    if (port == Port::TXRX_30MHz && !lowHam)
        return Channel::WB_1000;
    return band;
}

/*******************************************************************************
 * Power meter
 ******************************************************************************/

LimeRFE::PowerMeasurement LimeRFE::ComputePower(
    uint16_t powerADC, uint16_t reflectionADC, SWRSource source, const PowerMeterCalibration& calibration)
{
    PowerMeasurement m;
    m.powerADC = powerADC;
    m.reflectionADC = reflectionADC;
    const double v1 = ADCReference_V * (powerADC / 1024.0);
    const double v2 = ADCReference_V * (reflectionADC / 1024.0);
    const double dB_per_V = 1.0 / (DETECTOR_SLOPE_V_PER_DB * DETECTOR_GAIN);

    if (source == SWRSource::Cellular)
        m.power_dBm = CELLULAR_INTERCEPT_DBM + v1 * dB_per_V + CELLULAR_CORRECTION_DB + calibration.cellularPower_dB;
    else
    {
        m.power_dBm = EXTERNAL_INTERCEPT_DBM + v1 * dB_per_V + EXTERNAL_CORRECTION_DB + calibration.power_dB;
        m.hasReflection = true;
        m.returnLoss_dB = v2 * dB_per_V + calibration.returnLoss_dB;
        m.gamma = std::pow(10, -m.returnLoss_dB / 20.0);
        m.swr = m.gamma < 1.0 - 1e-6 ? (1 + m.gamma) / (1 - m.gamma) : std::numeric_limits<double>::infinity();
    }
    m.power_W = std::pow(10, (m.power_dBm - 30) / 10.0);
    return m;
}

/*******************************************************************************
 * Board
 ******************************************************************************/

LimeRFE::LimeRFE(std::shared_ptr<ILimeRFE_Comms> comms)
    : mComms(std::move(comms))
{
}

LimeRFE::~LimeRFE() = default;

static std::unique_ptr<LimeRFE> ProbeBoard(std::shared_ptr<ILimeRFE_Comms> comms, const std::string& where)
{
    LimeRFE_Identity identity;
    if (ProbeLimeRFE(*comms, LimeRFE_Product::LimeRFE, where, identity) != OpStatus::Success)
        return nullptr;
    return std::make_unique<LimeRFE>(comms);
}

static std::string I2CDescription(uint16_t address)
{
    char where[32];
    std::snprintf(where, sizeof(where), "I2C address 0x%02X", address);
    return where;
}

std::unique_ptr<LimeRFE> LimeRFE::OpenSerial(const std::string& portPath)
{
    auto comms = std::make_shared<LimeRFE_SerialComms>();
    if (comms->Open(portPath) != OpStatus::Success)
        return nullptr;
    return ProbeBoard(comms, portPath);
}

std::unique_ptr<LimeRFE> LimeRFE::OpenI2C(std::shared_ptr<II2C> port, uint16_t address)
{
    if (!port)
        return nullptr;
    return ProbeBoard(std::make_shared<LimeRFE_I2CComms>(port, address, I2CReplyDelay), I2CDescription(address));
}

std::unique_ptr<LimeRFE> LimeRFE::OpenI2C(SDRDevice* device, uint32_t bus, uint16_t address)
{
    if (!device)
        return nullptr;
    return OpenI2C(std::make_shared<SDRDevice_I2C>(device, bus), address);
}

std::unique_ptr<LimeRFE> LimeRFE::OpenGPIOI2C(SDRDevice* device, uint8_t sclPin, uint8_t sdaPin, uint16_t address)
{
    if (!device)
        return nullptr;
    return OpenI2C(std::make_shared<GPIO_I2C>(device, sclPin, sdaPin), address);
}

ILimeRFE_Comms::Link LimeRFE::GetLink() const
{
    return mComms->GetLink();
}

OpStatus LimeRFE::Command(uint8_t* packet, std::size_t length)
{
    return mComms->Transfer(packet, packet, length);
}

std::string_view LimeRFE::ConfigurationErrorToString(uint8_t errorCode)
{
    switch (errorCode)
    {
    case 0:
        return "Success"sv;
    case 1:
        return "the TX of the channel can't be routed to the selected TX port"sv;
    case 2:
        return "the RX of the channel can't be routed to the selected RX port"sv;
    case 3:
        return "mode TXRX is not allowed when RX and TX use the same port"sv;
    case 4:
        return "wrong mode for the cellular channel (FDD bands 1, 2, 3 and 7 need TXRX, band 38 RX or TX)"sv;
    case 5:
        return "cellular channels must be the same for RX and TX"sv;
    case 6:
        return "wrong channel code"sv;
    default:
        return "unknown error"sv;
    }
}

OpStatus LimeRFE::CheckConfigurationResult(uint8_t result, const char* what)
{
    if (result == 0)
        return OpStatus::Success;
    return ReportError(
        OpStatus::InvalidValue, "LimeRFE: %s refused: %s (error %i)", what, ConfigurationErrorToString(result).data(), result);
}

OpStatus LimeRFE::GetInfo(BoardInfo& info)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_GET_INFO;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    info.firmwareVersion = buf[1];
    info.hardwareVersion = buf[2];
    info.status1 = buf[3];
    info.status2 = buf[4];
    return OpStatus::Success;
}

OpStatus LimeRFE::Reset()
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_RESET;
    return Command(buf.data());
}

OpStatus LimeRFE::Configure(const BoardState& state)
{
    if (state.attenuation > AttenuationMaxCode)
        return ReportError(
            OpStatus::InvalidValue, "LimeRFE: attenuation code %i is over %i", state.attenuation, AttenuationMaxCode);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_CONFIG;
    buf[1] = static_cast<uint8_t>(state.rxChannel);
    buf[2] = static_cast<uint8_t>(state.txChannel);
    buf[3] = static_cast<uint8_t>(state.rxPort);
    buf[4] = static_cast<uint8_t>(state.txPort);
    buf[5] = static_cast<uint8_t>(state.mode);
    buf[6] = state.notch ? 1 : 0;
    buf[7] = state.attenuation;
    buf[8] = state.swrEnable ? 1 : 0;
    buf[9] = static_cast<uint8_t>(state.swrSource);
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    // buf[0] is the command, buf[1] the result
    return CheckConfigurationResult(buf[1], "configuration");
}

OpStatus LimeRFE::GetState(BoardState& state)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_GET_CONFIG;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    state.rxChannel = static_cast<Channel>(buf[1]);
    state.txChannel = static_cast<Channel>(buf[2]);
    state.rxPort = static_cast<Port>(buf[3]);
    state.txPort = static_cast<Port>(buf[4]);
    state.mode = static_cast<Mode>(buf[5]);
    state.notch = buf[6] != 0;
    state.attenuation = buf[7];
    state.swrEnable = buf[8] != 0;
    // The HW 1v0 firmware puts the fan state over the SWR source, so the fan state is not reported
    state.swrSource = static_cast<SWRSource>(buf[9] & 1);
    return OpStatus::Success;
}

OpStatus LimeRFE::SetMode(Mode mode)
{
    std::array<uint8_t, ShortCommandSize> buf{ CMD_MODE, static_cast<uint8_t>(mode) };
    OpStatus status = Command(buf.data(), buf.size());
    if (status != OpStatus::Success)
        return status;
    return CheckConfigurationResult(buf[1], "mode");
}

OpStatus LimeRFE::ReadADC(ADC adc, uint16_t& value)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = adc == ADC::Power ? CMD_READ_ADC1 : CMD_READ_ADC2;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    value = (buf[2] << 8) | buf[1];
    return OpStatus::Success;
}

OpStatus LimeRFE::ReadTemperature(double& temperature_C)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_READ_TEMP;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    temperature_C = static_cast<int16_t>((buf[1] << 8) | buf[2]);
    return OpStatus::Success;
}

OpStatus LimeRFE::SetFan(bool enable)
{
    // The firmware takes FAN as a short packet on the serial link, but only MODE is short over I2C
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_FAN;
    buf[1] = enable ? 1 : 0;
    return Command(buf.data(), GetLink() == ILimeRFE_Comms::Link::Serial ? ShortCommandSize : CommandSize);
}

OpStatus LimeRFE::ConfigureGPIO(uint8_t pin, GPIODirection direction)
{
    if (!IsValidGPIOPin(pin))
        return ReportError(OpStatus::InvalidValue, "LimeRFE: GPIO%i is not configurable", pin);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_CONFGPIO;
    buf[1] = pin;
    buf[2] = static_cast<uint8_t>(direction);
    return Command(buf.data());
}

OpStatus LimeRFE::SetGPIO(uint8_t pin, bool value)
{
    if (!IsValidGPIOPin(pin))
        return ReportError(OpStatus::InvalidValue, "LimeRFE: GPIO%i is not configurable", pin);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_SETGPIO;
    buf[1] = pin;
    buf[2] = value ? 1 : 0;
    return Command(buf.data());
}

OpStatus LimeRFE::GetGPIO(uint8_t pin, bool& value)
{
    if (!IsValidGPIOPin(pin))
        return ReportError(OpStatus::InvalidValue, "LimeRFE: GPIO%i is not configurable", pin);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_GETGPIO;
    buf[1] = pin;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    value = buf[1] != 0;
    return OpStatus::Success;
}

OpStatus LimeRFE::ReadPowerMeter(SWRSource source, PowerMeasurement& measurement)
{
    uint16_t power = 0;
    uint16_t reflection = 0;
    OpStatus status = ReadADC(ADC::Power, power);
    if (status != OpStatus::Success)
        return status;
    status = ReadADC(ADC::Reflection, reflection);
    if (status != OpStatus::Success)
        return status;
    measurement = ComputePower(power, reflection, source, mCalibration);
    return OpStatus::Success;
}

OpStatus LimeRFE::CalibratePowerMeter(SWRSource source, double measuredPower_dBm, double measuredReturnLoss_dB)
{
    PowerMeasurement m;
    OpStatus status = ReadPowerMeter(source, m);
    if (status != OpStatus::Success)
        return status;
    if (source == SWRSource::Cellular)
        mCalibration.cellularPower_dB += measuredPower_dBm - m.power_dBm;
    else
    {
        mCalibration.power_dB += measuredPower_dBm - m.power_dBm;
        mCalibration.returnLoss_dB += measuredReturnLoss_dB - m.returnLoss_dB;
    }
    return OpStatus::Success;
}

/*******************************************************************************
 * Configuration files
 ******************************************************************************/

OpStatus LimeRFE::ReadConfigFile(const std::string& filename, BoardState& state, PowerMeterCalibration& calibration)
{
    if (!std::ifstream(filename).good())
        return ReportError(OpStatus::FileNotFound, "LimeRFE: can't open %s", filename.c_str());

    INI parser(filename, true);
    if (!parser.select(std::string(INI_BOARD_SECTION), true))
        return ReportError(OpStatus::InvalidValue, "LimeRFE: %s has no [%s] section", filename.c_str(), INI_BOARD_SECTION.data());

    auto get = [&parser](const char* key) { return parser.getAs<int>(key, 0); };
    state = BoardState{};
    state.rxChannel = static_cast<Channel>(get("channelIDRX"));
    // The legacy LimeSuite takes a negative TX channel as the RX channel
    const int txChannel = get("channelIDTX");
    state.txChannel = txChannel < 0 ? state.rxChannel : static_cast<Channel>(txChannel);
    state.rxPort = static_cast<Port>(get("selPortRX"));
    state.txPort = static_cast<Port>(get("selPortTX"));
    state.mode = static_cast<Mode>(get("mode"));
    state.notch = get("notchOnOff") != 0;
    state.attenuation = std::clamp(get("attValue"), 0, static_cast<int>(AttenuationMaxCode));
    state.swrEnable = get("enableSWR") != 0;
    state.swrSource = static_cast<SWRSource>(get("sourceSWR") & 1);

    calibration = PowerMeterCalibration{};
    if (parser.select(std::string(INI_GUI_SECTION), true))
    {
        calibration.cellularPower_dB = parser.getAs<double>("CellularPowerCorrection", 0);
        calibration.power_dB = parser.getAs<double>("PowerCorrection", 0);
        calibration.returnLoss_dB = parser.getAs<double>("GammaCorrection", 0);
    }
    return OpStatus::Success;
}

OpStatus LimeRFE::WriteConfigFile(const std::string& filename, const BoardState& state, const PowerMeterCalibration& calibration)
{
    std::ofstream out(filename);
    if (!out.good())
        return ReportError(OpStatus::IOFailure, "LimeRFE: can't write %s", filename.c_str());

    // The legacy LimeSuite's layout
    out << "[" << INI_BOARD_SECTION << "]\n";
    out << "channelIDRX=" << static_cast<int>(state.rxChannel) << "\n";
    out << "channelIDTX=" << static_cast<int>(state.txChannel) << "\n";
    out << "selPortRX=" << static_cast<int>(state.rxPort) << "\n";
    out << "selPortTX=" << static_cast<int>(state.txPort) << "\n";
    out << "mode=" << static_cast<int>(state.mode) << "\n";
    out << "notchOnOff=" << (state.notch ? 1 : 0) << "\n";
    out << "attValue=" << static_cast<int>(state.attenuation) << "\n";
    out << "enableSWR=" << (state.swrEnable ? 1 : 0) << "\n";
    out << "sourceSWR=" << static_cast<int>(state.swrSource) << "\n";
    out << "[" << INI_GUI_SECTION << "]\n";
    out.precision(10);
    out << "CellularPowerCorrection=" << calibration.cellularPower_dB << "\n";
    out << "PowerCorrection=" << calibration.power_dB << "\n";
    out << "GammaCorrection=" << calibration.returnLoss_dB << "\n";
    if (!out.good())
        return ReportError(OpStatus::IOFailure, "LimeRFE: failed writing %s", filename.c_str());
    return OpStatus::Success;
}

OpStatus LimeRFE::LoadConfig(const std::string& filename)
{
    BoardState state;
    PowerMeterCalibration calibration;
    OpStatus status = ReadConfigFile(filename, state, calibration);
    if (status != OpStatus::Success)
        return status;
    status = Configure(state);
    if (status != OpStatus::Success)
        return status;
    mCalibration = calibration;
    return OpStatus::Success;
}

OpStatus LimeRFE::SaveConfig(const std::string& filename)
{
    BoardState state;
    OpStatus status = GetState(state);
    if (status != OpStatus::Success)
        return status;
    return WriteConfigFile(filename, state, mCalibration);
}

std::shared_ptr<DeviceTreeNode> LimeRFE::CreateDeviceTreeNode(const std::string& name)
{
    return std::make_shared<DeviceTreeNode>(this, DeviceTreeClass, name);
}

} // namespace lime
