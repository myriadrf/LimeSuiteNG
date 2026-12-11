#include "SC1905.h"

#include "limesuiteng/Logger.h"

#include <chrono>
#include <cstdio>
#include <thread>

using namespace std::literals::string_view_literals;

namespace lime {

namespace {
constexpr uint8_t SPECIAL_COMMAND = 0x10;
constexpr uint8_t REPLY_FLAG = 0x80;
constexpr int MAX_POWER_CLEAR_ATTEMPTS = 20;
constexpr auto MAX_POWER_CLEAR_POLL = std::chrono::milliseconds(100);
} // namespace

SC1905::SC1905(std::shared_ptr<ISC1905_Comms> comms)
    : mComms(std::move(comms))
{
}

OpStatus SC1905::Read(uint16_t address, uint8_t* value, uint8_t bytes, bool eeprom)
{
    if (bytes != 1 && bytes != 2)
        return OpStatus::InvalidValue;
    return mComms->MessageMemory(address, value, bytes, true, eeprom);
}

OpStatus SC1905::Write(uint16_t address, const uint8_t* value, uint8_t bytes, bool eeprom)
{
    if (bytes != 1 && bytes != 2)
        return OpStatus::InvalidValue;
    uint8_t tmp[2]{ value[0], static_cast<uint8_t>(bytes == 2 ? value[1] : 0) };
    return mComms->MessageMemory(address, tmp, bytes, false, eeprom);
}

OpStatus SC1905::Read8(uint16_t address, uint8_t& value, bool eeprom)
{
    return Read(address, &value, 1, eeprom);
}

OpStatus SC1905::Write8(uint16_t address, uint8_t value, bool eeprom)
{
    return Write(address, &value, 1, eeprom);
}

OpStatus SC1905::ReadBE16(uint16_t address, uint16_t& value, bool eeprom)
{
    uint8_t v[2]{};
    OpStatus status = Read(address, v, 2, eeprom);
    value = (v[0] << 8) | v[1];
    return status;
}

OpStatus SC1905::ReadLE16(uint16_t address, uint16_t& value, bool eeprom)
{
    uint8_t v[2]{};
    OpStatus status = Read(address, v, 2, eeprom);
    value = (v[1] << 8) | v[0];
    return status;
}

OpStatus SC1905::WriteLE16(uint16_t address, uint16_t value, bool eeprom)
{
    const uint8_t v[2]{ static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8) };
    return Write(address, v, 2, eeprom);
}

OpStatus SC1905::SpecialCommand(Command command)
{
    const uint8_t code = static_cast<uint8_t>(command);
    const std::array<uint8_t, 4> request{ SPECIAL_COMMAND, code, 0, 0 };
    std::array<uint8_t, 4> reply{};
    OpStatus status = mComms->SpecialCommand(request, reply);
    if (status != OpStatus::Success)
        return status;
    // The SC1905 echoes the command with the reply flag set
    if (reply[0] != (SPECIAL_COMMAND | REPLY_FLAG) || reply[1] != code || reply[2] != 0 || reply[3] != 0)
        return ReportError(OpStatus::Error,
            "SC1905: wrong reply to special command 0x%02X: %02X %02X %02X %02X",
            code,
            reply[0],
            reply[1],
            reply[2],
            reply[3]);
    return OpStatus::Success;
}

OpStatus SC1905::Reset()
{
    return mComms->Reset();
}

OpStatus SC1905::ApplyFrequency(uint8_t frequencyRange, uint16_t minFreq_MHz, uint16_t maxFreq_MHz)
{
    OpStatus status = Write8(FREQUENCY_RANGE, frequencyRange);
    if (status != OpStatus::Success)
        return status;
    // In 0.5 MHz units, big endian
    const uint16_t minCode = minFreq_MHz * 2;
    const uint8_t minVal[2]{ static_cast<uint8_t>(minCode >> 8), static_cast<uint8_t>(minCode) };
    status = Write(MIN_FREQUENCY, minVal, 2);
    if (status != OpStatus::Success)
        return status;
    const uint16_t maxCode = maxFreq_MHz * 2;
    const uint8_t maxVal[2]{ static_cast<uint8_t>(maxCode >> 8), static_cast<uint8_t>(maxCode) };
    return Write(MAX_FREQUENCY, maxVal, 2);
}

OpStatus SC1905::GetFirmwareVersion(std::string& version)
{
    constexpr std::array<uint16_t, 3> addresses{ FW_VERSION_0, FW_VERSION_1, FW_VERSION_2 };
    std::array<uint8_t, 3> fw{};
    for (std::size_t i = 0; i < addresses.size(); ++i)
    {
        OpStatus status = Read8(addresses[i], fw[i]);
        if (status != OpStatus::Success)
            return status;
    }
    char text[32];
    std::snprintf(text, sizeof(text), "%i.%i.%02i.%02i", fw[0] >> 4, fw[0] & 0x0F, fw[1], fw[2]);
    version = text;
    return OpStatus::Success;
}

OpStatus SC1905::ReadFrequency_MHz(uint16_t address, double& frequency_MHz)
{
    uint8_t v[2]{};
    OpStatus status = Read(address, v, 2);
    // Two decimal digit pairs, in 0.5 MHz units
    frequency_MHz = (v[0] * 100 + v[1]) / 2.0;
    return status;
}

OpStatus SC1905::ReadPMU(PowerInput input, double& power_dB)
{
    uint16_t code = 0;
    OpStatus status = ReadLE16(input == PowerInput::RFIN ? RFIN_PMU : RFFB_PMU, code);
    power_dB = static_cast<int16_t>(code) * PowerStep_dB;
    return status;
}

OpStatus SC1905::GetPowerOffset(PowerInput input, double& offset_dB)
{
    uint16_t code = 0;
    OpStatus status = ReadLE16(input == PowerInput::RFIN ? EE_RFIN_OFFSET : EE_RFFB_OFFSET, code, true);
    offset_dB = static_cast<int16_t>(code) * PowerStep_dB;
    return status;
}

OpStatus SC1905::SetPowerOffset(PowerInput input, double offset_dB)
{
    const int16_t code = static_cast<int16_t>(offset_dB / PowerStep_dB);
    return WriteLE16(input == PowerInput::RFIN ? EE_RFIN_OFFSET : EE_RFFB_OFFSET, static_cast<uint16_t>(code), true);
}

OpStatus SC1905::IsMaxPowerCalibrationOngoing(bool frequencyB, bool& ongoing)
{
    uint8_t value = 0;
    OpStatus status = Read8(frequencyB ? MAX_PWR_CAL_ONGOING_B : MAX_PWR_CAL_ONGOING_A, value);
    ongoing = value != 0;
    return status;
}

OpStatus SC1905::ClearMaxPowerCalibration()
{
    for (auto command : { Command::ClearMaxPowerCalParamA, Command::ClearMaxPowerCalParamB })
    {
        OpStatus status = SpecialCommand(command);
        if (status != OpStatus::Success)
            return status;
        bool done = false;
        for (int i = 0; i < MAX_POWER_CLEAR_ATTEMPTS && !done; ++i)
        {
            std::this_thread::sleep_for(MAX_POWER_CLEAR_POLL);
            uint8_t value = 0;
            status = Read8(MAX_PWR_CLEAR_ONGOING, value);
            if (status != OpStatus::Success)
                return status;
            done = value == 0;
        }
        if (!done)
            return ReportError(OpStatus::Timeout, "SC1905: clearing the max power calibration parameter did not finish");
    }
    return OpStatus::Success;
}

const SC1905::FrequencyRange* SC1905::FindFrequencyRange(uint8_t code)
{
    for (const auto& r : FrequencyRanges)
        if (r.code == code)
            return &r;
    return nullptr;
}

std::string_view SC1905::StatusToString(uint8_t status)
{
    switch (status)
    {
    case 0:
        return "INIT"sv;
    case 1:
        return "FSA"sv;
    case 3:
        return "TRACK"sv;
    case 6:
        return "CAL"sv;
    case 9:
        return "PDET"sv;
    default:
        return "Unknown"sv;
    }
}

std::string_view SC1905::ErrorToString(uint8_t errorCode)
{
    switch (errorCode)
    {
    case 0:
        return "No Error"sv;
    case 3:
        return "EEPROM Corrupted"sv;
    case 5:
        return "Center Frequency outside the Defined Frequency Range"sv;
    case 13:
        return "Wrong CLK Setting"sv;
    default:
        return "Internal Chip Error"sv;
    }
}

std::string_view SC1905::WarningToString(uint8_t warningCode)
{
    switch (warningCode)
    {
    case 0:
        return "No Warning"sv;
    case 44:
    case 48:
        return "Center Frequency Too Low"sv;
    case 62:
        return "IC Temperature Outside Allowed Range"sv;
    default:
        return "Internal Warning"sv;
    }
}

} // namespace lime
