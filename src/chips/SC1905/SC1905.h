#ifndef LIME_SC1905_H
#define LIME_SC1905_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace lime {

/** @brief Transport to one SC1905.

  The SC1905 SPI protocol (message memory and EEPROM transactions, special commands) is run by a
  controller, for example a board's MCU. Implementations route the access to their chip.
 */
class LIME_API ISC1905_Comms
{
  public:
    virtual ~ISC1905_Comms() = default;

    /// @brief Reads or writes the SC1905 message memory, or its EEPROM.
    /// @param address The message memory or EEPROM address.
    /// @param value 1 or 2 bytes, in the order they are transferred.
    /// @param bytes 1 or 2.
    /// @param isRead true to read into value, false to write value.
    /// @param eeprom true to access the EEPROM instead of the message memory.
    virtual OpStatus MessageMemory(uint16_t address, uint8_t* value, uint8_t bytes, bool isRead, bool eeprom) = 0;

    /// @brief Runs one special command frame.
    /// @param request The 4 byte command frame.
    /// @param reply The 4 byte frame the SC1905 answered with.
    virtual OpStatus SpecialCommand(const std::array<uint8_t, 4>& request, std::array<uint8_t, 4>& reply) = 0;

    /// @brief Resets the SC1905.
    virtual OpStatus Reset() = 0;
};

/** @brief Control of the SC1905 RF power amplifier linearizer (RFPAL). */
class LIME_API SC1905
{
  public:
    /// @brief The device tree class name of the chip, its GUI panel is registered under it.
    static constexpr std::string_view DeviceTreeClass{ "SC1905" };

    /// @brief Message memory addresses.
    enum Register : uint16_t {
        FW_VERSION_0 = 0x003,
        FW_VERSION_1 = 0x004,
        STATUS = 0x005,
        ERROR_CODE = 0x006,
        WARNING_CODE = 0x007,
        CORRECTION_ENABLE = 0x008,
        FW_VERSION_2 = 0x00A,
        FREQUENCY_RANGE = 0x010,
        MIN_FREQUENCY = 0x011, ///< 0.5 MHz units, big endian
        MAX_FREQUENCY = 0x013, ///< 0.5 MHz units, big endian
        DUTY_CYCLE_FEEDBACK = 0x017,
        SIGNAL_BANDWIDTH = 0x018,
        CENTER_FREQUENCY = 0x01A,
        ADAPTATION_STATE = 0x023,
        RFIN_AGC = 0x23C,
        RFFB_PMU = 0x245,
        RFIN_PMU = 0x247,
        PRODUCT_ID = 0x959,
        RFFB_AGC = 0x9C4,
        MAX_PWR_CLEAR_ONGOING = 0xDC3,
        MAX_PWR_CAL_ONGOING_A = 0xDC4,
        MAX_PWR_CAL_ONGOING_B = 0xDC6,
    };

    /// @brief EEPROM addresses.
    enum EEPROMAddress : uint16_t {
        EE_MIN_FREQUENCY_SCAN = 0xFC00,
        EE_MAX_FREQUENCY_SCAN = 0xFC02,
        EE_RFFB_OFFSET = 0xFC17, ///< signed 16 bit little endian, PowerStep_dB units
        EE_RFIN_OFFSET = 0xFC19, ///< signed 16 bit little endian, PowerStep_dB units
        EE_MAX_PWR_CAL_PARAM_1A = 0xFC1B,
        EE_GUARD_BAND = 0xFC62,
    };

    /// @brief Special commands, as their command codes.
    enum class Command : uint8_t {
        ClearWarning = 0x03,
        ActivateOutputs = 0x04,
        ClearMaxPowerCalParamA = 0xF3,
        ClearMaxPowerCalParamB = 0xF4,
        WriteMaxPowerCalParamA = 0xF5,
        WriteMaxPowerCalParamB = 0xF6,
    };

    /// @brief The power detector inputs.
    enum class PowerInput : uint8_t { RFIN, RFFB };

    /// @brief A frequency range, as its code and band edges in MHz.
    struct FrequencyRange {
        uint8_t code;
        uint16_t min_MHz;
        uint16_t max_MHz;
    };
    static constexpr std::array<FrequencyRange, 6> FrequencyRanges{ {
        { 4, 698, 1040 },
        { 5, 1040, 2080 },
        { 6, 698, 2700 },
        { 7, 1800, 2700 },
        { 8, 2700, 3500 },
        { 9, 3300, 3800 },
    } };

    /// @brief Step of the PMU readings and the power offsets (signed 16 bit little endian codes).
    static constexpr double PowerStep_dB = 3.01 / 1024.0;

    explicit SC1905(std::shared_ptr<ISC1905_Comms> comms);

    /// @brief Reads the message memory (or EEPROM).
    /// @param bytes 1 or 2.
    OpStatus Read(uint16_t address, uint8_t* value, uint8_t bytes, bool eeprom = false);
    /// @brief Writes the message memory (or EEPROM).
    /// @param bytes 1 or 2.
    OpStatus Write(uint16_t address, const uint8_t* value, uint8_t bytes, bool eeprom = false);

    OpStatus Read8(uint16_t address, uint8_t& value, bool eeprom = false);
    OpStatus Write8(uint16_t address, uint8_t value, bool eeprom = false);
    /// @brief Reads a big endian 16 bit message memory value.
    OpStatus ReadBE16(uint16_t address, uint16_t& value, bool eeprom = false);
    /// @brief Reads a little endian 16 bit value, as the EEPROM parameters and PMU readings are stored.
    OpStatus ReadLE16(uint16_t address, uint16_t& value, bool eeprom = false);
    /// @brief Writes a little endian 16 bit value.
    OpStatus WriteLE16(uint16_t address, uint16_t value, bool eeprom = false);

    /// @brief Runs a special command and checks that the SC1905 acknowledged it.
    OpStatus SpecialCommand(Command command);
    OpStatus Reset();

    /// @brief Sets the frequency range and the signal frequency limits (in MHz).
    OpStatus ApplyFrequency(uint8_t frequencyRange, uint16_t minFreq_MHz, uint16_t maxFreq_MHz);
    /// @brief Firmware version as text, a.b.cc.dd.
    OpStatus GetFirmwareVersion(std::string& version);
    /// @brief Reads a center or bandwidth style frequency value (registers CENTER_FREQUENCY, SIGNAL_BANDWIDTH).
    OpStatus ReadFrequency_MHz(uint16_t address, double& frequency_MHz);
    /// @brief Reads the power detector, without the offset.
    OpStatus ReadPMU(PowerInput input, double& power_dB);
    /// @brief Reads the power offset stored in the EEPROM.
    OpStatus GetPowerOffset(PowerInput input, double& offset_dB);
    /// @brief Writes the power offset into the EEPROM.
    OpStatus SetPowerOffset(PowerInput input, double offset_dB);
    /// @brief Tells whether a max power calibration (WriteMaxPowerCalParamA/B) is still running.
    OpStatus IsMaxPowerCalibrationOngoing(bool frequencyB, bool& ongoing);
    /// @brief Clears both max power calibration parameters, waiting for each to complete.
    OpStatus ClearMaxPowerCalibration();

    /// @brief The frequency range with the given code, nullptr if unknown.
    static const FrequencyRange* FindFrequencyRange(uint8_t code);
    static std::string_view StatusToString(uint8_t status);
    static std::string_view ErrorToString(uint8_t errorCode);
    static std::string_view WarningToString(uint8_t warningCode);

  private:
    std::shared_ptr<ISC1905_Comms> mComms;
};

} // namespace lime

#endif // LIME_SC1905_H
