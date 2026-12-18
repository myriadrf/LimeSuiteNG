#ifndef LIME_LIMERFE_H
#define LIME_LIMERFE_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"
#include "boards/LimeRFE/LimeRFE_Comms.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace lime {

class SDRDevice;
struct DeviceTreeNode;

/** @brief Control of the original LimeRFE RF front end board (HW 1v0 to 1v31).

  The board's MCU (ATmega328P) selects one of the HAM, wideband or cellular channels for RX and TX,
  their ports, the operating mode, the RX notch filter and attenuator, and the SWR/power meter.
  It checks each configuration itself and reports the reason it refuses one.
  The board is connected directly over USB (FT232R serial, /dev/ttyUSB<N>) or daisy chained to an SDR's
  I2C bus (address 0x51), either a real one or GPIO pins (GPIO_I2C, as the legacy LimeSuite did).
 */
class LIME_API LimeRFE
{
  public:
    /// @brief The device tree class name of the board, its GUI panel is registered under it.
    static constexpr std::string_view DeviceTreeClass{ "LimeRFE" };
    static constexpr uint16_t DefaultI2CAddress = LimeRFE_I2CComms::DefaultAddress;
    /// @brief Time given to the MCU to run a command before its reply is read over I2C.
    static constexpr std::chrono::milliseconds I2CReplyDelay{ 10 };
    static constexpr std::size_t CommandSize = 16; ///< MCU command packet size
    static constexpr std::size_t ShortCommandSize = 2; ///< Packet size of MODE (and of FAN over the serial link)
    static constexpr uint8_t AttenuationMaxCode = 7; ///< RX attenuator codes, 2 dB per step
    static constexpr double AttenuationStep_dB = 2.0;
    static constexpr double ADCReference_V = 5.0;
    static constexpr int ADCMaxCode = 1023; ///< 10 bit ADCs

    /// @brief Channel (band) IDs, as the firmware numbers them.
    enum class Channel : uint8_t {
        WB_1000 = 1, ///< Wideband 1 - 1000 MHz
        WB_4000 = 2, ///< Wideband 1000 - 4000 MHz
        HAM_0030 = 3, ///< HAM up to 30 MHz (HF)
        HAM_0070 = 4, ///< HAM 50 - 70 MHz
        HAM_0145 = 5, ///< HAM 144 - 146 MHz (2 m)
        HAM_0220 = 6, ///< HAM 220 - 225 MHz
        HAM_0435 = 7, ///< HAM 430 - 440 MHz (70 cm)
        HAM_0920 = 8, ///< HAM 902 - 928 MHz
        HAM_1280 = 9, ///< HAM 1240 - 1325 MHz (23 cm)
        HAM_2400 = 10, ///< HAM 2300 - 2450 MHz (13 cm)
        HAM_3500 = 11, ///< HAM 3300 - 3500 MHz
        CELL_BAND01 = 12, ///< Cellular band 1 (FDD)
        CELL_BAND02 = 13, ///< Cellular band 2 (FDD)
        CELL_BAND03 = 14, ///< Cellular band 3 (FDD)
        CELL_BAND07 = 15, ///< Cellular band 7 (FDD)
        CELL_BAND38 = 16, ///< Cellular band 38 (TDD)
        NotSelected = 100,
    };

    /// @brief Ports (connectors).
    enum class Port : uint8_t {
        Default = 0, ///< The firmware chooses (RX: J5 for HAM_0030/HAM_0070, J3 otherwise)
        TXRX = 1, ///< J3 "TX/RX"
        TX = 2, ///< J4 "TX"
        TXRX_30MHz = 3, ///< J5 "30 MHz TX/RX"
    };

    /// @brief Operating modes. Cellular FDD bands (1, 2, 3, 7) only allow TXRX, band 38 only RX or TX,
    /// and HAM channels using the same port for RX and TX don't allow TXRX.
    enum class Mode : uint8_t {
        RX = 0,
        TX = 1,
        None = 2,
        TXRX = 3,
    };

    /// @brief Source of the SWR/power meter's signals.
    enum class SWRSource : uint8_t {
        External = 0, ///< External coupler on J18 (forward) and J17 (reflected)
        Cellular = 1, ///< The cellular TX amplifier outputs' internal coupler
    };

    /// @brief The power meter ADCs.
    enum class ADC : uint8_t {
        Power = 0, ///< ADC1, proportional to the output power in dB
        Reflection = 1, ///< ADC2, proportional to the reflection coefficient in dB
    };

    enum class GPIODirection : uint8_t { Output = 0, Input = 1 };

    /// @brief Firmware and hardware identification.
    struct BoardInfo {
        uint8_t firmwareVersion{};
        uint8_t hardwareVersion{};
        uint8_t status1{};
        uint8_t status2{};
    };

    /// @brief The board configuration.
    struct BoardState {
        Channel rxChannel{ Channel::WB_1000 };
        Channel txChannel{ Channel::WB_1000 };
        Port rxPort{ Port::TXRX };
        Port txPort{ Port::TX };
        Mode mode{ Mode::None };
        bool notch{}; ///< RX notch filter (HAM and wideband channels below 1 GHz)
        uint8_t attenuation{}; ///< RX attenuator code, AttenuationStep_dB per step, 0 to AttenuationMaxCode
        bool swrEnable{};
        SWRSource swrSource{ SWRSource::External };
        bool operator==(const BoardState&) const = default;
    };

    /// @brief A channel and the frequency range that ChannelForFrequency() picks it for.
    struct ChannelInfo {
        Channel id;
        std::string_view name;
        double minFrequency_Hz;
        double maxFrequency_Hz;
    };
    static const std::array<ChannelInfo, 16>& GetChannels();
    static const ChannelInfo* FindChannel(Channel id);
    static bool IsCellular(Channel id);

    /// @brief The channel groups, as the channel choices are presented.
    enum class ChannelGroup : uint8_t { Wideband, HAM, Cellular };
    static ChannelGroup GetChannelGroup(Channel id);

    /// @brief The ports a channel's RX or TX can be routed to (the firmware refuses others):
    /// TX of cellular channels only on J3, TX of HAM_0030 and HAM_0070 only on J5, other TX on J3 or J4;
    /// RX on J3, and also on J5 for WB_1000 and the HAM channels up to 435 MHz.
    static std::vector<Port> GetPorts(Channel id, bool tx);
    /// @brief Whether the RX notch filter is in the channel's RX path (WB_1000 and the HAM channels up to 435 MHz).
    static bool HasNotch(Channel id);

    /** @brief The channel for an RX or TX frequency, as the legacy LimeSuite chose it automatically:
      the HAM channel containing the frequency, otherwise WB_1000 or WB_4000, adjusted to what the port can carry.
     */
    static Channel ChannelForFrequency(double frequency_Hz, bool tx, Port port);

    /// @brief Power meter calibration, offsets in dB added to the computed values.
    struct PowerMeterCalibration {
        double power_dB{}; ///< Power offset with the external coupler
        double cellularPower_dB{}; ///< Power offset with the cellular coupler
        double returnLoss_dB{}; ///< Return loss offset (external coupler only)
        bool operator==(const PowerMeterCalibration&) const = default;
    };

    /// @brief One power meter reading.
    struct PowerMeasurement {
        uint16_t powerADC{};
        uint16_t reflectionADC{};
        double power_dBm{};
        double power_W{};
        bool hasReflection{}; ///< Return loss, gamma and SWR are only measured with the external coupler
        double returnLoss_dB{};
        double gamma{}; ///< Reflection coefficient magnitude
        double swr{}; ///< Infinite at full reflection
    };

    /** @brief Converts the power meter ADC codes (ADL5513 detectors) as the legacy LimeSuite did. */
    static PowerMeasurement ComputePower(
        uint16_t powerADC, uint16_t reflectionADC, SWRSource source, const PowerMeterCalibration& calibration);

    /// @param comms The board controller's transport.
    explicit LimeRFE(std::shared_ptr<ILimeRFE_Comms> comms);
    ~LimeRFE();
    LimeRFE(const LimeRFE&) = delete;
    LimeRFE& operator=(const LimeRFE&) = delete;

    /// @brief Opens the board connected directly over USB.
    /// @param portPath The serial port, for example /dev/ttyUSB0 or COM3.
    /// @return The board, or nullptr if the port could not be opened or no LimeRFE answered.
    static std::unique_ptr<LimeRFE> OpenSerial(const std::string& portPath);

    /// @brief Opens the board daisy chained to an I2C bus.
    /// @return The board, or nullptr if no LimeRFE answered.
    static std::unique_ptr<LimeRFE> OpenI2C(std::shared_ptr<II2C> port, uint16_t address = DefaultI2CAddress);

    /// @brief Opens the board daisy chained to an I2C bus of another device.
    /// @param device The device the board is connected to. It has to outlive the board.
    /// @param bus The device's I2C bus index.
    static std::unique_ptr<LimeRFE> OpenI2C(SDRDevice* device, uint32_t bus = 0, uint16_t address = DefaultI2CAddress);

    /// @brief Opens the board daisy chained to GPIO pins of another device, with I2C bit banged on them
    /// (the legacy LimeSuite's connection: GPIO6 SCL, GPIO7 SDA of the LimeSDR GPIO header).
    /// @param device The device the board is connected to. It has to outlive the board.
    static std::unique_ptr<LimeRFE> OpenGPIOI2C(SDRDevice* device,
        uint8_t sclPin = GPIO_I2C::DefaultSCLPin,
        uint8_t sdaPin = GPIO_I2C::DefaultSDAPin,
        uint16_t address = DefaultI2CAddress);

    ILimeRFE_Comms::Link GetLink() const;

    OpStatus GetInfo(BoardInfo& info);
    /// @brief Resets the board to its default configuration (WB_1000, mode None).
    OpStatus Reset();

    /// @brief Applies a configuration. The firmware checks it: a refused configuration gives OpStatus::InvalidValue
    /// with the reason (see ConfigurationErrorToString()), and the board keeps its previous one.
    OpStatus Configure(const BoardState& state);
    OpStatus GetState(BoardState& state);
    /// @brief Changes only the operating mode.
    OpStatus SetMode(Mode mode);

    OpStatus ReadADC(ADC adc, uint16_t& value);
    /// @brief Reads the MCU's internal temperature sensor (whole degrees).
    OpStatus ReadTemperature(double& temperature_C);
    OpStatus SetFan(bool enable);

    /// @brief The configurable GPIOs. The HW 1v0 firmware numbers them 4 and 5, the HW 1v31 firmware 0 and 1
    /// (and uses GPIO1 as the band 38 TX enable input); both report the same versions, so the pin is passed as is.
    /// @param pin 0, 1, 4 or 5.
    OpStatus ConfigureGPIO(uint8_t pin, GPIODirection direction);
    OpStatus SetGPIO(uint8_t pin, bool value);
    OpStatus GetGPIO(uint8_t pin, bool& value);

    const PowerMeterCalibration& GetPowerMeterCalibration() const { return mCalibration; }
    void SetPowerMeterCalibration(const PowerMeterCalibration& calibration) { mCalibration = calibration; }
    /// @brief Reads both power meter ADCs and converts them with the calibration.
    OpStatus ReadPowerMeter(SWRSource source, PowerMeasurement& measurement);
    /** @brief Adjusts the calibration so that the current reading matches externally measured values.
      @param measuredPower_dBm The externally measured power.
      @param measuredReturnLoss_dB The externally measured return loss, only used with the external coupler.
     */
    OpStatus CalibratePowerMeter(SWRSource source, double measuredPower_dBm, double measuredReturnLoss_dB = 0);

    /// @brief Loads the configuration (and the power meter calibration) from a legacy LimeSuite .ini file and applies it.
    OpStatus LoadConfig(const std::string& filename);
    /// @brief Reads the configuration and saves it with the power meter calibration into a legacy LimeSuite .ini file.
    OpStatus SaveConfig(const std::string& filename);
    static OpStatus ReadConfigFile(const std::string& filename, BoardState& state, PowerMeterCalibration& calibration);
    static OpStatus WriteConfigFile(const std::string& filename, const BoardState& state, const PowerMeterCalibration& calibration);

    /// @brief The firmware's reason for refusing a configuration or mode.
    static std::string_view ConfigurationErrorToString(uint8_t errorCode);

    /// @brief Builds the board's device tree node.
    std::shared_ptr<DeviceTreeNode> CreateDeviceTreeNode(const std::string& name = "LimeRFE");

  private:
    OpStatus Command(uint8_t* packet, std::size_t length = CommandSize);
    OpStatus CheckConfigurationResult(uint8_t result, const char* what);

    std::shared_ptr<ILimeRFE_Comms> mComms;
    PowerMeterCalibration mCalibration;
};

} // namespace lime

#endif // LIME_LIMERFE_H
