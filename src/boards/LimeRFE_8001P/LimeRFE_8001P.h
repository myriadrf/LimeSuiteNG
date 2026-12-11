#ifndef LIME_LIMERFE_8001P_H
#define LIME_LIMERFE_8001P_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"
#include "comms/II2C.h"

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>

namespace lime {

class ADF4002;
class ISPI;
class LMS8001;
class SDRDevice;
struct DeviceTreeNode;

/** @brief Transport of the LimeRFE-8001P board controller (MCU) commands.

  The MCU takes fixed size command packets and answers each one with a packet of the same size.
  The direct USB link additionally carries LMS64C packets for the board's SPI peripherals.
 */
class LIME_API ILimeRFE_8001P_Comms
{
  public:
    virtual ~ILimeRFE_8001P_Comms() = default;

    /// @brief Sends one MCU command packet and reads the reply.
    /// @param request The command packet.
    /// @param reply Buffer for the reply, can be the same as request.
    /// @param length Packet length, the same for the request and the reply.
    virtual OpStatus BoardCommand(const uint8_t* request, uint8_t* reply, std::size_t length) = 0;

    /// @brief Runs one 64 byte LMS64C packet in place (the request is replaced by the reply).
    /// @return OpStatus::NotSupported if the link can't reach the SPI peripherals.
    virtual OpStatus ControlPacket(uint8_t* packet, std::size_t length)
    {
        (void)packet;
        (void)length;
        return OpStatus::NotSupported;
    }

    /// @brief Tells whether ControlPacket() can be used, i.e. whether the LMS8001 and ADF4002 chips are reachable.
    virtual bool HasControlPackets() const { return false; }
};

/** @brief The LimeRFE-8001P board connected directly over its USB serial port (/dev/ttyACM<N>). */
class LIME_API LimeRFE_8001P_SerialComms : public ILimeRFE_8001P_Comms
{
  public:
    LimeRFE_8001P_SerialComms();
    ~LimeRFE_8001P_SerialComms() override;

    OpStatus Open(const std::string& portPath);
    void Close();
    bool IsOpen() const;
    const std::string& GetPortPath() const { return mPortPath; }

    OpStatus BoardCommand(const uint8_t* request, uint8_t* reply, std::size_t length) override;
    OpStatus ControlPacket(uint8_t* packet, std::size_t length) override;
    bool HasControlPackets() const override { return true; }

  private:
    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length);
    std::mutex mLock;
    std::string mPortPath;
    int mFd;
};

/** @brief The LimeRFE-8001P board daisy chained to another device's I2C bus.

  Each command packet is written to the MCU's I2C address, the reply is read back after a delay.
  Only the MCU commands go over I2C, the LMS8001 and ADF4002 chips are not reachable.
  Note: the 1v0/1v1 firmware in the LimeRFE-8001P repository has no I2C slave (its daisy chain link is
  an SPI slave register window), this needs firmware that answers on I2C.
 */
class LIME_API LimeRFE_8001P_I2CComms : public ILimeRFE_8001P_Comms
{
  public:
    /// @param port The I2C bus the board is on.
    /// @param address 7 bit I2C address of the board's MCU.
    LimeRFE_8001P_I2CComms(std::shared_ptr<II2C> port, uint16_t address);

    OpStatus BoardCommand(const uint8_t* request, uint8_t* reply, std::size_t length) override;

  private:
    std::mutex mLock;
    std::shared_ptr<II2C> mPort;
    uint16_t mAddress;
};

/** @brief II2C adapter onto an SDRDevice's I2C API, for daisy chaining the board to that device. */
class LIME_API SDRDevice_I2C : public II2C
{
  public:
    /// @param device The device, it has to outlive the adapter.
    /// @param bus The device's I2C bus index.
    SDRDevice_I2C(SDRDevice* device, uint32_t bus);
    OpStatus I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length) override;
    OpStatus I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length) override;

  private:
    SDRDevice* mDevice;
    uint32_t mBus;
};

/** @brief Control of the LimeRFE-8001P RF front end board.

  The board has two identical channels. Each has a PA chain with an SC1905 RFPAL linearizer,
  an LNA, attenuators and an LMS8001 frequency converter. An ADF4002 PLL provides the LMS8001 reference.
 */
class LIME_API LimeRFE_8001P
{
  public:
    /// @brief The device tree class name of the board, its GUI panel is registered under it.
    static constexpr std::string_view DeviceTreeClass{ "LimeRFE_8001P" };
    static constexpr uint16_t DefaultI2CAddress = 0x51;
    static constexpr uint8_t ChannelCount = 2;
    static constexpr std::size_t CommandSize = 16; ///< MCU command packet size
    static constexpr std::size_t StateSize =
        10; ///< Board state size in bytes (8 shift register chain bytes + MCU byte + MISC byte)
    static constexpr uint8_t AttenuationMaxCode = 127; ///< Attenuator codes, 0.25 dB per step
    static constexpr double AttenuationStep_dB = 0.25;

    using RawState = std::array<uint8_t, StateSize>;

    /// @brief Firmware and hardware identification.
    struct BoardInfo {
        uint8_t firmwareVersion{};
        uint8_t hardwareVersion{};
        uint8_t status1{};
        uint8_t status2{};
    };

    /// @brief Controls of one channel. The *n members are active low signals, stored as their pin levels.
    struct ChannelState {
        bool lms8001_SSENn{}; ///< LMS8001 SPI chip select
        bool lms8001_RESETn{}; ///< LMS8001 reset (true - out of reset, enabled)
        bool sc1905_SSENn{}; ///< SC1905 SPI chip select
        bool sc1905_RESETn{}; ///< SC1905 reset (true - out of reset, enabled)
        bool bypassAmp{}; ///< BP_AMP: bypass the RX amplifier
        bool disableAmp{}; ///< SD_AMP: shut down the RX amplifier
        bool daA_EN{}; ///< Driver amplifier A enable
        bool daB_EN{}; ///< Driver amplifier B enable
        bool daA_B_CTRL{}; ///< Driver amplifier select (true - A, false - B)
        bool lnaEnable{};
        bool pdaEnable{}; ///< Pre-driver amplifier enable
        uint8_t orxAttenuation{}; ///< Observation RX attenuator code (0.25 dB per step)
        uint8_t txAttenuation{}; ///< TX attenuator code (0.25 dB per step)
        bool txrx{}; ///< TX/RX switch (true - TX, false - RX)
    };

    /// @brief The whole board configuration, as kept by the MCU.
    struct BoardState {
        bool spi2_MCU_DIR_OUT_in{};
        bool extPLL_SSENn{}; ///< ADF4002 SPI chip select
        std::array<ChannelState, ChannelCount> channels{};
        uint8_t activeChannel{}; ///< The channel the SPI peripherals (LMS8001, SC1905) are routed to
    };

    /// @brief SC1905 special commands.
    enum class SC1905Command : uint8_t {
        ClearWarning,
        ActivateOutputs,
        WriteMaxPowerCalParamA,
        WriteMaxPowerCalParamB,
        ClearMaxPowerCalParamA,
        ClearMaxPowerCalParamB,
    };

    /// @param comms The board controller's transport.
    /// @param lms8001RefClk_MHz The LMS8001 reference clock frequency.
    explicit LimeRFE_8001P(std::shared_ptr<ILimeRFE_8001P_Comms> comms, double lms8001RefClk_MHz = 40.0);
    ~LimeRFE_8001P();
    LimeRFE_8001P(const LimeRFE_8001P&) = delete;
    LimeRFE_8001P& operator=(const LimeRFE_8001P&) = delete;

    /// @brief Opens the board connected directly over USB.
    /// @param portPath The serial port, for example /dev/ttyACM0.
    /// @return The board, or nullptr if the port could not be opened or the board did not answer.
    static std::unique_ptr<LimeRFE_8001P> OpenSerial(const std::string& portPath);

    /// @brief Opens the board daisy chained to an I2C bus.
    /// @return The board, or nullptr if the board did not answer.
    static std::unique_ptr<LimeRFE_8001P> OpenI2C(std::shared_ptr<II2C> port, uint16_t address = DefaultI2CAddress);

    /// @brief Opens the board daisy chained to the I2C bus of another device.
    /// @param device The device the board is connected to. It has to outlive the board.
    /// @param bus The device's I2C bus index.
    static std::unique_ptr<LimeRFE_8001P> OpenI2C(SDRDevice* device, uint32_t bus = 0, uint16_t address = DefaultI2CAddress);

    /// @brief Tells whether the LMS8001 and ADF4002 chips are reachable (only over the direct USB link).
    bool HasSPIPeripherals() const;

    OpStatus GetInfo(BoardInfo& info);
    /// @brief Resets the board controller to its default state.
    OpStatus Reset();
    /// @brief Enables or disables both LMS8001 chips.
    OpStatus EnableLMS8001(bool enable);
    /// @brief Routes the SPI peripherals (LMS8001, SC1905) to the given channel.
    OpStatus SelectChannel(uint8_t channel);

    OpStatus GetState(BoardState& state);
    OpStatus SetState(const BoardState& state);
    OpStatus GetRawState(RawState& state);
    OpStatus SetRawState(const RawState& state);

    static RawState PackState(const BoardState& state);
    static BoardState UnpackState(const RawState& state);

    /// @brief Loads the board state from an .ini file and applies it to the board.
    OpStatus LoadConfig(const std::string& filename);
    /// @brief Reads the board state and saves it into an .ini file.
    OpStatus SaveConfig(const std::string& filename);
    static OpStatus ReadConfigFile(const std::string& filename, BoardState& state);
    static OpStatus WriteConfigFile(const std::string& filename, const BoardState& state);

    OpStatus SetTXAttenuation(uint8_t channel, double attenuation_dB);
    OpStatus GetTXAttenuation(uint8_t channel, double& attenuation_dB);
    OpStatus SetORXAttenuation(uint8_t channel, double attenuation_dB);
    OpStatus GetORXAttenuation(uint8_t channel, double& attenuation_dB);

    /// @brief Takes the SC1905 of the given channel out of reset, or puts it into reset.
    OpStatus SC1905_Enable(uint8_t channel, bool enable);
    /// @brief Resets the SC1905 of the active channel through the MCU.
    OpStatus SC1905_Reset();
    /// @brief Reads the message memory (or EEPROM) of the active channel's SC1905.
    /// @param bytes 1 or 2.
    OpStatus SC1905_Read(uint16_t address, uint8_t* value, uint8_t bytes, bool eeprom = false);
    /// @brief Writes the message memory (or EEPROM) of the active channel's SC1905.
    /// @param bytes 1 or 2.
    OpStatus SC1905_Write(uint16_t address, const uint8_t* value, uint8_t bytes, bool eeprom = false);
    OpStatus SC1905_SpecialCommand(SC1905Command command);
    /// @brief Sets the frequency range and limits (in MHz) of the active channel's SC1905.
    OpStatus SC1905_ApplyFrequency(uint8_t frequencyRange, uint16_t minFreq_MHz, uint16_t maxFreq_MHz);

    static std::string_view SC1905_StatusToString(uint8_t status);
    static std::string_view SC1905_ErrorToString(uint8_t errorCode);
    static std::string_view SC1905_WarningToString(uint8_t warningCode);

    /// @brief The last error reported by the MCU for an SC1905 operation, as text.
    static std::string_view SC1905_ResultToString(uint8_t result);

    /// @brief LMS8001 of the given channel, nullptr if HasSPIPeripherals() is false.
    LMS8001* GetLMS8001(uint8_t channel);
    /// @brief SPI of the given channel's LMS8001 (routes the board's SPI to the channel), nullptr if HasSPIPeripherals() is false.
    std::shared_ptr<ISPI> GetLMS8001_SPI(uint8_t channel);
    /// @brief The ADF4002 reference PLL, nullptr if HasSPIPeripherals() is false.
    ADF4002* GetADF4002();

    /// @brief Builds the board's device tree node with its chips as children.
    std::shared_ptr<DeviceTreeNode> CreateDeviceTreeNode(const std::string& name = "LimeRFE-8001P");

    /// @brief Routes the SPI peripherals to the channel, unless they already are.
    OpStatus EnsureChannelSelected(uint8_t channel);

  private:
    OpStatus Command(uint8_t* packet);
    std::shared_ptr<ILimeRFE_8001P_Comms> mComms;
    std::recursive_mutex mChannelLock;
    int mSelectedChannel; ///< cached SPI routing, -1 when unknown
    std::array<std::shared_ptr<ISPI>, ChannelCount> mLMS8001_SPI;
    std::array<std::unique_ptr<LMS8001>, ChannelCount> mLMS8001;
    std::shared_ptr<ISPI> mADF4002_SPI;
    std::unique_ptr<ADF4002> mADF4002;

    friend class LimeRFE_8001P_LMS8001_SPI;
};

} // namespace lime

#endif // LIME_LIMERFE_8001P_H
