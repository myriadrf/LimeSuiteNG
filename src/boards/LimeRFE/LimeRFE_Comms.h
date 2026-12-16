#ifndef LIME_LIMERFE_COMMS_H
#define LIME_LIMERFE_COMMS_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"
#include "comms/II2C.h"
#include "comms/Serial/SerialPort.h"

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace lime {

class SDRDevice;

/** @brief Transport to the MCU of a LimeRFE family board (LimeRFE, LimeRFE-8001P).

  The boards' MCUs take fixed size packets: the first byte is the command, and each packet is answered
  with a packet of the same size. The packet size depends on the product and the command, so it is
  given with each transfer.
 */
class LIME_API ILimeRFE_Comms
{
  public:
    /// @brief How the board is connected.
    enum class Link : uint8_t {
        Serial, ///< Directly over its USB serial port
        I2C, ///< Daisy chained to another device's I2C bus
    };

    virtual ~ILimeRFE_Comms() = default;

    virtual Link GetLink() const = 0;

    /// @brief Sends one packet and reads the reply of the same length.
    /// @param request The packet.
    /// @param reply Buffer for the reply, can be the same as request.
    /// @param length Packet length.
    virtual OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) = 0;

    /// @brief Synchronizes the link: the MCU drops any partially received packet and answers the HELLO byte.
    /// @return OpStatus::NotSupported if the link has no HELLO (I2C, where every transfer is framed).
    virtual OpStatus Hello() { return OpStatus::NotSupported; }
};

/** @brief A LimeRFE family board connected directly over its USB serial port.

  The LimeRFE uses an FT232R USB serial converter (/dev/ttyUSB<N> on Linux), the LimeRFE-8001P is a USB CDC
  device (/dev/ttyACM<N> on Linux). Both run at 9600 baud 8N1. On Windows both are COM ports. See SerialPort.
 */
class LIME_API LimeRFE_SerialComms : public ILimeRFE_Comms
{
  public:
    /// @brief The HELLO command byte, answered with the same byte.
    static constexpr uint8_t HelloCommand = 0x00;
    /// @brief Opening the FT232R port resets the LimeRFE's MCU, which then spends a while in its bootloader.
    /// The legacy LimeSuite waited up to 10 * 200 ms for the HELLO answer.
    static constexpr int HelloAttempts = 10;
    static constexpr std::chrono::milliseconds HelloInterval{ 200 };
    static constexpr std::chrono::milliseconds DefaultTimeout{ 1000 };
    static constexpr uint32_t BaudRate = 9600;

    LimeRFE_SerialComms();
    ~LimeRFE_SerialComms() override;
    LimeRFE_SerialComms(const LimeRFE_SerialComms&) = delete;
    LimeRFE_SerialComms& operator=(const LimeRFE_SerialComms&) = delete;

    /// @param portPath The serial port, for example /dev/ttyUSB0 or COM3.
    OpStatus Open(const std::string& portPath);
    void Close();
    bool IsOpen() const;
    const std::string& GetPortPath() const;

    /// @brief How long a transfer waits for the reply.
    void SetTimeout(std::chrono::milliseconds timeout) { mTimeout = timeout; }

    Link GetLink() const override { return Link::Serial; }
    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) override;
    OpStatus Hello() override;

  private:
    mutable std::mutex mLock;
    SerialPort mPort;
    std::chrono::milliseconds mTimeout;
};

/** @brief A LimeRFE family board daisy chained to an I2C bus.

  Each packet is written to the MCU's I2C address, and the reply is read back after a delay.
 */
class LIME_API LimeRFE_I2CComms : public ILimeRFE_Comms
{
  public:
    /// @brief The I2C address of the LimeRFE and LimeRFE-8001P MCUs.
    static constexpr uint16_t DefaultAddress = 0x51;

    /// @param port The I2C bus the board is on.
    /// @param address 7 bit I2C address of the board's MCU.
    /// @param replyDelay Time the MCU needs to run a command before its reply can be read.
    LimeRFE_I2CComms(std::shared_ptr<II2C> port,
        uint16_t address = DefaultAddress,
        std::chrono::milliseconds replyDelay = std::chrono::milliseconds(0));

    uint16_t GetAddress() const { return mAddress; }
    void SetReplyDelay(std::chrono::milliseconds replyDelay) { mReplyDelay = replyDelay; }

    Link GetLink() const override { return Link::I2C; }
    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) override;

  private:
    std::mutex mLock;
    std::shared_ptr<II2C> mPort;
    uint16_t mAddress;
    std::chrono::milliseconds mReplyDelay;
};

/** @brief II2C adapter onto an SDRDevice's I2C API, for daisy chaining a board to that device. */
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

/** @brief Access to a device's GPIO registers, as SDRDevice provides it (8 pins per register, pin N is bit N % 8 of
  register N / 8; direction bit 1 - output). */
class LIME_API IGPIORegisters
{
  public:
    virtual ~IGPIORegisters() = default;
    virtual OpStatus GPIORead(uint8_t* buffer, std::size_t count) = 0;
    virtual OpStatus GPIOWrite(const uint8_t* buffer, std::size_t count) = 0;
    virtual OpStatus GPIODirRead(uint8_t* buffer, std::size_t count) = 0;
    virtual OpStatus GPIODirWrite(const uint8_t* buffer, std::size_t count) = 0;
};

/** @brief I2C master bit banged on two GPIO pins.

  The original LimeRFE is daisy chained this way, to the GPIO header of a LimeSDR (GPIO6 SCL, GPIO7 SDA).
  The lines are driven open drain: a 0 is driven low as an output, a 1 is released as an input and pulled up.
  Every line change is a GPIO access of the device, so the bus runs as fast as the device's control link.
 */
class LIME_API GPIO_I2C : public II2C
{
  public:
    static constexpr uint8_t DefaultSCLPin = 6;
    static constexpr uint8_t DefaultSDAPin = 7;

    GPIO_I2C(std::shared_ptr<IGPIORegisters> gpio, uint8_t sclPin = DefaultSCLPin, uint8_t sdaPin = DefaultSDAPin);
    /// @param device The device whose GPIOs are used, it has to outlive the adapter.
    GPIO_I2C(SDRDevice* device, uint8_t sclPin = DefaultSCLPin, uint8_t sdaPin = DefaultSDAPin);

    OpStatus I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length) override;
    OpStatus I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length) override;

  private:
    class Bus;
    /// @brief Sends the STOP condition, also after a failed transaction.
    OpStatus Finish(Bus& bus);
    std::mutex mLock;
    std::shared_ptr<IGPIORegisters> mGpio;
    uint8_t mSCLPin;
    uint8_t mSDAPin;
};

} // namespace lime

#endif // LIME_LIMERFE_COMMS_H
