#include "LimeRFE_Comms.h"

#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDevice.h"

#include <array>
#include <cstring>
#include <thread>
#include <vector>

namespace lime {

/*******************************************************************************
 * Serial port
 ******************************************************************************/

LimeRFE_SerialComms::LimeRFE_SerialComms()
    : mTimeout(DefaultTimeout)
{
}

LimeRFE_SerialComms::~LimeRFE_SerialComms()
{
    Close();
}

bool LimeRFE_SerialComms::IsOpen() const
{
    std::lock_guard<std::mutex> lock(mLock);
    return mPort.IsOpen();
}

const std::string& LimeRFE_SerialComms::GetPortPath() const
{
    return mPort.GetPath();
}

OpStatus LimeRFE_SerialComms::Open(const std::string& portPath)
{
    std::lock_guard<std::mutex> lock(mLock);
    // 9600 baud is only nominal for the LimeRFE-8001P's USB CDC port
    return mPort.Open(portPath, BaudRate);
}

void LimeRFE_SerialComms::Close()
{
    std::lock_guard<std::mutex> lock(mLock);
    mPort.Close();
}

OpStatus LimeRFE_SerialComms::Transfer(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    std::lock_guard<std::mutex> lock(mLock);
    if (!mPort.IsOpen())
        return OpStatus::NotConnected;

    // Drop leftovers of an earlier transfer that timed out, so they are not taken as this reply
    mPort.FlushInput();
    OpStatus status = mPort.Write(request, length, mTimeout);
    if (status != OpStatus::Success)
        return status;
    std::vector<uint8_t> buffer(length);
    status = mPort.Read(buffer.data(), length, mTimeout);
    if (status != OpStatus::Success)
        return status;
    std::memcpy(reply, buffer.data(), length);
    return OpStatus::Success;
}

OpStatus LimeRFE_SerialComms::Hello()
{
    std::lock_guard<std::mutex> lock(mLock);
    if (!mPort.IsOpen())
        return OpStatus::NotConnected;

    for (int attempt = 0; attempt < HelloAttempts; ++attempt)
    {
        mPort.FlushInput();
        OpStatus status = mPort.Write(&HelloCommand, 1, mTimeout);
        if (status != OpStatus::Success)
            return status;
        uint8_t answer = 0xFF;
        status = mPort.Read(&answer, 1, HelloInterval);
        if (status == OpStatus::IOFailure)
            return status;
        if (status == OpStatus::Success && answer == HelloCommand)
        {
            // A packet the MCU was in the middle of may still be answered: let it arrive and drop it
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            mPort.FlushInput();
            return OpStatus::Success;
        }
    }
    return ReportError(OpStatus::Timeout, "LimeRFE: no answer to HELLO on %s", mPort.GetPath().c_str());
}

/*******************************************************************************
 * I2C
 ******************************************************************************/

LimeRFE_I2CComms::LimeRFE_I2CComms(std::shared_ptr<II2C> port, uint16_t address, std::chrono::milliseconds replyDelay)
    : mPort(port)
    , mAddress(address)
    , mReplyDelay(replyDelay)
{
}

OpStatus LimeRFE_I2CComms::Transfer(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    std::lock_guard<std::mutex> lock(mLock);
    OpStatus status = mPort->I2CWrite(mAddress, 0, 0, request, length);
    if (status != OpStatus::Success)
        return status;
    if (mReplyDelay.count() > 0)
        std::this_thread::sleep_for(mReplyDelay);
    return mPort->I2CRead(mAddress, 0, 0, reply, length);
}

SDRDevice_I2C::SDRDevice_I2C(SDRDevice* device, uint32_t bus)
    : mDevice(device)
    , mBus(bus)
{
}

OpStatus SDRDevice_I2C::I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length)
{
    return mDevice->I2CWrite(mBus, address, offset, offset_len, data, data_length);
}

OpStatus SDRDevice_I2C::I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length)
{
    return mDevice->I2CRead(mBus, address, offset, offset_len, data, data_length);
}

/*******************************************************************************
 * I2C bit banged on GPIOs
 ******************************************************************************/

/// @brief One bus transaction. Lines are open drain: the output values stay 0, and only the directions change
/// (output - driven low, input - released high). The first error sticks, later line operations do nothing.
class GPIO_I2C::Bus
{
  public:
    // Half of a 100 kHz SCL period; the device's GPIO accesses take longer anyway
    static constexpr auto HalfPeriod = std::chrono::microseconds(5);
    static constexpr int ClockStretchAttempts = 100;

    Bus(IGPIORegisters& gpio, uint8_t sclPin, uint8_t sdaPin)
        : mGpio(gpio)
        , mScl(sclPin)
        , mSda(sdaPin)
        , mRegisters(std::max(sclPin, sdaPin) / 8 + 1)
        , mStatus(OpStatus::Success)
    {
        mStatus = mGpio.GPIODirRead(mDir.data(), mRegisters);
        if (mStatus != OpStatus::Success)
            return;
        std::array<uint8_t, MaxRegisters> values{};
        mStatus = mGpio.GPIORead(values.data(), mRegisters);
        if (mStatus != OpStatus::Success)
            return;
        Clear(values, mScl);
        Clear(values, mSda);
        mStatus = mGpio.GPIOWrite(values.data(), mRegisters);
    }

    OpStatus Status() const { return mStatus; }
    void Fail(OpStatus status)
    {
        if (mStatus == OpStatus::Success)
            mStatus = status;
    }

    void Start()
    {
        Set(mSda, true);
        Set(mScl, true);
        Set(mSda, false);
        Set(mScl, false);
    }

    void Stop()
    {
        Set(mSda, false);
        Set(mScl, true);
        Set(mSda, true);
    }

    /// @return true if the byte was acknowledged.
    bool Write(uint8_t byte)
    {
        for (int i = 7; i >= 0; --i)
        {
            Set(mSda, (byte >> i) & 1);
            ReleaseSCL();
            Set(mScl, false);
        }
        Set(mSda, true);
        ReleaseSCL();
        const bool ack = !Get(mSda);
        Set(mScl, false);
        return ack;
    }

    uint8_t Read(bool ack)
    {
        uint8_t byte = 0;
        Set(mSda, true);
        for (int i = 0; i < 8; ++i)
        {
            ReleaseSCL();
            byte = (byte << 1) | (Get(mSda) ? 1 : 0);
            Set(mScl, false);
        }
        Set(mSda, !ack);
        ReleaseSCL();
        Set(mScl, false);
        Set(mSda, true);
        return byte;
    }

  private:
    static constexpr std::size_t MaxRegisters = 32;

    static void Clear(std::array<uint8_t, MaxRegisters>& regs, uint8_t pin) { regs.at(pin / 8) &= ~(1 << (pin % 8)); }

    void Set(uint8_t pin, bool high)
    {
        if (mStatus != OpStatus::Success)
            return;
        uint8_t& reg = mDir.at(pin / 8);
        const uint8_t mask = 1 << (pin % 8);
        const uint8_t value = high ? (reg & ~mask) : (reg | mask); // direction 1 - output
        if (value != reg)
        {
            reg = value;
            mStatus = mGpio.GPIODirWrite(mDir.data(), mRegisters);
        }
        std::this_thread::sleep_for(HalfPeriod);
    }

    bool Get(uint8_t pin)
    {
        if (mStatus != OpStatus::Success)
            return true;
        std::array<uint8_t, MaxRegisters> values{};
        mStatus = mGpio.GPIORead(values.data(), mRegisters);
        return (values.at(pin / 8) >> (pin % 8)) & 1;
    }

    /// @brief Releases SCL and waits for a slave that stretches the clock.
    void ReleaseSCL()
    {
        Set(mScl, true);
        for (int i = 0; i < ClockStretchAttempts && mStatus == OpStatus::Success; ++i)
            if (Get(mScl))
                return;
        Fail(OpStatus::Timeout);
    }

    IGPIORegisters& mGpio;
    uint8_t mScl;
    uint8_t mSda;
    std::size_t mRegisters;
    std::array<uint8_t, MaxRegisters> mDir{};
    OpStatus mStatus;
};

OpStatus GPIO_I2C::Finish(Bus& bus)
{
    if (bus.Status() == OpStatus::Success)
    {
        bus.Stop();
        return bus.Status();
    }
    // The failed transaction's line operations are stopped, a new one releases the bus
    Bus(*mGpio, mSCLPin, mSDAPin).Stop();
    return bus.Status();
}

namespace {
/// @brief The GPIO registers of an SDRDevice.
class SDRDevice_GPIORegisters : public IGPIORegisters
{
  public:
    explicit SDRDevice_GPIORegisters(SDRDevice* device)
        : mDevice(device)
    {
    }
    OpStatus GPIORead(uint8_t* buffer, std::size_t count) override { return mDevice->GPIORead(buffer, count); }
    OpStatus GPIOWrite(const uint8_t* buffer, std::size_t count) override { return mDevice->GPIOWrite(buffer, count); }
    OpStatus GPIODirRead(uint8_t* buffer, std::size_t count) override { return mDevice->GPIODirRead(buffer, count); }
    OpStatus GPIODirWrite(const uint8_t* buffer, std::size_t count) override { return mDevice->GPIODirWrite(buffer, count); }

  private:
    SDRDevice* mDevice;
};
} // namespace

GPIO_I2C::GPIO_I2C(std::shared_ptr<IGPIORegisters> gpio, uint8_t sclPin, uint8_t sdaPin)
    : mGpio(std::move(gpio))
    , mSCLPin(sclPin)
    , mSDAPin(sdaPin)
{
}

GPIO_I2C::GPIO_I2C(SDRDevice* device, uint8_t sclPin, uint8_t sdaPin)
    : GPIO_I2C(std::make_shared<SDRDevice_GPIORegisters>(device), sclPin, sdaPin)
{
}

OpStatus GPIO_I2C::I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length)
{
    if (offset_len > 4)
        return OpStatus::InvalidValue;
    std::lock_guard<std::mutex> lock(mLock);
    Bus bus(*mGpio, mSCLPin, mSDAPin);
    bus.Start();
    if (!bus.Write(address << 1))
        bus.Fail(OpStatus::NotConnected);
    for (int i = offset_len - 1; i >= 0; --i)
        if (!bus.Write(offset >> (i * 8)))
            bus.Fail(OpStatus::IOFailure);
    for (uint32_t i = 0; i < data_length; ++i)
        if (!bus.Write(data[i]))
            bus.Fail(OpStatus::IOFailure);
    const OpStatus status = Finish(bus);
    if (status == OpStatus::NotConnected)
        return ReportError(status, "GPIO I2C: no device answered at address 0x%02X", address);
    return status;
}

OpStatus GPIO_I2C::I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length)
{
    if (offset_len > 4)
        return OpStatus::InvalidValue;
    std::lock_guard<std::mutex> lock(mLock);
    Bus bus(*mGpio, mSCLPin, mSDAPin);
    if (offset_len > 0)
    {
        bus.Start();
        if (!bus.Write(address << 1))
            bus.Fail(OpStatus::NotConnected);
        for (int i = offset_len - 1; i >= 0; --i)
            if (!bus.Write(offset >> (i * 8)))
                bus.Fail(OpStatus::IOFailure);
    }
    bus.Start(); // a repeated start after the offset
    if (!bus.Write((address << 1) | 1))
        bus.Fail(OpStatus::NotConnected);
    for (uint32_t i = 0; i < data_length; ++i)
        data[i] = bus.Read(i + 1 < data_length);
    const OpStatus status = Finish(bus);
    if (status == OpStatus::NotConnected)
        return ReportError(status, "GPIO I2C: no device answered at address 0x%02X", address);
    return status;
}

} // namespace lime
