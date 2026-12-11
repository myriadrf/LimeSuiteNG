#include <gtest/gtest.h>

#include "boards/LimeRFE/LimeRFE_Comms.h"
#include "boards/LimeRFE/LimeRFE_Identify.h"

#include <array>
#include <vector>

using namespace lime;

namespace {

/// @brief Answers like the MCU firmware of a product does, on a serial or I2C link.
class FakeMCU : public ILimeRFE_Comms
{
  public:
    enum class Kind { LimeRFE, LimeRFE_8001P, Silent, EmptyBus };

    FakeMCU(Kind kind, Link link)
        : kind(kind)
        , link(link)
    {
    }

    Link GetLink() const override { return link; }

    OpStatus Hello() override
    {
        ++hellos;
        if (link == Link::I2C)
            return OpStatus::NotSupported;
        return helloAnswers ? OpStatus::Success : OpStatus::Timeout;
    }

    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) override
    {
        commands.push_back(request[0]);
        std::vector<uint8_t> answer(length, 0);
        switch (kind)
        {
        case Kind::LimeRFE_8001P:
            // A command byte from 0x80 up starts a 64 byte LMS64C packet: a 16 byte packet is never answered
            if (request[0] >= 0x80 && length != 64)
                return OpStatus::Timeout;
            if (request[0] == 0x11)
                answer = { 1, 2, 1, 1, 1 };
            answer.resize(length);
            break;
        case Kind::LimeRFE:
            if (request[0] == 0xE1)
                answer = { 0xE1, 0x01, 0x10, 1, 1 };
            else
                answer[0] = request[0]; // unknown command: zeros
            answer.resize(length);
            if (link == Link::I2C)
                answer[0] = 0; // the I2C reply does not restore the command byte
            break;
        case Kind::Silent:
            break;
        case Kind::EmptyBus:
            std::fill(answer.begin(), answer.end(), 0xFF);
            break;
        }
        std::copy(answer.begin(), answer.end(), reply);
        return OpStatus::Success;
    }

    Kind kind;
    Link link;
    bool helloAnswers{ true };
    int hellos{};
    std::vector<uint8_t> commands;
};

/// @brief GPIO registers with an open drain I2C bus on pins 6 (SCL) and 7 (SDA), and an I2C slave on it.
class FakeGPIOI2CSlave : public IGPIORegisters
{
  public:
    static constexpr int SCL = 6;
    static constexpr int SDA = 7;

    explicit FakeGPIOI2CSlave(uint8_t address = 0x51)
        : address(address)
    {
    }

    OpStatus GPIORead(uint8_t* buffer, std::size_t count) override
    {
        EXPECT_EQ(count, 1u);
        buffer[0] = (Level(SCL) << SCL) | (Level(SDA) << SDA) | (Level(0) << 0);
        return OpStatus::Success;
    }
    OpStatus GPIOWrite(const uint8_t* buffer, std::size_t count) override
    {
        out = buffer[0];
        Update();
        return OpStatus::Success;
    }
    OpStatus GPIODirRead(uint8_t* buffer, std::size_t count) override
    {
        buffer[0] = dir;
        return OpStatus::Success;
    }
    OpStatus GPIODirWrite(const uint8_t* buffer, std::size_t count) override
    {
        dir = buffer[0];
        Update();
        return OpStatus::Success;
    }

    uint8_t address;
    uint8_t dir{ 0x01 }; ///< pin 0 is an output of something else, driven high
    uint8_t out{ 0x01 };
    std::vector<uint8_t> received;
    std::vector<uint8_t> toSend;
    int starts{};
    int stops{};

  private:
    enum class State { Idle, Address, Write, Read };

    bool Level(int pin) const
    {
        const bool drivenLow = ((dir >> pin) & 1) && !((out >> pin) & 1);
        return !(drivenLow || (pin == SDA && slaveSdaLow));
    }

    void Update()
    {
        const bool scl = Level(SCL);
        const bool sda = Level(SDA);
        if (scl && prevScl && sda != prevSda)
            sda ? OnStop() : OnStart();
        else if (scl && !prevScl)
            OnSclRise(sda);
        else if (!scl && prevScl)
            OnSclFall();
        prevScl = Level(SCL);
        prevSda = Level(SDA);
    }

    void OnStart()
    {
        ++starts;
        state = State::Address;
        bit = 0;
        shift = 0;
        ackSlot = false;
        slaveSdaLow = false;
    }

    void OnStop()
    {
        ++stops;
        state = State::Idle;
        slaveSdaLow = false;
    }

    void OnSclRise(bool sda)
    {
        if (state == State::Idle)
            return;
        if (ackSlot)
        {
            if (state == State::Read)
                masterAcked = !sda;
            return;
        }
        if (state == State::Address || state == State::Write)
        {
            shift = (shift << 1) | (sda ? 1 : 0);
            ++bit;
        }
    }

    void OnSclFall()
    {
        if (state == State::Idle)
            return;
        if (ackSlot)
        {
            ackSlot = false;
            slaveSdaLow = false;
            if (state == State::Read && !masterAcked)
                state = State::Idle;
            else if (state == State::Read || pendingRead)
            {
                state = State::Read;
                pendingRead = false;
                DriveNextByte();
            }
            bit = 0;
            shift = 0;
            return;
        }
        if (state == State::Read)
        {
            ++bit;
            if (bit < 8)
                slaveSdaLow = !((current >> (7 - bit)) & 1);
            else
            {
                slaveSdaLow = false;
                ackSlot = true;
            }
            return;
        }
        if (bit < 8)
            return;
        if (state == State::Address)
        {
            if ((shift >> 1) != address)
            {
                state = State::Idle;
                return;
            }
            pendingRead = shift & 1;
            state = State::Write;
        }
        else
            received.push_back(shift);
        slaveSdaLow = true; // ACK
        ackSlot = true;
    }

    void DriveNextByte()
    {
        current = sendIndex < toSend.size() ? toSend[sendIndex++] : 0xFF;
        bit = 0;
        slaveSdaLow = !(current & 0x80);
    }

    State state{ State::Idle };
    bool prevScl{ true };
    bool prevSda{ true };
    bool slaveSdaLow{};
    bool ackSlot{};
    bool masterAcked{};
    bool pendingRead{};
    int bit{};
    uint8_t shift{};
    uint8_t current{};
    std::size_t sendIndex{};
};

} // namespace

TEST(LimeRFE_Identify, LimeRFE_8001P_OverSerial)
{
    FakeMCU mcu(FakeMCU::Kind::LimeRFE_8001P, ILimeRFE_Comms::Link::Serial);
    LimeRFE_Identity id;
    ASSERT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::Success);
    EXPECT_EQ(id.product, LimeRFE_Product::LimeRFE_8001P);
    EXPECT_EQ(id.firmwareVersion, 2);
    EXPECT_EQ(id.hardwareVersion, 1);
    EXPECT_EQ(mcu.hellos, 1);
    // nothing the LimeRFE-8001P would take as the start of an LMS64C packet
    EXPECT_EQ(mcu.commands, std::vector<uint8_t>{ 0x11 });
}

TEST(LimeRFE_Identify, LimeRFE_OverSerial)
{
    FakeMCU mcu(FakeMCU::Kind::LimeRFE, ILimeRFE_Comms::Link::Serial);
    LimeRFE_Identity id;
    ASSERT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::Success);
    EXPECT_EQ(id.product, LimeRFE_Product::LimeRFE);
    EXPECT_EQ(id.firmwareVersion, 1);
    EXPECT_EQ(id.hardwareVersion, 0x10);
    EXPECT_EQ(mcu.commands, (std::vector<uint8_t>{ 0x11, 0xE1 }));
}

TEST(LimeRFE_Identify, LimeRFE_OverI2C)
{
    FakeMCU mcu(FakeMCU::Kind::LimeRFE, ILimeRFE_Comms::Link::I2C);
    LimeRFE_Identity id;
    ASSERT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::Success);
    EXPECT_EQ(id.product, LimeRFE_Product::LimeRFE);
}

TEST(LimeRFE_Identify, EmptyI2CBus)
{
    FakeMCU mcu(FakeMCU::Kind::EmptyBus, ILimeRFE_Comms::Link::I2C);
    LimeRFE_Identity id;
    EXPECT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::NotConnected);
    EXPECT_EQ(id.product, LimeRFE_Product::Unknown);
}

TEST(LimeRFE_Identify, UnknownBoard)
{
    FakeMCU mcu(FakeMCU::Kind::Silent, ILimeRFE_Comms::Link::Serial);
    LimeRFE_Identity id;
    ASSERT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::Success);
    EXPECT_EQ(id.product, LimeRFE_Product::Unknown);
}

TEST(LimeRFE_Identify, NoHelloNoCommands)
{
    FakeMCU mcu(FakeMCU::Kind::LimeRFE, ILimeRFE_Comms::Link::Serial);
    mcu.helloAnswers = false;
    LimeRFE_Identity id;
    EXPECT_EQ(IdentifyLimeRFE(mcu, id), OpStatus::Timeout);
    EXPECT_TRUE(mcu.commands.empty());
}

TEST(LimeRFE_GPIO_I2C, PacketIsWrittenThenRead)
{
    auto gpio = std::make_shared<FakeGPIOI2CSlave>();
    gpio->toSend = { 0xE1, 0x01, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA5 };
    LimeRFE_I2CComms comms(std::make_shared<GPIO_I2C>(gpio));

    std::array<uint8_t, 16> request{ 0xE1, 0x00, 0x7F, 0x80 };
    std::array<uint8_t, 16> reply{};
    ASSERT_EQ(comms.Transfer(request.data(), reply.data(), request.size()), OpStatus::Success);
    EXPECT_EQ(gpio->received, std::vector<uint8_t>(request.begin(), request.end()));
    EXPECT_EQ(std::vector<uint8_t>(reply.begin(), reply.end()), gpio->toSend);
    EXPECT_EQ(gpio->starts, 2);
    EXPECT_EQ(gpio->stops, 2);
    // the other pins are left as they were, SCL and SDA end released
    EXPECT_EQ(gpio->dir, 0x01);
    EXPECT_EQ(gpio->out & 0x01, 0x01);
}

TEST(LimeRFE_GPIO_I2C, ReadWithOffsetUsesRepeatedStart)
{
    auto gpio = std::make_shared<FakeGPIOI2CSlave>(0x48);
    gpio->toSend = { 0x12, 0x34 };
    GPIO_I2C i2c(gpio);
    uint8_t data[2]{};
    ASSERT_EQ(i2c.I2CRead(0x48, 0x0102, 2, data, 2), OpStatus::Success);
    EXPECT_EQ(gpio->received, (std::vector<uint8_t>{ 0x01, 0x02 }));
    EXPECT_EQ(data[0], 0x12);
    EXPECT_EQ(data[1], 0x34);
    EXPECT_EQ(gpio->starts, 2);
    EXPECT_EQ(gpio->stops, 1);
}

TEST(LimeRFE_GPIO_I2C, NoDeviceAtAddress)
{
    auto gpio = std::make_shared<FakeGPIOI2CSlave>(0x51);
    GPIO_I2C i2c(gpio);
    const uint8_t data = 0xE1;
    EXPECT_EQ(i2c.I2CWrite(0x52, 0, 0, &data, 1), OpStatus::NotConnected);
    EXPECT_TRUE(gpio->received.empty());
    EXPECT_EQ(gpio->stops, 1);
    EXPECT_EQ(gpio->dir, 0x01);
}
