#include <gtest/gtest.h>

#include "chips/SC1905/SC1905.h"

#include <map>

using namespace lime;

namespace {

/// @brief Message memory and EEPROM as byte maps, special commands answered like the SC1905 does.
class FakeSC1905 : public ISC1905_Comms
{
  public:
    OpStatus MessageMemory(uint16_t address, uint8_t* value, uint8_t bytes, bool isRead, bool eeprom) override
    {
        auto& memory = eeprom ? ee : mm;
        for (uint8_t i = 0; i < bytes; ++i)
        {
            if (isRead)
                value[i] = memory[address + i];
            else
                memory[address + i] = value[i];
        }
        return OpStatus::Success;
    }

    OpStatus SpecialCommand(const std::array<uint8_t, 4>& request, std::array<uint8_t, 4>& reply) override
    {
        lastCommand = request;
        reply = request;
        reply[0] |= 0x80;
        if (request[1] == 0xF3 || request[1] == 0xF4)
            mm[SC1905::MAX_PWR_CLEAR_ONGOING] = 0;
        return OpStatus::Success;
    }

    OpStatus Reset() override
    {
        ++resets;
        return OpStatus::Success;
    }

    std::map<uint16_t, uint8_t> mm;
    std::map<uint16_t, uint8_t> ee;
    std::array<uint8_t, 4> lastCommand{};
    int resets{};
};

} // namespace

TEST(SC1905, ApplyFrequencyWritesHalfMHzBigEndian)
{
    auto comms = std::make_shared<FakeSC1905>();
    SC1905 chip(comms);
    ASSERT_EQ(chip.ApplyFrequency(7, 1950, 2050), OpStatus::Success);
    EXPECT_EQ(comms->mm[SC1905::FREQUENCY_RANGE], 7);
    uint16_t value = 0;
    ASSERT_EQ(chip.ReadBE16(SC1905::MIN_FREQUENCY, value), OpStatus::Success);
    EXPECT_EQ(value, 3900);
    ASSERT_EQ(chip.ReadBE16(SC1905::MAX_FREQUENCY, value), OpStatus::Success);
    EXPECT_EQ(value, 4100);
}

TEST(SC1905, PowerOffsetRoundTrip)
{
    auto comms = std::make_shared<FakeSC1905>();
    SC1905 chip(comms);
    ASSERT_EQ(chip.SetPowerOffset(SC1905::PowerInput::RFFB, -10 * SC1905::PowerStep_dB), OpStatus::Success);
    EXPECT_EQ(comms->ee[SC1905::EE_RFFB_OFFSET], 0xF6); // little endian
    EXPECT_EQ(comms->ee[SC1905::EE_RFFB_OFFSET + 1], 0xFF);
    double offset = 0;
    ASSERT_EQ(chip.GetPowerOffset(SC1905::PowerInput::RFFB, offset), OpStatus::Success);
    EXPECT_DOUBLE_EQ(offset, -10 * SC1905::PowerStep_dB);
}

TEST(SC1905, SpecialCommandSendsItsCode)
{
    auto comms = std::make_shared<FakeSC1905>();
    SC1905 chip(comms);
    ASSERT_EQ(chip.SpecialCommand(SC1905::Command::WriteMaxPowerCalParamB), OpStatus::Success);
    EXPECT_EQ(comms->lastCommand, (std::array<uint8_t, 4>{ 0x10, 0xF6, 0, 0 }));
}

TEST(SC1905, ClearMaxPowerWaitsForTheFlag)
{
    auto comms = std::make_shared<FakeSC1905>();
    comms->mm[SC1905::MAX_PWR_CLEAR_ONGOING] = 1;
    SC1905 chip(comms);
    EXPECT_EQ(chip.ClearMaxPowerCalibration(), OpStatus::Success);
    EXPECT_EQ(comms->lastCommand[1], 0xF4);
}

TEST(SC1905, FirmwareVersionAndRanges)
{
    auto comms = std::make_shared<FakeSC1905>();
    comms->mm[SC1905::FW_VERSION_0] = 0x12;
    comms->mm[SC1905::FW_VERSION_1] = 3;
    comms->mm[SC1905::FW_VERSION_2] = 45;
    SC1905 chip(comms);
    std::string version;
    ASSERT_EQ(chip.GetFirmwareVersion(version), OpStatus::Success);
    EXPECT_EQ(version, "1.2.03.45");
    ASSERT_NE(SC1905::FindFrequencyRange(9), nullptr);
    EXPECT_EQ(SC1905::FindFrequencyRange(9)->max_MHz, 3800);
    EXPECT_EQ(SC1905::FindFrequencyRange(1), nullptr);
}
