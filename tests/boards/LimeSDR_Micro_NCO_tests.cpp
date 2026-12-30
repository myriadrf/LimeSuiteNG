#include <gtest/gtest.h>

#include <cstdint>
#include <optional>

#include "boards/LimeSDR_Micro/LimeSDR_Micro_NCO.h"

using namespace lime;

class LimeSDR_Micro_NCO_Test : public ::testing::Test
{
  protected:
    LimeSDR_Micro_NCO MakeNCO()
    {
        return LimeSDR_Micro_NCO(TRXDir::Rx,
            { [this]() { return word; },
                [this](int32_t value) {
                    word = value;
                    return OpStatus::Success;
                },
                [this]() { return rate; } });
    }
    std::optional<int32_t> word{ 0 }; // the VSPA's frequency word
    double rate{ 61.44e6 };
};

TEST_F(LimeSDR_Micro_NCO_Test, FrequencyWord)
{
    auto nco = MakeNCO();
    EXPECT_EQ(nco.SetFrequency(0, rate / 8), OpStatus::Success);
    EXPECT_EQ(word, 0); // not enabled
    EXPECT_EQ(nco.Enable(true), OpStatus::Success);
    EXPECT_EQ(word, 1 << 29);
    EXPECT_EQ(nco.SetFrequency(0, -rate / 8), OpStatus::Success);
    EXPECT_EQ(word, -(1 << 29));
    EXPECT_EQ(nco.SetFrequency(0, rate / 2), OpStatus::Success); // the same as -rate/2
    EXPECT_EQ(word, INT32_MIN);
    EXPECT_EQ(nco.SetFrequency(0, rate * 0.51), OpStatus::OutOfRange);
    EXPECT_EQ(nco.GetFrequency(0), rate / 2);
    EXPECT_EQ(nco.Enable(false), OpStatus::Success);
    EXPECT_EQ(word, 0);
}

TEST_F(LimeSDR_Micro_NCO_Test, Presets)
{
    auto nco = MakeNCO();
    ASSERT_EQ(nco.SetFrequency(3, rate / 4), OpStatus::Success);
    ASSERT_EQ(nco.Enable(true), OpStatus::Success);
    EXPECT_EQ(word, 0);
    EXPECT_EQ(nco.SelectPreset(3), OpStatus::Success);
    EXPECT_EQ(word, 1 << 30);
    EXPECT_EQ(nco.GetSelectedPreset(), 3);
    EXPECT_EQ(nco.SelectPreset(16), OpStatus::OutOfRange);
}

TEST_F(LimeSDR_Micro_NCO_Test, ConverterRateChange)
{
    auto nco = MakeNCO();
    ASSERT_EQ(nco.SetFrequency(0, 10e6), OpStatus::Success);
    ASSERT_EQ(nco.Enable(true), OpStatus::Success);
    rate = 40e6;
    EXPECT_EQ(nco.OnConverterRateChanged(), OpStatus::Success);
    EXPECT_EQ(word, 1 << 30);
    rate = 15e6; // too low for 10 MHz
    EXPECT_EQ(nco.OnConverterRateChanged(), OpStatus::Success);
    EXPECT_EQ(word, 0);
    EXPECT_EQ(nco.IsEnabled(), TriState::Disabled);
}

// The frequency was set by another process
TEST_F(LimeSDR_Micro_NCO_Test, LoadsFrequencyInUse)
{
    word = -(1 << 29);
    auto nco = MakeNCO();
    EXPECT_EQ(nco.IsEnabled(), TriState::Enabled);
    EXPECT_DOUBLE_EQ(nco.GetFrequency(0), -rate / 8);
    EXPECT_EQ(nco.Reset(), OpStatus::Success);
    EXPECT_EQ(word, 0);
}

TEST_F(LimeSDR_Micro_NCO_Test, OldFirmware)
{
    word = std::nullopt;
    auto nco = MakeNCO();
    EXPECT_FALSE(nco.IsAvailable());
    EXPECT_EQ(nco.Reset(), OpStatus::Success);
    EXPECT_EQ(nco.Enable(false), OpStatus::Success);
    ASSERT_EQ(nco.SetFrequency(0, 1e6), OpStatus::Success);
    EXPECT_EQ(nco.Enable(true), OpStatus::NotSupported);
}

TEST_F(LimeSDR_Micro_NCO_Test, PhaseOffsetNotSupported)
{
    auto nco = MakeNCO();
    EXPECT_EQ(nco.SetPhaseOffset(0, 0), OpStatus::Success);
    EXPECT_EQ(nco.SetPhaseOffset(0, 90), OpStatus::NotSupported);
}
