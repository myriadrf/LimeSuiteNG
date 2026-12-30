#include <gtest/gtest.h>

#include "comms/SPI/ISPI.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/LMS7002MCSR.h"
#include "tests/embedded/lms7002m/lms7002m_embedded_tests.h"

#include <memory>

using namespace lime;
using namespace lime::testing;

namespace {

/// Emulates the registers of both channels, with CGEN always locked
class ChipSPI : public ISPI
{
  public:
    ChipSPI() { stub.registers[0][0x008C] = 0x2 << 12; }
    OpStatus Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override
    {
        for (uint32_t i = 0; i < count; ++i)
        {
            // ISPI reads have the address in the low half, the stub expects it in the high half
            const bool isWrite = MOSI[i] & (1u << 31);
            const uint32_t mosi = isWrite ? MOSI[i] : (MOSI[i] & 0x7FFF) << 16;
            uint32_t miso = 0;
            LMS7002M_SPI_STUB::spi16_transact(&mosi, &miso, 1, &stub);
            if (MISO != nullptr)
                MISO[i] = miso;
        }
        return OpStatus::Success;
    }
    LMS7002M_SPI_STUB stub;
};

/// Settings that depend on other settings have to follow their changes
class LMS7002M_Dependencies : public ::testing::Test
{
  protected:
    LMS7002M_Dependencies()
        : chip(std::make_shared<ChipSPI>())
    {
        chip.Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 1);
        for (uint8_t channel : { 0, 1 })
            Set(channel, LMS7002MCSR::G_TIA_RFE, 3);
        for (auto csr : { LMS7002MCSR::GFIR1_BYP_RXTSP,
                 LMS7002MCSR::GFIR2_BYP_RXTSP,
                 LMS7002MCSR::GFIR3_BYP_RXTSP,
                 LMS7002MCSR::GFIR1_BYP_TXTSP,
                 LMS7002MCSR::GFIR2_BYP_TXTSP,
                 LMS7002MCSR::GFIR3_BYP_TXTSP })
        {
            Set(0, csr, 1);
            Set(1, csr, 1);
        }
    }

    int Get(uint8_t channel, LMS7002MCSR csr)
    {
        LMS7002M::ChannelScope scope(&chip, channel);
        return chip.Get_SPI_Reg_bits(csr);
    }

    void Set(uint8_t channel, LMS7002MCSR csr, int value)
    {
        LMS7002M::ChannelScope scope(&chip, channel);
        chip.Modify_SPI_Reg_bits(csr, value);
    }

    double GetNCO(TRXDir dir, uint8_t channel, uint8_t index)
    {
        LMS7002M::ChannelScope scope(&chip, channel);
        return chip.GetNCOFrequency(dir, index);
    }

    void SetNCO(TRXDir dir, uint8_t channel, uint8_t index, double frequency)
    {
        LMS7002M::ChannelScope scope(&chip, channel);
        ASSERT_EQ(chip.SetNCOFrequency(dir, index, frequency), OpStatus::Success);
    }

    /// Rx clock = cgen / 4, Tx clock = cgen / 2^clkhOverClkl
    void SetRate(double cgen, uint8_t interpolation, uint8_t decimation, uint8_t clkhOverClkl)
    {
        ASSERT_EQ(chip.SetInterfaceFrequency(cgen, interpolation, decimation, clkhOverClkl), OpStatus::Success);
    }

    LMS7002M chip;
};

} // namespace

TEST_F(LMS7002M_Dependencies, RxLPFKeepsPGAGain)
{
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    for (int gain : { -12, 0, 5, 19 })
    {
        ASSERT_EQ(chip.SetRBBPGA_dB(gain, LMS7002M::Channel::ChA), OpStatus::Success);
        const int rcc = chip.Get_SPI_Reg_bits(LMS7002MCSR::RCC_CTL_PGA_RBB);
        const int cap = chip.Get_SPI_Reg_bits(LMS7002MCSR::C_CTL_PGA_RBB);
        for (double bandwidth : { 10e6, 60e6, 0.0 })
        {
            ASSERT_EQ(chip.SetRxLPF(bandwidth), OpStatus::Success);
            EXPECT_EQ(chip.GetRBBPGA_dB(LMS7002M::Channel::ChA), gain) << bandwidth;
            EXPECT_EQ(chip.Get_SPI_Reg_bits(LMS7002MCSR::RCC_CTL_PGA_RBB), rcc) << bandwidth;
            EXPECT_EQ(chip.Get_SPI_Reg_bits(LMS7002MCSR::C_CTL_PGA_RBB), cap) << bandwidth;
        }
    }
}

TEST_F(LMS7002M_Dependencies, GenericRxGainSetsPGACompensation)
{
    for (int gain = -12; gain <= 50; ++gain)
    {
        ASSERT_EQ(chip.SetGenericRxGain_dB(gain, LMS7002M::Channel::ChA), OpStatus::Success);
        const int pga = Get(0, LMS7002MCSR::G_PGA_RBB);
        EXPECT_EQ(Get(0, LMS7002MCSR::C_CTL_PGA_RBB), pga < 8 ? 3 : pga < 13 ? 2 : pga < 21 ? 1 : 0) << pga;
        EXPECT_EQ(chip.GetGenericRxGain_dB(LMS7002M::Channel::ChA), gain);
    }
}

TEST_F(LMS7002M_Dependencies, SampleRateChangeKeepsNCOFrequencies)
{
    SetRate(160e6, 2, 2, 2);
    SetNCO(TRXDir::Rx, 0, 0, 1e6);
    SetNCO(TRXDir::Rx, 0, 15, 3.3e6);
    SetNCO(TRXDir::Rx, 1, 1, 2e6);
    SetNCO(TRXDir::Tx, 1, 2, 4e6);

    // the last one changes the Tx clock only by its divider
    struct {
        double cgen;
        uint8_t interpolation, clkhOverClkl;
    } const rates[] = { { 80e6, 2, 2 }, { 640e6, 3, 1 }, { 640e6, 4, 0 }, { 160e6, 2, 2 } };
    for (const auto& rate : rates)
    {
        SetRate(rate.cgen, rate.interpolation, 2, rate.clkhOverClkl);
        EXPECT_NEAR(GetNCO(TRXDir::Rx, 0, 0), 1e6, 1) << rate.cgen;
        EXPECT_NEAR(GetNCO(TRXDir::Rx, 0, 15), 3.3e6, 1) << rate.cgen;
        EXPECT_NEAR(GetNCO(TRXDir::Rx, 1, 1), 2e6, 1) << rate.cgen;
        EXPECT_NEAR(GetNCO(TRXDir::Tx, 1, 2), 4e6, 1) << rate.cgen;
        EXPECT_EQ(GetNCO(TRXDir::Rx, 0, 3), 0);
    }

    ASSERT_EQ(chip.SetFrequencyCGEN(320e6), OpStatus::Success);
    EXPECT_NEAR(GetNCO(TRXDir::Rx, 0, 0), 1e6, 1);
}

TEST_F(LMS7002M_Dependencies, UnreachableAndNegativeNCOFrequencies)
{
    SetRate(160e6, 2, 2, 2); // Rx clock 40 MHz
    SetNCO(TRXDir::Rx, 0, 0, 15e6);
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    const uint16_t unreachable = chip.SPI_read(0x0442);
    chip.SPI_write(0x0444, 0xF000); // -1/16 of the clock
    chip.SPI_write(0x0445, 0);
    SetRate(80e6, 2, 2, 2);
    EXPECT_EQ(chip.SPI_read(0x0442), unreachable);
    EXPECT_NEAR(chip.SPI_read(0x0444) << 16 | chip.SPI_read(0x0445), static_cast<int>(0xE0000000), 256);
}

TEST_F(LMS7002M_Dependencies, RedesignKeepsBypassedGFIR)
{
    SetRate(80e6, 0, 0, 2);
    ASSERT_EQ(chip.SetGFIRFilter(TRXDir::Rx, LMS7002M::Channel::ChA, true, 3e6), OpStatus::Success);
    Set(0, LMS7002MCSR::GFIR2_BYP_RXTSP, 1);
    SetRate(160e6, 2, 2, 2);
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR1_L_RXTSP), 7);
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR1_BYP_RXTSP), 0);
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR2_BYP_RXTSP), 1);
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR3_BYP_RXTSP), 0);
}

TEST_F(LMS7002M_Dependencies, SampleRateChangeKeepsNCOPhaseOffsets)
{
    SetRate(160e6, 2, 2, 2);
    SetNCO(TRXDir::Rx, 0, 0, 1e6);
    SetNCO(TRXDir::Rx, 0, 1, 2e6); // in the phase mode these registers are two phase offsets
    Set(0, LMS7002MCSR::MODE_RX, 1);
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    const uint16_t offset = chip.SPI_read(0x0444);
    SetRate(80e6, 2, 2, 2);
    EXPECT_NEAR(chip.GetNCOFrequency(TRXDir::Rx, 0), 1e6, 1);
    EXPECT_EQ(chip.SPI_read(0x0444), offset);
}

TEST_F(LMS7002M_Dependencies, SampleRateChangeRedesignsGFIR)
{
    auto coefficients = [this]() {
        LMS7002M::ChannelScope scope(&chip, uint8_t{ 1 });
        std::array<double, 120> values;
        EXPECT_EQ(chip.GetGFIRCoefficients(TRXDir::Rx, 2, values.data(), values.size()), OpStatus::Success);
        return values;
    };

    SetRate(80e6, 0, 0, 2); // Rx clock 20 MHz, 10 MS/s
    ASSERT_EQ(chip.SetGFIRFilter(TRXDir::Rx, LMS7002M::Channel::ChB, true, 3e6), OpStatus::Success);
    const auto expected = coefficients();
    const int expectedL = Get(1, LMS7002MCSR::GFIR3_L_RXTSP);

    SetRate(160e6, 2, 2, 2); // 5 MS/s
    EXPECT_EQ(Get(1, LMS7002MCSR::GFIR1_L_RXTSP), 7);
    EXPECT_EQ(Get(1, LMS7002MCSR::GFIR3_N_RXTSP), 7);
    EXPECT_NE(coefficients(), expected);

    SetRate(40e6, 2, 2, 2); // 1.25 MS/s, too low for the filter
    EXPECT_EQ(Get(1, LMS7002MCSR::GFIR3_BYP_RXTSP), 1);

    SetRate(80e6, 0, 0, 2);
    EXPECT_EQ(Get(1, LMS7002MCSR::GFIR3_BYP_RXTSP), 0);
    EXPECT_EQ(Get(1, LMS7002MCSR::GFIR3_L_RXTSP), expectedL);
    // coefficients past the used ones are left over from the longer filter
    const auto result = coefficients();
    for (int bank = 0; bank < 15; ++bank)
        for (int i = 0; i <= expectedL; ++i)
            EXPECT_EQ(result[bank * 8 + i], expected[bank * 8 + i]) << bank << "," << i;
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR3_BYP_RXTSP), 1) << "the other channel's filter is not in use";
}

TEST_F(LMS7002M_Dependencies, DisabledOrCustomGFIRIsLeftAlone)
{
    SetRate(80e6, 0, 0, 2);
    ASSERT_EQ(chip.SetGFIRFilter(TRXDir::Rx, LMS7002M::Channel::ChA, true, 3e6), OpStatus::Success);
    ASSERT_EQ(chip.SetGFIRFilter(TRXDir::Rx, LMS7002M::Channel::ChA, false, 0), OpStatus::Success);
    SetRate(160e6, 2, 2, 2);
    EXPECT_EQ(Get(0, LMS7002MCSR::GFIR1_BYP_RXTSP), 1);

    ASSERT_EQ(chip.SetGFIRFilter(TRXDir::Rx, LMS7002M::Channel::ChA, true, 3e6), OpStatus::Success);
    const std::array<double, 5> custom{ 0.1, 0.2, 0.3, 0.2, 0.1 };
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    ASSERT_EQ(chip.SetGFIRCoefficients(TRXDir::Rx, 0, custom.data(), custom.size()), OpStatus::Success);
    const uint16_t first = chip.SPI_read(0x0480);
    SetRate(80e6, 0, 0, 2);
    EXPECT_EQ(chip.SPI_read(0x0480), first);
}
