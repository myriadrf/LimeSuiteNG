#include <gtest/gtest.h>

#include "chips/LMS7002M/LMS7002M_Modules.h"
#include "tests/comms/SPI_utilities_tests.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/LMS7002MCSR.h"

#include <memory>
#include <ostream>

using namespace lime;
using namespace lime::testing;

namespace {

constexpr LMS7002M_LPF::GroupDelayModel delayModel{
    .rxLowBand = 740e-3,
    .rxHighBand = 570e-3,
    .txLowBand = 900e-3,
    .txHighBand = 230e-3,
};

class LMS7002M_LPF_Test : public ::testing::Test
{
  protected:
    LMS7002M_LPF_Test()
        : spi(std::make_shared<SPI_emulation>())
        , chip(spi)
    {
        chip.Modify_SPI_Reg_bits(LMS7002MCSR::G_TIA_RFE, 3); // lms7002m_set_rx_lpf() refuses a TIA gain of 0
    }

    /// Sets the Tx filter without the Tx gain calibration, which needs the hardware
    void SetTxCodes(double bandwidth_Hz)
    {
        LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
        ASSERT_EQ(chip.SetTxLPF(bandwidth_Hz, false), OpStatus::Success);
    }

    std::shared_ptr<SPI_emulation> spi;
    LMS7002M chip;
};

} // namespace

TEST_F(LMS7002M_LPF_Test, RxBandwidthRecoveredFromCodes)
{
    LMS7002M_LPF lpf(&chip, TRXDir::Rx, 0, delayModel);
    for (double bandwidth : { 1.5e6, 5e6, 10e6, 20e6, 29e6, 40e6, 80e6, 120e6, 160e6 })
    {
        ASSERT_EQ(lpf.SetBandwidth(bandwidth), OpStatus::Success);
        EXPECT_DOUBLE_EQ(lpf.GetBandwidth(), bandwidth);

        // A second object, e.g. another program, only sees the codes
        LMS7002M_LPF other(&chip, TRXDir::Rx, 0, delayModel);
        double recovered = 0;
        const auto section = other.ReadSection(recovered);
        EXPECT_EQ(section, bandwidth <= 30e6 ? LMS7002M_LPF::Section::RxLowBand : LMS7002M_LPF::Section::RxHighBand);
        EXPECT_NEAR(recovered, bandwidth, 0.02 * bandwidth) << bandwidth;
        EXPECT_DOUBLE_EQ(other.GetBandwidth(), recovered);

        const double k = bandwidth <= 30e6 ? delayModel.rxLowBand : delayModel.rxHighBand;
        EXPECT_NEAR(lpf.GetGroupDelay(), k / bandwidth, 0.02 * k / bandwidth) << bandwidth;
        EXPECT_EQ(lpf.IsEnabled(), TriState::Enabled);
    }
}

TEST_F(LMS7002M_LPF_Test, TxBandwidthRecoveredFromCodes)
{
    LMS7002M_LPF lpf(&chip, TRXDir::Tx, 0, delayModel);
    for (double bandwidth : { 5.3e6, 8e6, 10e6, 15e6, 20e6, 25e6, 30e6, 33e6, 56e6, 80e6, 130e6, 160e6 })
    {
        SetTxCodes(bandwidth);
        double recovered = 0;
        const auto section = lpf.ReadSection(recovered);
        EXPECT_EQ(section, bandwidth <= 33e6 ? LMS7002M_LPF::Section::TxLowBand : LMS7002M_LPF::Section::TxHighBand);
        // the driver truncates the bandwidth to 100 kHz (ladder) or 1 MHz (high band) steps before computing the code
        EXPECT_NEAR(recovered, bandwidth, 0.03 * bandwidth) << bandwidth;

        const double k = bandwidth <= 33e6 ? delayModel.txLowBand : delayModel.txHighBand;
        EXPECT_NEAR(lpf.GetGroupDelay(), k / bandwidth, 0.03 * k / bandwidth) << bandwidth;
        EXPECT_EQ(lpf.IsEnabled(), TriState::Enabled);
    }
}

TEST_F(LMS7002M_LPF_Test, ClampedBandwidthReportsWhatIsSet)
{
    LMS7002M_LPF lpf(&chip, TRXDir::Rx, 0, delayModel);
    ASSERT_EQ(lpf.SetBandwidth(500e3), OpStatus::Success); // below the minimum, the driver sets 1.5 MHz
    EXPECT_NEAR(lpf.GetBandwidth(), 1.5e6, 0.02 * 1.5e6);
}

TEST_F(LMS7002M_LPF_Test, BypassedHasNoBandwidthNorDelay)
{
    LMS7002M_LPF rx(&chip, TRXDir::Rx, 0, delayModel);
    ASSERT_EQ(rx.SetBandwidth(20e6), OpStatus::Success);
    ASSERT_EQ(rx.SetBandwidth(0), OpStatus::Success);
    EXPECT_EQ(rx.GetBandwidth(), 0);
    EXPECT_EQ(rx.GetGroupDelay(), 0);
    EXPECT_EQ(rx.IsEnabled(), TriState::Disabled);

    LMS7002M_LPF tx(&chip, TRXDir::Tx, 0, delayModel);
    SetTxCodes(0);
    EXPECT_EQ(tx.GetBandwidth(), 0);
    EXPECT_EQ(tx.GetGroupDelay(), 0);
    EXPECT_EQ(tx.IsEnabled(), TriState::Disabled);
}

TEST_F(LMS7002M_LPF_Test, DefaultDelayModelIsTypical)
{
    LMS7002M_LPF lpf(&chip, TRXDir::Rx, 0);
    ASSERT_EQ(lpf.SetBandwidth(20e6), OpStatus::Success);
    EXPECT_NEAR(lpf.GetGroupDelay(), LMS7002M_LPFGroupDelayModel().rxLowBand / 20e6, 1e-9);
    EXPECT_GT(lpf.GetGroupDelay(), 0);
}

TEST_F(LMS7002M_LPF_Test, UnknownDelayModelGivesNoDelay)
{
    LMS7002M_LPF lpf(&chip, TRXDir::Rx, 0, LMS7002M_LPFGroupDelayModel{ 0, 0, 0, 0 });
    ASSERT_EQ(lpf.SetBandwidth(20e6), OpStatus::Success);
    EXPECT_DOUBLE_EQ(lpf.GetBandwidth(), 20e6);
    EXPECT_EQ(lpf.GetGroupDelay(), 0);
}

namespace {

struct TIATuning {
    int gain;
    int cfb;
    int rcomp;
    int ccomp;
    bool operator==(const TIATuning&) const = default;
};

std::ostream& operator<<(std::ostream& os, const TIATuning& t)
{
    return os << "G_TIA " << t.gain << " CFB " << t.cfb << " RCOMP " << t.rcomp << " CCOMP " << t.ccomp;
}

TIATuning ReadTIA(LMS7002M& chip)
{
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    return { chip.Get_SPI_Reg_bits(LMS7002MCSR::G_TIA_RFE),
        chip.Get_SPI_Reg_bits(LMS7002MCSR::CFB_TIA_RFE),
        chip.Get_SPI_Reg_bits(LMS7002MCSR::RCOMP_TIA_RFE),
        chip.Get_SPI_Reg_bits(LMS7002MCSR::CCOMP_TIA_RFE) };
}

/// The TIA tuning lms7002m_set_rx_lpf() writes for the bandwidth at the given TIA gain
TIATuning TunedTIA(LMS7002M& chip, int gain, double bandwidth)
{
    LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
    chip.Modify_SPI_Reg_bits(LMS7002MCSR::G_TIA_RFE, gain);
    EXPECT_EQ(chip.SetRxLPF(bandwidth), OpStatus::Success);
    return ReadTIA(chip);
}

} // namespace

TEST_F(LMS7002M_LPF_Test, TIAGainChangeRetunesTIA)
{
    for (double bandwidth : { 4e6, 5e6, 7e6, 10e6, 15e6, 20e6, 29e6, 40e6, 60e6, 100e6, 160e6 })
    {
        const TIATuning gain1 = TunedTIA(chip, 1, bandwidth);
        const TIATuning gain3 = TunedTIA(chip, 3, bandwidth);
        ASSERT_NE(gain1.cfb, gain3.cfb);

        // the generic gain sets G_TIA_RFE 1 for gains >= 0 dB. The gain 3 tuning is truncated, so the converted
        // one can differ from tuning at gain 1 by the 45/14 times larger rounding error.
        ASSERT_EQ(chip.SetGenericRxGain_dB(10, LMS7002M::Channel::ChA), OpStatus::Success);
        const TIATuning converted = ReadTIA(chip);
        EXPECT_EQ(converted.gain, 1);
        EXPECT_NEAR(converted.cfb, gain1.cfb, 2) << bandwidth;
        EXPECT_NEAR(converted.rcomp, gain1.rcomp, 1) << bandwidth;
        EXPECT_NEAR(converted.ccomp, gain1.ccomp, 1) << bandwidth;

        // TIA gain stage: 12 dB is G_TIA_RFE 3, back to exactly the gain 3 tuning
        ASSERT_EQ(chip.SetRFETIA_dB(12, LMS7002M::Channel::ChA), OpStatus::Success);
        EXPECT_EQ(ReadTIA(chip), gain3) << bandwidth;

        // gains 2 and 3 share the tuning
        ASSERT_EQ(chip.SetRFETIA_dB(9, LMS7002M::Channel::ChA), OpStatus::Success);
        EXPECT_EQ(ReadTIA(chip), (TIATuning{ 2, gain3.cfb, gain3.rcomp, gain3.ccomp })) << bandwidth;

        // toggling does not drift
        for (int i = 0; i < 10; ++i)
        {
            ASSERT_EQ(chip.SetGenericRxGain_dB(10, LMS7002M::Channel::ChA), OpStatus::Success);
            EXPECT_EQ(ReadTIA(chip), converted) << bandwidth;
            ASSERT_EQ(chip.SetRFETIA_dB(12, LMS7002M::Channel::ChA), OpStatus::Success);
            EXPECT_EQ(ReadTIA(chip), gain3) << bandwidth;
        }

        // starting from a gain 1 tuning, the first round trip may move it once, then it stays
        TunedTIA(chip, 1, bandwidth);
        ASSERT_EQ(chip.SetRFETIA_dB(12, LMS7002M::Channel::ChA), OpStatus::Success);
        EXPECT_NEAR(ReadTIA(chip).cfb, gain3.cfb, 1) << bandwidth;
        ASSERT_EQ(chip.SetGenericRxGain_dB(10, LMS7002M::Channel::ChA), OpStatus::Success);
        EXPECT_NEAR(ReadTIA(chip).cfb, gain1.cfb, 3) << bandwidth;
    }
}

TEST_F(LMS7002M_LPF_Test, TIAGainChangeKeepsUntunedTIA)
{
    // not changing between gain 1 and gains 2-3 leaves the tuning as it is, e.g. set by another program
    TunedTIA(chip, 3, 20e6);
    {
        LMS7002M::ChannelScope scope(&chip, uint8_t{ 0 });
        chip.Modify_SPI_Reg_bits(LMS7002MCSR::CFB_TIA_RFE, 1000);
    }
    ASSERT_EQ(chip.SetRFETIA_dB(9, LMS7002M::Channel::ChA), OpStatus::Success);
    EXPECT_EQ(ReadTIA(chip).cfb, 1000);
}
