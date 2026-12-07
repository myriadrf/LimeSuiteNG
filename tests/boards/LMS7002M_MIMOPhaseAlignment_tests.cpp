#include "boards/LMS7002M_MIMOPhaseAlignment.h"

#include <gtest/gtest.h>

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/SDRConfig.h"
#include "limesuiteng/SDRDevice.h"

#include "tests/externalData.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <optional>
#include <vector>

using namespace lime;

namespace {

/// @brief The configuration of the MIMO Rx channels.
struct MIMOSampleRate {
    double sampleRate;
    uint8_t oversample;
    const char* rxPath; ///< The Rx path name, as the LMS7002M boards name them
    double rxLO;
};

std::ostream& operator<<(std::ostream& os, const MIMOSampleRate& p)
{
    return os << p.sampleRate / 1e6 << " MSps, oversample " << static_cast<int>(p.oversample) << ", " << p.rxPath << " at "
              << p.rxLO / 1e6 << " MHz";
}

/// @brief The largest distance between the angles, each taken modulo the given period (degrees).
double AngleSpread(const std::vector<double>& angles, double period)
{
    double spread = 0;
    for (std::size_t i = 0; i < angles.size(); ++i)
        for (std::size_t j = i + 1; j < angles.size(); ++j)
        {
            const double d = std::fmod(std::abs(angles[i] - angles[j]), period);
            spread = std::max(spread, std::min(d, period - d));
        }
    return spread;
}

} // namespace

namespace lime::testing {

/// @brief Checks the Rx MIMO channels phase alignment of an LMS7002M based SDRDevice
/// Both Rx and both Tx channels of module 0 get enabled, the measurements use the chip's
/// internal loopbacks. LNAH has no internal loopback, its quadrature alignment needs
/// an over the air loopback: antennas on both Rx channels and Tx channel A, which transmits on the Tx
/// path whose antenna range covers the frequency. Without them its tests are skipped.
class LMS7002M_MIMOPhaseAlignment_tests : public ::testing::TestWithParam<MIMOSampleRate>
{
  protected:
    void SetUp() override
    {
        device = DeviceRegistry::makeDevice(std::string{ GetTestDeviceHandleArgument() });
        ASSERT_NE(device, nullptr);
        ASSERT_EQ(device->Init(), OpStatus::Success);

        const auto& rfsoc = device->GetDescriptor().rfSOC;
        ASSERT_GT(rfsoc.size(), moduleIndex);
        if (rfsoc.at(moduleIndex).channelCount < 2)
            GTEST_SKIP() << "the device has less than 2 channels";

        // the Rx path matters for AlignQuadrature(), LMS7002M boards name them the same, but not all of them have all
        const std::vector<std::string>& rxPaths = rfsoc.at(moduleIndex).pathNames.at(TRXDir::Rx);
        const auto rxPath = std::find(rxPaths.begin(), rxPaths.end(), GetParam().rxPath);
        if (rxPath == rxPaths.end())
            GTEST_SKIP() << "the device does not have the " << GetParam().rxPath << " Rx path";

        // LNAH has no internal loopback, Tx A transmits over the air on the Tx path whose antenna covers the frequency
        int txPathIndex = -1;
        if (std::string{ GetParam().rxPath } == "LNAH")
        {
            const std::vector<std::string>& txPaths = rfsoc.at(moduleIndex).pathNames.at(TRXDir::Tx);
            const auto ranges = rfsoc.at(moduleIndex).antennaRange.find(TRXDir::Tx);
            if (ranges != rfsoc.at(moduleIndex).antennaRange.end())
                for (const auto& [name, range] : ranges->second)
                {
                    const auto txPath = std::find(txPaths.begin(), txPaths.end(), name);
                    if (txPath != txPaths.end() && range.min <= GetParam().rxLO && GetParam().rxLO <= range.max)
                        txPathIndex = std::distance(txPaths.begin(), txPath);
                }
        }

        SDRConfig config;
        for (uint8_t ch = 0; ch < 2; ++ch)
        {
            ChannelConfig::Direction& rx = config.channel[ch].rx;
            rx.enabled = true;
            rx.path = std::distance(rxPaths.begin(), rxPath);
            rx.centerFrequency = GetParam().rxLO;
            rx.sampleRate = GetParam().sampleRate;
            rx.oversample = GetParam().oversample;
            rx.calibrate = CalibrationFlag::NONE;

            ChannelConfig::Direction& tx = config.channel[ch].tx;
            tx.enabled = true;
            tx.centerFrequency = GetParam().rxLO + 5e6;
            if (txPathIndex >= 0)
                tx.path = txPathIndex;
            tx.sampleRate = GetParam().sampleRate;
            tx.oversample = GetParam().oversample;
            tx.calibrate = CalibrationFlag::NONE;
        }
        ASSERT_EQ(device->Configure(config, moduleIndex), OpStatus::Success);
        configuration = config;
        alignment = std::make_unique<LMS7002M_MIMOPhaseAlignment>(device, moduleIndex);
        if (!alignment->IsMIMOStreamSupported())
            GTEST_SKIP() << "the device can not stream 2 Rx channels";

        // LNAH has no internal loopback, it needs enough leakage or an over the air loopback (antennas connected)
        if (!LMS7002M_MIMOPhaseAlignment::HasInternalLoopback(alignment->GetRxPathRFE()) &&
            !alignment->MeasureQuadratureOffset().has_value())
        {
            GTEST_SKIP() << "no " << GetParam().rxPath << " signal to align with (" << alignment->GetLastToneSNR()
                         << " dB SNR), it has no internal loopback, connect antennas for an over the air loopback";
        }
    }

    void TearDown() override
    {
        alignment.reset();
        DeviceRegistry::freeDevice(device);
    }

    /// @brief Measures the channels phase offset several times without changing anything in between.
    std::vector<double> MeasureRepeatedly(double toneFrequency, int count)
    {
        std::vector<double> offsets;
        for (int i = 0; i < count; ++i)
        {
            const std::optional<double> offset = alignment->GetPhaseOffset(toneFrequency);
            EXPECT_TRUE(offset.has_value()) << "failed to receive samples";
            if (offset)
                offsets.push_back(*offset);
        }
        return offsets;
    }

    static constexpr uint8_t moduleIndex = 0;
    SDRDevice* device = nullptr;
    SDRConfig configuration;
    std::unique_ptr<LMS7002M_MIMOPhaseAlignment> alignment;
};

/// 2.1: after the RxTSP and LML FIFO resets both channels' RxTSP NCO test signals arrive in the same samples.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignRxTSPMatchesTestSignalSamples)
{
    const std::optional<int> attempts = alignment->AlignRxTSP();
    ASSERT_TRUE(attempts.has_value()) << "the RxTSP NCO test signals of the channels did not match";
    RecordProperty("AlignRxTSPAttempts", *attempts);
}

/// 2.2, 2.3: the CGEN clock state, in which the phase offsets at SampleRate/16 and SampleRate/8 differ as expected for
/// aligned channels, can be found. While nothing is reset the measured offsets stay the same.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignRxRFFindsAlignedState)
{
    const LMS7002M_MIMOPhaseAlignment::RxRFResult result = alignment->AlignRxRF(false);
    const double diff = WrapDegrees(result.offset1 - result.offset2);
    RecordProperty("AlignRxRFAttempts", result.attempts);
    ASSERT_TRUE(result.found) << "no aligned state found in " << result.attempts << " attempts, last offsets " << result.offset1
                              << " and " << result.offset2 << " deg, expected difference " << result.expectedDifference << " +-"
                              << result.tolerance << " deg";
    EXPECT_NEAR(diff, result.expectedDifference, result.tolerance);

    // the device is still in the loopback test configuration with the Tx LO at SampleRate/8
    const double srate = alignment->GetRxSampleRate();
    const std::vector<double> offsets = MeasureRepeatedly(srate / 8.0, 5);
    for (double offset : offsets)
        EXPECT_NEAR(WrapDegrees(offset - result.offset2), 0.0, 1.0) << "the phase offset is not stable";
}

/// The channel phase offset after the alignment does not depend on the clock state the alignment started from.
/// The Tx quadrature generators can still flip 180 degrees between the runs, so the offsets are compared modulo 180.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignRxRFResultIsReproducible)
{
    constexpr int runs = 3;
    std::vector<double> offsets;
    for (int i = 0; i < runs; ++i)
    {
        const LMS7002M_MIMOPhaseAlignment::RxRFResult result = alignment->AlignRxRF(true);
        ASSERT_TRUE(result.found) << "run " << i << ": no aligned state found in " << result.attempts << " attempts";
        offsets.push_back(result.offset1);
        std::cout << "run " << i << ": " << result.attempts << " attempts, offset at SampleRate/16 " << result.offset1
                  << " deg, at SampleRate/8 " << result.offset2 << " deg" << std::endl;
    }
    // one TSP clock (4 CGEN clocks) of misalignment at SampleRate/16 would be several degrees, see AlignRxRF()
    EXPECT_LT(AngleSpread(offsets, 180.0), 3.0);
}

/// 2.4: after aligning the clocks, resetting the Rx quadrature generators brings the channels within 90 degrees.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignQuadratureFindsAlignedState)
{
    const LMS7002M_MIMOPhaseAlignment::RxRFResult rf = alignment->AlignRxRF(true);
    ASSERT_TRUE(rf.found) << "no aligned state found in " << rf.attempts << " attempts";

    const LMS7002M_MIMOPhaseAlignment::QuadratureResult quadrature = alignment->AlignQuadrature(false);
    RecordProperty("AlignQuadratureAttempts", quadrature.attempts);
    ASSERT_TRUE(quadrature.found) << "the channels are still " << quadrature.offset << " deg apart after " << quadrature.attempts
                                  << " attempts";

    // the device is still in the quadrature test configuration
    const double srate = alignment->GetRxSampleRate();
    for (double offset : MeasureRepeatedly(srate / 16.0, 5))
        EXPECT_LE(std::abs(offset), 90.0);
}

/// 2.4: toggling the SXR VCO leaves the Rx quadrature generators 0 or 180 degrees apart at random, AlignQuadrature()
/// brings them back to the same state every time. RstRxIQGen() alone does not always do it, depending on the LO
/// divider and the path it can end in the same state every time, or in either.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignQuadratureUndoesQuadratureFlip)
{
    const LMS7002M_MIMOPhaseAlignment::RxRFResult rf = alignment->AlignRxRF(true);
    ASSERT_TRUE(rf.found) << "no aligned state found in " << rf.attempts << " attempts";

    const LMS7002M_MIMOPhaseAlignment::QuadratureResult first = alignment->AlignQuadrature(false);
    ASSERT_TRUE(first.found) << "the channels are still " << first.offset << " deg apart after " << first.attempts << " attempts";
    const double reference = first.offset;
    const double srate = alignment->GetRxSampleRate();

    constexpr int runs = 10;
    int flips = 0;
    int attempts = 0;
    int vcoToggles = 0;
    for (int i = 0; i < runs; ++i)
    {
        ASSERT_EQ(alignment->ToggleSXRVCO(), OpStatus::Success);
        const std::optional<double> toggled = alignment->GetPhaseOffset(srate / 16.0);
        ASSERT_TRUE(toggled.has_value());
        if (std::abs(WrapDegrees(*toggled - reference)) > 90.0)
            ++flips;

        const LMS7002M_MIMOPhaseAlignment::QuadratureResult quadrature = alignment->AlignQuadrature(false);
        ASSERT_TRUE(quadrature.found) << "run " << i << ": the channels are still " << quadrature.offset << " deg apart after "
                                      << quadrature.attempts << " attempts";
        attempts += quadrature.attempts;
        vcoToggles += quadrature.vcoToggles;
        EXPECT_NEAR(WrapDegrees(quadrature.offset - reference), 0.0, 5.0)
            << "run " << i << ": " << quadrature.offset << " deg, reference " << reference << " deg";
    }
    std::cout << "reference offset " << reference << " deg, the SXR VCO toggle flipped the quadrature " << flips << " of " << runs
              << " times, " << attempts << " measurements and " << vcoToggles << " VCO power cycles to align them" << std::endl;
    RecordProperty("QuadratureFlips", flips);
}

/// When RstRxIQGen() keeps ending in the state that is not the wanted one, AlignQuadrature() power cycles the SXR VCO to
/// get out of it. The wanted state is made the opposite of the one found, so that it is needed at least where
/// RstRxIQGen() is deterministic.
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignQuadratureGetsOutOfStuckReset)
{
    const LMS7002M_MIMOPhaseAlignment::RxRFResult rf = alignment->AlignRxRF(true);
    ASSERT_TRUE(rf.found) << "no aligned state found in " << rf.attempts << " attempts";
    const LMS7002M_MIMOPhaseAlignment::QuadratureResult first = alignment->AlignQuadrature(false);
    ASSERT_TRUE(first.found);

    const double opposite = WrapDegrees(first.offset + 180.0);
    for (double reference : { opposite, first.offset })
    {
        const LMS7002M_MIMOPhaseAlignment::QuadratureResult result = alignment->AlignQuadrature(false, 100, reference);
        ASSERT_TRUE(result.found) << "the channels are still " << result.offset << " deg apart after " << result.attempts
                                  << " attempts, wanted " << reference << " deg";
        EXPECT_NEAR(WrapDegrees(result.offset - reference), 0.0, 5.0);
        std::cout << "wanted " << reference << " deg: " << result.offset << " deg after " << result.attempts << " measurements, "
                  << result.vcoToggles << " VCO power cycles" << std::endl;
    }
}

/// SDRDevice::AlignRxChannelsPhase(): every Configure() leaves the clocks and quadrature generators in a random state,
/// after the alignment the channels phase offset is the same every time. It is measured with the quadrature test
/// configuration on the Rx path in use (Tx A only, so Tx quadrature flips do not matter) and with the RF loopback
/// configuration (both Tx, compared modulo 180).
TEST_P(LMS7002M_MIMOPhaseAlignment_tests, AlignRxChannelsPhaseGivesReproduciblePhase)
{
    constexpr int runs = 4;
    std::vector<double> quadratureOffsets;
    std::vector<double> loopbackOffsets;
    for (int i = 0; i < runs; ++i)
    {
        if (i > 0)
        {
            ASSERT_EQ(device->Configure(configuration, moduleIndex), OpStatus::Success);
        }
        ASSERT_EQ(device->AlignRxChannelsPhase(moduleIndex), OpStatus::Success) << "run " << i;

        // The quadrature first, it stays on the Rx path in use. The RF loopback switches to LNAL and back, which can
        // flip the quadrature generators, it is compared modulo 180.
        const std::optional<double> quadrature = alignment->MeasureQuadratureOffset();
        ASSERT_TRUE(quadrature.has_value());
        const std::optional<double> loopback = alignment->MeasureRxRFOffset();
        ASSERT_TRUE(loopback.has_value());

        std::cout << "run " << i << ": quadrature configuration offset " << *quadrature << " deg, RF loopback offset " << *loopback
                  << " deg" << std::endl;
        quadratureOffsets.push_back(*quadrature);
        loopbackOffsets.push_back(*loopback);
    }
    EXPECT_LT(AngleSpread(quadratureOffsets, 360.0), 3.0);
    EXPECT_LT(AngleSpread(loopbackOffsets, 180.0), 3.0);
}

TEST(LMS7002M_MIMOPhaseAlignment, AlignRxChannelsPhaseRejectsInvalidModule)
{
    SDRDevice* device = DeviceRegistry::makeDevice(std::string{ GetTestDeviceHandleArgument() });
    ASSERT_NE(device, nullptr);
    ASSERT_EQ(device->Init(), OpStatus::Success);
    const uint8_t modules = device->GetDescriptor().rfSOC.size();
    EXPECT_NE(device->AlignRxChannelsPhase(modules), OpStatus::Success);
    // a device that can not stream two Rx channels (LimeSDR-Micro, LimeSDR-Mini) reports it is not supported
    if (!LMS7002M_MIMOPhaseAlignment(device, 0).IsMIMOStreamSupported())
    {
        EXPECT_EQ(device->AlignRxChannelsPhase(0), OpStatus::NotSupported);
    }
    DeviceRegistry::freeDevice(device);
}

INSTANTIATE_TEST_SUITE_P(SampleRates,
    LMS7002M_MIMOPhaseAlignment_tests,
    ::testing::Values(MIMOSampleRate{ 10e6, 2, "LNAL", 450e6 },
        MIMOSampleRate{ 20e6, 2, "LNAL", 450e6 },
        MIMOSampleRate{ 10e6, 8, "LNAL", 450e6 },
        MIMOSampleRate{ 10e6, 2, "LNAL", 900e6 }, // RstRxIQGen() ends in either state
        MIMOSampleRate{ 10e6, 2, "LNAW", 1.8e9 },
        MIMOSampleRate{ 10e6, 2, "LNAW", 2.4e9 }, // RstRxIQGen() (nearly) always ends in the same state
        MIMOSampleRate{ 10e6, 2, "LNAH", 3.5e9 }, // needs an over the air loopback, antennas on Rx A, Rx B and Tx A
        MIMOSampleRate{ 10e6, 2, "LNAH", 3.7e9 }),
    [](const ::testing::TestParamInfo<MIMOSampleRate>& info) {
        return std::to_string(static_cast<int>(info.param.sampleRate / 1e6)) + "MSps_x" +
               std::to_string(static_cast<int>(info.param.oversample)) + "_" + info.param.rxPath + "_" +
               std::to_string(static_cast<int>(info.param.rxLO / 1e6)) + "MHz";
    });

} // namespace lime::testing
