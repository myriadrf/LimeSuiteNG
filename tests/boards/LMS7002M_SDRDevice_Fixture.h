#ifndef LIMESUITENG_LMS7002M_SDRDEVICE_FIXTURE_H
#define LIMESUITENG_LMS7002M_SDRDEVICE_FIXTURE_H

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/RFStream.h"

#include <vector>

namespace lime::testing {

class LMS7002M_SDRDevice_Fixture : public ::testing::Test
{
  protected:
    LMS7002M_SDRDevice_Fixture();
    LMS7002M_SDRDevice_Fixture(const std::string& deviceHandleHint);

    void SetUp() override;

    void TearDown() override;

    void SetUpDeviceForRxTestPattern(
        ChannelConfig::Direction::TestSignal::Scale scale, ChannelConfig::Direction::TestSignal::Divide divide);

    void SetupStream();
    void DestroySteam();

    /// @brief Checks that the samples hold a single tone of the given frequency and amplitude, using an FFT.
    /// @param samples The received samples, their count has to be a power of two.
    /// @param expectedFrequency The expected tone frequency, as a fraction of the sample rate (-0.5 to 0.5).
    /// @param expectedAmplitudeDBFS The expected tone amplitude, in dB relative to full scale.
    void ExpectTone(const std::vector<complex16_t>& samples, double expectedFrequency, double expectedAmplitudeDBFS);

    void Configure4HalfTestPatternAndReceiveIt();
    void Configure4FullTestPatternAndReceiveIt();
    void Configure8HalfTestPatternAndReceiveIt();
    void Configure8FullTestPatternAndReceiveIt();

  protected:
    std::string deviceHandleHint;
    uint8_t moduleIndex{ 0 };
    bool configValid{ false };

    SDRDevice* device = nullptr;
    std::unique_ptr<RFStream> stream;
};

} // namespace lime::testing

#endif // LIMESUITENG_LMS7002M_SDRDEVICE_FIXTURE_H
