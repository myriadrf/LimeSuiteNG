#include "LMS7002M_SDRDevice_Fixture.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/StreamConfig.h"
#include "limesuiteng/StreamMeta.h"
#include "DSP/FFT/FFT.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "tests/externalData.h"

using namespace lime;
using namespace lime::testing;
using namespace std::literals::string_literals;

LMS7002M_SDRDevice_Fixture::LMS7002M_SDRDevice_Fixture()
    : deviceHandleHint()
{
}

LMS7002M_SDRDevice_Fixture::LMS7002M_SDRDevice_Fixture(const std::string& deviceHandleHint)
    : deviceHandleHint(deviceHandleHint)
{
}

void LMS7002M_SDRDevice_Fixture::SetUp()
{
    device = DeviceRegistry::makeDevice(std::string{ GetTestDeviceHandleArgument() });
    ASSERT_NE(device, nullptr);
    ASSERT_EQ(device->Init(), OpStatus::Success);
}

void LMS7002M_SDRDevice_Fixture::TearDown()
{
    if (stream)
        stream->Stop();
    stream.reset();
    DeviceRegistry::freeDevice(device);
}

void LMS7002M_SDRDevice_Fixture::SetUpDeviceForRxTestPattern(
    ChannelConfig::Direction::TestSignal::Scale scale, ChannelConfig::Direction::TestSignal::Divide divide)
{
    SDRConfig deviceConfiguration;
    ChannelConfig::Direction& directionConfiguration = deviceConfiguration.channel[0].rx;
    directionConfiguration.enabled = true;
    directionConfiguration.centerFrequency = 1.4e9;
    directionConfiguration.sampleRate = 30.72e6;
    directionConfiguration.path = 2;
    directionConfiguration.oversample = 2;
    directionConfiguration.lpf = 130e6;
    directionConfiguration.testSignal.enabled = true;
    directionConfiguration.testSignal.dcMode = false;
    directionConfiguration.testSignal.scale = scale;
    directionConfiguration.testSignal.divide = divide;

    ASSERT_EQ(device->Configure(deviceConfiguration, moduleIndex), OpStatus::Success);
}

void LMS7002M_SDRDevice_Fixture::SetupStream()
{
    StreamConfig streamConfiguration;
    streamConfiguration.channels[TRXDir::Rx] = { 0 };
    streamConfiguration.format = DataFormat::I16;

    stream = device->StreamCreate(streamConfiguration, moduleIndex);
    ASSERT_TRUE(stream);
    stream->Start();
}

void LMS7002M_SDRDevice_Fixture::DestroySteam()
{
    stream->Stop();
    stream.reset();
    // device->StreamDestroy(moduleIndex);
}

void LMS7002M_SDRDevice_Fixture::ExpectTone(
    const std::vector<complex16_t>& samples, double expectedFrequency, double expectedAmplitudeDBFS)
{
    const int fftSize = samples.size();
    ASSERT_GT(fftSize, 0);
    ASSERT_EQ(fftSize & (fftSize - 1), 0) << "FFT size has to be a power of two";

    // normalized to the full scale of the 16-bit sample format
    std::vector<complex32f_t> normalized(fftSize);
    std::transform(samples.begin(), samples.end(), normalized.begin(), [](const complex16_t& sample) {
        return complex32f_t{ sample.real() / 32768.0f, sample.imag() / 32768.0f };
    });
    // the window coefficients are amplitude corrected, so a tone keeps its power in its peak bin
    std::vector<float> bins = FFT::Calc(normalized, FFT::WindowFunctionType::BLACKMAN_HARRIS);
    FFT::ConvertToDBFS(bins);

    const int peakBin = std::distance(bins.begin(), std::max_element(bins.begin(), bins.end()));
    const double peakFrequency = (peakBin < fftSize / 2 ? peakBin : peakBin - fftSize) / static_cast<double>(fftSize);
    const float peakDBFS = bins[peakBin];

    // The Blackman-Harris main lobe spans +-4 bins, everything outside of it is a spur
    constexpr int mainLobeHalfWidth = 4;
    float spurDBFS = -150;
    int spurBin = 0;
    for (int i = 0; i < fftSize; ++i)
    {
        int distance = std::abs(i - peakBin);
        distance = std::min(distance, fftSize - distance);
        if (distance > mainLobeHalfWidth && bins[i] > spurDBFS)
        {
            spurDBFS = bins[i];
            spurBin = i;
        }
    }

    EXPECT_NEAR(peakFrequency, expectedFrequency, 1.0 / fftSize) << "tone found in bin " << peakBin;
    EXPECT_NEAR(peakDBFS, expectedAmplitudeDBFS, 1.0) << "tone found in bin " << peakBin;
    EXPECT_LT(spurDBFS, peakDBFS - 40) << "strongest spur in bin " << spurBin << " at " << spurDBFS << " dBFS";
}

TEST_F(LMS7002M_SDRDevice_Fixture, Configure8HalfTestPatternAndReceiveIt)
{
    ASSERT_NO_FATAL_FAILURE(SetUpDeviceForRxTestPattern(
        ChannelConfig::Direction::TestSignal::Scale::Half, ChannelConfig::Direction::TestSignal::Divide::Div8));
    ASSERT_NO_FATAL_FAILURE(SetupStream());

    // the first samples after the stream start can still be settling, analyze only the last ones
    constexpr int samplesToReceive = 16384;
    constexpr int fftSize = 8192;

    std::vector<complex16_t> sampleBuffer(samplesToReceive, complex16_t{ 0, 0 });
    complex16_t* const data = sampleBuffer.data();
    StreamRxMeta meta{};
    const auto actualSamplesReceived{ stream->Receive(&data, samplesToReceive, &meta) };
    EXPECT_EQ(meta.timestamp.GetTicks(), 0u);
    ASSERT_EQ(samplesToReceive, actualSamplesReceived);

    // the NCO test signal is a tone at +SampleRate/8 (Div8) of -6 dBFS amplitude (Half scale)
    const std::vector<complex16_t> analyzed(sampleBuffer.end() - fftSize, sampleBuffer.end());
    ExpectTone(analyzed, 1.0 / 8, 20 * std::log10(0.5));
}
