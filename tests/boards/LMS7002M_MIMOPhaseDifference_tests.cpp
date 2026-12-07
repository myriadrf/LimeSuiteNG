#include "boards/LMS7002M_MIMOPhaseAlignment.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using namespace lime;

namespace {

constexpr double pi = 3.14159265358979323846;

std::vector<complex16_t> Tone(std::size_t count, double bin, double phaseDegrees, double amplitude = 10000)
{
    std::vector<complex16_t> samples(count);
    for (std::size_t n = 0; n < count; ++n)
    {
        const double angle = 2 * pi * bin * n / count + phaseDegrees * pi / 180;
        samples[n] = complex16_t(std::lround(amplitude * std::cos(angle)), std::lround(amplitude * std::sin(angle)));
    }
    return samples;
}

} // namespace

TEST(LMS7002M_MIMOPhaseDifference, WrapDegrees)
{
    EXPECT_DOUBLE_EQ(WrapDegrees(0), 0);
    EXPECT_DOUBLE_EQ(WrapDegrees(190), -170);
    EXPECT_DOUBLE_EQ(WrapDegrees(-190), 170);
    EXPECT_DOUBLE_EQ(WrapDegrees(720 + 45), 45);
    EXPECT_DOUBLE_EQ(WrapDegrees(-720 - 45), -45);
}

TEST(LMS7002M_MIMOPhaseDifference, MeasuresPhaseOfChannelBRelativeToA)
{
    constexpr std::size_t count = 4096;
    constexpr double bin = count / 16;
    for (double phase : { -179.0, -90.0, -1.5, 0.0, 30.0, 135.0, 179.0 })
    {
        const auto a = Tone(count, bin, 20);
        const auto b = Tone(count, bin, 20 + phase);
        EXPECT_NEAR(ChannelPhaseDifference(a.data(), b.data(), count, bin), phase, 0.05) << "phase " << phase;
    }
}

TEST(LMS7002M_MIMOPhaseDifference, IgnoresOtherBinsAndAmplitude)
{
    constexpr std::size_t count = 4096;
    constexpr double bin = count / 8;
    auto a = Tone(count, bin, 0, 2000);
    auto b = Tone(count, bin, 60, 12000);
    // a strong DC offset and a tone in another bin on one channel only
    const auto other = Tone(count, count / 16, 0, 8000);
    for (std::size_t n = 0; n < count; ++n)
        a[n] = complex16_t(a[n].real() + other[n].real() + 3000, a[n].imag() + other[n].imag() - 3000);
    EXPECT_NEAR(ChannelPhaseDifference(a.data(), b.data(), count, bin), 60, 0.05);
}

TEST(LMS7002M_MIMOPhaseDifference, SampleDelayShiftsPhaseByToneFrequency)
{
    // one sample of delay on channel B at a tone of SampleRate/16 is -22.5 degrees
    constexpr std::size_t count = 4096;
    constexpr double bin = count / 16;
    const auto a = Tone(count + 1, bin * (count + 1) / count, 0);
    const std::vector<complex16_t> b(a.begin(), a.end() - 1);
    const std::vector<complex16_t> aNow(a.begin() + 1, a.end());
    EXPECT_NEAR(ChannelPhaseDifference(aNow.data(), b.data(), count, bin), -22.5, 0.05);
}

TEST(LMS7002M_MIMOPhaseDifference, ToneSNR)
{
    constexpr std::size_t count = 4096;
    constexpr double bin = count / 16;
    // a clean tone, only the 16-bit rounding as noise
    const auto clean = Tone(count, bin, 0, 10000);
    EXPECT_GT(ToneSNR(clean.data(), count, bin), 80);

    // a tone at the level of a uniform noise, the bin gains the count as processing gain: about 36 dB at 4096
    std::vector<complex16_t> noisy(count);
    uint32_t seed = 1;
    auto noise = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<int>(seed >> 20) - 2048; // -2048..2047, about 1182 rms
    };
    const auto weak = Tone(count, bin, 0, 1182);
    for (std::size_t n = 0; n < count; ++n)
        noisy[n] = complex16_t(weak[n].real() + noise(), weak[n].imag() + noise());
    EXPECT_NEAR(ToneSNR(noisy.data(), count, bin), 10 * std::log10(count / 2.0), 3);

    // only noise, no tone in the bin
    for (std::size_t n = 0; n < count; ++n)
        noisy[n] = complex16_t(noise(), noise());
    EXPECT_LT(ToneSNR(noisy.data(), count, bin), LMS7002M_MIMOPhaseAlignment::minToneSNR);

    // a DC offset is not a tone, and not noise either
    std::vector<complex16_t> dc(count, complex16_t(5000, -3000));
    for (std::size_t n = 0; n < count; ++n)
        dc[n] = complex16_t(dc[n].real() + clean[n].real() / 100, dc[n].imag() + clean[n].imag() / 100);
    EXPECT_GT(ToneSNR(dc.data(), count, bin), 60);
}
