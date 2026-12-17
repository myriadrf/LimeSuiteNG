#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <numbers>
#include <thread>
#include <vector>

#include "limesuiteng/RFStream.h"
#include "limesuiteng/StreamMeta.h"
#include "nlohmann/json.hpp"
#include "streaming/TRXProcessor.h"

using namespace lime;
using namespace std::chrono_literals;

namespace lime::testing {

namespace {

/// Produces a complex tone on every channel, channel c scaled by (c + 1), with continuous sample timestamps.
/// Records the timestamps of the transmitted samples.
class ToneStream : public RFStream
{
  public:
    ToneStream(double sampleRate, double toneHz, double amplitude, std::size_t channels)
        : sampleRate(sampleRate)
        , toneHz(toneHz)
        , amplitude(amplitude)
        , channels(channels)
    {
    }

    uint64_t GetHardwareTimestamp() const override { return ticks; }
    OpStatus Setup(const StreamConfig& cfg) override
    {
        config = cfg;
        return OpStatus::Success;
    }
    const StreamConfig& GetConfig() const override { return config; }
    OpStatus Start() override { return OpStatus::Success; }
    OpStatus StageStart() override { return OpStatus::Success; }
    void Stop() override {}
    void Teardown() override {}
    void StreamStatus(StreamStats* rx, StreamStats* tx) override {}

    uint32_t Receive(complex32f_t* const* samples, uint32_t count, StreamRxMeta* meta) override { return 0; }
    uint32_t Receive(complex12_t* const* samples, uint32_t count, StreamRxMeta* meta) override { return 0; }
    uint32_t Receive(complex16_t* const* samples, uint32_t count, StreamRxMeta* meta) override
    {
        std::this_thread::sleep_for(200us);
        for (uint32_t i = 0; i < count; ++i)
        {
            const double phase = 2 * std::numbers::pi * toneHz * static_cast<double>(ticks + i) / sampleRate;
            for (std::size_t c = 0; c < channels; ++c)
            {
                const double a = amplitude * (c + 1);
                samples[c][i] = complex16_t(std::lround(a * std::cos(phase)), std::lround(a * std::sin(phase)));
            }
        }
        meta->timestamp = Timespec(0, static_cast<int64_t>(ticks), sampleRate);
        meta->hasTimestamp = true;
        ticks += count;
        return count;
    }

    uint32_t Transmit(const complex32f_t* const* samples, uint32_t count, const StreamTxMeta* meta) override { return 0; }
    uint32_t Transmit(const complex12_t* const* samples, uint32_t count, const StreamTxMeta* meta) override { return 0; }
    uint32_t Transmit(const complex16_t* const* samples, uint32_t count, const StreamTxMeta* meta) override
    {
        std::lock_guard lk{ txMutex };
        txTimestamps.push_back(meta->hasTimestamp ? static_cast<int64_t>(meta->timestamp.GetTicks()) : -1);
        return count;
    }

    double sampleRate;
    double toneHz;
    double amplitude;
    std::size_t channels;
    uint64_t ticks{ 0 };
    StreamConfig config;
    std::mutex txMutex;
    std::vector<int64_t> txTimestamps;
};

TRXProcessor::Spectrum WaitForSpectrum(TRXProcessor& processor)
{
    TRXProcessor::Spectrum spectrum;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!processor.GetSpectrum(spectrum) && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
    return spectrum;
}

} // namespace

TEST(TRXProcessor, FrequencyAxisCentersZero)
{
    const auto even = TRXProcessor::FrequencyAxis(8, 8e3);
    EXPECT_DOUBLE_EQ(even.front(), -4e3);
    EXPECT_DOUBLE_EQ(even[4], 0);
    EXPECT_DOUBLE_EQ(even.back(), 3e3);

    const auto odd = TRXProcessor::FrequencyAxis(5, 5e3);
    EXPECT_DOUBLE_EQ(odd.front(), -2e3);
    EXPECT_DOUBLE_EQ(odd[2], 0);
    EXPECT_DOUBLE_EQ(odd.back(), 2e3);
}

TEST(TRXProcessor, FindPeakSkipsDC)
{
    std::vector<float> bins(8, -100);
    bins[4] = 0; // DC
    bins[6] = -20;
    const auto peak = TRXProcessor::FindPeak(bins, 8e3);
    EXPECT_EQ(peak.bin, 6);
    EXPECT_DOUBLE_EQ(peak.frequency, 2e3);
    EXPECT_FLOAT_EQ(peak.amplitude, -20);
    EXPECT_EQ(TRXProcessor::FindPeak(bins, 8e3, false).bin, 4);
}

TEST(TRXProcessor, ToneLevelAndFrequency)
{
    for (auto window : { FFT::WindowFunctionType::NONE, FFT::WindowFunctionType::BLACKMAN_HARRIS })
    {
        const double fs = 1.024e6;
        const double tone = -128e3; // on a bin

        TRXProcessor::Config config;
        config.channels = { 0, 1 };
        config.sampleRate = fs;
        config.fftSize = 1024;

        TRXProcessor processor;
        processor.SetWindowFunction(window);
        processor.SetAverageCount(4);
        // channel 1 is twice as strong
        ASSERT_EQ(processor.Start(std::make_unique<ToneStream>(fs, tone, 32768 / 4, 2), config), OpStatus::Success);
        const TRXProcessor::Spectrum spectrum = WaitForSpectrum(processor);
        processor.Stop();

        ASSERT_GT(spectrum.sequence, 0u);
        ASSERT_EQ(spectrum.bins.size(), 2u);
        EXPECT_EQ(spectrum.averagedFrames, 4u);
        for (std::size_t c = 0; c < 2; ++c)
        {
            const auto peak = TRXProcessor::FindPeak(spectrum.bins[c], fs);
            const double expected = 20 * std::log10(0.25 * (c + 1));
            EXPECT_NEAR(peak.frequency, tone, 1e-6);
            EXPECT_NEAR(peak.amplitude, expected, 0.05);
            // the power within the band holds all of the tone, also with the window's spread
            EXPECT_NEAR(TRXProcessor::ChannelPower(spectrum, c, tone, 20e3), expected, 0.05);
        }
        ASSERT_EQ(spectrum.samples.size(), 2u);
        EXPECT_NEAR(std::abs(spectrum.samples[0][0]), 0.25, 0.01);
    }
}

TEST(TRXProcessor, RecordsSigMF)
{
    const auto base = std::filesystem::temp_directory_path() / "limesuiteng_trxprocessor_test";
    const std::string dataPath = base.string() + ".sigmf-data";
    const std::string metaPath = base.string() + ".sigmf-meta";
    std::filesystem::remove(dataPath);
    std::filesystem::remove(metaPath);

    TRXProcessor::Config config;
    config.channels = { 0, 1 };
    config.sampleRate = 1e6;
    config.centerFrequency = 100e6;
    config.fftSize = 256;
    config.rxBatchSize = 1000;
    config.recordFilename = dataPath; // the extension is dropped
    config.samplesLimit = 4500;
    config.recordSamples = 4500;

    auto stream = std::make_unique<ToneStream>(1e6, 10e3, 1000, 2);
    TRXProcessor processor;
    ASSERT_EQ(processor.Start(std::move(stream), config), OpStatus::Success);
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (processor.IsRunning() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
    EXPECT_FALSE(processor.IsRunning()); // stops at the sample limit
    processor.Stop();

    const auto status = processor.GetStatus();
    EXPECT_TRUE(status.error.empty()) << status.error;
    EXPECT_EQ(status.samplesReceived, 4500u);
    EXPECT_EQ(status.samplesRecorded, 4500u);
    EXPECT_EQ(status.timestampGaps, 0u);

    // interleaved, channel 1 twice channel 0
    std::ifstream data(dataPath, std::ios::binary);
    std::vector<complex16_t> samples(4500 * 2);
    data.read(reinterpret_cast<char*>(samples.data()), samples.size() * sizeof(complex16_t));
    EXPECT_EQ(data.gcount(), static_cast<std::streamsize>(samples.size() * sizeof(complex16_t)));
    EXPECT_EQ(std::filesystem::file_size(dataPath), samples.size() * sizeof(complex16_t));
    EXPECT_EQ(samples[0].real(), 1000);
    EXPECT_EQ(samples[1].real(), 2000);
    EXPECT_NEAR(samples[2 * 4499 + 1].real(), 2 * samples[2 * 4499].real(), 1);

    std::ifstream metaFile(metaPath);
    const auto meta = nlohmann::json::parse(metaFile);
    EXPECT_EQ(meta["global"]["core:datatype"], "ci16_le");
    EXPECT_EQ(meta["global"]["core:num_channels"], 2);
    EXPECT_DOUBLE_EQ(meta["global"]["core:sample_rate"].get<double>(), 1e6);
    ASSERT_EQ(meta["captures"].size(), 1u); // continuous timestamps: a single segment
    EXPECT_EQ(meta["captures"][0]["core:sample_start"], 0);
    EXPECT_DOUBLE_EQ(meta["captures"][0]["core:frequency"].get<double>(), 100e6);

    // Windows does not remove files that are open
    data.close();
    metaFile.close();
    std::filesystem::remove(dataPath);
    std::filesystem::remove(metaPath);
}

TEST(TRXProcessor, RepeaterTimestamps)
{
    TRXProcessor::Config config;
    config.channels = { 0 };
    config.sampleRate = 1e6;
    config.fftSize = 256;
    config.rxBatchSize = 1000;
    config.txSource = TRXProcessor::TxSource::Repeater;
    config.repeaterDelay = 5000;
    config.samplesLimit = 3000;

    auto stream = std::make_unique<ToneStream>(1e6, 10e3, 1000, 1);
    ToneStream* tone = stream.get();
    TRXProcessor processor;
    ASSERT_EQ(processor.Start(std::move(stream), config), OpStatus::Success);
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (processor.IsRunning() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
    {
        // the stream lives until Stop()
        std::lock_guard lk{ tone->txMutex };
        ASSERT_EQ(tone->txTimestamps.size(), 3u);
        for (std::size_t i = 0; i < 3; ++i)
            EXPECT_EQ(tone->txTimestamps[i], static_cast<int64_t>(i * 1000 + 1000 + 5000));
    }
    processor.Stop();
    EXPECT_EQ(processor.GetStatus().samplesTransmitted, 3000u);
}

} // namespace lime::testing
