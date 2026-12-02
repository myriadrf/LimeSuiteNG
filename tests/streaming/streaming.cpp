#include "streaming.h"

#include <chrono>
#include <thread>

#include "limesuiteng/limesuiteng.hpp"
#include "limesuiteng/StreamMeta.h"

#include "tests/externalData.h"

using namespace lime;

using namespace std;
using namespace std::literals::string_literals;

namespace lime::testing {

SDRDevice_streaming::SDRDevice_streaming()
    : device(nullptr)
    , channelCount(1)
    , sampleRate(10e6)
    , moduleIndex(0)
{
}

void SDRDevice_streaming::SetUp()
{
    device = DeviceRegistry::makeDevice(std::string{ GetTestDeviceHandleArgument() });
    ASSERT_NE(device, nullptr);

    ASSERT_EQ(device->Init(), OpStatus::Success);

    uint64_t frequencyLO = 1e9;
    uint8_t moduleIndex = 0;

    // RF parameters
    SDRConfig config;
    config.channel[0].rx.enabled = true;
    config.channel[0].rx.centerFrequency = frequencyLO;
    config.channel[0].rx.sampleRate = sampleRate;
    config.channel[0].rx.oversample = 2;
    config.channel[0].rx.lpf = 0;
    config.channel[0].rx.path = 2; // TODO: replace with string names
    config.channel[0].rx.calibrate = CalibrationFlag::NONE;
    config.channel[0].rx.testSignal.enabled = false;

    config.channel[0].tx.enabled = false;
    config.channel[0].tx.sampleRate = sampleRate;
    config.channel[0].tx.oversample = 2;
    config.channel[0].tx.path = 2; // TODO: replace with string names
    config.channel[0].tx.centerFrequency = frequencyLO - 1e6;
    config.channel[0].tx.testSignal.enabled = false;

    ASSERT_EQ(device->Configure(config, moduleIndex), OpStatus::Success);
}

void SDRDevice_streaming::TearDown()
{
    DeviceRegistry::freeDevice(device);
}

TEST_F(SDRDevice_streaming, SetSampleRateIsAccurate)
{
    StreamConfig stream;
    stream.channels[TRXDir::Rx] = { 0 };
    stream.channels[TRXDir::Tx] = { 0 };
    stream.format = DataFormat::I16;
    stream.linkFormat = DataFormat::I12;

    const int samplesBatchSize = 5000;
    complex16_t samplesA[samplesBatchSize];
    complex16_t samplesB[samplesBatchSize];

    complex16_t* rxSamples[2] = { samplesA, samplesB };

    auto rfstream = device->StreamCreate(stream, moduleIndex);
    ASSERT_TRUE(rfstream);
    ASSERT_EQ(rfstream->Start(), OpStatus::Success);

    auto t1 = chrono::high_resolution_clock::now();

    int samplesReceived = 0;
    int samplesRemaining = sampleRate;
    while (samplesRemaining > 0)
    {
        int toRead = samplesRemaining < samplesBatchSize ? samplesRemaining : samplesBatchSize;
        int samplesGot = 0;

        StreamRxMeta rxMeta{};
        samplesGot = rfstream->Receive(rxSamples, toRead, &rxMeta);

        ASSERT_EQ(samplesGot, toRead);

        if (samplesGot != toRead)
            break;
        samplesReceived += samplesGot;
        samplesRemaining -= toRead;
    }
    auto t2 = chrono::high_resolution_clock::now();
    ASSERT_EQ(samplesRemaining, 0);
    ASSERT_EQ(samplesReceived, sampleRate);
    const auto duration{ chrono::duration_cast<chrono::milliseconds>(t2 - t1) };
    bool timeCorrect = chrono::milliseconds(980) < duration && duration < chrono::milliseconds(1020);
    ASSERT_TRUE(timeCorrect);

    //Stop streaming
    rfstream->Stop();
    rfstream.reset();
}

TEST_F(SDRDevice_streaming, RepeatedStartStopWorks)
{
    StreamConfig stream;
    stream.channels[TRXDir::Rx] = { 0 };
    stream.format = DataFormat::I16;
    stream.linkFormat = DataFormat::I12;

    const int samplesBatchSize = 5000;
    complex16_t samplesA[samplesBatchSize];
    complex16_t samplesB[samplesBatchSize];

    complex16_t* rxSamples[2] = { samplesA, samplesB };

    auto rfstream = device->StreamCreate(stream, moduleIndex);
    ASSERT_TRUE(rfstream);
    ASSERT_EQ(rfstream->Start(), OpStatus::Success);

    int samplesReceived = 0;
    int samplesRemaining = samplesBatchSize;
    uint64_t lastTimestamp = 0;
    bool firstRead = true;
    while (samplesRemaining > 0)
    {
        int toRead = samplesRemaining < samplesBatchSize ? samplesRemaining : samplesBatchSize;
        int samplesGot = 0;

        StreamRxMeta rxMeta{};
        samplesGot = rfstream->Receive(rxSamples, toRead, &rxMeta);
        if (firstRead)
        {
            EXPECT_EQ(rxMeta.timestamp.GetTicks(), 0u);
            firstRead = false;
        }

        ASSERT_EQ(samplesGot, toRead);

        if (samplesGot != toRead)
            break;
        samplesReceived += samplesGot;
        samplesRemaining -= toRead;
        EXPECT_GE(rxMeta.timestamp.GetTicks(), lastTimestamp);
        lastTimestamp = rxMeta.timestamp.GetTicks();
    }

    rfstream->Stop();

    ASSERT_EQ(rfstream->Start(), OpStatus::Success);

    samplesReceived = 0;
    samplesRemaining = samplesBatchSize;
    lastTimestamp = 0;
    firstRead = true;
    while (samplesRemaining > 0)
    {
        int toRead = samplesRemaining < samplesBatchSize ? samplesRemaining : samplesBatchSize;
        int samplesGot = 0;

        StreamRxMeta rxMeta{};
        samplesGot = rfstream->Receive(rxSamples, toRead, &rxMeta);
        if (firstRead)
        {
            EXPECT_EQ(rxMeta.timestamp.GetTicks(), 0u);
            firstRead = false;
        }

        ASSERT_EQ(samplesGot, toRead);

        if (samplesGot != toRead)
            break;
        samplesReceived += samplesGot;
        samplesRemaining -= toRead;
        EXPECT_GE(rxMeta.timestamp.GetTicks(), lastTimestamp);
        lastTimestamp = rxMeta.timestamp.GetTicks();
    }
    ASSERT_EQ(samplesRemaining, 0);
    ASSERT_EQ(samplesReceived, samplesBatchSize);

    //Stop streaming
    rfstream->Stop();
    rfstream.reset();
}

TEST_F(SDRDevice_streaming, RepeatedSetupDestroyWorks)
{
    StreamConfig stream;
    stream.channels[TRXDir::Rx] = { 0 };
    stream.format = DataFormat::I16;
    stream.linkFormat = DataFormat::I12;

    const int samplesBatchSize = 5000;
    complex16_t samplesA[samplesBatchSize];
    complex16_t samplesB[samplesBatchSize];

    complex16_t* rxSamples[2] = { samplesA, samplesB };

    auto rfstream = device->StreamCreate(stream, moduleIndex);
    ASSERT_TRUE(rfstream);
    ASSERT_EQ(rfstream->Start(), OpStatus::Success);
    rfstream->Stop();
    rfstream.reset();

    rfstream = device->StreamCreate(stream, moduleIndex);
    ASSERT_TRUE(rfstream);
    ASSERT_EQ(rfstream->Start(), OpStatus::Success);

    auto t1 = chrono::high_resolution_clock::now();

    int samplesReceived = 0;
    int samplesRemaining = sampleRate;
    while (samplesRemaining > 0)
    {
        int toRead = samplesRemaining < samplesBatchSize ? samplesRemaining : samplesBatchSize;
        int samplesGot = 0;

        StreamRxMeta rxMeta{};
        samplesGot = rfstream->Receive(rxSamples, toRead, &rxMeta);

        ASSERT_EQ(samplesGot, toRead);

        if (samplesGot != toRead)
            break;
        samplesReceived += samplesGot;
        samplesRemaining -= toRead;
    }
    auto t2 = chrono::high_resolution_clock::now();
    ASSERT_EQ(samplesRemaining, 0);
    ASSERT_EQ(samplesReceived, sampleRate);
    const auto duration{ chrono::duration_cast<chrono::milliseconds>(t2 - t1) };
    bool timeCorrect = chrono::milliseconds(980) < duration && duration < chrono::milliseconds(1020);
    ASSERT_TRUE(timeCorrect);

    //Stop streaming
    rfstream->Stop();
    rfstream.reset();
}

} // namespace lime::testing
