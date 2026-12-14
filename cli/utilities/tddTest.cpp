/**
    @file   tddTest.cpp
    @brief  Streams periodic timestamped Tx bursts with continuous Rx (TDD pattern) and checks both directions:
            Tx underruns/late/loss, Rx loss/overrun, timestamp continuity, and where the Rx samples are zero (gap
            filled), inside or outside the Tx bursts. With half duplex the Rx samples during Tx bursts are expected to
            be zeros, and nowhere else.
*/

#include "limesuiteng/limesuiteng.hpp"
#include "args.hxx"
#include "../common.h"

#include <atomic>
#include <cinttypes>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <thread>
#include <vector>

#ifndef M_PI // <cmath> defines it on MSVC only with _USE_MATH_DEFINES
    #define M_PI 3.14159265358979323846
#endif

using namespace lime;
using namespace std;

static std::atomic<bool> stopRequested{ false };
static void intHandler(int)
{
    stopRequested.store(true);
}

static LogLevel logVerbosity = LogLevel::Warning;
static void LogCallback(LogLevel lvl, const std::string& msg)
{
    if (lvl > logVerbosity)
        return;
    cerr << msg << endl;
}

struct RxCheck {
    int64_t start{ 0 }; ///< timestamp of the first Tx burst
    int64_t period{ 0 };
    int64_t txLen{ 0 };
    int64_t margin{ 0 }; ///< zeros this close to a burst are not counted as unexpected
    int64_t minZeroRun{ 32 }; ///< shorter zero runs can be signal

    int64_t expectedTs{ -1 };
    uint64_t discontinuities{ 0 };
    uint64_t samples{ 0 };
    uint64_t inBurstSamples{ 0 };
    uint64_t inBurstZeros{ 0 };
    uint64_t unexpectedZeros{ 0 }; ///< zeros in runs >= minZeroRun, outside bursts +- margin
    uint64_t unexpectedZeroRuns{ 0 };
    uint64_t burstsWithSignal{ 0 }; ///< bursts during which Rx had any non-zero sample
    uint64_t burstsChecked{ 0 };

    // edges of the zero runs at bursts (gaps), relative to the burst's start and end
    int64_t gapStartMin{ INT64_MAX }, gapStartMax{ INT64_MIN };
    int64_t gapEndMin{ INT64_MAX }, gapEndMax{ INT64_MIN };
    uint64_t gaps{ 0 };
    uint64_t gapZeros{ 0 };

    int64_t zeroRunStart{ -1 };
    bool runOutside{ false }; ///< current zero run has a sample outside bursts +- margin
    int64_t lastBurst{ -1 };
    uint64_t lastBurstNonZero{ 0 };

    /// @brief Position of t relative to the burst pattern, constant until t + length
    void Classify(int64_t t, bool& inBurst, bool& nearBurst, int64_t& burstIndex, int64_t& length) const
    {
        inBurst = nearBurst = false;
        burstIndex = -1;
        const int64_t rel = t - start;
        if (rel < 0)
        {
            nearBurst = rel >= -margin;
            length = nearBurst ? -rel : -margin - rel;
            return;
        }
        const int64_t k = rel / period;
        const int64_t offset = rel - k * period;
        if (offset < txLen)
        {
            inBurst = nearBurst = true;
            burstIndex = k;
            length = txLen - offset;
        }
        else if (offset < txLen + margin)
        {
            nearBurst = true;
            length = txLen + margin - offset;
        }
        else if (offset < period - margin)
            length = period - margin - offset;
        else
        {
            nearBurst = true;
            length = period - offset;
        }
    }

    void EndZeroRun(int64_t t)
    {
        if (zeroRunStart < 0)
            return;
        const int64_t len = t - zeroRunStart;
        if (len >= minZeroRun && runOutside)
        {
            ++unexpectedZeroRuns;
            unexpectedZeros += len;
        }
        else if (len >= minZeroRun)
        {
            const int64_t k = std::max<int64_t>(0, (zeroRunStart - start + margin) / period);
            const int64_t burstBegin = start + k * period;
            const int64_t startOffset = zeroRunStart - burstBegin;
            const int64_t endOffset = t - (burstBegin + txLen);
            gapStartMin = std::min(gapStartMin, startOffset);
            gapStartMax = std::max(gapStartMax, startOffset);
            gapEndMin = std::min(gapEndMin, endOffset);
            gapEndMax = std::max(gapEndMax, endOffset);
            ++gaps;
            gapZeros += len;
        }
        zeroRunStart = -1;
        runOutside = false;
    }

    void Process(const complex16_t* s, uint32_t count, int64_t ts)
    {
        if (expectedTs >= 0 && ts != expectedTs)
            ++discontinuities;
        static_assert(sizeof(complex16_t) == sizeof(uint32_t));
        const uint32_t* w = reinterpret_cast<const uint32_t*>(s);
        uint32_t i = 0;
        while (i < count)
        {
            const int64_t t = ts + i;
            bool inBurst, nearBurst;
            int64_t k, length;
            Classify(t, inBurst, nearBurst, k, length);
            const uint32_t n = std::min<int64_t>(length, count - i);
            if (k != lastBurst && k >= 0)
            {
                if (lastBurst >= 0)
                {
                    ++burstsChecked;
                    if (lastBurstNonZero)
                        ++burstsWithSignal;
                }
                lastBurst = k;
                lastBurstNonZero = 0;
            }
            uint32_t zeros = 0;
            for (uint32_t j = i; j < i + n; ++j)
            {
                if (w[j] == 0)
                {
                    ++zeros;
                    if (zeroRunStart < 0)
                        zeroRunStart = ts + j;
                    runOutside |= !nearBurst;
                }
                else if (zeroRunStart >= 0)
                    EndZeroRun(ts + j);
            }
            if (inBurst)
            {
                inBurstSamples += n;
                inBurstZeros += zeros;
                lastBurstNonZero += n - zeros;
            }
            i += n;
        }
        samples += count;
        expectedTs = ts + count;
    }
};

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser            parser("tddTest - periodic Tx bursts with continuous Rx", "Configure the device first, e.g. with limeConfig.");
    args::HelpFlag                  helpFlag(parser, "help", "This help", {'h', "help"});
    args::ValueFlag<std::string>    deviceFlag(parser, "name", "Specifies which device to use", {'d', "device"});
    args::ValueFlag<double>         periodFlag(parser, "us", "TDD period", {"period"}, 1000, args::Options{});
    args::ValueFlag<double>         txFlag(parser, "us", "Tx burst duration in each period", {"tx"}, 500, args::Options{});
    args::ValueFlag<double>         timeFlag(parser, "s", "Test duration", {"time"}, 5, args::Options{});
    args::ValueFlag<double>         leadFlag(parser, "us", "How far ahead of its time each Tx burst is submitted (default: burst duration + 2 ms)", {"lead"});
    args::ValueFlag<double>         amplitudeFlag(parser, "0..1", "Tx tone amplitude", {"amplitude"}, 0.5, args::Options{});
    args::ValueFlag<int64_t>        marginFlag(parser, "samples", "Zeros this close to a Tx burst are not unexpected", {"margin"}, 2048, args::Options{});
    args::ValueFlag<std::string>    logFlag(parser, "", "Log verbosity: info, warning, error, verbose, debug", {'l', "log"}, "warning", args::Options{});
    // clang-format on

    try
    {
        parser.ParseCLI(argc, argv);
    } catch (args::Help&)
    {
        cout << parser << endl;
        return EXIT_SUCCESS;
    } catch (const std::exception& e)
    {
        cerr << e.what() << endl;
        return EXIT_FAILURE;
    }

    logVerbosity = cli::strToLogLevel(args::get(logFlag));
    SDRDevice* device = cli::ConnectToFilteredOrDefaultDevice(args::get(deviceFlag));
    if (!device)
        return EXIT_FAILURE;
    device->SetMessageLogCallback(LogCallback);
    lime::registerLogHandler(LogCallback);

    const double sampleRate = device->GetSampleRate(0, TRXDir::Rx, 0);
    if (sampleRate <= 0)
    {
        cerr << "Unknown sample rate" << endl;
        return EXIT_FAILURE;
    }
    const int64_t period = std::llround(args::get(periodFlag) * 1e-6 * sampleRate);
    const int64_t txLen = std::llround(args::get(txFlag) * 1e-6 * sampleRate);
    // Transmit() of a long burst takes a good part of its duration, its end must still be in time
    const double leadUs = leadFlag ? args::get(leadFlag) : args::get(txFlag) + 2000;
    const int64_t lead = std::llround(leadUs * 1e-6 * sampleRate);
    const int64_t totalSamples = std::llround(args::get(timeFlag) * sampleRate);
    if (txLen <= 0 || txLen >= period)
    {
        cerr << "Tx burst must be shorter than the period" << endl;
        return EXIT_FAILURE;
    }
    printf("Sample rate %.3f MS/s, period %" PRIi64 " samples, Tx burst %" PRIi64 " samples (%.1f%%), lead %" PRIi64 "\n",
        sampleRate / 1e6,
        period,
        txLen,
        100.0 * txLen / period,
        lead);

    StreamConfig config;
    config.channels.at(TRXDir::Rx).push_back(0);
    config.channels.at(TRXDir::Tx).push_back(0);
    config.format = DataFormat::I16;
    config.linkFormat = DataFormat::I16;
    config.hintSampleRate = sampleRate;

    std::unique_ptr<RFStream> stream = device->StreamCreate(config, 0);
    if (!stream)
    {
        cerr << "Failed to create stream" << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }

    // tone at fs/16
    std::vector<complex16_t> burst(txLen);
    const double amplitude = args::get(amplitudeFlag) * 32767;
    for (int64_t i = 0; i < txLen; ++i)
    {
        const double phase = 2 * M_PI * i / 16;
        burst[i] = complex16_t(std::lround(amplitude * cos(phase)), std::lround(amplitude * sin(phase)));
    }

    RxCheck check;
    check.period = period;
    check.txLen = txLen;
    check.margin = args::get(marginFlag);
    check.start = -1;

    std::atomic<int64_t> rxTimestamp{ -1 };
    std::atomic<int64_t> burstStart{ -1 };
    std::atomic<uint64_t> burstsSent{ 0 };
    std::atomic<uint64_t> burstsShort{ 0 };
    std::atomic<bool> done{ false };

    signal(SIGINT, intHandler);
    stream->Start();

    std::thread txThread([&]() {
        while (burstStart.load() < 0 && !done.load())
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        const int64_t start = burstStart.load();
        for (int64_t k = 0; !done.load(); ++k)
        {
            const int64_t ts = start + k * period;
            if (ts + txLen > start + totalSamples)
                break;
            while (rxTimestamp.load(std::memory_order_relaxed) < ts - lead && !done.load())
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            StreamTxMeta meta{};
            meta.hasTimestamp = true;
            meta.timestamp = Timespec(0, ts, sampleRate);
            meta.flags = StreamTxMeta::StartOfBurst | StreamTxMeta::EndOfBurst;
            const complex16_t* src[1] = { burst.data() };
            const uint32_t sent = stream->Transmit(src, txLen, &meta);
            ++burstsSent;
            if (sent != static_cast<uint32_t>(txLen))
                ++burstsShort;
        }
    });

    const uint32_t chunk = std::max<int64_t>(1024, std::min<int64_t>(period / 4, 65536));
    std::vector<complex16_t> rxBuf(chunk);
    complex16_t* dest[1] = { rxBuf.data() };
    int64_t received = 0;
    int64_t firstTs = -1;
    auto lastReport = std::chrono::steady_clock::now();
    while (!stopRequested.load())
    {
        StreamRxMeta meta{};
        const uint32_t got = stream->Receive(dest, chunk, &meta);
        if (got == 0)
        {
            cerr << "Rx: no samples" << endl;
            break;
        }
        const int64_t ts = meta.timestamp.GetTicks();
        if (firstTs < 0)
        {
            firstTs = ts;
            // first burst 10 ms after the first Rx samples, aligned to the period
            check.start = ((ts + int64_t(0.01 * sampleRate)) / period + 1) * period;
            burstStart.store(check.start);
        }
        check.Process(rxBuf.data(), got, ts);
        rxTimestamp.store(ts + got, std::memory_order_relaxed);
        received += got;
        if (ts + got >= check.start + totalSamples)
            break;

        const auto now = std::chrono::steady_clock::now();
        if (now - lastReport >= std::chrono::seconds(1))
        {
            lastReport = now;
            StreamStats rxs, txs;
            stream->StreamStatus(&rxs, &txs);
            printf("t=%.1fs bursts:%" PRIu64 " | Tx u:%u late:%u l:%u | Rx o:%u l:%u disc:%" PRIu64 " | in-burst zeros %.2f%%, "
                   "unexpected zeros %" PRIu64 " in %" PRIu64 " runs\n",
                double(ts - firstTs) / sampleRate,
                burstsSent.load(),
                txs.underrun,
                txs.late,
                txs.loss,
                rxs.overrun,
                rxs.loss,
                check.discontinuities,
                check.inBurstSamples ? 100.0 * check.inBurstZeros / check.inBurstSamples : 0.0,
                check.unexpectedZeros,
                check.unexpectedZeroRuns);
        }
    }
    done.store(true);
    txThread.join();
    // let the last bursts go out before reading the statistics
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    StreamStats rxs, txs;
    stream->StreamStatus(&rxs, &txs);
    stream->Stop();

    check.EndZeroRun(check.expectedTs);
    printf("\nResult: %" PRIu64 " bursts sent (%" PRIu64 " short), %" PRIi64 " Rx samples\n",
        burstsSent.load(),
        burstsShort.load(),
        received);
    printf("  Tx: underrun %u, late %u, loss %u\n", txs.underrun, txs.late, txs.loss);
    printf("  Rx: overrun %u, loss %u, timestamp discontinuities %" PRIu64 "\n", rxs.overrun, rxs.loss, check.discontinuities);
    printf("  Rx during Tx bursts: %.2f%% zeros, %" PRIu64 " of %" PRIu64 " bursts had non-zero Rx samples\n",
        check.inBurstSamples ? 100.0 * check.inBurstZeros / check.inBurstSamples : 0.0,
        check.burstsWithSignal,
        check.burstsChecked);
    printf("  Rx outside Tx bursts (+-%" PRIi64 "): %" PRIu64 " zeros in %" PRIu64 " runs of >= %" PRIi64 "\n",
        check.margin,
        check.unexpectedZeros,
        check.unexpectedZeroRuns,
        check.minZeroRun);

    if (check.gaps)
        printf("  Rx gaps at bursts: %" PRIu64 ", start %+" PRIi64 "..%+" PRIi64 " from burst start, end %+" PRIi64 "..%+" PRIi64
               " from burst end, %.0f samples on average (burst %" PRIi64 ")\n",
            check.gaps,
            check.gapStartMin,
            check.gapStartMax,
            check.gapEndMin,
            check.gapEndMax,
            double(check.gapZeros) / check.gaps,
            txLen);

    const bool ok = txs.underrun == 0 && txs.late == 0 && txs.loss == 0 && burstsShort.load() == 0 && rxs.overrun == 0 &&
                    rxs.loss == 0 && check.discontinuities == 0 && check.unexpectedZeroRuns == 0;
    printf("%s\n", ok ? "PASS" : "FAIL");

    stream.reset();
    DeviceRegistry::freeDevice(device);
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
