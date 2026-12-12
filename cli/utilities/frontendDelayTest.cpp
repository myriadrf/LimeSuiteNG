#include "limesuiteng/StreamConfig.h"
#include "streaming/StreamComposite.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/StreamMeta.h"
#include "limesuiteng/OpStatus.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <optional>
#include <chrono>
#include <signal.h>
#include <thread>
#include <condition_variable>
#include <mutex>
#include <filesystem>
#include <memory>
#include "args.hxx"

#include "../common.h"
#include "../src/DSP/FFT/FFT.h"
#include "../src/DSP/math/math.h"
#include "../src/utilities/WorkerThread.h"

#define _USE_MATH_DEFINES
#include <math.h>
#ifndef M_PI // <math.h> may already be included without _USE_MATH_DEFINES (MSVC)
    #define M_PI 3.14159265358979323846
#endif

#define USE_GNU_PLOT 1
#ifdef USE_GNU_PLOT
    #include "gnuPlotPipe.h"
#endif

using namespace lime;
using namespace std;

std::mutex globalGnuPlotMutex; // Seems multiple plot pipes can't be used concurrently
bool showPlots = false;

static LogLevel logVerbosity = LogLevel::Error;
static LogLevel strToLogLevel(const std::string_view str)
{
    if ("debug"sv == str)
        return LogLevel::Debug;
    else if ("verbose"sv == str)
        return LogLevel::Verbose;
    else if ("error"sv == str)
        return LogLevel::Error;
    else if ("warning"sv == str)
        return LogLevel::Warning;
    else if ("info"sv == str)
        return LogLevel::Info;
    return LogLevel::Error;
}

static void LogCallback(LogLevel lvl, const std::string& msg)
{
    if (lvl > logVerbosity)
        return;
    cerr << msg << endl;
}

static std::vector<int> ParseIntArray(args::NargsValueFlag<int>& flag)
{
    std::vector<int> numbers;
    for (const auto& number : args::get(flag))
        numbers.push_back(number);
    return numbers;
}

static lime::complex32f_t Chirp(double w1, double w2, double amplitude, double chirpDuration, double time)
{
    double phase = w1 * time + (w2 - w1) * time * time / (2 * chirpDuration);
    return lime::complex32f_t(amplitude * cos(phase), amplitude * sin(phase));
}

static std::vector<lime::complex32f_t> GenerateChirp(double duration, double sampleRate, double w1, double w2)
{
    std::vector<lime::complex32f_t> values;
    double step = 1.0 / sampleRate;
    double angularF = w1 * 2 * M_PI * sampleRate / 2;
    double angularF2 = w2 * 2 * M_PI * sampleRate / 2;
    double amplitude = 0.9;
    for (double t = 0; t <= duration; t += step)
    {
        auto v = Chirp(angularF, angularF2, amplitude, duration, t);
        values.push_back(v);
    }
    return values;
}

static void PlotSamples(const complex32f_t* samples, size_t count, int xoffset = 0)
{
    if (!showPlots)
        return;

    std::vector<float> temp;
    temp.resize(count * 2);
    size_t p = 0;
    for (uint32_t i = 0; i < count; ++i)
    {
        temp[p] = i + xoffset;
        ++p;
        temp[p] = samples[i].real();
        ++p;
    }

    GNUPlotPipe plot;
    plot.writef("set terminal x11\n");
    plot.writef("set yrange[%f:%f]\n", -1.0, 1.0);
    // plot.write("plot '-' with lines, '-' with lines\n");

    // uint32_t i = 0;
    // for (; i < count; ++i)
    //     plot.writef("%i %f\n", i + xoffset, samples[i].real());
    // plot.write("e\n");
    // i = 0;
    // for (; i < count; ++i)
    //     plot.writef("%i %f\n", i + xoffset, samples[i].imag());
    // plot.write("e\n");

    // plot.flush();

    plot.write("plot '-' binary record=");
    plot.writef("%lu", temp.size());
    plot.write(" format='%float' with lines\n");
    plot.writebinary(temp.data(), temp.size() * sizeof(float));
    plot.flush();
}

// static void Plotline(std::vector<double>& samples)
// {
//     if (!showPlots)
//         return;

//     GNUPlotPipe plot;
//     //plot.writef("set yrange[%f:%f]\n", -1.0, 1.0);
//     plot.write("plot '-' with lines, '-' with lines\n");
//     uint32_t i = 0;
//     for (const auto& s : samples)
//         plot.writef("%i %f\n", i++, s);
//     plot.write("e\n");
//     plot.flush();
// }

template<class T> size_t GetMaxElementIndex(const std::vector<T>& values)
{
    size_t maxIndex = 0;
    for (size_t i = 0; i < values.size(); ++i)
    {
        if (values[i] > values[maxIndex])
            maxIndex = i;
    }
    return maxIndex;
}

/// A single Tx burst scheduled at a specific timestamp
struct TxBurst {
    int64_t timestamp;
    std::vector<complex32f_t> samples;
};

class ReceiverThread : public WorkerThread
{
  public:
    ReceiverThread(lime::RFStream* stream, size_t rxSize)
        : stream(stream)
        , rxSize(rxSize)
    {
        rxChannel.resize(rxSize);
    }

    bool Work() override
    {
        StreamRxMeta rxMeta{};
        complex32f_t* rxBuffers[1] = { rxChannel.data() };
        samplesReceived = stream->Receive(rxBuffers, rxSize, &rxMeta);
        return false;
    }

  public:
    lime::RFStream* stream;
    size_t rxSize;
    size_t samplesReceived{ 0 };
    std::vector<complex32f_t> rxChannel;
};

class TransmitterThread : public WorkerThread
{
  public:
    TransmitterThread(lime::RFStream* stream, const std::vector<TxBurst>& bursts)
        : stream(stream)
        , bursts(bursts)
    {
        samplesSent.resize(bursts.size(), 0);
    }

    bool Work() override
    {
        for (size_t i = 0; i < bursts.size(); ++i)
        {
            const TxBurst& burst = bursts[i];
            StreamTxMeta txMeta{};
            txMeta.hasTimestamp = true;
            txMeta.timestamp = Timespec(burst.timestamp);
            txMeta.flags = StreamTxMeta::StartOfBurst | StreamTxMeta::EndOfBurst;
            const complex32f_t* txSamples[1] = { burst.samples.data() };
            samplesSent[i] = stream->Transmit(txSamples, burst.samples.size(), &txMeta);
        }
        return false;
    }

  public:
    lime::RFStream* stream;
    const std::vector<TxBurst>& bursts;
    std::vector<uint32_t> samplesSent;
};

/// Result of one Rx/Tx streaming session
struct StreamRunResult {
    std::vector<complex32f_t> rx; ///< Received samples, index 0 is Rx timestamp 0
    std::vector<uint32_t> samplesSent; ///< Transmit() return value for each burst
    StreamStats txStats;
    StreamStats rxStats;
};

/// Starts the stream, transmits the given bursts while receiving rxCount samples, and stops the stream.
static StreamRunResult RunStream(RFStream* stream, const std::vector<TxBurst>& bursts, size_t rxCount)
{
    StreamRunResult result;
    ReceiverThread rx(stream, rxCount);
    TransmitterThread tx(stream, bursts);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    stream->Start();
    tx.Start();
    rx.Start();

    rx.Wait();
    tx.Wait();

    stream->StreamStatus(&result.rxStats, &result.txStats);
    stream->Stop();

    result.rx = std::move(rx.rxChannel);
    result.rx.resize(rx.samplesReceived);
    result.samplesSent = tx.samplesSent;
    return result;
}

/// Marks first and last samples of the burst with distinct values, makes burst edges easy to spot in plots.
static std::vector<complex32f_t> MakeBurst(const std::vector<complex32f_t>& waveform, float amplitude)
{
    std::vector<complex32f_t> samples(waveform);
    samples.front() = complex32f_t(amplitude, -amplitude);
    if (samples.size() >= 3)
    {
        samples[samples.size() - 2] = complex32f_t(amplitude, -amplitude);
        samples[samples.size() - 1] = complex32f_t(-amplitude, amplitude);
    }
    return samples;
}

static size_t RxSamplesCount(const std::vector<TxBurst>& bursts, double sampleRate)
{
    const TxBurst& last = bursts.back();
    const int64_t txEnd = last.timestamp + last.samples.size();
    // margin for the front end delay itself
    const int64_t margin = std::max<int64_t>(2.2 * sampleRate / 1000, last.samples.size());
    return txEnd + margin;
}

struct BurstLocation {
    int64_t timestamp; ///< Rx timestamp where the burst was found
    double magnitude; ///< Correlation magnitude
};

// Chirp sweep ranges in cycles/sample, and correlation search steps safely under their correlation main lobe widths
constexpr double delayChirpFrequencies[2] = { 0.0025, 0.02 }; // main lobe ~50 samples
constexpr size_t delayChirpCoarseStep = 16;
constexpr double gapChirpFrequencies[2] = { 0.05, 0.2 }; // main lobe ~7 samples, phase changes >= 18 degrees per sample
constexpr size_t gapChirpCoarseStep = 2;

/// @param coarseStep Correlation search step, must be well under the correlation main lobe width (~1/chirp bandwidth).
static BurstLocation FindBurst(
    const std::vector<complex32f_t>& rx, const std::vector<complex32f_t>& reference, int64_t searchFrom, size_t coarseStep)
{
    searchFrom = std::clamp<int64_t>(searchFrom, 0, rx.size());
    const std::vector<complex32f_t> window(rx.begin() + searchFrom, rx.end());
    const CrossCorrelationPeakResult peak = CrossCorrelationPeak(window, reference, coarseStep);
    return { searchFrom + static_cast<int64_t>(peak.lag), peak.magnitude };
}

static bool CheckTxStats(const StreamRunResult& run, const std::vector<TxBurst>& bursts)
{
    bool ok = true;
    for (size_t i = 0; i < bursts.size(); ++i)
    {
        if (run.samplesSent[i] != bursts[i].samples.size())
        {
            std::cerr << "  Tx burst " << i << ": sent " << run.samplesSent[i] << " of " << bursts[i].samples.size() << " samples"
                      << std::endl;
            ok = false;
        }
    }
    if (run.txStats.underrun || run.txStats.late || run.txStats.loss)
        std::cerr << "  Tx stats: underrun " << run.txStats.underrun << ", late " << run.txStats.late << ", loss "
                  << run.txStats.loss << std::endl;
    if (run.txStats.late || run.txStats.loss)
        ok = false;
    return ok;
}

/// @return Sub-sample offset (-0.5..0.5) of the correlation peak around integer lag @p lag: vertex of the parabola
/// through the correlation magnitudes at lag-1, lag and lag+1. The delay chirp's main lobe is ~50 samples wide, smooth
/// enough for the parabola.
static double CorrelationPeakFraction(const std::vector<complex32f_t>& rx, const std::vector<complex32f_t>& reference, int64_t lag)
{
    if (lag < 1 || lag + 1 >= static_cast<int64_t>(rx.size()))
        return 0;
    const auto at = [&](int64_t l) {
        return detail::CrossCorrelationAtLag(rx.data(), rx.size(), reference.data(), reference.size(), static_cast<size_t>(l));
    };
    const double before = at(lag - 1);
    const double peak = at(lag);
    const double after = at(lag + 1);
    const double curvature = before - 2 * peak + after;
    if (curvature >= 0)
        return 0; // not a maximum
    return std::clamp(0.5 * (before - after) / curvature, -0.5, 0.5);
}

/// Transmits a single burst at a known timestamp and measures at which Rx timestamp it is received.
static OpStatus MeasureTimestampDelay(
    RFStream* stream, const std::vector<complex32f_t>& chirp, double sampleRate, int64_t burstStart, int runs)
{
    std::vector<int64_t> offsets;
    std::vector<double> preciseOffsets;
    const std::vector<TxBurst> bursts{ { burstStart, MakeBurst(chirp, 0.8) } };
    const size_t rxCount = RxSamplesCount(bursts, sampleRate);

    for (int r = 0; r < runs; ++r)
    {
        const StreamRunResult run = RunStream(stream, bursts, rxCount);
        if (run.rx.size() != rxCount)
        {
            std::cerr << "Run " << r << ": received only " << run.rx.size() << " of " << rxCount << " samples" << std::endl;
            return OpStatus::Error;
        }
        CheckTxStats(run, bursts);

        PlotSamples(run.rx.data(), run.rx.size());

        // approximate point of the expected data
        const int64_t searchFrom = std::max<int64_t>(0, burstStart - chirp.size() / 8);
        const BurstLocation found = FindBurst(run.rx, chirp, searchFrom, delayChirpCoarseStep);
        PlotSamples(run.rx.data() + searchFrom, std::min<size_t>(chirp.size() * 2.2, run.rx.size() - searchFrom), searchFrom);

        const int64_t diff = found.timestamp - burstStart;
        std::cout << "Run " << r << ": Tx burst @ " << burstStart << " length " << chirp.size() << ", Rx found @ "
                  << found.timestamp << ", samples diff: " << diff << ", time diff: " << int64_t(1e6 * diff / sampleRate)
                  << "us, signal correlation: " << found.magnitude << std::endl;
        offsets.push_back(diff);
        preciseOffsets.push_back(diff + CorrelationPeakFraction(run.rx, chirp, found.timestamp));
    }

    double preciseMean = 0;
    for (double o : preciseOffsets)
        preciseMean += o;
    preciseMean /= preciseOffsets.size();
    std::cout << std::fixed << std::setprecision(2) << "Interpolated samples diff, mean over " << preciseOffsets.size()
              << " runs: " << preciseMean << " (" << 1e9 * preciseMean / sampleRate << " ns)" << std::defaultfloat << std::endl;

    if (offsets.size() > 1)
    {
        const auto [minIt, maxIt] = std::minmax_element(offsets.begin(), offsets.end());
        double mean = 0;
        for (int64_t o : offsets)
            mean += o;
        mean /= offsets.size();
        std::cout << "Samples diff over " << offsets.size() << " runs: min " << *minIt << ", max " << *maxIt << ", mean " << mean
                  << std::endl;
    }
    return OpStatus::Success;
}

struct GapTestConfig {
    std::vector<int64_t> gaps; ///< Gaps to test, in samples
    int runs; ///< Runs per gap, a gap passes only if all runs pass
    int64_t positionTolerance; ///< Allowed deviation of the second burst position, in samples
    double maxError; ///< Maximum normalized error energy of received burst samples against the transmitted waveform
    int64_t segmentLength; ///< Bursts are checked piecewise in segments of this many samples
};

/// How completely a burst was received, compared sample by sample against the transmitted waveform
struct BurstCoverage {
    int64_t missingHead{ 0 }; ///< Samples at the start of the burst that don't match the transmitted waveform
    int64_t missingTail{ 0 }; ///< Samples at the end of the burst that don't match
    int badSegments{ 0 }; ///< Segments whose error exceeds the limit, anywhere in the burst
    double maxError{ 0 }; ///< Worst segment error
};

/// Complex gain of each burst segment: sum(rx * conj(ref)) / sum(|ref|^2)
static std::vector<std::complex<double>> SegmentGains(
    const std::vector<complex32f_t>& rx, const std::vector<complex32f_t>& ref, int64_t position, int64_t segmentLength)
{
    std::vector<std::complex<double>> gains;
    for (int64_t from = 0; from < static_cast<int64_t>(ref.size()); from += segmentLength)
    {
        const int64_t to = std::min<int64_t>(from + segmentLength, ref.size());
        std::complex<double> acc = 0;
        double energy = 0;
        for (int64_t i = from; i < to; ++i)
        {
            const int64_t rxIndex = position + i;
            energy += std::norm(ref[i]);
            if (rxIndex >= 0 && rxIndex < static_cast<int64_t>(rx.size()))
                acc += std::complex<double>(rx[rxIndex]) * std::conj(std::complex<double>(ref[i]));
        }
        gains.push_back(energy > 0 ? acc / energy : 0.0);
    }
    return gains;
}

/// Normalized error of the received samples against the expected ones: |rx - gain * ref|^2 / |gain * ref|^2
static double SampleError(const std::vector<complex32f_t>& rx, int64_t rxIndex, std::complex<double> expected)
{
    if (rxIndex < 0 || rxIndex >= static_cast<int64_t>(rx.size()) || std::norm(expected) == 0)
        return std::numeric_limits<double>::infinity();
    return std::norm(std::complex<double>(rx[rxIndex]) - expected) / std::norm(expected);
}

/// Compares the received burst with the transmitted one scaled by the nominal gain.
/// Matching the complex value, not only the correlation magnitude, matters: the chirp's low frequency start is nearly
/// constant over a segment, so a constant fill value in place of the burst would otherwise look like a match.
static BurstCoverage CheckCoverage(const std::vector<complex32f_t>& rx,
    const std::vector<complex32f_t>& ref,
    int64_t position,
    std::complex<double> nominalGain,
    int64_t segmentLength,
    double maxError)
{
    BurstCoverage coverage;
    const int64_t length = ref.size();

    // segment errors, for pass/fail: averaging over a segment keeps noise from tripping single samples
    for (int64_t from = 0; from < length; from += segmentLength)
    {
        const int64_t to = std::min<int64_t>(from + segmentLength, length);
        double errorEnergy = 0, energy = 0;
        for (int64_t i = from; i < to; ++i)
        {
            const std::complex<double> expected = nominalGain * std::complex<double>(ref[i]);
            const int64_t rxIndex = position + i;
            energy += std::norm(expected);
            errorEnergy += (rxIndex >= 0 && rxIndex < static_cast<int64_t>(rx.size()))
                               ? std::norm(std::complex<double>(rx[rxIndex]) - expected)
                               : std::norm(expected);
        }
        const double error = energy > 0 ? errorEnergy / energy : std::numeric_limits<double>::infinity();
        coverage.maxError = std::max(coverage.maxError, error);
        if (error > maxError)
            ++coverage.badSegments;
    }

    // exact edges: the burst is considered to begin (end) at the first (last) run of matching samples
    constexpr int64_t goodRun = 8;
    const auto isGood = [&](int64_t i) {
        return SampleError(rx, position + i, nominalGain * std::complex<double>(ref[i])) <= maxError;
    };
    const auto findEdge = [&](bool fromHead) -> int64_t {
        int64_t run = 0;
        for (int64_t n = 0; n < length; ++n)
        {
            const int64_t i = fromHead ? n : length - 1 - n;
            run = isGood(i) ? run + 1 : 0;
            if (run == goodRun)
                return n - goodRun + 1;
        }
        return length;
    };
    coverage.missingHead = findEdge(true);
    coverage.missingTail = coverage.missingHead >= length ? 0 : findEdge(false);
    return coverage;
}

static std::string CoverageToString(const BurstCoverage& c)
{
    std::stringstream ss;
    if (c.badSegments == 0 && c.missingHead == 0 && c.missingTail == 0)
        ss << "complete";
    else
    {
        ss << "corrupted";
        if (c.missingHead)
            ss << " head " << c.missingHead;
        if (c.missingTail)
            ss << " tail " << c.missingTail;
        if (c.missingHead == 0 && c.missingTail == 0)
            ss << " in " << c.badSegments << " segments";
    }
    ss << " (max error " << std::fixed << std::setprecision(3) << c.maxError << std::defaultfloat << ")";
    return ss.str();
}

/// Plots the received samples around both bursts, with the bursts' expected edges marked
static void PlotBursts(
    const std::vector<complex32f_t>& rx, int64_t from, int64_t to, const std::vector<int64_t>& edges, const std::string& title)
{
    if (!showPlots)
        return;
    from = std::clamp<int64_t>(from, 0, rx.size());
    to = std::clamp<int64_t>(to, from, rx.size());

    GNUPlotPipe plot;
    plot.writef("set terminal x11\n");
    plot.writef("set title '%s'\n", title.c_str());
    plot.writef("set yrange[%f:%f]\n", -1.0, 1.0);
    plot.writef("set xrange[%li:%li]\n", from, to);
    for (const int64_t edge : edges)
        plot.writef("set arrow from %li, graph 0 to %li, graph 1 nohead dashtype 2 linecolor rgb 'red'\n", edge, edge);
    plot.write("plot '-' with lines title 'I', '-' with lines title '|IQ|'\n");
    for (int64_t i = from; i < to; ++i)
        plot.writef("%li %f\n", i, rx[i].real());
    plot.write("e\n");
    for (int64_t i = from; i < to; ++i)
        plot.writef("%li %f\n", i, std::abs(rx[i]));
    plot.write("e\n");
    plot.flush();
}

/// For each gap, transmits two bursts separated by that gap and checks that both are received whole, the second one
/// at the expected position relative to the first one.
/// The bursts are an up-chirp and a down-chirp (see GenerateTestChirp()), so they can be told apart by correlation
/// even if they overlap or swap, and so that a missing piece at a burst's edge is as visible as anywhere else in it.
static OpStatus MeasureMinimumGap(
    RFStream* stream, const std::vector<complex32f_t>& chirp, double sampleRate, int64_t burstStart, const GapTestConfig& cfg)
{
    std::vector<complex32f_t> downChirp(chirp.size());
    for (size_t i = 0; i < chirp.size(); ++i)
        downChirp[i] = std::conj(chirp[i]);

    const int64_t length = chirp.size();
    std::vector<std::pair<int64_t, bool>> results;

    for (const int64_t gap : cfg.gaps)
    {
        bool gapPassed = true;
        for (int r = 0; r < cfg.runs; ++r)
        {
            const std::vector<TxBurst> bursts{
                { burstStart, chirp },
                { burstStart + length + gap, downChirp },
            };
            const size_t rxCount = RxSamplesCount(bursts, sampleRate);
            const StreamRunResult run = RunStream(stream, bursts, rxCount);

            bool pass = true;
            if (run.rx.size() != rxCount)
            {
                std::cerr << "  received only " << run.rx.size() << " of " << rxCount << " samples" << std::endl;
                pass = false;
            }
            if (!CheckTxStats(run, bursts))
                pass = false;

            const int64_t searchFrom = std::max<int64_t>(0, burstStart - length / 8);
            const BurstLocation first = FindBurst(run.rx, chirp, searchFrom, gapChirpCoarseStep);
            const BurstLocation second = FindBurst(run.rx, downChirp, searchFrom, gapChirpCoarseStep);

            const int64_t delay = first.timestamp - burstStart;
            const int64_t positionError = (second.timestamp - first.timestamp) - (length + gap);
            if (std::abs(positionError) > cfg.positionTolerance)
                pass = false;

            // Check both bursts piecewise where they are expected to be: the 1st where it was found,
            // the 2nd at its scheduled offset from the 1st.
            const int64_t firstPos = first.timestamp;
            const int64_t secondPos = first.timestamp + length + gap;
            const std::vector<std::complex<double>> firstGains = SegmentGains(run.rx, chirp, firstPos, cfg.segmentLength);
            const std::vector<std::complex<double>> secondGains = SegmentGains(run.rx, downChirp, secondPos, cfg.segmentLength);

            // Nominal gain: median of the segment gains of both bursts, robust against some of the segments being corrupted
            std::vector<double> re, im;
            for (const auto* gains : { &firstGains, &secondGains })
            {
                for (const auto& g : *gains)
                {
                    re.push_back(g.real());
                    im.push_back(g.imag());
                }
            }
            std::nth_element(re.begin(), re.begin() + re.size() / 2, re.end());
            std::nth_element(im.begin(), im.begin() + im.size() / 2, im.end());
            const std::complex<double> nominalGain(re[re.size() / 2], im[im.size() / 2]);

            const BurstCoverage firstCoverage =
                CheckCoverage(run.rx, chirp, firstPos, nominalGain, cfg.segmentLength, cfg.maxError);
            const BurstCoverage secondCoverage =
                CheckCoverage(run.rx, downChirp, secondPos, nominalGain, cfg.segmentLength, cfg.maxError);
            if (firstCoverage.badSegments || secondCoverage.badSegments || firstCoverage.missingHead || firstCoverage.missingTail ||
                secondCoverage.missingHead || secondCoverage.missingTail)
                pass = false;

            std::stringstream title;
            title << "gap " << gap << " run " << r << (pass ? " PASS" : " FAIL");
            const int64_t margin = std::max<int64_t>(64, length / 16);
            PlotBursts(run.rx,
                firstPos - margin,
                secondPos + length + margin,
                { firstPos, firstPos + length, secondPos, secondPos + length },
                title.str());

            std::cout << "gap " << std::setw(7) << gap << " (" << std::fixed << std::setprecision(2) << 1e6 * gap / sampleRate
                      << "us) run " << r << std::defaultfloat << ": delay " << delay << ", 2nd burst offset error " << positionError
                      << ", 1st burst " << CoverageToString(firstCoverage) << ", 2nd burst " << CoverageToString(secondCoverage)
                      << std::defaultfloat << " -> " << (pass ? "PASS" : "FAIL") << std::endl;
            gapPassed &= pass;
        }
        results.emplace_back(gap, gapPassed);
    }

    // Minimum gap: smallest gap for which it and every larger tested gap passed
    std::sort(results.begin(), results.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::optional<int64_t> minGap;
    for (const auto& [gap, passed] : results)
    {
        if (!passed)
            break;
        minGap = gap;
    }

    std::cout << "Burst length: " << length << " samples" << std::endl;
    if (minGap)
        std::cout << "Minimum working gap: " << *minGap << " samples (" << 1e6 * *minGap / sampleRate << "us)" << std::endl;
    else
        std::cout << "Minimum working gap: none of the tested gaps passed" << std::endl;

    const auto firstFail = std::find_if(results.begin(), results.end(), [](const auto& r) { return !r.second; });
    if (firstFail != results.end())
    {
        const bool passesBelow = std::any_of(firstFail, results.end(), [](const auto& r) { return r.second; });
        if (passesBelow)
            std::cout << "Note: some gaps below " << firstFail->first
                      << " passed, the hardware may require gaps aligned to its batch size" << std::endl;
    }
    return OpStatus::Success;
}

/// Delay test chirp: triangular envelope, low frequency sweep.
/// Gap test chirp: flat envelope, higher frequency sweep. The triangular envelope has near zero amplitude at the burst
/// edges, and a low frequency sweep is nearly constant over tens of samples, either way missing or substituted samples
/// at a burst's edges (e.g. a held DC value) would be indistinguishable from the real ones.
static std::vector<complex32f_t> GenerateTestChirp(size_t length, bool gapTest)
{
    double fs = 1e6;
    double chirpTime = length / fs;
    if (gapTest)
    {
        auto chirp = GenerateChirp(chirpTime, fs, 2 * gapChirpFrequencies[0], 2 * gapChirpFrequencies[1]);
        chirp.resize(length);
        for (auto& v : chirp)
            v *= 0.7f / 0.9f;
        return chirp;
    }
    auto chirp = GenerateChirp(chirpTime, fs, 2 * delayChirpFrequencies[0], 2 * delayChirpFrequencies[1]);
    chirp.resize(length);

    // triangular envelope
    double c = 0;
    for (size_t i = 0; i < chirp.size(); ++i)
    {
        chirp[i] = complex32f_t(chirp[i].real() * c, chirp[i].imag() * c);
        if (i < chirp.size() / 2)
            c += 2.0 / chirp.size();
        else
            c -= 2.0 / chirp.size();
    }
    return chirp;
}

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser                parser("frontendDelayTest - measure front end timing",
        "Mode 'delay': transmits a burst at a known timestamp and measures at which Rx timestamp it is received.\n"
        "Mode 'gap': transmits two bursts with varying gap between the first one's end and the second one's start, "
        "to find the minimum gap at which the second burst is still transmitted correctly.");
    args::HelpFlag                      helpFlag(parser, "help", "This help", {'h', "help"});

    args::ValueFlag<std::string>        deviceFlag(parser, "name", "Specifies which device to use", {'d', "device"});
    args::NargsValueFlag<int>           chipFlag(parser, "index", "Specify chip index, or index list for aggregation [0,1...]", {'c', "chip"}, args::Nargs{1, static_cast<size_t>(-1)}); // Arg count range [1, size_t::maxValue]

    args::ValueFlag<std::string>        modeFlag(parser, "delay|gap", "Measurement mode", {'m', "mode"}, "delay", args::Options{});
    args::ValueFlag<int64_t>            lengthFlag(parser, "samples", "Transmitted burst length in samples", {'n', "length"}, 512 * 8 + 13, args::Options{});
    args::ValueFlag<int64_t>            startFlag(parser, "samples", "Timestamp of the first Tx burst (default: 1ms worth of samples)", {"start"});
    args::ValueFlag<int>                runsFlag(parser, "count", "Repetitions of each measurement", {'r', "runs"}, 1, args::Options{});

    args::Group                         gapGroup(parser, "Gap mode options:");
    args::NargsValueFlag<int64_t>       gapsFlag(gapGroup, "samples", "Explicit list of gaps to test, overrides the range options", {"gaps"}, args::Nargs{1, static_cast<size_t>(-1)});
    args::ValueFlag<int64_t>            gapMinFlag(gapGroup, "samples", "Smallest gap to test", {"gap-min"}, 0, args::Options{});
    args::ValueFlag<int64_t>            gapMaxFlag(gapGroup, "samples", "Largest gap to test (default: burst length)", {"gap-max"});
    args::ValueFlag<int64_t>            gapStepFlag(gapGroup, "samples", "Gap step", {"gap-step"}, 64, args::Options{});
    args::ValueFlag<int64_t>            toleranceFlag(gapGroup, "samples", "Allowed deviation of the second burst position", {"tolerance"}, 2, args::Options{});
    args::ValueFlag<double>             maxErrorFlag(gapGroup, "ratio", "Maximum error energy of received burst samples against the transmitted ones, relative to signal energy", {"max-error"}, 0.25, args::Options{});
    args::ValueFlag<int64_t>            segmentFlag(gapGroup, "samples", "Length of the segments the bursts are checked in", {"segment"}, 32, args::Options{});

    args::ValueFlag<int64_t>            txonoffset(parser, "samples", "TxOn offset", {"txon"}, 0, args::Options{});
    args::ValueFlag<int64_t>            txoffoffset(parser, "samples", "TxOff offset", {"txoff"}, 0, args::Options{});

    args::ValueFlag<std::string>        logFlag(parser, "", "Log verbosity: info, warning, error, verbose, debug", {'l', "log"}, "error", args::Options{});
    args::Flag plotsFlag(parser, "plot", "Draw information plots", { 'p', "plot" });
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
    showPlots = plotsFlag;

    const std::string mode = args::get(modeFlag);
    if (mode != "delay" && mode != "gap")
    {
        cerr << "Unknown mode: " << mode << endl;
        return EXIT_FAILURE;
    }

    const int64_t burstLength = args::get(lengthFlag);
    if (burstLength < 64)
    {
        cerr << "Burst length must be at least 64 samples" << endl;
        return EXIT_FAILURE;
    }
    const int runs = std::max(1, args::get(runsFlag));

    GapTestConfig gapConfig;
    gapConfig.runs = runs;
    gapConfig.positionTolerance = args::get(toleranceFlag);
    gapConfig.maxError = args::get(maxErrorFlag);
    gapConfig.segmentLength = std::max<int64_t>(1, args::get(segmentFlag));
    if (gapsFlag)
        gapConfig.gaps = args::get(gapsFlag);
    else
    {
        const int64_t gapMin = std::max<int64_t>(0, args::get(gapMinFlag));
        const int64_t gapMax = gapMaxFlag ? args::get(gapMaxFlag) : burstLength;
        const int64_t gapStep = std::max<int64_t>(1, args::get(gapStepFlag));
        for (int64_t gap = gapMax; gap >= gapMin; gap -= gapStep)
            gapConfig.gaps.push_back(gap);
    }
    for (const int64_t gap : gapConfig.gaps)
    {
        if (gap < 0)
        {
            cerr << "Gaps can't be negative" << endl;
            return EXIT_FAILURE;
        }
    }
    if (mode == "gap" && gapConfig.gaps.empty())
    {
        cerr << "No gaps to test" << endl;
        return EXIT_FAILURE;
    }

    const std::string devName = args::get(deviceFlag);

    std::vector<int> chipIndexes = ParseIntArray(chipFlag);

    logVerbosity = strToLogLevel(args::get(logFlag));
    int chipIndex = 0;

    auto handles = DeviceRegistry::enumerate();
    if (handles.size() == 0)
    {
        cerr << "No devices found"sv << endl;
        return EXIT_FAILURE;
    }

    SDRDevice* device = cli::ConnectToFilteredOrDefaultDevice(devName);
    if (!device)
        return EXIT_FAILURE;

    device->SetMessageLogCallback(LogCallback);
    lime::registerLogHandler(LogCallback);

    // if chip index is not specified and device has only one, use it by default
    if (chipIndexes.empty() && device->GetDescriptor().rfSOC.size() == 1)
        chipIndexes.push_back(0);

    float sampleRate = device->GetSampleRate(chipIndex, TRXDir::Rx, 0);
    if (sampleRate <= 0)
        sampleRate = 1e6; // sample rate read-back not available, assign default value

    const int64_t burstStart = startFlag ? args::get(startFlag) : int64_t(sampleRate / 1000); // 1ms
    const std::vector<complex32f_t> chirp = GenerateTestChirp(burstLength, mode == "gap");

    StreamConfig stream;
    stream.channels.at(TRXDir::Rx).push_back(0);
    stream.channels.at(TRXDir::Tx).push_back(0);

    stream.format = DataFormat::F32;
    stream.linkFormat = DataFormat::I12;
    stream.hintSampleRate = device->GetSampleRate(0, TRXDir::Rx, 0);
    stream.extraConfig.txonoffset = args::get(txonoffset);
    stream.extraConfig.txoffoffset = args::get(txoffoffset);
    printf("TDD switch offsets on:%li off:%li\n", stream.extraConfig.txonoffset, stream.extraConfig.txoffoffset);

    std::unique_ptr<RFStream> trx = device->StreamCreate(stream, 0);
    if (!trx)
    {
        cerr << "Failed to create stream" << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }

    OpStatus ret;
    if (mode == "gap")
        ret = MeasureMinimumGap(trx.get(), chirp, sampleRate, burstStart, gapConfig);
    else
        ret = MeasureTimestampDelay(trx.get(), chirp, sampleRate, burstStart, runs);
    if (ret != OpStatus::Success)
        printf("Error\n");

    trx.reset();
    DeviceRegistry::freeDevice(device);
    return ret == OpStatus::Success ? EXIT_SUCCESS : EXIT_FAILURE;
}
