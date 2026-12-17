#include "TRXProcessor.h"

#include "limesuiteng/Logger.h"
#include "limesuiteng/RFStream.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/StreamMeta.h"
#include "limesuiteng/Timespec.h"

#include "kiss_fft.h"
#include "nlohmann/json.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>

using namespace std::literals::string_literals;

namespace lime {

namespace {

int64_t SteadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string TimespecToUTCString(int64_t seconds, double fracSeconds)
{
    std::time_t sec = static_cast<std::time_t>(seconds);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &sec);
#else
    gmtime_r(&sec, &tm);
#endif
    char buf[64];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", &tm);
    char frac[16];
    std::snprintf(frac, sizeof(frac), ".%09luZ", static_cast<unsigned long>(fracSeconds * 1e9));
    return std::string(buf) + frac;
}

} // namespace

/// Writes the received samples as a SigMF recording: interleaved ci16_le samples, and a capture segment at every
/// timestamp discontinuity.
struct TRXProcessor::Recorder {
    std::string basePath;
    std::ofstream data;
    nlohmann::json captures = nlohmann::json::array();
    std::vector<complex16_t> interleaved;
    double sampleRate{ 0 };
    double centerFrequency{ 0 };
    std::size_t channelCount{ 0 };
    TimestampType timestampType{ TimestampType::SAMPLE_TICKS };
    double expectedTime{ NAN };
    uint64_t written{ 0 };

    OpStatus Open(const std::string& path, std::size_t channels)
    {
        basePath = path;
        for (const char* ext : { ".sigmf-data", ".sigmf-meta" })
        {
            const std::string e{ ext };
            if (basePath.size() > e.size() && basePath.compare(basePath.size() - e.size(), e.size(), e) == 0)
                basePath.resize(basePath.size() - e.size());
        }
        channelCount = channels;
        data.open(basePath + ".sigmf-data", std::ofstream::out | std::ofstream::binary);
        if (!data)
            return ReportError(OpStatus::IOFailure, "Failed to open Rx output file: %s.sigmf-data", basePath.c_str());
        return OpStatus::Success;
    }

    bool Write(const complex16_t* const* samples, uint32_t count, const Timespec& timestamp)
    {
        const double time = timestamp.GetRealSeconds();
        // a gap of more than half a sample starts a new capture segment
        if (std::isnan(expectedTime) || std::fabs(time - expectedTime) > 0.5 / sampleRate)
        {
            nlohmann::json capture{ { "core:sample_start", written } };
            if (centerFrequency > 0)
                capture["core:frequency"] = centerFrequency;
            if (timestampType == TimestampType::UNIX_EPOCH)
                capture["core:datetime"] = TimespecToUTCString(timestamp.GetSeconds(), timestamp.GetFracSeconds());
            captures.push_back(std::move(capture));
        }
        expectedTime = time + count / sampleRate;

        if (channelCount == 1)
            data.write(reinterpret_cast<const char*>(samples[0]), count * sizeof(complex16_t));
        else
        {
            interleaved.resize(count * channelCount);
            std::size_t dest = 0;
            for (uint32_t s = 0; s < count; ++s)
                for (std::size_t c = 0; c < channelCount; ++c)
                    interleaved[dest++] = samples[c][s];
            data.write(reinterpret_cast<const char*>(interleaved.data()), dest * sizeof(complex16_t));
        }
        written += count;
        return static_cast<bool>(data);
    }

    OpStatus Close()
    {
        data.close();
        if (!data)
            return ReportError(OpStatus::IOFailure, "Failed to write Rx output file: %s.sigmf-data", basePath.c_str());

        nlohmann::json meta = { { "global",
                                    { { "core:datatype", "ci16_le" },
                                        { "core:num_channels", channelCount },
                                        { "core:sample_rate", sampleRate },
                                        { "core:version", "1.0.0" },
                                        { "core:recorder", "LimeSuiteNG" } } },
            { "captures", captures },
            { "annotations", nlohmann::json::array() } };
        std::ofstream metaFile(basePath + ".sigmf-meta", std::ofstream::out);
        metaFile << meta.dump(2);
        metaFile.close();
        if (!metaFile)
            return ReportError(OpStatus::IOFailure, "Failed to write Rx metadata file: %s.sigmf-meta", basePath.c_str());
        return OpStatus::Success;
    }
};

TRXProcessor::TRXProcessor() = default;

TRXProcessor::~TRXProcessor()
{
    Stop();
}

std::vector<double> TRXProcessor::FrequencyAxis(uint32_t fftSize, double sampleRate)
{
    std::vector<double> axis(fftSize);
    const int64_t half = fftSize / 2;
    for (uint32_t i = 0; i < fftSize; ++i)
        axis[i] = (static_cast<int64_t>(i) - half) * sampleRate / fftSize;
    return axis;
}

TRXProcessor::Peak TRXProcessor::FindPeak(const std::vector<float>& bins, double sampleRate, bool excludeDC)
{
    Peak peak;
    const std::size_t n = bins.size();
    const std::size_t dcBin = n / 2;
    for (std::size_t i = 0; i < n; ++i)
    {
        if (excludeDC && i == dcBin)
            continue;
        if (peak.bin < 0 || bins[i] > peak.amplitude)
        {
            peak.bin = static_cast<int>(i);
            peak.amplitude = bins[i];
        }
    }
    if (peak.bin >= 0)
        peak.frequency = (static_cast<int64_t>(peak.bin) - static_cast<int64_t>(dcBin)) * sampleRate / n;
    return peak;
}

float TRXProcessor::NoiseBandwidth(FFT::WindowFunctionType window, uint32_t fftSize)
{
    if (fftSize == 0)
        return 1;
    std::vector<float> coeffs;
    FFT::GenerateWindowCoefficients(window, fftSize, coeffs);
    double sum = 0;
    double sumSquares = 0;
    for (float c : coeffs)
    {
        sum += c;
        sumSquares += static_cast<double>(c) * c;
    }
    return sum > 0 ? static_cast<float>(fftSize * sumSquares / (sum * sum)) : 1;
}

float TRXProcessor::ChannelPower(const Spectrum& spectrum, std::size_t channel, double centerHz, double bandwidthHz)
{
    if (channel >= spectrum.bins.size() || spectrum.fftSize == 0)
        return -150;
    const std::vector<float>& bins = spectrum.bins[channel];
    const double f0 = centerHz - bandwidthHz / 2;
    const double f1 = centerHz + bandwidthHz / 2;
    const int64_t half = spectrum.fftSize / 2;
    double sum = 0;
    for (std::size_t i = 0; i < bins.size(); ++i)
    {
        const double f = (static_cast<int64_t>(i) - half) * spectrum.sampleRate / spectrum.fftSize;
        if (f0 <= f && f <= f1)
            sum += std::pow(10.0, bins[i] / 10.0);
    }
    sum /= spectrum.noiseBandwidth;
    return sum > 0 ? static_cast<float>(10 * std::log10(sum)) : -150;
}

OpStatus TRXProcessor::Start(SDRDevice* device, const Config& config)
{
    Stop();
    {
        std::lock_guard lk{ mStatusMutex };
        mError.clear();
    }
    if (!device)
    {
        Fail("No device"s);
        return OpStatus::InvalidValue;
    }

    Config cfg = config;
    if (cfg.sampleRate <= 0)
        cfg.sampleRate = device->GetSampleRate(cfg.chipIndex, TRXDir::Rx, 0);
    if (cfg.centerFrequency <= 0 && !cfg.channels.empty())
    {
        try
        {
            cfg.centerFrequency = device->GetFrequency(cfg.chipIndex, TRXDir::Rx, cfg.channels.front());
        } catch (...)
        {
            cfg.centerFrequency = 0;
        }
    }

    StreamConfig streamCfg;
    streamCfg.format = DataFormat::I16;
    streamCfg.linkFormat = cfg.linkFormat;
    streamCfg.timestampType = cfg.timestampType;
    streamCfg.extraConfig = cfg.extraConfig;
    streamCfg.channels.at(TRXDir::Rx) = cfg.channels;
    streamCfg.channels.at(TRXDir::Tx).clear();
    if (cfg.txSource != TxSource::None)
        streamCfg.channels.at(TRXDir::Tx) = cfg.channels;

    std::unique_ptr<RFStream> stream = device->StreamCreate(streamCfg, cfg.chipIndex);
    if (!stream)
    {
        Fail("Failed to set up the stream"s);
        return OpStatus::Error;
    }
    return Start(std::move(stream), cfg);
}

OpStatus TRXProcessor::Start(std::unique_ptr<RFStream> stream, const Config& config)
{
    Stop();
    {
        std::lock_guard lk{ mStatusMutex };
        mError.clear();
    }
    if (!stream)
    {
        Fail("No stream"s);
        return OpStatus::InvalidValue;
    }
    if (config.channels.empty() || config.fftSize == 0)
    {
        Fail("No channels or FFT size selected"s);
        return OpStatus::InvalidValue;
    }

    mConfig = config;
    if (mConfig.sampleRate <= 0)
        mConfig.sampleRate = 1; // sample rate read-back not available
    const std::size_t channelCount = mConfig.channels.size();

    if (!mConfig.recordFilename.empty())
    {
        mRecorder = std::make_unique<Recorder>();
        mRecorder->sampleRate = mConfig.sampleRate;
        mRecorder->centerFrequency = mConfig.centerFrequency;
        mRecorder->timestampType = mConfig.timestampType;
        if (mRecorder->Open(mConfig.recordFilename, channelCount) != OpStatus::Success)
        {
            mRecorder.reset();
            Fail("Failed to open "s + mConfig.recordFilename + ".sigmf-data"s);
            return OpStatus::IOFailure;
        }
    }

    if (mConfig.txSource == TxSource::File)
    {
        std::ifstream test(mConfig.txFilename, std::ifstream::in | std::ifstream::binary);
        if (!test.is_open())
        {
            mRecorder.reset();
            Fail("Failed to open file: "s + mConfig.txFilename);
            return OpStatus::FileNotFound;
        }
    }

    mSamplesReceived = 0;
    mSamplesRecorded = 0;
    mSamplesTransmitted = 0;
    mTimestampGaps = 0;
    mStartNs = 0;
    mStopNs = 0;
    {
        std::lock_guard lk{ mSpectrumMutex };
        mSpectrum = Spectrum{};
        mSpectrum.sampleRate = mConfig.sampleRate;
        mSpectrum.fftSize = mConfig.fftSize;
        mSpectrum.channels = mConfig.channels;
        mSpectrum.bins.assign(channelCount, std::vector<float>(mConfig.fftSize, -150.0f));
        mSpectrum.samples.assign(channelCount, std::vector<complex32f_t>(mConfig.fftSize));
    }
    {
        std::lock_guard lk{ mFrameMutex };
        mFramePending = false;
        mFrame.assign(channelCount, std::vector<complex32f_t>(mConfig.fftSize));
    }

    mStream = std::move(stream);
    OpStatus status = mStream->Start();
    if (status != OpStatus::Success)
    {
        mStream.reset();
        mRecorder.reset();
        Fail("Failed to start the stream"s);
        return status;
    }

    mTerminate = false;
    mRunning = true;
    mSpectrumThread = std::thread(&TRXProcessor::SpectrumLoop, this);
    mRxThread = std::thread(&TRXProcessor::RxLoop, this);
    if (mConfig.txSource == TxSource::File)
        mTxThread = std::thread(&TRXProcessor::TxFileLoop, this);
    return OpStatus::Success;
}

void TRXProcessor::Stop()
{
    Terminate();
    if (mTxThread.joinable())
        mTxThread.join();
    if (mRxThread.joinable())
        mRxThread.join();
    if (mSpectrumThread.joinable())
        mSpectrumThread.join();
    if (mStream)
    {
        mStream->Stop();
        mStream.reset();
    }
    if (mRecorder)
    {
        if (mRecorder->Close() != OpStatus::Success)
            Fail("Failed to write the recording "s + mRecorder->basePath);
        mRecorder.reset();
    }
    if (mStopNs == 0 && mStartNs != 0)
        mStopNs = SteadyNowNs();
    mRunning = false;
}

void TRXProcessor::Terminate()
{
    {
        // under the lock, so the spectrum thread can't miss it between checking and starting to wait
        std::lock_guard lk{ mFrameMutex };
        mTerminate = true;
    }
    mFrameReady.notify_all();
}

void TRXProcessor::Fail(const std::string& message)
{
    lime::error(message);
    std::lock_guard lk{ mStatusMutex };
    if (mError.empty())
        mError = message;
}

bool TRXProcessor::GetSpectrum(Spectrum& out) const
{
    std::lock_guard lk{ mSpectrumMutex };
    if (mSpectrum.sequence == 0 || mSpectrum.sequence == out.sequence)
        return false;
    out = mSpectrum;
    return true;
}

TRXProcessor::Status TRXProcessor::GetStatus() const
{
    Status status;
    status.running = mRunning.load();
    status.samplesReceived = mSamplesReceived.load();
    status.samplesRecorded = mSamplesRecorded.load();
    status.samplesTransmitted = mSamplesTransmitted.load();
    status.timestampGaps = mTimestampGaps.load();
    const int64_t start = mStartNs.load();
    if (start != 0)
    {
        const int64_t stop = mStopNs.load();
        status.elapsed = std::chrono::nanoseconds((stop != 0 ? stop : SteadyNowNs()) - start);
    }
    if (mStream && status.running)
        mStream->StreamStatus(&status.rx, &status.tx);
    std::lock_guard lk{ mStatusMutex };
    status.error = mError;
    return status;
}

void TRXProcessor::OfferFrame(const complex16_t* const* samples)
{
    // never wait for the spectrum thread, skip the frame while it is busy
    std::unique_lock lk{ mFrameMutex, std::try_to_lock };
    if (!lk.owns_lock() || mFramePending)
        return;

    const bool swapIQ = mSwapIQ.load(std::memory_order_relaxed);
    const bool realOnly = mRealOnly.load(std::memory_order_relaxed);
    // the I16 samples are at 16 bit full scale whatever the link format (12 bit link samples are shifted up)
    constexpr float scale = 1.0f / 32768;
    for (std::size_t c = 0; c < mFrame.size(); ++c)
    {
        complex32f_t* dest = mFrame[c].data();
        const complex16_t* src = samples[c];
        for (uint32_t i = 0; i < mConfig.fftSize; ++i)
        {
            float re = src[i].real() * scale;
            float im = src[i].imag() * scale;
            if (swapIQ)
                std::swap(re, im);
            if (realOnly)
                im = 0;
            dest[i] = complex32f_t(re, im);
        }
    }
    mFramePending = true;
    lk.unlock();
    mFrameReady.notify_one();
}

void TRXProcessor::RxLoop()
{
    const std::size_t channelCount = mConfig.channels.size();
    uint32_t batch = mConfig.rxBatchSize != 0 ? mConfig.rxBatchSize : std::max<uint32_t>(mConfig.fftSize, 16384);
    batch = std::max(batch, mConfig.fftSize);

    std::vector<std::vector<complex16_t>> buffers(channelCount, std::vector<complex16_t>(batch));
    std::vector<complex16_t*> pointers(channelCount);
    for (std::size_t c = 0; c < channelCount; ++c)
        pointers[c] = buffers[c].data();

    const int tickRatio = mConfig.timestampType == TimestampType::SAMPLE_TICKS ? 1 : 2;
    const bool repeater = mConfig.txSource == TxSource::Repeater;
    StreamRxMeta rxMeta{};
    StreamTxMeta txMeta{};
    uint64_t received = 0;
    double expectedTime = NAN;

    while (!mTerminate.load(std::memory_order_relaxed))
    {
        uint32_t toRead = batch;
        if (mConfig.samplesLimit != 0)
        {
            if (received >= mConfig.samplesLimit)
                break;
            toRead = static_cast<uint32_t>(std::min<uint64_t>(batch, mConfig.samplesLimit - received));
        }

        const uint32_t samplesRead = mStream->Receive(pointers.data(), toRead, &rxMeta);
        const int64_t now = SteadyNowNs();
        if (samplesRead > 0 && mStartNs.load(std::memory_order_relaxed) == 0)
            mStartNs = now; // waiting for the PPS can take a while, count from the first samples
        if (mConfig.duration.count() != 0 && mStartNs != 0 &&
            std::chrono::nanoseconds(now - mStartNs) > std::chrono::duration_cast<std::chrono::nanoseconds>(mConfig.duration))
            break;
        if (samplesRead == 0)
            continue;

        const double time = rxMeta.timestamp.GetRealSeconds();
        if (!std::isnan(expectedTime) && std::fabs(time - expectedTime) > 0.5 / mConfig.sampleRate)
            ++mTimestampGaps;
        expectedTime = time + samplesRead / mConfig.sampleRate;

        if (repeater)
        {
            txMeta.flags = 0;
            txMeta.hasTimestamp = mConfig.repeaterDelay >= 0;
            if (txMeta.hasTimestamp)
            {
                Timespec txts = rxMeta.timestamp;
                txts.AddTicks(tickRatio * mConfig.repeaterDelay);
                txts.AddTicks(tickRatio * static_cast<int64_t>(samplesRead));
                txMeta.timestamp = txts;
                txMeta.flags = StreamTxMeta::StartOfBurst;
            }
            const uint32_t sent = mStream->Transmit(pointers.data(), samplesRead, &txMeta);
            mSamplesTransmitted += sent;
        }

        if (mRecorder)
        {
            const uint64_t recorded = mSamplesRecorded.load(std::memory_order_relaxed);
            uint32_t toWrite = samplesRead;
            if (mConfig.recordSamples != 0)
                toWrite = static_cast<uint32_t>(std::min<uint64_t>(toWrite, mConfig.recordSamples - recorded));
            if (toWrite > 0)
            {
                if (!mRecorder->Write(pointers.data(), toWrite, rxMeta.timestamp))
                {
                    Fail("Failed to write Rx output file: "s + mRecorder->basePath + ".sigmf-data"s);
                    break;
                }
                mSamplesRecorded = recorded + toWrite;
            }
        }

        received += samplesRead;
        mSamplesReceived = received;

        if (samplesRead >= mConfig.fftSize)
            OfferFrame(pointers.data());
    }

    mStopNs = SteadyNowNs();
    // a limit was reached or it failed: stop the other threads too, the owner calls Stop() to clean up
    Terminate();
    mRunning = false;
}

void TRXProcessor::TxFileLoop()
{
    std::ifstream fin(mConfig.txFilename, std::ifstream::in | std::ifstream::binary);
    if (!fin.is_open())
    {
        Fail("Failed to open file: "s + mConfig.txFilename);
        return;
    }
    const std::size_t channelCount = mConfig.channels.size();

    fin.seekg(0, fin.end);
    const std::streamsize fileSize = fin.tellg();
    const int64_t samplesTotal = fileSize / sizeof(complex16_t) / channelCount;
    lime::info("Tx file size : "s + std::to_string(fileSize) + " bytes."s);

    constexpr int batchSize = 16384;
    std::vector<std::vector<complex16_t>> buffers(channelCount, std::vector<complex16_t>(batchSize));
    std::vector<complex16_t*> pointers(channelCount);
    for (std::size_t c = 0; c < channelCount; ++c)
        pointers[c] = buffers[c].data();
    std::vector<complex16_t> interleaved;
    if (channelCount > 1)
        interleaved.resize(batchSize * channelCount);

    StreamTxMeta txMeta{};
    txMeta.flags = StreamTxMeta::StartOfBurst;
    txMeta.timestamp = Timespec(int64_t(0));
    txMeta.hasTimestamp = false; // transmit immediately

    do
    {
        // rewind for every pass; clear() first, the failbit from hitting EOF is sticky
        fin.clear();
        fin.seekg(0, fin.beg);
        int64_t remaining = samplesTotal;
        while (remaining > 0 && !mTerminate.load(std::memory_order_relaxed))
        {
            const int toSend = static_cast<int>(std::min<int64_t>(remaining, batchSize));
            if (channelCount == 1)
                fin.read(reinterpret_cast<char*>(pointers[0]), toSend * sizeof(complex16_t));
            else
            {
                fin.read(reinterpret_cast<char*>(interleaved.data()), channelCount * toSend * sizeof(complex16_t));
                std::size_t src = 0;
                for (int s = 0; s < toSend; ++s)
                    for (std::size_t c = 0; c < channelCount; ++c)
                        pointers[c][s] = interleaved[src++];
            }
            if (!mConfig.txLoop && remaining <= batchSize)
                txMeta.flags = StreamTxMeta::EndOfBurst;
            // Transmit can accept fewer samples than requested (0 when the FIFO push times out). Resend the tail of
            // this chunk before reading the next one, so no samples are skipped.
            int32_t chunkSent = 0;
            while (chunkSent < toSend)
            {
                std::vector<const complex16_t*> offset(channelCount);
                for (std::size_t c = 0; c < channelCount; ++c)
                    offset[c] = pointers[c] + chunkSent;
                const int32_t sent = mStream->Transmit(offset.data(), toSend - chunkSent, &txMeta);
                if (sent <= 0)
                {
                    if (mTerminate.load(std::memory_order_relaxed))
                        break;
                    continue;
                }
                txMeta.flags &= ~StreamTxMeta::StartOfBurst; // clear start after first submit
                txMeta.timestamp.AddTicks(sent);
                chunkSent += sent;
                mSamplesTransmitted += sent;
            }
            remaining -= chunkSent;
        }
    } while (mConfig.txLoop && !mTerminate.load(std::memory_order_relaxed));
}

void TRXProcessor::SpectrumLoop()
{
    const std::size_t channelCount = mConfig.channels.size();
    const uint32_t n = mConfig.fftSize;
    const uint32_t shift = n - n / 2; // output bin i takes FFT bin (i + shift) % n: the zero frequency at n / 2

    kiss_fft_cfg plan = kiss_fft_alloc(n, 0, nullptr, nullptr);
    std::vector<kiss_fft_cpx> fftIn(n);
    std::vector<kiss_fft_cpx> fftOut(n);
    std::vector<std::vector<double>> accumulator(channelCount, std::vector<double>(n, 0.0));
    std::vector<std::vector<complex32f_t>> frame(channelCount, std::vector<complex32f_t>(n));

    FFT::WindowFunctionType windowType = mWindow.load();
    std::vector<float> window;
    FFT::GenerateWindowCoefficients(windowType, n, window);
    float noiseBandwidth = NoiseBandwidth(windowType, n);
    uint32_t averageTarget = mAverageCount.load();
    uint32_t frames = 0;

    while (true)
    {
        {
            std::unique_lock lk{ mFrameMutex };
            mFrameReady.wait(lk, [&] { return mFramePending || mTerminate.load(); });
            if (mTerminate.load())
                break;
            frame.swap(mFrame);
            mFramePending = false;
        }

        if (!mSpectrumEnabled.load(std::memory_order_relaxed))
        {
            frames = 0;
            std::lock_guard lk{ mSpectrumMutex };
            mSpectrum.samples = frame;
            ++mSpectrum.sequence;
            continue;
        }

        if (frames == 0)
        {
            // settings apply from the start of an average
            averageTarget = mAverageCount.load();
            const FFT::WindowFunctionType newWindow = mWindow.load();
            if (newWindow != windowType)
            {
                windowType = newWindow;
                FFT::GenerateWindowCoefficients(windowType, n, window);
                noiseBandwidth = NoiseBandwidth(windowType, n);
            }
            for (auto& acc : accumulator)
                std::fill(acc.begin(), acc.end(), 0.0);
        }

        for (std::size_t c = 0; c < channelCount; ++c)
        {
            for (uint32_t i = 0; i < n; ++i)
            {
                fftIn[i].r = frame[c][i].real() * window[i];
                fftIn[i].i = frame[c][i].imag() * window[i];
            }
            kiss_fft(plan, fftIn.data(), fftOut.data());
            std::vector<double>& acc = accumulator[c];
            for (uint32_t i = 0; i < n; ++i)
            {
                const kiss_fft_cpx& v = fftOut[(i + shift) % n];
                acc[i] += static_cast<double>(v.r) * v.r + static_cast<double>(v.i) * v.i;
            }
        }
        ++frames;
        if (frames < averageTarget)
            continue;

        // normalize: a full scale complex tone reads 0 dBFS
        const double norm = 1.0 / (static_cast<double>(frames) * n * n);
        std::lock_guard lk{ mSpectrumMutex };
        for (std::size_t c = 0; c < channelCount; ++c)
        {
            std::vector<float>& bins = mSpectrum.bins[c];
            for (uint32_t i = 0; i < n; ++i)
            {
                const double p = accumulator[c][i] * norm;
                bins[i] = p > 1e-15 ? static_cast<float>(10 * std::log10(p)) : -150.0f;
            }
        }
        mSpectrum.samples = frame;
        mSpectrum.averagedFrames = frames;
        mSpectrum.noiseBandwidth = noiseBandwidth;
        ++mSpectrum.sequence;
        frames = 0;
    }
    kiss_fft_free(plan);
}

} // namespace lime
