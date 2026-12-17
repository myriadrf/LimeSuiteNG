#ifndef LIME_TRXPROCESSOR_H
#define LIME_TRXPROCESSOR_H

#include "limesuiteng/complex.h"
#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"
#include "limesuiteng/StreamConfig.h"
#include "DSP/FFT/FFT.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lime {

class SDRDevice;
class RFStream;

/// @brief Realtime Rx/Tx streaming with spectrum analysis, shared by the limeTRX CLI and the limeGUI FFT viewer.
///
/// It runs the stream on threads of its own: an Rx thread that receives the samples, records them to a SigMF file and
/// retransmits them (repeater), a Tx thread that transmits a file, and a spectrum thread that computes the averaged FFT.
/// The Rx thread never waits for the spectrum: it hands a frame of fftSize samples over only when the spectrum thread
/// is idle, so the analysis can't make the stream overrun. The front ends poll GetSpectrum() and GetStatus().
class LIME_API TRXProcessor
{
  public:
    /// @brief Where the transmitted samples come from.
    enum class TxSource : uint8_t {
        None, ///< Rx only.
        File, ///< Transmit Config::txFilename.
        Repeater, ///< Retransmit the received samples, Config::repeaterDelay samples later.
    };

    /// @brief The stream setup, fixed while the processor runs.
    struct Config {
        uint8_t chipIndex{ 0 }; ///< The RF SoC to stream from.
        std::vector<uint8_t> channels{ 0 }; ///< The device's channel indexes, used for both Rx and Tx.
        DataFormat linkFormat{ DataFormat::I12 }; ///< The data format on the link to the device.
        TimestampType timestampType{ TimestampType::SAMPLE_TICKS };
        StreamConfig::Extras extraConfig{}; ///< Packet sizes, waiting for PPS.
        double sampleRate{ 0 }; ///< 0: read it from the device.
        double centerFrequency{ 0 }; ///< Rx LO, Hz, for the SigMF metadata. 0: read it from the device.

        uint32_t fftSize{ 16384 }; ///< Samples per FFT frame.
        uint32_t rxBatchSize{ 0 }; ///< Samples per Receive() call, 0: fftSize, at least 16384.

        TxSource txSource{ TxSource::None };
        std::string txFilename; ///< Interleaved ci16_le samples of all channels.
        bool txLoop{ false }; ///< Transmit the file over and over.
        /// Repeater: transmit at the Rx timestamp + samples count + this delay, in samples. Negative: transmit
        /// immediately, without timestamps.
        int64_t repeaterDelay{ 0 };

        /// Record the received samples to <recordFilename>.sigmf-data and .sigmf-meta (empty: don't record).
        /// A .sigmf-data or .sigmf-meta extension is dropped.
        std::string recordFilename;
        uint64_t recordSamples{ 0 }; ///< Stop recording after this many samples per channel, 0: until stopped.

        uint64_t samplesLimit{ 0 }; ///< Stop after receiving this many samples per channel, 0: no limit.
        std::chrono::milliseconds duration{ 0 }; ///< Stop after streaming this long, 0: no limit.
    };

    /// @brief The latest averaged spectrum, and the time domain frame it ended with.
    struct Spectrum {
        uint64_t sequence{ 0 }; ///< Incremented on every update, 0: no data yet.
        double sampleRate{ 0 };
        uint32_t fftSize{ 0 };
        std::vector<uint8_t> channels; ///< The device channel index of each entry below.
        /// Power in dBFS per channel, the zero frequency centered: bin i is at -sampleRate/2 + i * sampleRate/fftSize.
        /// Kept from the previous update while the spectrum is disabled.
        std::vector<std::vector<float>> bins;
        /// The last frame of the average per channel, normalized to full scale (+-1.0).
        std::vector<std::vector<complex32f_t>> samples;
        uint32_t averagedFrames{ 0 }; ///< Number of FFT frames averaged into bins.
        float noiseBandwidth{ 1 }; ///< The window's equivalent noise bandwidth, in bins.
    };

    /// @brief Counters and stream statistics.
    struct Status {
        bool running{ false }; ///< False once stopped, by Stop(), a limit or an error.
        uint64_t samplesReceived{ 0 }; ///< Per channel.
        uint64_t samplesRecorded{ 0 }; ///< Per channel.
        uint64_t samplesTransmitted{ 0 }; ///< Per channel.
        uint32_t timestampGaps{ 0 }; ///< Discontinuities in the received timestamps.
        StreamStats rx;
        StreamStats tx;
        std::chrono::steady_clock::duration elapsed{}; ///< Since the first received samples.
        std::string error; ///< Why the processor stopped on its own, if it failed.
    };

    /// @brief A spectrum peak.
    struct Peak {
        int bin{ -1 }; ///< Index into Spectrum::bins, -1: none.
        double frequency{ 0 }; ///< Offset from the center frequency, Hz.
        float amplitude{ -150 }; ///< dBFS.
    };

    TRXProcessor();
    ~TRXProcessor();
    TRXProcessor(const TRXProcessor&) = delete;
    TRXProcessor& operator=(const TRXProcessor&) = delete;

    /// @brief Creates the stream on the device and starts it.
    OpStatus Start(SDRDevice* device, const Config& config);
    /// @brief Starts on a stream created by the caller, which is set up for config.channels and I16 samples.
    OpStatus Start(std::unique_ptr<RFStream> stream, const Config& config);
    /// @brief Stops the threads and destroys the stream, finishing the recording. Safe to call repeatedly.
    void Stop();
    /// @brief False once the processor has stopped, also by reaching a limit or failing.
    bool IsRunning() const { return mRunning.load(); }

    /// @brief The configuration it was started with.
    const Config& GetConfig() const { return mConfig; }

    // Analysis settings, these can change while running. They take effect on the next average.
    void SetWindowFunction(FFT::WindowFunctionType window) { mWindow.store(window); }
    FFT::WindowFunctionType GetWindowFunction() const { return mWindow.load(); }
    void SetAverageCount(uint32_t count) { mAverageCount.store(count < 1 ? 1 : count); }
    uint32_t GetAverageCount() const { return mAverageCount.load(); }
    /// Swap I and Q of the analysed samples (not the recorded or transmitted ones).
    void SetSwapIQ(bool swap) { mSwapIQ.store(swap); }
    /// Zero Q of the analysed samples (not the recorded or transmitted ones).
    void SetRealOnly(bool realOnly) { mRealOnly.store(realOnly); }
    /// Skip the FFT. The time domain frames are still updated.
    void SetSpectrumEnabled(bool enabled) { mSpectrumEnabled.store(enabled); }

    /// @brief Copies the latest spectrum into out, if it is newer than out.sequence.
    /// @return True if out was updated.
    bool GetSpectrum(Spectrum& out) const;
    Status GetStatus() const;

    /// @brief The frequency of every Spectrum::bins entry, relative to the center frequency, Hz.
    static std::vector<double> FrequencyAxis(uint32_t fftSize, double sampleRate);
    /// @brief The strongest bin of a channel's spectrum.
    /// @param excludeDC Skip the bin at 0 Hz, which holds the DC offset.
    static Peak FindPeak(const std::vector<float>& bins, double sampleRate, bool excludeDC = true);
    /// @brief The total power within [centerHz - bandwidthHz/2, centerHz + bandwidthHz/2], dBFS.
    /// Corrected for the window's noise bandwidth, so it's right for noise and modulated signals.
    static float ChannelPower(const Spectrum& spectrum, std::size_t channel, double centerHz, double bandwidthHz);
    /// @brief Equivalent noise bandwidth of a window, in bins.
    static float NoiseBandwidth(FFT::WindowFunctionType window, uint32_t fftSize);

  private:
    struct Recorder;

    void RxLoop();
    void TxFileLoop();
    void SpectrumLoop();
    void Fail(const std::string& message);
    void Terminate();
    void OfferFrame(const complex16_t* const* samples);

    Config mConfig;
    std::unique_ptr<RFStream> mStream;

    std::atomic<bool> mRunning{ false };
    std::atomic<bool> mTerminate{ false };
    std::thread mRxThread;
    std::thread mTxThread;
    std::thread mSpectrumThread;

    std::atomic<FFT::WindowFunctionType> mWindow{ FFT::WindowFunctionType::BLACKMAN_HARRIS };
    std::atomic<uint32_t> mAverageCount{ 1 };
    std::atomic<bool> mSwapIQ{ false };
    std::atomic<bool> mRealOnly{ false };
    std::atomic<bool> mSpectrumEnabled{ true };

    // The frame handed from the Rx thread to the spectrum thread.
    std::mutex mFrameMutex;
    std::condition_variable mFrameReady;
    bool mFramePending{ false };
    std::vector<std::vector<complex32f_t>> mFrame;

    mutable std::mutex mSpectrumMutex;
    Spectrum mSpectrum;

    mutable std::mutex mStatusMutex;
    std::string mError;
    std::atomic<uint64_t> mSamplesReceived{ 0 };
    std::atomic<uint64_t> mSamplesRecorded{ 0 };
    std::atomic<uint64_t> mSamplesTransmitted{ 0 };
    std::atomic<uint32_t> mTimestampGaps{ 0 };
    std::atomic<int64_t> mStartNs{ 0 }; ///< steady_clock time of the first received samples, 0: none yet.
    std::atomic<int64_t> mStopNs{ 0 }; ///< steady_clock time the Rx thread ended, 0: still running.
    std::unique_ptr<Recorder> mRecorder;
};

} // namespace lime

#endif // LIME_TRXPROCESSOR_H
