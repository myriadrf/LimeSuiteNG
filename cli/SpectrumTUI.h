#ifndef LIME_CLI_SPECTRUMTUI_H
#define LIME_CLI_SPECTRUMTUI_H

#include "limesuiteng/Logger.h"
#include "streaming/TRXProcessor.h"

#include <atomic>
#include <string>

namespace lime::cli {

/// @brief Full screen terminal front end of a TRXProcessor: draws the spectrum with ASCII characters and takes
/// single key commands. Uses ANSI escape sequences, colors unless NO_COLOR is set.
class SpectrumTUI
{
  public:
    SpectrumTUI(TRXProcessor& processor, const std::string& deviceName);

    /// @brief Runs until the 'q' key, stop becoming true or the processor stopping.
    void Run(const std::atomic<bool>& stop);

    /// @brief A log handler for while the TUI runs: it shows the messages in its status line instead of printing
    /// them over the plot. Messages above logVerbosity are dropped.
    static void LogMessage(LogLevel level, const std::string& message);
    /// @brief Prints the messages that LogMessage() kept to stderr, for after the TUI ended.
    static void FlushLog();

  private:
    struct View {
        double spanStart{ 0 }; ///< Hz, relative to the center frequency
        double span{ 0 }; ///< Hz, 0: the full sample rate
        float refLevel{ 0 }; ///< dBFS at the top of the plot
        float range{ 130 }; ///< dB from the top to the bottom of the plot
        int channel{ -1 }; ///< index into the processor's channels, -1: all
        bool frozen{ false };
        bool peakHold{ false };
        bool help{ false };
    };

    bool HandleKey(int key);
    void AutoScale();
    std::string Render(int width, int height);

    TRXProcessor& mProcessor;
    std::string mDeviceName;
    TRXProcessor::Spectrum mSpectrum;
    std::vector<std::vector<float>> mPeakHold;
    View mView;
    bool mColor{ true };
    bool mAutoScalePending{ true };
    bool mSwapIQ{ false };
};

} // namespace lime::cli

#endif
