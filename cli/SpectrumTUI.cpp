#include "SpectrumTUI.h"

#include "common.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <thread>

#ifdef _WIN32
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
    #include <conio.h>
    #include <io.h>
#else
    #include <poll.h>
    #include <sys/ioctl.h>
    #include <termios.h>
    #include <unistd.h>
#endif

using namespace std::literals::string_literals;

namespace lime::cli {

namespace {

enum Key : int { KeyNone = -1, KeyEsc = 27, KeyUp = 0x100, KeyDown, KeyLeft, KeyRight };

/// Switches the terminal to the alternate screen with the cursor hidden and reads single keys, restores it on exit.
class Terminal
{
  public:
    Terminal()
    {
#ifdef _WIN32
        HANDLE out = GetStdHandle(STD_OUTPUT_HANDLE);
        mHasOutMode = GetConsoleMode(out, &mOutMode);
        if (mHasOutMode)
            SetConsoleMode(out, mOutMode | ENABLE_PROCESSED_OUTPUT | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
        mInteractive = _isatty(_fileno(stdin));
#else
        mInteractive = isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &mOriginal) == 0;
        if (mInteractive)
        {
            termios raw = mOriginal;
            raw.c_lflag &= ~(ICANON | ECHO); // keep ISIG: Ctrl+C still raises SIGINT
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        }
#endif
        Write("\x1b[?1049h\x1b[?25l\x1b[2J"s);
    }

    ~Terminal()
    {
        Write("\x1b[0m\x1b[?25h\x1b[?1049l"s);
#ifdef _WIN32
        if (mHasOutMode)
            SetConsoleMode(GetStdHandle(STD_OUTPUT_HANDLE), mOutMode);
#else
        if (mInteractive)
            tcsetattr(STDIN_FILENO, TCSANOW, &mOriginal);
#endif
    }

    Terminal(const Terminal&) = delete;
    Terminal& operator=(const Terminal&) = delete;

    void Write(const std::string& text)
    {
        std::fwrite(text.data(), 1, text.size(), stdout);
        std::fflush(stdout);
    }

    void Size(int& width, int& height) const
    {
        width = 80;
        height = 24;
#ifdef _WIN32
        CONSOLE_SCREEN_BUFFER_INFO info;
        if (GetConsoleScreenBufferInfo(GetStdHandle(STD_OUTPUT_HANDLE), &info))
        {
            width = info.srWindow.Right - info.srWindow.Left + 1;
            height = info.srWindow.Bottom - info.srWindow.Top + 1;
        }
#else
        winsize ws{};
        if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col > 0 && ws.ws_row > 0)
        {
            width = ws.ws_col;
            height = ws.ws_row;
        }
#endif
    }

    /// @brief Waits up to timeoutMs for a key.
    int ReadKey(int timeoutMs)
    {
        if (!mInteractive)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(timeoutMs));
            return KeyNone;
        }
#ifdef _WIN32
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (true)
        {
            if (_kbhit())
            {
                const int c = _getch();
                if (c == 0 || c == 0xE0)
                {
                    switch (_getch())
                    {
                    case 72:
                        return KeyUp;
                    case 80:
                        return KeyDown;
                    case 75:
                        return KeyLeft;
                    case 77:
                        return KeyRight;
                    default:
                        return KeyNone;
                    }
                }
                return c;
            }
            if (std::chrono::steady_clock::now() >= end)
                return KeyNone;
            Sleep(10);
        }
#else
        unsigned char c;
        if (!ReadByte(c, timeoutMs))
            return KeyNone;
        if (c != KeyEsc)
            return c;
        // an escape sequence follows quickly, otherwise it was the Esc key
        unsigned char seq[2];
        if (!ReadByte(seq[0], 30))
            return KeyEsc;
        if ((seq[0] != '[' && seq[0] != 'O') || !ReadByte(seq[1], 30))
            return KeyNone;
        switch (seq[1])
        {
        case 'A':
            return KeyUp;
        case 'B':
            return KeyDown;
        case 'C':
            return KeyRight;
        case 'D':
            return KeyLeft;
        default:
            return KeyNone;
        }
#endif
    }

  private:
#ifdef _WIN32
    DWORD mOutMode{};
    bool mHasOutMode{ false };
#else
    bool ReadByte(unsigned char& c, int timeoutMs)
    {
        pollfd pfd{ STDIN_FILENO, POLLIN, 0 };
        if (poll(&pfd, 1, timeoutMs) <= 0)
            return false;
        return read(STDIN_FILENO, &c, 1) == 1;
    }
    termios mOriginal{};
#endif
    bool mInteractive{ false };
};

struct LogEntry {
    LogLevel level;
    std::string text;
    std::chrono::steady_clock::time_point time;
};

std::mutex gLogMutex;
std::deque<LogEntry> gLog;

/// 1, 2 or 5 times a power of 10, at least value.
double NiceStep(double value)
{
    if (value <= 0)
        return 1;
    const double magnitude = std::pow(10.0, std::floor(std::log10(value)));
    for (double m : { 1.0, 2.0, 5.0, 10.0 })
        if (m * magnitude >= value)
            return m * magnitude;
    return 10 * magnitude;
}

const char* WindowName(FFT::WindowFunctionType window)
{
    switch (window)
    {
    case FFT::WindowFunctionType::BLACKMAN_HARRIS:
        return "Blackman-Harris";
    case FFT::WindowFunctionType::HAMMING:
        return "Hamming";
    case FFT::WindowFunctionType::HANNING:
        return "Hann";
    default:
        return "none";
    }
}

std::string Format [[gnu::format(printf, 1, 2)]] (const char* format, ...);
std::string Format(const char* format, ...)
{
    char buf[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    return buf;
}

std::string FormatRate(float bytesPerSecond)
{
    if (bytesPerSecond >= 1e6f)
        return Format("%.1f MB/s", bytesPerSecond / 1e6);
    if (bytesPerSecond >= 1e3f)
        return Format("%.1f KB/s", bytesPerSecond / 1e3);
    return Format("%.0f B/s", bytesPerSecond);
}

/// The frequency in MHz with as many decimals as the step needs.
std::string FormatMHz(double hz, double stepHz)
{
    const int decimals = std::clamp(static_cast<int>(std::ceil(-std::log10(stepHz / 1e6) - 1e-9)), 0, 6);
    return Format("%.*f", decimals, hz / 1e6);
}

char ChannelLetter(uint8_t channel)
{
    return static_cast<char>('A' + channel);
}

// colors of the cells
enum Color : uint8_t { ColorDefault, ColorGrid, ColorHold, ColorWarning, ColorChannel };
constexpr const char* colorCodes[] = { "\x1b[0m", "\x1b[0;2m", "\x1b[0;31m", "\x1b[0;33m" };
constexpr const char* channelColorCodes[] = { "\x1b[0;32m", "\x1b[0;36m", "\x1b[0;35m", "\x1b[0;33m" };

} // namespace

void SpectrumTUI::LogMessage(LogLevel level, const std::string& message)
{
    if (level > logVerbosity)
        return;
    std::lock_guard lk{ gLogMutex };
    gLog.push_back({ level, message, std::chrono::steady_clock::now() });
    while (gLog.size() > 50)
        gLog.pop_front();
}

void SpectrumTUI::FlushLog()
{
    std::lock_guard lk{ gLogMutex };
    for (const LogEntry& entry : gLog)
        std::cerr << entry.text << std::endl;
    gLog.clear();
}

SpectrumTUI::SpectrumTUI(TRXProcessor& processor, const std::string& deviceName)
    : mProcessor(processor)
    , mDeviceName(deviceName)
{
    const char* noColor = std::getenv("NO_COLOR");
    mColor = !(noColor && noColor[0] != '\0');
}

void SpectrumTUI::Run(const std::atomic<bool>& stop)
{
    Terminal terminal;
    auto lastDraw = std::chrono::steady_clock::time_point{};
    while (!stop.load() && mProcessor.IsRunning())
    {
        bool dirty = false;
        for (int key = terminal.ReadKey(40); key != KeyNone; key = terminal.ReadKey(0))
        {
            if (!HandleKey(key))
                return;
            dirty = true;
        }

        if (!mView.frozen && mProcessor.GetSpectrum(mSpectrum))
        {
            if (mView.peakHold)
            {
                if (mPeakHold.size() != mSpectrum.bins.size())
                    mPeakHold = mSpectrum.bins;
                for (std::size_t c = 0; c < mPeakHold.size(); ++c)
                    for (std::size_t i = 0; i < mPeakHold[c].size() && i < mSpectrum.bins[c].size(); ++i)
                        mPeakHold[c][i] = std::max(mPeakHold[c][i], mSpectrum.bins[c][i]);
            }
            if (mAutoScalePending)
            {
                AutoScale();
                mAutoScalePending = false;
            }
            dirty = true;
        }

        const auto now = std::chrono::steady_clock::now();
        if (dirty || now - lastDraw > std::chrono::milliseconds(250))
        {
            int width;
            int height;
            terminal.Size(width, height);
            terminal.Write(Render(width, height));
            lastDraw = now;
        }
    }
}

bool SpectrumTUI::HandleKey(int key)
{
    const double sampleRate = mProcessor.GetConfig().sampleRate;
    const double minSpan = std::max(1.0, 16 * sampleRate / std::max<uint32_t>(1, mProcessor.GetConfig().fftSize));
    const double span = mView.span > 0 ? mView.span : sampleRate;
    const double center = mView.span > 0 ? mView.spanStart + span / 2 : 0;
    auto setSpan = [&](double newSpan, double newCenter) {
        newSpan = std::clamp(newSpan, minSpan, sampleRate);
        if (newSpan >= sampleRate)
        {
            mView.span = 0;
            return;
        }
        mView.span = newSpan;
        mView.spanStart = std::clamp(newCenter - newSpan / 2, -sampleRate / 2, sampleRate / 2 - newSpan);
    };

    switch (key)
    {
    case 'q':
    case 'Q':
    case KeyEsc:
        return false;
    case ' ':
        mView.frozen = !mView.frozen;
        break;
    case 'w': {
        const auto window = mProcessor.GetWindowFunction();
        auto next = FFT::WindowFunctionType::NONE;
        switch (window)
        {
        case FFT::WindowFunctionType::NONE:
            next = FFT::WindowFunctionType::BLACKMAN_HARRIS;
            break;
        case FFT::WindowFunctionType::BLACKMAN_HARRIS:
            next = FFT::WindowFunctionType::HAMMING;
            break;
        case FFT::WindowFunctionType::HAMMING:
            next = FFT::WindowFunctionType::HANNING;
            break;
        default:
            break;
        }
        mProcessor.SetWindowFunction(next);
        break;
    }
    case 'a':
        mProcessor.SetAverageCount(std::max<uint32_t>(1, mProcessor.GetAverageCount() / 2));
        break;
    case 'A':
        mProcessor.SetAverageCount(std::min<uint32_t>(4096, mProcessor.GetAverageCount() * 2));
        break;
    case KeyUp:
        mView.refLevel = std::min(mView.refLevel + 5, 30.0f);
        break;
    case KeyDown:
        mView.refLevel = std::max(mView.refLevel - 5, -200.0f);
        break;
    case '+':
    case '=':
        mView.range = std::max(10.0f, mView.range - 10);
        break;
    case '-':
    case '_':
        mView.range = std::min(250.0f, mView.range + 10);
        break;
    case 'z':
        setSpan(span / 2, center);
        break;
    case 'Z':
        setSpan(span * 2, center);
        break;
    case KeyLeft:
        if (mView.span > 0)
            setSpan(span, center - span / 4);
        break;
    case KeyRight:
        if (mView.span > 0)
            setSpan(span, center + span / 4);
        break;
    case '0':
        mView.span = 0;
        break;
    case 'r':
        AutoScale();
        break;
    case 'c': {
        const int channels = static_cast<int>(mProcessor.GetConfig().channels.size());
        mView.channel = mView.channel + 1 >= channels ? -1 : mView.channel + 1;
        if (channels <= 1)
            mView.channel = -1;
        break;
    }
    case 'h':
        mView.peakHold = !mView.peakHold;
        mPeakHold.clear();
        break;
    case 'i':
        mSwapIQ = !mSwapIQ;
        mProcessor.SetSwapIQ(mSwapIQ);
        break;
    case '?':
        mView.help = !mView.help;
        break;
    default:
        break;
    }
    return true;
}

void SpectrumTUI::AutoScale()
{
    std::vector<float> values;
    float peak = -150;
    for (std::size_t c = 0; c < mSpectrum.bins.size(); ++c)
    {
        if (mView.channel >= 0 && static_cast<int>(c) != mView.channel)
            continue;
        values.insert(values.end(), mSpectrum.bins[c].begin(), mSpectrum.bins[c].end());
        if (!mSpectrum.bins[c].empty())
            peak = std::max(peak, *std::max_element(mSpectrum.bins[c].begin(), mSpectrum.bins[c].end()));
    }
    if (values.empty())
        return;
    std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
    const float noiseFloor = values[values.size() / 2];
    mView.refLevel = std::min(10.0f, std::ceil((peak + 5) / 10) * 10);
    const float bottom = std::floor((noiseFloor - 10) / 10) * 10;
    mView.range = std::clamp(mView.refLevel - bottom, 20.0f, 250.0f);
}

std::string SpectrumTUI::Render(int width, int height)
{
    width = std::max(width, 40);
    height = std::max(height, 12);

    const TRXProcessor::Config& cfg = mProcessor.GetConfig();
    const TRXProcessor::Status status = mProcessor.GetStatus();
    const double sampleRate = cfg.sampleRate;
    const double fc = cfg.centerFrequency;

    std::string out = "\x1b[H"s;
    const char* currentCode = colorCodes[ColorDefault];
    auto setColor = [&](Color color, int channel = 0) {
        if (!mColor)
            return;
        const char* code = color == ColorChannel ? channelColorCodes[channel % 4] : colorCodes[color];
        if (code == currentCode)
            return;
        out += code;
        currentCode = code;
    };
    auto endLine = [&](bool last = false) {
        setColor(ColorDefault);
        out += "\x1b[K"s;
        if (!last)
            out += "\r\n"s;
    };
    auto textLine = [&](std::string text, Color color = ColorDefault) {
        if (static_cast<int>(text.size()) > width)
            text.resize(width);
        setColor(color);
        out += text;
        endLine();
    };

    // header
    std::string flags;
    if (mView.frozen)
        flags += " FROZEN"s;
    if (mView.peakHold)
        flags += " HOLD"s;
    if (mSwapIQ)
        flags += " SwapIQ"s;
    textLine(Format("limeTRX %s | Fc %s MHz | Fs %.3f MS/s | FFT %u | %s | Avg %u%s",
        mDeviceName.c_str(),
        fc > 0 ? Format("%.6f", fc / 1e6).c_str() : "?",
        sampleRate / 1e6,
        cfg.fftSize,
        WindowName(mProcessor.GetWindowFunction()),
        mProcessor.GetAverageCount(),
        flags.c_str()));

    std::string stats = Format("Rx %s FIFO %3.0f%% ovr %u loss %u",
        FormatRate(status.rx.dataRate_Bps).c_str(),
        status.rx.FIFO.totalCount ? 100.0 * status.rx.FIFO.ratio() : 0.0,
        status.rx.overrun,
        status.rx.loss);
    if (cfg.txSource != TRXProcessor::TxSource::None)
        stats += Format(" | Tx %s und %u late %u", FormatRate(status.tx.dataRate_Bps).c_str(), status.tx.underrun, status.tx.late);
    stats += Format(" | %llu samples %.1f s",
        static_cast<unsigned long long>(status.samplesReceived),
        std::chrono::duration<double>(status.elapsed).count());
    if (status.timestampGaps)
        stats += Format(" gaps %u", status.timestampGaps);
    if (!cfg.recordFilename.empty())
        stats += Format(" | Rec %llu", static_cast<unsigned long long>(status.samplesRecorded));
    textLine(stats);

    std::string peaks = "Peak"s;
    for (std::size_t c = 0; c < mSpectrum.bins.size(); ++c)
    {
        if (mView.channel >= 0 && static_cast<int>(c) != mView.channel)
            continue;
        const auto peak = TRXProcessor::FindPeak(mSpectrum.bins[c], mSpectrum.sampleRate);
        if (peak.bin < 0)
            continue;
        peaks += Format(
            "  %c: %7.2f dBFS @ %.4f MHz", ChannelLetter(mSpectrum.channels[c]), peak.amplitude, (fc + peak.frequency) / 1e6);
    }
    if (mSpectrum.sequence == 0)
        peaks += "  waiting for samples..."s;
    textLine(peaks);

    // plot geometry
    constexpr int labelWidth = 7;
    const int plotWidth = std::max(10, width - labelWidth - 1);
    const int plotRows = std::max(4, height - 6);
    const double span = mView.span > 0 ? mView.span : sampleRate;
    const double spanStart = mView.span > 0 ? mView.spanStart : -sampleRate / 2;
    const float top = mView.refLevel;
    const float range = mView.range;
    const float rowDB = range / plotRows;

    // frequency ticks
    const double tickStep = NiceStep(span / std::max(1, plotWidth / 14));
    std::vector<int> tickColumns;
    std::vector<double> tickFrequencies;
    for (double f = std::ceil((fc + spanStart) / tickStep) * tickStep; f <= fc + spanStart + span; f += tickStep)
    {
        const int x = static_cast<int>(std::lround((f - fc - spanStart) / span * plotWidth));
        if (x >= 0 && x < plotWidth)
        {
            tickColumns.push_back(x);
            tickFrequencies.push_back(f);
        }
    }
    std::vector<bool> isTickColumn(plotWidth, false);
    for (int x : tickColumns)
        isTickColumn[x] = true;

    // level grid: label the rows that hold a multiple of the dB step
    const float dbStep = static_cast<float>(NiceStep(range / std::max(1, plotRows / 3)));
    std::vector<float> rowLabel(plotRows, NAN);
    for (int r = 0; r < plotRows; ++r)
    {
        const float hi = top - r * rowDB;
        const float lo = hi - rowDB;
        const float mark = std::floor(hi / dbStep) * dbStep;
        if (mark > lo)
            rowLabel[r] = mark;
    }

    // cells
    std::vector<char> cells(plotRows * plotWidth, ' ');
    std::vector<uint8_t> colors(plotRows * plotWidth, ColorDefault);
    std::vector<uint8_t> cellChannels(plotRows * plotWidth, 0);
    auto cell = [&](int row, int x) { return row * plotWidth + x; };
    for (int r = 0; r < plotRows; ++r)
    {
        for (int x = 0; x < plotWidth; ++x)
        {
            if (isTickColumn[x])
            {
                cells[cell(r, x)] = std::isnan(rowLabel[r]) ? ':' : '+';
                colors[cell(r, x)] = ColorGrid;
            }
            else if (!std::isnan(rowLabel[r]) && x % 2 == 0)
            {
                cells[cell(r, x)] = '.';
                colors[cell(r, x)] = ColorGrid;
            }
        }
    }

    const uint32_t n = mSpectrum.fftSize;
    const double binWidth = n ? mSpectrum.sampleRate / n : 1;
    // the largest bin within every column, so narrow signals don't fall between the columns
    auto columnValue = [&](const std::vector<float>& bins, int x) {
        const double f0 = spanStart + span * x / plotWidth;
        const double f1 = spanStart + span * (x + 1) / plotWidth;
        int64_t i0 = static_cast<int64_t>(std::floor(f0 / binWidth + n / 2 + 0.5));
        int64_t i1 = static_cast<int64_t>(std::floor(f1 / binWidth + n / 2 + 0.5)) - 1;
        i0 = std::clamp<int64_t>(i0, 0, n - 1);
        i1 = std::clamp<int64_t>(std::max(i1, i0), 0, n - 1);
        float value = bins[i0];
        for (int64_t i = i0 + 1; i <= i1; ++i)
            value = std::max(value, bins[i]);
        return value;
    };
    // level in rows from the bottom of the plot
    auto level = [&](float db) { return (db - (top - range)) / rowDB; };

    std::vector<std::size_t> shown;
    for (std::size_t c = 0; c < mSpectrum.bins.size(); ++c)
        if ((mView.channel < 0 || static_cast<int>(c) == mView.channel) && mSpectrum.bins[c].size() == n)
            shown.push_back(c);
    const bool overlay = shown.size() > 1;

    if (n > 0)
    {
        for (std::size_t c : shown)
        {
            const bool hold = mView.peakHold && c < mPeakHold.size() && mPeakHold[c].size() == n;
            for (int x = 0; x < plotWidth; ++x)
            {
                const float y = level(columnValue(mSpectrum.bins[c], x));
                const int full = static_cast<int>(std::floor(y)); // rows completely below the trace
                const float frac = y - full;
                if (hold)
                {
                    const int h = static_cast<int>(std::floor(level(columnValue(mPeakHold[c], x))));
                    if (h >= full && h >= 0 && h < plotRows && !(h == full && frac >= 0.1f))
                    {
                        const int row = plotRows - 1 - h;
                        cells[cell(row, x)] = '-';
                        colors[cell(row, x)] = ColorHold;
                    }
                }
                if (y <= 0)
                    continue;
                if (overlay)
                {
                    // only the trace, so the channels don't cover each other
                    const int h = std::min(full, plotRows - 1);
                    const int row = plotRows - 1 - h;
                    cells[cell(row, x)] = mColor ? (y >= plotRows ? '^' : '*') : ChannelLetter(mSpectrum.channels[c]);
                    colors[cell(row, x)] = ColorChannel;
                    cellChannels[cell(row, x)] = mSpectrum.channels[c];
                    continue;
                }
                for (int b = 0; b < plotRows && b <= full; ++b)
                {
                    const int row = plotRows - 1 - b;
                    char ch;
                    if (b < full)
                        ch = '|';
                    else if (frac >= 0.66f)
                        ch = '|';
                    else if (frac >= 0.33f)
                        ch = ':';
                    else if (frac >= 0.1f)
                        ch = '.';
                    else
                        continue;
                    if (b == plotRows - 1 && y >= plotRows)
                        ch = '^'; // clipped at the top
                    cells[cell(row, x)] = ch;
                    colors[cell(row, x)] = ColorChannel;
                    cellChannels[cell(row, x)] = mSpectrum.channels[c];
                }
            }
        }
    }

    // plot rows with the level labels
    for (int r = 0; r < plotRows; ++r)
    {
        setColor(ColorDefault);
        if (!std::isnan(rowLabel[r]))
            out += Format("%5.0f |", rowLabel[r]);
        else
            out += "      |"s;
        for (int x = 0; x < plotWidth; ++x)
        {
            const int i = cell(r, x);
            setColor(static_cast<Color>(colors[i]), cellChannels[i]);
            out += cells[i];
        }
        endLine();
    }

    // frequency axis
    std::string axis(labelWidth - 1, ' ');
    axis += '+';
    for (int x = 0; x < plotWidth; ++x)
        axis += isTickColumn[x] ? '+' : '-';
    textLine(axis);

    std::string labels(labelWidth + plotWidth + 1, ' ');
    int freeFrom = 0;
    for (std::size_t t = 0; t < tickColumns.size(); ++t)
    {
        const std::string label = FormatMHz(tickFrequencies[t], tickStep);
        int start = labelWidth + tickColumns[t] - static_cast<int>(label.size()) / 2;
        start = std::max(start, freeFrom);
        if (start + static_cast<int>(label.size()) > static_cast<int>(labels.size()))
            break;
        labels.replace(start, label.size(), label);
        freeFrom = start + static_cast<int>(label.size()) + 2;
    }
    textLine(labels + (fc > 0 ? " MHz"s : " MHz offset"s));

    // footer: the latest log message for a while, otherwise the keys
    std::string footer;
    Color footerColor = ColorGrid;
    {
        std::lock_guard lk{ gLogMutex };
        if (!gLog.empty() && std::chrono::steady_clock::now() - gLog.back().time < std::chrono::seconds(5))
        {
            footer = gLog.back().text;
            footerColor = gLog.back().level <= LogLevel::Warning ? ColorWarning : ColorDefault;
        }
    }
    if (!status.error.empty())
    {
        footer = status.error;
        footerColor = ColorWarning;
    }
    if (footer.empty())
    {
        footer = mView.help ? "q quit | space freeze | w window | a/A average -/+ | up/down ref level | +/- dB range | "
                              "z/Z zoom | left/right pan | 0 full span | r autoscale | c channel | h peak hold | i swap IQ"s
                            : "q quit  space freeze  w window  a/A avg  arrows ref/pan  +/- range  z/Z zoom  r auto  "
                              "c chan  h hold  ? help"s;
    }
    if (static_cast<int>(footer.size()) > width)
        footer.resize(width);
    setColor(footerColor);
    out += footer;
    endLine(true);
    out += "\x1b[J"s;
    return out;
}

} // namespace lime::cli
