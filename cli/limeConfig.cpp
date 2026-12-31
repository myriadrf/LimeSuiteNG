#include "common.h"

#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/IRFSOC.h"
#include "limesuiteng/IToneGenerator.h"
#include "limesuiteng/IRxAGC.h"
#include "limesuiteng/ITrimDAC.h"
#include "DeviceTreeNode.h"
#include "limesuiteng/Logger.h"

#include "chips/LMS8001/LMS8001.h"

#include <cassert>
#include <cmath>
#include <limits>
#include <cstring>
#include <string_view>
#include "args.hxx"

using namespace std;
using namespace lime;
using namespace lime::cli;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

/// Finds the first module of type T, e.g. ITrimDAC, in the device tree.
template<class T> static T* FindModule(const std::shared_ptr<DeviceTreeNode>& node)
{
    if (!node)
        return nullptr;
    if (node->moduleClass == T::DeviceTreeClass)
        return static_cast<T*>(node->module);
    for (const auto& child : node->children)
    {
        T* module = FindModule<T>(child);
        if (module)
            return module;
    }
    return nullptr;
}

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser            parser("limeConfig - SDR parameters configuring", "");
    args::HelpFlag                  help(parser, "help", "This help", {'h', "help"});
    args::ValueFlag<std::string>    deviceFlag(parser, "device", "Specifies which device to use", {'d', "device"}, "");
    args::NargsValueFlag<int>       chipFlag(parser, "chip", "Selects destination chip/chips", {'c', "chips"}, {1, static_cast<size_t>(-1)});
    args::ValueFlag<std::string>    logFlag(parser, "log level", "Log verbosity: info, warning, error, verbose, debug", {'l', "log"}, "error");
    args::Flag                      initializeFlag(parser, "", "Reset and fully configure device using default values and the provided parameters. Without this flag only the provided parameters are changed", {'i', "initialize"});
    args::ValueFlag<std::string>    chMaskFlag(parser, "mask", "Bitmask of channels to apply the parameters to (e.g. 0x3). Default: all channels", {"chmask"});

    args::ValueFlag<double>         refclkFlag(parser, "reference clock", "Reference clock in Hz", {"refclk"});
    args::ValueFlag<std::string>    refclkSourceFlag(parser, "reference clock source", "Reference clock input source (internal/external)", {"refclk_source"});
    args::ValueFlag<double>         samplerateFlag(parser, "sample rate", "Sampling rate in Hz", {"samplerate"});

    args::Group                     rxGroup(parser, "Receiver"); // NOLINT(cppcoreguidelines-slicing)
    args::ValueFlag<bool>           rxenFlag(parser, "rx enable", "Enable receiver [0, 1]", {"rxen"});
    args::ValueFlag<double>         rxloFlag(parser, "rxlo", "Receiver center frequency in Hz", {"rxlo"});
    args::ValueFlag<std::string>    rxpathFlag(parser, "antenna name", "Receiver antenna path, auto - the best one for the center frequency", {"rxpath"}, "");
    args::ValueFlag<double>         rxlpfFlag(parser, "Hz", "Receiver low pass filter bandwidth in Hz", {"rxlpf"});
    args::ValueFlag<double>         rxgfirFlag(parser, "Hz", "Receiver digital GFIR low pass filter bandwidth in Hz", {"rxgfir"});
    args::ValueFlag<uint32_t>       rxoversampleFlag(parser, "", "Receiver decimation 1,2,4,8...", {"rxoversample"});
    args::ValueFlag<bool>           rxtestsignalFlag(parser, "", "Enables receiver test signal if available", {"rxtestsignal"});
    args::ValueFlag<double>         rxGainFlag(parser, "", "Rx gain", {"rxgain"});
    args::ValueFlag<std::string>    rxAgcFlag(parser, "on|off|get", "Turns the automatic Rx gain control of the selected channels on or off, after all the other parameters are applied. It works while streaming and starts from the gain set with --rxgain. \"get\" prints its state", {"rxagc"});
    args::ValueFlag<int>            rxAgcTargetFlag(parser, "dBFS", "Peak level that the Rx AGC sets, the gain changes when the peak is 3 dB above or 6 dB below it. Range [-57, -4], -6 until it is set, the device keeps it until its firmware is restarted", {"rxagctarget"});
    args::Flag                      rxCalibrateFlag(parser, "", "Calibrates Rx DC and IQ imbalance", {"rxcalibrate"});
    args::Flag                      rxAlignFlag(parser, "", "Aligns the phases of the chip's Rx channels for MIMO, after all the other parameters are applied. Uses internal loopbacks, the device must not be streaming", {"rxalign"});

    args::Group                     txGroup(parser, "Transmitter"); // NOLINT(cppcoreguidelines-slicing)
    args::ValueFlag<bool>           txenFlag(parser, "tx enable", "Enable transmitter", {"txen"});
    args::ValueFlag<double>         txloFlag(parser, "txlo", "Transmitter center frequency in Hz", {"txlo"});
    args::ValueFlag<std::string>    txpathFlag(parser, "antenna name", "Transmitter antenna path, auto - the best one for the center frequency", {"txpath"}, "");
    args::ValueFlag<double>         txlpfFlag(parser, "Hz", "Transmitter low pass filter bandwidth in Hz", {"txlpf"});
    args::ValueFlag<double>         txgfirFlag(parser, "Hz", "Transmitter digital GFIR low pass filter bandwidth in Hz", {"txgfir"});
    args::ValueFlag<uint32_t>       txoversampleFlag(parser, "", "Transmitter interpolation 1,2,4,8...", {"txoversample"});
    args::ValueFlag<bool>           txtestsignalFlag(parser, "", "Enables transmitter test signal if available", {"txtestsignal"});
    args::ValueFlag<double>         txGainFlag(parser, "", "Tx gain", {"txgain"});
    args::Flag                      txCalibrateFlag(parser, "", "Calibrates Tx DC and IQ imbalance", {"txcalibrate"});
    args::ValueFlag<std::string>    txToneFlag(parser, "Hz|off", "Transmits a tone from the Tx tone generator at the given frequency offset from the Tx LO in Hz (0 for DC, use --txtone=-1e6 for negative offsets), \"off\" stops it. The tone keeps running after the program exits, until a Tx stream starts", {"txtone"});
    args::ValueFlag<double>         txToneAmplitudeFlag(parser, "0-1", "Tx tone generator amplitude relative to full scale. Default when starting the tone: 0.9", {"txtoneamplitude"});

    args::ValueFlag<std::string>    trimDacFlag(parser, "value|get|stored", "Sets the reference oscillator (VCTCXO) trim DAC to the given value, without storing it to the non-volatile memory. \"get\" prints the current value, \"stored\" prints the value stored in the non-volatile memory", {"trimdac"});
    args::Flag                      storeTrimDacFlag(parser, "", "Stores the trim DAC value to the non-volatile memory, where the device loads it from at power up: the value given with --trimdac, or the current one", {"storetrimdac"});

    args::ValueFlag<std::string>    iniFlag(parser, "", "Path to LMS7002M .ini configuration file to use as a base", {"ini"}, "");
    args::ValueFlag<std::string>    lms8ini(parser, "", "Path to LMS8001 .ini configuration file to use as a base", {"lms8ini"}, "");
    // clang-format on

    try
    {
        parser.ParseCLI(argc, argv);
    } catch (const args::Help&)
    {
        cout << parser;
        return EXIT_SUCCESS;
    } catch (const std::exception& e)
    {
        cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }

    if (argc == 1)
    {
        std::cout << parser;
        return EXIT_SUCCESS;
    }

    const bool doConfigure = refclkFlag || refclkSourceFlag || samplerateFlag || rxenFlag || rxloFlag || rxpathFlag || rxlpfFlag ||
                             rxgfirFlag || rxoversampleFlag || rxtestsignalFlag || rxGainFlag || rxCalibrateFlag || txenFlag ||
                             txloFlag || txpathFlag || txlpfFlag || txgfirFlag || txoversampleFlag || txtestsignalFlag ||
                             txGainFlag || txCalibrateFlag || rxAlignFlag;
    const bool doTone = txToneFlag;

    const std::string devName = args::get(deviceFlag);
    const bool initializeBoard = initializeFlag;
    const std::string iniFilename = args::get(iniFlag);
    const std::string rxAntennaName = args::get(rxpathFlag);
    const std::string txAntennaName = args::get(txpathFlag);

    logVerbosity = strToLogLevel(args::get(logFlag));
    std::vector<int> chipIndexes = ParseIntArray(chipFlag);

    uint32_t channelMask = std::numeric_limits<uint32_t>::max();
    if (chMaskFlag)
    {
        try
        {
            channelMask = std::stoul(args::get(chMaskFlag), nullptr, 0);
        } catch (const std::exception&)
        {
            cerr << "Invalid channels mask: "sv << args::get(chMaskFlag) << endl;
            return EXIT_FAILURE;
        }
    }

    // Tx tone generator: frequency offset, or disabled
    bool txToneEnable = false;
    double txToneFrequency = 0;
    if (txToneFlag)
    {
        const std::string value = args::get(txToneFlag);
        if (value != "off"sv)
        {
            try
            {
                size_t parsed = 0;
                txToneFrequency = std::stod(value, &parsed);
                if (parsed != value.size())
                    throw std::invalid_argument(value);
            } catch (const std::exception&)
            {
                cerr << "Invalid Tx tone frequency: "sv << value << endl;
                return EXIT_FAILURE;
            }
            txToneEnable = true;
        }
    }
    const double txToneAmplitude = txToneAmplitudeFlag ? args::get(txToneAmplitudeFlag) : 0.9;
    if (txToneAmplitude < 0 || txToneAmplitude > 1)
    {
        cerr << "Tx tone amplitude must be in range [0, 1]"sv << endl;
        return EXIT_FAILURE;
    }
    if (txToneAmplitudeFlag && !txToneFlag)
    {
        cerr << "--txtoneamplitude requires --txtone"sv << endl;
        return EXIT_FAILURE;
    }

    const std::string rxAgcMode = args::get(rxAgcFlag);
    if (rxAgcFlag && rxAgcMode != "on"sv && rxAgcMode != "off"sv && rxAgcMode != "get"sv)
    {
        cerr << "Invalid Rx AGC mode: "sv << rxAgcMode << endl;
        return EXIT_FAILURE;
    }
    if (rxAgcTargetFlag && rxAgcMode != "on"sv)
    {
        cerr << "--rxagctarget requires --rxagc=on"sv << endl;
        return EXIT_FAILURE;
    }

    // Reference oscillator trim DAC: value to set, or read the current one
    const bool trimDacGet = trimDacFlag && args::get(trimDacFlag) == "get"sv;
    const bool trimDacGetStored = trimDacFlag && args::get(trimDacFlag) == "stored"sv;
    int64_t trimDacValue = -1;
    if (trimDacFlag && !trimDacGet && !trimDacGetStored)
    {
        const std::string value = args::get(trimDacFlag);
        try
        {
            size_t parsed = 0;
            trimDacValue = std::stoll(value, &parsed, 0);
            if (parsed != value.size() || trimDacValue < 0)
                throw std::invalid_argument(value);
        } catch (const std::exception&)
        {
            cerr << "Invalid trim DAC value: "sv << value << endl;
            return EXIT_FAILURE;
        }
    }

    int32_t referenceClockSource = 0;
    if (refclkSourceFlag)
    {
        const std::string clksrc = args::get(refclkSourceFlag);
        if (clksrc == "internal")
            referenceClockSource = 0;
        else if (clksrc == "external")
            referenceClockSource = 1;
        else
        {
            cerr << "Invalid reference clock source"sv << endl;
            return EXIT_FAILURE;
        }
        if (!initializeBoard)
        {
            cerr << "Reference clock source can only be changed together with --initialize"sv << endl;
            return EXIT_FAILURE;
        }
    }

    // Channel configuration with defaults and the values provided in the arguments, used for full initialization
    ChannelConfig chConfig;
    // clang-format off
    if (samplerateFlag)
    {
        chConfig.rx.sampleRate = args::get(samplerateFlag);
        chConfig.tx.sampleRate = args::get(samplerateFlag);
    }
    if (rxenFlag)           chConfig.rx.enabled = args::get(rxenFlag);
    if (rxloFlag)           chConfig.rx.centerFrequency = args::get(rxloFlag);
    if (rxlpfFlag)          chConfig.rx.lpf = args::get(rxlpfFlag);
    if (rxgfirFlag)
    {
        chConfig.rx.gfir.bandwidth = args::get(rxgfirFlag);
        chConfig.rx.gfir.enabled = true;
    }
    if (rxoversampleFlag)   chConfig.rx.oversample = args::get(rxoversampleFlag);
    if (rxtestsignalFlag)   chConfig.rx.testSignal.enabled = args::get(rxtestsignalFlag);
    if (rxGainFlag)         chConfig.rx.gain[eGainTypes::GENERIC] = args::get(rxGainFlag);
    if (rxCalibrateFlag)    chConfig.rx.calibrate = CalibrationFlag::DCIQ;

    if (txenFlag)           chConfig.tx.enabled = args::get(txenFlag);
    if (txloFlag)           chConfig.tx.centerFrequency = args::get(txloFlag);
    if (txlpfFlag)          chConfig.tx.lpf = args::get(txlpfFlag);
    if (txgfirFlag)
    {
        chConfig.tx.gfir.bandwidth = args::get(txgfirFlag);
        chConfig.tx.gfir.enabled = true;
    }
    if (txoversampleFlag)   chConfig.tx.oversample = args::get(txoversampleFlag);
    if (txtestsignalFlag)   chConfig.tx.testSignal.enabled = args::get(txtestsignalFlag);
    if (txGainFlag)         chConfig.tx.gain[eGainTypes::GENERIC] = args::get(txGainFlag);
    if (txCalibrateFlag)    chConfig.tx.calibrate = CalibrationFlag::DCIQ;
    // clang-format on

    auto handles = DeviceRegistry::enumerate();
    if (handles.size() == 0)
    {
        cerr << "No devices found"sv << endl;
        return EXIT_FAILURE;
    }

    SDRDevice* device = ConnectToFilteredOrDefaultDevice(devName);
    if (!device)
        return EXIT_FAILURE;

    // if chip index is not specified and device has only one, use it by default
    if (chipIndexes.empty() && device->GetDescriptor().rfSOC.size() == 1)
        chipIndexes.push_back(0);

    for (int index : chipIndexes)
    {
        if (index < 0 || static_cast<size_t>(index) >= device->GetDescriptor().rfSOC.size())
        {
            cerr << "Invalid chip index: "sv << index << endl;
            DeviceRegistry::freeDevice(device);
            return EXIT_FAILURE;
        }
    }

    device->SetMessageLogCallback(lime::cli::LogCallback);
    lime::registerLogHandler(lime::cli::LogCallback);

    // throws on failure, unsupported parameters are reported but do not stop the rest of the configuration
    auto check = [](OpStatus status, const std::string& what, int channel = -1) {
        if (status == OpStatus::Success)
            return;
        const std::string target = channel >= 0 ? " (channel "s + std::to_string(channel) + ")"s : ""s;
        if (status == OpStatus::NotImplemented || status == OpStatus::NotSupported)
        {
            cerr << "Warning: "sv << what << target << " is not supported by the device"sv << endl;
            return;
        }
        throw std::runtime_error("failed to "s + what + target);
    };

    // The tone generator is set last, configuring and calibrating the channels can use and stop it
    auto applyTone = [&](int moduleId, const std::vector<uint8_t>& channels) {
        if (!doTone)
            return;
        for (uint8_t ch : channels)
        {
            double clockRate = 0;
            IToneGenerator* tone = device->GetToneGenerator(moduleId, TRXDir::Tx, ch, &clockRate);
            if (!tone)
            {
                cerr << "Warning: Tx tone generator (channel "sv << static_cast<int>(ch) << ") is not supported by the device"sv
                     << endl;
                continue;
            }
            if (!txToneEnable)
            {
                check(tone->Enabled(false), "stop Tx tone"s, ch);
                continue;
            }
            if (clockRate <= 0)
                throw std::runtime_error("unknown Tx tone generator sample rate (channel "s + std::to_string(ch) + ")"s);
            const double weight = txToneFrequency / clockRate;
            if (std::fabs(weight) > 0.5)
                throw std::runtime_error(
                    "Tx tone frequency is outside of the +/-"s + std::to_string(std::lround(clockRate / 2)) + " Hz Nyquist range"s);
            check(tone->SetAmplitude(txToneAmplitude), "set Tx tone amplitude"s, ch);
            check(tone->SetFrequency(weight), "set Tx tone frequency"s, ch);
            check(tone->Enabled(true), "start Tx tone"s, ch);
        }
    };

    // The Rx channels are aligned after everything that resets the clocks, LOs or Rx paths, and before the tone,
    // the alignment uses the Tx paths
    auto applyRxAlign = [&](int moduleId) {
        if (rxAlignFlag)
            check(device->AlignRxChannelsPhase(moduleId), "align Rx channels phase"s);
    };

    // The AGC starts from the configured gain
    auto applyRxAgc = [&]() {
        if (!rxAgcFlag)
            return;
        IRxAGC* agc = FindModule<IRxAGC>(device->GetDescriptor().socTree);
        if (!agc)
            throw std::runtime_error("the device does not have Rx AGC"s);

        if (rxAgcTargetFlag)
        {
            IRxAGC::Config config;
            config.targetLevel_dBFS = args::get(rxAgcTargetFlag);
            config.highLevel_dBFS = config.targetLevel_dBFS + 3;
            config.lowLevel_dBFS = config.targetLevel_dBFS - 6;
            check(agc->Configure(config), "configure Rx AGC"s);
        }
        const int channelCount = device->GetDescriptor().rfSOC.at(0).channelCount;
        for (int ch = 0; ch < channelCount; ++ch)
        {
            if (!(channelMask & (1u << ch)))
                continue;
            if (rxAgcMode != "get"sv)
            {
                check(agc->Enable(ch, rxAgcMode == "on"sv), "set Rx AGC"s, ch);
                continue;
            }
            IRxAGC::Status status;
            check(agc->GetStatus(ch, status), "read Rx AGC status"s, ch);
            cout << "Rx AGC ch"sv << ch << ": "sv;
            if (status.enabled)
                cout << "on, gain "sv << status.gain_dB << " dB, peak "sv << std::fixed << std::setprecision(1) << status.peak_dBFS
                     << " dBFS, "sv << status.gainChanges << " gain changes, "sv << status.overloads << " overloads"sv << endl;
            else
                cout << "off"sv << endl;
        }
    };

    // The trim DAC is set after the chips are configured, initializing the board can reload its default value
    auto applyTrimDac = [&]() {
        if (!trimDacFlag && !storeTrimDacFlag)
            return;
        ITrimDAC* dac = FindModule<ITrimDAC>(device->GetDescriptor().socTree);
        if (!dac)
            throw std::runtime_error("the device does not have a trim DAC"s);

        auto read = [&](bool nonVolatile) {
            uint32_t value = 0;
            const OpStatus status = nonVolatile ? dac->GetNonVolatileValue(value) : dac->GetValue(value);
            if (status == OpStatus::NotSupported)
                throw std::runtime_error("the device does not store the trim DAC value"s);
            if (status != OpStatus::Success)
                throw std::runtime_error(
                    nonVolatile ? "failed to read the stored trim DAC value"s : "failed to read the trim DAC"s);
            return value;
        };

        if (trimDacGet)
            cout << read(false) << endl;
        if (trimDacGetStored)
            cout << read(true) << endl;

        const Range<uint32_t> range = dac->GetRange();
        if (trimDacValue >= 0)
        {
            if (trimDacValue < range.min || trimDacValue > range.max)
                throw std::runtime_error(
                    "trim DAC value is outside of range ["s + std::to_string(range.min) + ", "s + std::to_string(range.max) + "]"s);
            if (dac->SetValue(static_cast<uint32_t>(trimDacValue)) != OpStatus::Success)
                throw std::runtime_error("failed to set the trim DAC"s);
        }

        if (storeTrimDacFlag)
        {
            const uint32_t value = trimDacValue >= 0 ? static_cast<uint32_t>(trimDacValue) : read(false);
            const OpStatus status = dac->SetNonVolatileValue(value);
            if (status == OpStatus::NotSupported)
                throw std::runtime_error("the device does not store the trim DAC value"s);
            if (status == OpStatus::OutOfRange)
                throw std::runtime_error("trim DAC value "s + std::to_string(value) + " can not be stored"s);
            if (status != OpStatus::Success)
                throw std::runtime_error("failed to store the trim DAC value"s);
        }
    };

    try
    {
        std::string configFilepath = ""s;
        if (!iniFilename.empty())
        {
            // resolve a relative path against the working directory, the standard CLI
            // behavior; keying it off argv[0] broke PATH invocation and pointed at the
            // installed binary's directory
            configFilepath = iniFilename;

            // .ini file replaces the defaults, so reset the chips before loading it
            if (initializeBoard && device->Init() != OpStatus::Success)
                throw std::runtime_error("failed to initialize device"s);
        }

        for (int moduleId : chipIndexes)
        {
            if (lms8ini)
            {
                // relative paths resolve against the working directory, like --ini
                const std::string lms8Filepath = args::get(lms8ini);
                LMS8001* lms8 = static_cast<LMS8001*>(device->GetInternalChip(moduleId));
                if (!lms8)
                    throw std::runtime_error("failed to get internal chip "s + std::to_string(moduleId));
                if (!lms8Filepath.empty() && lms8->LoadConfig(lms8Filepath) != OpStatus::Success)
                    throw std::runtime_error("error loading file: "s + lms8Filepath);
                if (lms8->SmartTune(args::get(txloFlag), 300e3, 50, 2, false, 0) != OpStatus::Success)
                    throw std::runtime_error("LMS8001 smart tune failed"s);
            }
            if (!lms8ini || !configFilepath.empty())
            {
                IRFSOC* chip = device->GetRFSOC(moduleId);
                if (!chip)
                    throw std::runtime_error("failed to get RF SoC "s + std::to_string(moduleId));
                if (!configFilepath.empty() && chip->LoadConfig(configFilepath) != OpStatus::Success)
                    throw std::runtime_error("error loading file: "s + configFilepath);
            }

            const auto& chipDescriptor = device->GetDescriptor().rfSOC[moduleId];

            // the center frequency that will be in use after the configuration
            auto autoSelectPath = [&](TRXDir dir) {
                auto& loFlag = dir == TRXDir::Rx ? rxloFlag : txloFlag;
                const char* dirName = dir == TRXDir::Rx ? "Rx" : "Tx";
                if (!loFlag && initializeBoard)
                    throw std::runtime_error("automatic "s + dirName + " antenna selection needs the center frequency"s);
                const double frequency = loFlag ? args::get(loFlag) : device->GetFrequency(moduleId, dir, channelMask & 1 ? 0 : 1);
                const int path = chipDescriptor.SelectAntenna(dir, frequency);
                if (path < 0)
                    throw std::runtime_error("the frequencies of the "s + dirName + " antennas are not known"s);
                cout << dirName << " antenna selected for "sv << frequency / 1e6 << " MHz: "sv
                     << chipDescriptor.pathNames.at(dir).at(path) << endl;
                return path;
            };

            int rxPathIndex = -1;
            int txPathIndex = -1;
            if (rxAntennaName == "auto"sv)
                rxPathIndex = autoSelectPath(TRXDir::Rx);
            else if (!rxAntennaName.empty())
            {
                rxPathIndex = AntennaNameToIndex(chipDescriptor.pathNames.at(TRXDir::Rx), rxAntennaName);
                if (rxPathIndex < 0)
                    throw std::runtime_error("invalid Rx antenna name"s);
            }
            if (txAntennaName == "auto"sv)
                txPathIndex = autoSelectPath(TRXDir::Tx);
            else if (!txAntennaName.empty())
            {
                txPathIndex = AntennaNameToIndex(chipDescriptor.pathNames.at(TRXDir::Tx), txAntennaName);
                if (txPathIndex < 0)
                    throw std::runtime_error("invalid Tx antenna name"s);
            }

            std::vector<uint8_t> channels;
            for (int i = 0; i < chipDescriptor.channelCount && i < 32; ++i)
                if (channelMask & (1u << i))
                    channels.push_back(i);

            if (channels.empty())
                throw std::runtime_error("channels mask does not select any channel of chip "s + std::to_string(moduleId));

            if (initializeBoard)
            {
                SDRConfig config;
                config.skipDefaults = !configFilepath.empty();
                config.referenceClockSource = referenceClockSource;
                if (refclkFlag)
                    config.referenceClockFreq = args::get(refclkFlag);

                // channels not selected by the mask keep the default configuration
                for (uint8_t ch : channels)
                {
                    config.channel[ch] = chConfig;
                    if (rxPathIndex >= 0)
                        config.channel[ch].rx.path = rxPathIndex;
                    if (txPathIndex >= 0)
                        config.channel[ch].tx.path = txPathIndex;
                }

                if (device->Configure(config, moduleId) != OpStatus::Success)
                    throw std::runtime_error("failed to configure device (chip "s + std::to_string(moduleId) + ")"s);
                applyRxAlign(moduleId);
                applyTone(moduleId, channels);
                continue;
            }

            if (!doConfigure)
            {
                applyTone(moduleId, channels);
                continue;
            }

            if (refclkFlag)
                check(device->SetClockFreq(
                          static_cast<uint8_t>(LMS7002M::ClockID::CLK_REFERENCE), args::get(refclkFlag), moduleId * 2),
                    "set reference clock"s);

            for (uint8_t ch : channels)
            {
                if (rxenFlag)
                    check(device->EnableChannel(moduleId, TRXDir::Rx, ch, args::get(rxenFlag)), "enable Rx channel"s, ch);
                if (txenFlag)
                    check(device->EnableChannel(moduleId, TRXDir::Tx, ch, args::get(txenFlag)), "enable Tx channel"s, ch);
            }

            // sample rate is common to all channels of the chip
            if (samplerateFlag || rxoversampleFlag || txoversampleFlag)
            {
                const uint8_t ch = channels.front();
                const double sampleRate =
                    samplerateFlag ? args::get(samplerateFlag) : device->GetSampleRate(moduleId, TRXDir::Rx, ch, nullptr);
                const uint8_t oversample = rxoversampleFlag   ? args::get(rxoversampleFlag)
                                           : txoversampleFlag ? args::get(txoversampleFlag)
                                                              : 0;
                check(device->SetSampleRate(moduleId, TRXDir::Rx, ch, sampleRate, oversample), "set sample rate"s);
            }

            for (uint8_t ch : channels)
            {
                // clang-format off
                if (rxloFlag)         check(device->SetFrequency(moduleId, TRXDir::Rx, ch, args::get(rxloFlag)), "set Rx LO"s, ch);
                if (txloFlag)         check(device->SetFrequency(moduleId, TRXDir::Tx, ch, args::get(txloFlag)), "set Tx LO"s, ch);
                if (rxPathIndex >= 0) check(device->SetAntenna(moduleId, TRXDir::Rx, ch, rxPathIndex), "set Rx antenna"s, ch);
                if (txPathIndex >= 0) check(device->SetAntenna(moduleId, TRXDir::Tx, ch, txPathIndex), "set Tx antenna"s, ch);
                if (rxlpfFlag)        check(device->SetLowPassFilter(moduleId, TRXDir::Rx, ch, args::get(rxlpfFlag)), "set Rx LPF"s, ch);
                if (txlpfFlag)        check(device->SetLowPassFilter(moduleId, TRXDir::Tx, ch, args::get(txlpfFlag)), "set Tx LPF"s, ch);
                if (rxGainFlag)       check(device->SetGain(moduleId, TRXDir::Rx, ch, eGainTypes::GENERIC, args::get(rxGainFlag)), "set Rx gain"s, ch);
                if (txGainFlag)       check(device->SetGain(moduleId, TRXDir::Tx, ch, eGainTypes::GENERIC, args::get(txGainFlag)), "set Tx gain"s, ch);
                if (rxgfirFlag)       check(device->ConfigureGFIR(moduleId, TRXDir::Rx, ch, chConfig.rx.gfir), "set Rx GFIR"s, ch);
                if (txgfirFlag)       check(device->ConfigureGFIR(moduleId, TRXDir::Tx, ch, chConfig.tx.gfir), "set Tx GFIR"s, ch);
                if (rxtestsignalFlag) check(device->SetTestSignal(moduleId, TRXDir::Rx, ch, chConfig.rx.testSignal), "set Rx test signal"s, ch);
                if (txtestsignalFlag) check(device->SetTestSignal(moduleId, TRXDir::Tx, ch, chConfig.tx.testSignal), "set Tx test signal"s, ch);
                // clang-format on
            }

            // calibrate after all the parameters have been applied
            for (uint8_t ch : channels)
            {
                if (rxCalibrateFlag)
                    check(device->Calibrate(moduleId, TRXDir::Rx, ch, device->GetSampleRate(moduleId, TRXDir::Rx, ch, nullptr)),
                        "calibrate Rx"s,
                        ch);
                if (txCalibrateFlag)
                    check(device->Calibrate(moduleId, TRXDir::Tx, ch, device->GetSampleRate(moduleId, TRXDir::Tx, ch, nullptr)),
                        "calibrate Tx"s,
                        ch);
            }

            applyRxAlign(moduleId);
            applyTone(moduleId, channels);
        }
        applyRxAgc();
        applyTrimDac();
    } catch (std::runtime_error& e)
    {
        DeviceRegistry::freeDevice(device);
        cerr << "Config failed: "sv << e.what() << endl;
        return EXIT_FAILURE;
    } catch (std::logic_error& e)
    {
        DeviceRegistry::freeDevice(device);
        cerr << "Config failed: "sv << e.what() << endl;
        return EXIT_FAILURE;
    }

    DeviceRegistry::freeDevice(device);

    return EXIT_SUCCESS;
}
