#include "common.h"
#include "SpectrumTUI.h"

#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/StreamConfig.h"
#include "streaming/TRXProcessor.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <signal.h>
#include <thread>
#include "args.hxx"

using namespace lime;
using namespace lime::cli;
using namespace std;

std::atomic<bool> stopProgram(false);
void intHandler(int dummy)
{
    stopProgram.store(true);
}

static uint32_t hex2int(const std::string_view hexstr)
{
    uint32_t value = 0;
    sscanf(hexstr.data(), "%X", &value);
    return value;
}

static bool ParseWindow(const std::string& name, FFT::WindowFunctionType& window)
{
    if (name == "none")
        window = FFT::WindowFunctionType::NONE;
    else if (name == "blackman-harris")
        window = FFT::WindowFunctionType::BLACKMAN_HARRIS;
    else if (name == "hamming")
        window = FFT::WindowFunctionType::HAMMING;
    else if (name == "hann" || name == "hanning")
        window = FFT::WindowFunctionType::HANNING;
    else
        return false;
    return true;
}

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser                parser("limeTRX - Realtime streaming of RF samples", "");
    args::HelpFlag                      helpFlag(parser, "help", "This help", {'h', "help"});

    args::ValueFlag<std::string>        deviceFlag(parser, "name", "Specifies which device to use", {'d', "device"});
    args::NargsValueFlag<int>           chipFlag(parser, "index", "Specify chip index, or index list for aggregation [0,1...]", {'c', "chip"}, args::Nargs{1, static_cast<size_t>(-1)}); // Arg count range [1, size_t::maxValue]
    args::ValueFlag<std::string>        inputFlag(parser, "file path", "Waveform file for samples transmitting", {'i', "input"});
    args::ValueFlag<std::string>        outputFlag(parser, "file path", "Waveform file for received samples", {'o', "output"}, "", args::Options{});
    args::Flag                          looptxFlag(parser, "", "Loop tx samples transmission", {"looptx"});
    args::ValueFlag<int64_t>            samplesCountFlag(parser, "sample count", "Number of samples to receive", {'s', "samplesCount"}, 0, args::Options{});
    args::ValueFlag<int64_t>            timeFlag(parser, "ms", "Time duration in milliseconds to receive", {"time"}, 0, args::Options{});
    args::Flag                          fftFlag(parser, "", "Print the Rx spectrum peak", {"fft"});
    args::Flag                          tuiFlag(parser, "", "Full screen terminal UI with an ASCII plot of the Rx spectrum", {"tui"});
    args::ValueFlag<std::string>        logFlag(parser, "", "Log verbosity: info, warning, error, verbose, debug", {'l', "log"}, "error", args::Options{});
    args::ImplicitValueFlag<std::string>   channelsMaskArg(parser, "channels mask", "which channels to use", {"channelsmask"}, "1", args::Options{});
    args::ImplicitValueFlag<int64_t>    repeaterFlag(parser, "delaySamples", "retransmit received samples with a delay", {"repeater"}, 0, args::Options{});
    args::ValueFlag<std::string>        linkFormatFlag(parser, "I16, I12", "Data transfer format. Default: I12", {"linkFormat"}, "I12", args::Options{});
    args::Flag                          syncPPSFlag(parser, "", "start sampling on next PPS", {"syncPPS"});
    args::ValueFlag<int>                rxSamplesInPacketFlag(parser, "packets", "number of samples in Rx packet", {"rxSamplesInPacket"}, 0, args::Options{});
    args::ValueFlag<int>                txSamplesInPacketFlag(parser, "packets", "number of samples in Tx packet", {"txSamplesInPacket"}, 0, args::Options{});
    args::ValueFlag<int>                rxPacketsInBatchFlag(parser, "packets", "number of Rx packets in data transfer", {"rxPacketsInBatch"}, 0, args::Options{});
    args::ValueFlag<int>                txPacketsInBatchFlag(parser, "packets", "number of Tx packets in data transfer", {"txPacketsInBatch"}, 0, args::Options{});
    args::ValueFlag<int>                latencyFlag(parser, "us", "Expected data transfer latency in microseconds", {"latency"}, 0, args::Options{});
    args::ValueFlag<int>                workerCountFlag(parser, "workers", "Samples processing worker thread count", {"workers"}, 0, args::Options{});
    args::ValueFlag<int>                fftSizeFlag(parser, "samplesCount", "FFT size in samples", {"fftSize"}, 16384, args::Options{});
    args::ValueFlag<std::string>        windowFlag(parser, "name", "FFT window: none, blackman-harris, hamming, hann. Default: none, blackman-harris with --tui", {"window"}, "", args::Options{});
    args::ValueFlag<int>                averageFlag(parser, "count", "Number of FFTs to average. Default: 1, 4 with --tui", {"average"}, 0, args::Options{});
    args::ValueFlag<std::string>        timestampFlag(parser, "", "Timestamp type: ticks, seconds, unix", {'t', "timestamp"}, "ticks", args::Options{});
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

    const std::string devName = args::get(deviceFlag);
    const bool showFFT = fftFlag;
    const bool tui = tuiFlag;
    const uint32_t channelsMask = hex2int(args::get(channelsMaskArg));
    std::vector<int> chipIndexes = ParseIntArray(chipFlag);
    logVerbosity = strToLogLevel(args::get(logFlag));

    TRXProcessor::Config config;
    config.channels.clear();
    for (int i = 0; i < 16; ++i)
        if (channelsMask & (1 << i))
            config.channels.push_back(i);
    if (config.channels.empty())
    {
        cerr << "No channels selected" << std::endl;
        return EXIT_FAILURE;
    }

    config.linkFormat = DataFormat::I12;
    if (linkFormatFlag)
    {
        std::string val = args::get(linkFormatFlag);
        if (val == "I16")
            config.linkFormat = DataFormat::I16;
        else if (val == "I12")
            config.linkFormat = DataFormat::I12;
        else
        {
            cerr << "Invalid linkFormat "sv << val << std::endl;
            return EXIT_FAILURE;
        }
    }

    {
        const std::string str = args::get(timestampFlag);
        if ("seconds"sv == str)
            config.timestampType = TimestampType::REALTIME_SECONDS;
        else if ("unix"sv == str)
            config.timestampType = TimestampType::UNIX_EPOCH;
        else
            config.timestampType = TimestampType::SAMPLE_TICKS;
    }

    config.extraConfig.waitPPS = syncPPSFlag;
    config.extraConfig.rx.samplesInPacket = args::get(rxSamplesInPacketFlag);
    config.extraConfig.tx.samplesInPacket = args::get(txSamplesInPacketFlag);
    config.extraConfig.rx.packetsInBatch = args::get(rxPacketsInBatchFlag);
    config.extraConfig.tx.packetsInBatch = args::get(txPacketsInBatchFlag);
    config.extraConfig.rx.latency = std::chrono::microseconds(args::get(latencyFlag));
    config.extraConfig.tx.latency = config.extraConfig.rx.latency;
    config.extraConfig.rx.workerCount = args::get(workerCountFlag);
    config.extraConfig.tx.workerCount = args::get(workerCountFlag);

    if (args::get(fftSizeFlag) <= 0)
    {
        cerr << "Invalid fftSize" << std::endl;
        return EXIT_FAILURE;
    }
    config.fftSize = args::get(fftSizeFlag);

    FFT::WindowFunctionType window = tui ? FFT::WindowFunctionType::BLACKMAN_HARRIS : FFT::WindowFunctionType::NONE;
    if (windowFlag && !ParseWindow(args::get(windowFlag), window))
    {
        cerr << "Invalid window "sv << args::get(windowFlag) << std::endl;
        return EXIT_FAILURE;
    }
    const int averageCount = averageFlag ? args::get(averageFlag) : (tui ? 4 : 1);

    // the receiving always runs, it provides the timestamps for the repeater
    if (repeaterFlag)
    {
        config.txSource = TRXProcessor::TxSource::Repeater;
        config.repeaterDelay = args::get(repeaterFlag);
    }
    else if (inputFlag)
    {
        config.txSource = TRXProcessor::TxSource::File;
        config.txFilename = args::get(inputFlag);
        config.txLoop = looptxFlag;
    }

    const std::string rxFilename = args::get(outputFlag);
    config.recordFilename = rxFilename;
    config.samplesLimit = args::get(samplesCountFlag);
    config.recordSamples = config.samplesLimit;
    config.duration = std::chrono::milliseconds(args::get(timeFlag));

    SDRDevice* device = ConnectToFilteredOrDefaultDevice(devName);
    if (!device)
        return EXIT_FAILURE;

    device->SetMessageLogCallback(lime::cli::LogCallback);
    lime::registerLogHandler(lime::cli::LogCallback);

    // if chip index is not specified and device has only one, use it by default
    if (chipIndexes.empty() && device->GetDescriptor().rfSOC.size() == 1)
        chipIndexes.push_back(0);
    if (chipIndexes.empty())
    {
        cerr << "Specify the chip index (-c)"sv << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }
    config.chipIndex = chipIndexes.front();

    if (!rxFilename.empty())
        std::cout << "Rx data to file: "sv << rxFilename << std::endl;

    TRXProcessor processor;
    processor.SetWindowFunction(window);
    processor.SetAverageCount(averageCount);
    if (processor.Start(device, config) != OpStatus::Success)
    {
        cerr << "Failed to start streaming: "sv << processor.GetStatus().error << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }

    signal(SIGINT, intHandler);

    if (tui)
    {
        // keep the log messages from printing over the plot
        device->SetMessageLogCallback(SpectrumTUI::LogMessage);
        lime::registerLogHandler(SpectrumTUI::LogMessage);
        {
            SpectrumTUI screen(processor, device->GetDescriptor().name);
            screen.Run(stopProgram);
        }
        processor.Stop();
        device->SetMessageLogCallback(lime::cli::LogCallback);
        lime::registerLogHandler(lime::cli::LogCallback);
        SpectrumTUI::FlushLog();
    }
    else
    {
        const double centerFrequency = processor.GetConfig().centerFrequency;
        TRXProcessor::Spectrum spectrum;
        auto nextReport = std::chrono::steady_clock::now();
        while (!stopProgram.load() && processor.IsRunning())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const auto now = std::chrono::steady_clock::now();
            if (now < nextReport)
                continue;
            nextReport = now + std::chrono::milliseconds(500);

            const TRXProcessor::Status status = processor.GetStatus();
            std::cerr << "Samples received: " << status.samplesReceived;
            if (showFFT && processor.GetSpectrum(spectrum))
            {
                const auto peak = TRXProcessor::FindPeak(spectrum.bins.at(0), spectrum.sampleRate);
                std::cerr << " Peak amplitude " << std::fixed << std::setprecision(2) << peak.amplitude << " dBFS @ "
                          << std::setprecision(3) << (centerFrequency + peak.frequency) / 1e6 << " MHz";
            }
            std::cerr << endl;
        }
        processor.Stop();
    }

    const TRXProcessor::Status status = processor.GetStatus();
    DeviceRegistry::freeDevice(device);

    if (!status.error.empty())
    {
        cerr << status.error << endl;
        return EXIT_FAILURE;
    }
    if (tui || showFFT)
        cerr << "Samples received: " << status.samplesReceived << endl;
    return EXIT_SUCCESS;
}
