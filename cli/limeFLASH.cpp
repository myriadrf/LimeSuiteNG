#include "common.h"
#include <filesystem>
#include "args.hxx"

#include "limesuiteng/SDRDescriptor.h"

using namespace std;
using namespace lime;
using namespace lime::cli;

SDRDevice* device = nullptr;
bool terminateProgress(false);

void intHandler(int sig)
{
    if (terminateProgress == true)
    {
        cerr << "Force exiting"sv << endl;
        exit(-1);
    }
    terminateProgress = true;
}

static void PrintMemoryDevices(SDRDescriptor descriptor)
{
    for (const auto& memoryDevice : descriptor.memoryDevices)
    {
        cerr << '\t' << memoryDevice.first << endl;
    }
}

static const std::shared_ptr<DataStorage> FindMemoryDeviceByName(SDRDevice* device, const std::string_view targetName)
{
    if (!device)
    {
        return std::make_shared<DataStorage>(nullptr, eMemoryDevice::COUNT);
    }

    const auto descriptor = device->GetDescriptor();
    const auto memoryDevices = descriptor.memoryDevices;
    if (targetName.size() == 0)
    {
        // If name is not specified, but only single choice is available, use that.
        if (memoryDevices.size() == 1)
        {
            return memoryDevices.begin()->second;
        }

        cerr << "Multiple targets found. Specify memory device target, -t, --target\nAvailable targets:"sv << endl;
        PrintMemoryDevices(descriptor);
        return std::make_shared<DataStorage>(nullptr, eMemoryDevice::COUNT);
    }

    try
    {
        return memoryDevices.at(std::string{ targetName });
    } catch (const std::out_of_range& e)
    { /*Handled outside catch block*/
    }

    cerr << "Device does not contain target device ("sv << targetName << "). Available list:"sv << endl;
    PrintMemoryDevices(descriptor);

    return std::make_shared<DataStorage>(nullptr, eMemoryDevice::COUNT);
}

/// @brief Whether programming the target loads the image straight into a running core, so it takes effect without a
/// power cycle. The LimeSDR-Micro's M4 and VSPA images are loaded into the cores' memory, while its EEPROM, like the
/// flash and EEPROM targets of the other boards, is only read at boot.
static bool IsLoadedIntoRunningCore(eMemoryDevice target)
{
    return target == eMemoryDevice::ARM_M4 || target == eMemoryDevice::VSPA;
}

static auto lastProgressUpdate = std::chrono::steady_clock::now();
bool progressCallBack(std::size_t bsent, std::size_t btotal, const std::string& statusMessage)
{
    float percentage = 100.0 * bsent / btotal;
    const bool hasCompleted = bsent == btotal;
    auto now = std::chrono::steady_clock::now();
    // no need to spam the text with each callback
    if (now - lastProgressUpdate > std::chrono::milliseconds(10) || hasCompleted)
    {
        lastProgressUpdate = now;
        std::cout << "[" << std::fixed << std::setprecision(0) << percentage << "] bytes written " << bsent << "/" << btotal << "\r"
                  << std::flush;
    }
    if (hasCompleted)
        cout << endl;
    if (!terminateProgress)
    {
        return false;
    }

    printf("\nAborting programming might corrupt firmware and could need external programmer to fix it. Are you sure? [y/n]: ");
    fflush(stdout);
    std::string answer;
    while (1)
    {
        if (!std::getline(std::cin, answer))
        {
            // nothing is left to read, retrying just spins. Aborting corrupts the
            // firmware, so an unanswered prompt has to continue the programming.
            terminateProgress = false;
            cout << "\nno input to read, continuing..."sv << endl;
            return false;
        }
        if (answer[0] == 'y')
        {
            cout << "\naborting..."sv << endl;
            return true;
        }
        else if (answer[0] == 'n')
        {
            terminateProgress = false;
            cout << "\ncontinuing..."sv << endl;
            return false;
        }
        else
        {
            cout << "Invalid option("sv << answer << "), [y/n]: "sv;
        }
    }
    return false;
}

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser            parser("limeFLASH - Program gateware file to device flash memory", "");
    args::HelpFlag                  help(parser, "help", "This help", {'h', "help"});
    args::ValueFlag<std::string>    deviceFlag(parser, "device", "Specifies which device to use", {'d', "device"}, "");
    args::ValueFlag<std::string>    targetFlag(parser, "TARGET", "Specifies which target to use", {'t', "target"}, "");
    args::Flag                      listFlag(parser, "list", "list available device's targets", {'l', "list"});
    args::ValueFlag<std::string>    logFlag(parser, "level", "Log verbosity: info, warning, error, verbose, debug", {"log"}, "info");
    args::Flag                      forceFlag(parser, "force", "Program the file even if it fails the device's compatibility checks, e.g. firmware built for a different product", {'f', "force"});
    args::Positional<std::string>   fileFlag(parser, "file path", "Input file path");
    // clang-format on

    try
    {
        parser.ParseCLI(argc, argv);
    } catch (args::Help&)
    {
        cout << parser << endl;
        return EXIT_SUCCESS;
    } catch (const args::RequiredError& e)
    {
        if (!listFlag)
        {
            cerr << e.what() << std::endl;
            return EXIT_FAILURE;
        }
    } catch (const std::exception& e)
    {
        cerr << e.what() << endl;
        return EXIT_FAILURE;
    }

    logVerbosity = strToLogLevel(args::get(logFlag));
    lime::registerLogHandler(lime::cli::LogCallback);

    auto handles = DeviceRegistry::enumerate();
    if (handles.size() == 0)
    {
        cerr << "No devices found"sv << endl;
        return EXIT_FAILURE;
    }

    std::string devName = args::get(deviceFlag);
    std::string targetName = args::get(targetFlag);
    signal(SIGINT, intHandler);

    SDRDevice* device = ConnectToFilteredOrDefaultDevice(devName);
    if (!device)
        return EXIT_FAILURE;
    device->SetMessageLogCallback(lime::cli::LogCallback);

    if (listFlag)
    {
        cerr << "Available targets:" << endl;
        PrintMemoryDevices(device->GetDescriptor());
        DeviceRegistry::freeDevice(device);
        return EXIT_SUCCESS;
    }

    auto memorySelect = FindMemoryDeviceByName(device, targetName);
    if (memorySelect->ownerDevice == nullptr)
    {
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }

    if (!fileFlag)
    {
        cerr << "File path is required." << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }
    const std::string filePath = args::get(fileFlag);

    std::vector<char> data;
    std::ifstream inputFile;
    inputFile.open(filePath, std::ifstream::in | std::ifstream::binary);
    if (!inputFile)
    {
        DeviceRegistry::freeDevice(device);
        cerr << "Failed to open file: "sv << filePath << endl;
        return EXIT_FAILURE;
    }
    inputFile.seekg(0, std::ios_base::end);
    auto cnt = inputFile.tellg();
    inputFile.seekg(0, std::ios_base::beg);
    // a pipe or another non seekable input reports -1, and a directory opens fine and
    // reports the maximum value. Both would be resized into a length_error that
    // nothing catches
    constexpr std::streamoff maxImageSize = 256 << 20;
    if (cnt < 0 || cnt > maxImageSize)
    {
        DeviceRegistry::freeDevice(device);
        cerr << "Not a readable image file: "sv << filePath << endl;
        return EXIT_FAILURE;
    }
    cerr << "File size : "sv << cnt << " bytes."sv << endl;
    data.resize(cnt);
    inputFile.read(data.data(), cnt);
    inputFile.close();

    UploadMemoryOptions options;
    options.force = forceFlag;
    OpStatus status = memorySelect->ownerDevice->UploadMemory(
        memorySelect->memoryDeviceType, 0, data.data(), data.size(), progressCallBack, options);
    if (status == OpStatus::Aborted)
    {
        DeviceRegistry::freeDevice(device);
        cerr << "Programming aborted."sv << endl;
        return EXIT_FAILURE;
    }
    if (status != OpStatus::Success)
    {
        DeviceRegistry::freeDevice(device);
        cout << "Device programming failed. ("sv << int(status) << ")" << endl;
        return EXIT_FAILURE;
    }
    if (terminateProgress)
        cerr << "Programming aborted."sv << endl;
    else if (IsLoadedIntoRunningCore(memorySelect->memoryDeviceType))
        cerr << "Programming completed. The updated firmware is running."sv << endl;
    else
        cerr << "Programming completed. Power cycle the device to boot the updated image."sv << endl;

    DeviceRegistry::freeDevice(device);
    return EXIT_SUCCESS;
}
