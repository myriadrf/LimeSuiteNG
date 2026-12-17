#include "common.h"

#include "limesuiteng/SDRDescriptor.h"
#include "DeviceTreeNode.h"

#include <cassert>
#include <cstring>
#include <filesystem>
#include <list>
#include "args.hxx"

#include "boards/GPIO.h"

using namespace std;
using namespace lime;
using namespace lime::cli;

static list<shared_ptr<DeviceTreeNode>> FindModules(shared_ptr<DeviceTreeNode> node, const string& klass)
{
    list<shared_ptr<DeviceTreeNode>> foundModules;

    if (node->moduleClass == klass)
        foundModules.push_back(node);

    for (const auto& subnode : node->children)
        foundModules.splice(foundModules.end(), FindModules(subnode, klass));

    return foundModules;
}

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser                    parser("limeGPIO - GPIO controls", "");
    args::HelpFlag                          help(parser, "help", "This help", {'h', "help"});
    args::ValueFlag<std::string>            logFlag(parser, "", "Log verbosity: info, warning, error, verbose, debug", {'l', "log"}, "error", args::Options{});

    args::Group                             commands(parser, "commands");
    args::Command                           load(commands, "load", "Load GPIO values from file");
    args::Positional<std::string>           loadPath(load, "filepath", "filepath");
    args::Command                           save(commands, "save", "Save GPIO values to file");
    args::Positional<std::string>           savePath(save, "filepath", "filepath");

    args::Command                           writepin(commands, "write", "Set GPIO value");
    args::Positional<int>                   writepinIndex(writepin, "pinIndex", "GPIO pin index");
    args::Positional<int>                   writepinValue(writepin, "pinValue", "GPIO pin value");

    args::Command                           readpin(commands, "read", "Get GPIO value");
    args::Positional<int>                   readpinIndex(readpin, "pinIndex", "GPIO pin index");

    args::Group                             commonArgs(parser, "arguments", args::Group::Validators::DontCare, args::Options::Global); // NOLINT(cppcoreguidelines-slicing)
    args::ValueFlag<std::string>            deviceFlag(commonArgs, "name", "Specifies which device to use", {'d', "device"}, "");
    args::ValueFlag<std::string>            chipFlag(commonArgs, "name", "Selects destination chip", {'c', "chip"}, "");

    args::Group                             writeGroup(commonArgs, "Data options");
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
        cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }

    const std::string devName = args::get(deviceFlag);
    const std::string chipName = args::get(chipFlag);

    auto handles = DeviceRegistry::enumerate();
    if (handles.size() == 0)
    {
        cerr << "No devices found"sv << endl;
        return EXIT_FAILURE;
    }

    logVerbosity = strToLogLevel(args::get(logFlag));

    SDRDevice* device = ConnectToFilteredOrDefaultDevice(devName);
    if (!device)
        return EXIT_FAILURE;

    device->SetMessageLogCallback(lime::cli::LogCallback);
    lime::registerLogHandler(lime::cli::LogCallback);

    list<shared_ptr<DeviceTreeNode>> modules = FindModules(device->GetDescriptor().socTree, "GPIO"s);

    if (modules.size() == 0)
    {
        cerr << "No GPIO modules found" << endl;
        DeviceRegistry::freeDevice(device);
        return EXIT_FAILURE;
    }

    lime::GPIO_Interface* gpioModule = reinterpret_cast<lime::GPIO_Interface*>(modules.front()->module);

    OpStatus status = OpStatus::Success;
    if (save)
    {
        status = gpioModule->ReadAll();
        if (status != OpStatus::Success)
            goto close_device;

        status = gpioModule->SaveFile(args::get(savePath));
        if (status != OpStatus::Success)
            goto close_device;
    }
    else if (load)
    {
        status = gpioModule->LoadFile(args::get(loadPath));
        if (status != OpStatus::Success)
            goto close_device;
    }
    else if (writepin)
    {
        gpioModule->SetValue(args::get(writepinIndex), args::get(writepinValue));
        status = gpioModule->WriteAll();
        if (status != OpStatus::Success)
            goto close_device;
    }
    else if (readpin)
    {
        uint32_t pinvalue = gpioModule->GetValue(args::get(readpinIndex));
        std::cout << pinvalue << endl;
    }

close_device:
    DeviceRegistry::freeDevice(device);
    return status == OpStatus::Success ? EXIT_SUCCESS : EXIT_FAILURE;
}
