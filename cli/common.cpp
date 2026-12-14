#include "common.h"

#include <iostream>

#include "limesuiteng/SDRDevice.h"

using namespace lime;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

namespace lime::cli {

LogLevel logVerbosity = LogLevel::Error;
LogLevel strToLogLevel(const std::string_view str)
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

void LogCallback(LogLevel lvl, const std::string& msg)
{
    if (lvl > logVerbosity)
        return;
    std::cerr << msg << std::endl;
}

void CStyleLogCallback(LogLevel lvl, const char* msg)
{
    if (lvl > logVerbosity)
        return;
    std::cerr << msg << std::endl;
}

std::vector<int> ParseIntArray(args::NargsValueFlag<int>& flag)
{
    std::vector<int> numbers;
    for (const auto& number : args::get(flag))
        numbers.push_back(number);
    return numbers;
}

bool FuzzyHandleMatch(const DeviceHandle& handle, const std::string_view text)
{
    if (text.empty())
        return true;

    if (!handle.name.empty() && handle.name.find(text) != std::string::npos)
        return true;

    if (!handle.addr.empty() && handle.addr.find(text) != std::string::npos)
        return true;

    if (!handle.serial.empty() && handle.serial.find(text) != std::string::npos)
        return true;

    if (!handle.media.empty() && handle.media.find(text) != std::string::npos)
        return true;

    return false;
}

// The argument as a handle, a bare argument (e.g. "/dev/limepcie0") taken as the address
static DeviceHandle AddressHint(const std::string_view hintArguments)
{
    DeviceHandle hint(std::string{ hintArguments });
    if (hint.addr.empty() && hint.media.empty() && hint.serial.empty())
    {
        hint.addr = hint.name;
        hint.name.clear();
    }
    return hint;
}

// Whether an enumerated handle matches a -d argument, in serialized handle form or as text in one of its fields
static bool MatchesArgument(const DeviceHandle& handle, const std::string_view argument)
{
    const DeviceHandle deserializedHandle(std::string{ argument });
    return handle.IsEqualIgnoringEmpty(deserializedHandle) || FuzzyHandleMatch(handle, argument);
}

std::vector<DeviceHandle> FindDevices(const std::string_view argument)
{
    if (argument.empty())
        return DeviceRegistry::enumerate();

    // An address that a registry entry recognizes on its own: the entries describe only the device there
    const DeviceHandle addressHint = AddressHint(argument);
    if (!addressHint.addr.empty())
    {
        const auto identified = DeviceRegistry::identify(addressHint);
        if (!identified.empty())
        {
            const auto described = DeviceRegistry::enumerate(addressHint);
            return described.empty() ? identified : described;
        }
    }

    std::vector<DeviceHandle> filteredHandles;
    for (const DeviceHandle& h : DeviceRegistry::enumerate())
    {
        if (MatchesArgument(h, argument))
            filteredHandles.push_back(h);
    }
    return filteredHandles;
}

static SDRDevice* ConnectUsingNameHint(const std::string_view hintArguments)
{
    // An address that a registry entry recognizes on its own is connected to without enumerating the devices
    const DeviceHandle addressHint = AddressHint(hintArguments);
    if (!addressHint.addr.empty() && !DeviceRegistry::identify(addressHint).empty())
    {
        SDRDevice* device = DeviceRegistry::makeDevice(addressHint);
        if (!device)
            std::cerr << "Failed to connect to: "sv << addressHint.Serialize() << std::endl;
        return device;
    }

    auto handles = DeviceRegistry::enumerate();
    if (handles.empty())
    {
        std::cerr << "No devices detected."sv << std::endl;
        return nullptr;
    }

    std::vector<DeviceHandle> filteredHandles;
    for (const DeviceHandle& h : handles)
    {
        if (MatchesArgument(h, hintArguments))
            filteredHandles.push_back(h);
    }

    if (filteredHandles.empty())
    {
        std::cerr << "No devices found that match: "sv << hintArguments << std::endl;
        return nullptr;
    }

    if (filteredHandles.size() > 1)
    {
        std::cerr << "Ambiguous device argument, matches:\n"sv;
        for (const auto& h : handles)
            std::cerr << "\t"sv << h.Serialize() << std::endl;
        return nullptr;
    }

    SDRDevice* device = DeviceRegistry::makeDevice(filteredHandles.front());
    if (!device)
    {
        std::cerr << "Failed to connect to: "sv << filteredHandles.front().Serialize() << std::endl;
        return nullptr;
    }
    return device;
}

SDRDevice* ConnectToFilteredOrDefaultDevice(const std::string_view argument)
{
    if (!argument.empty())
        return ConnectUsingNameHint(argument);

    // Connect to
    auto handles = DeviceRegistry::enumerate();
    if (handles.empty())
    {
        std::cerr << "No devices detected."sv << std::endl;
        return nullptr;
    }
    if (handles.size() > 1)
    {
        std::cerr << "Multiple devices detected, specify which one to use with -d, --device:"sv << std::endl;
        for (const DeviceHandle& h : handles)
            std::cerr << "\t"sv << h.Serialize() << std::endl;
        return nullptr;
    }

    SDRDevice* device = DeviceRegistry::makeDevice(handles.at(0));
    if (!device)
    {
        std::cerr << "Failed to connect to: "sv << handles.at(0).Serialize() << std::endl;
        return nullptr;
    }
    return device;
}

int AntennaNameToIndex(const std::vector<std::string>& antennaNames, const std::string& name)
{
    if (name.empty())
        return -1;

    for (size_t j = 0; j < antennaNames.size(); ++j)
    {
        if (antennaNames[j] == name)
            return j;
    }
    std::cerr << "Antenna "sv << name << " not found. Available:"sv << std::endl;
    for (const auto& iter : antennaNames)
        std::cerr << "\t\""sv << iter << "\""sv << std::endl;
    return -1;
}

} // namespace lime::cli
