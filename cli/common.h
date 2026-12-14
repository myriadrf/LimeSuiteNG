#ifndef LIMESUITENG_CLI_COMMON_H
#define LIMESUITENG_CLI_COMMON_H

#include <chrono>
#include <vector>
#include <cstdint>
#include <iostream>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <signal.h>
#include <string>
#include <string_view>
#include "args.hxx"

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDevice.h"

namespace lime::cli {

extern LogLevel logVerbosity;
LogLevel strToLogLevel(const std::string_view str);
void LogCallback(LogLevel lvl, const std::string& msg);
void CStyleLogCallback(LogLevel lvl, const char* msg);
std::vector<int> ParseIntArray(args::NargsValueFlag<int>& flag);

bool FuzzyHandleMatch(const DeviceHandle& handle, const std::string_view text);
/// @brief The devices that a -d argument selects: all of them for an empty argument, only the one at an address that
/// a registry entry recognizes (e.g. /dev/limepcie0, /dev/bus/usb/001/005) without enumerating the others, otherwise
/// the enumerated devices that match the argument.
std::vector<DeviceHandle> FindDevices(const std::string_view argument);
lime::SDRDevice* ConnectToFilteredOrDefaultDevice(const std::string_view argument);

int AntennaNameToIndex(const std::vector<std::string>& antennaNames, const std::string& name);

} // namespace lime::cli

#endif
