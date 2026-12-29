#include "common.h"
#include "args.hxx"

#include "limesuiteng/OEMData.h"
#include "limesuiteng/OEMDataStorage.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/ToString.h"

#include <cmath>

using namespace std;
using namespace lime;
using namespace lime::cli;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

void PrintDeviceDetails(SDRDevice* device)
{
    auto d = device->GetDescriptor();
    cout << '\t' << "Expansion name\t\t: " << d.expansionName << endl;
    cout << '\t' << "Firmware version\t: " << d.firmwareVersion << endl;
    cout << '\t' << "Gateware version\t: " << d.gatewareVersion << endl;
    cout << '\t' << "Gateware revision\t: " << d.gatewareRevision << endl;
    cout << '\t' << "Gateware target board\t: " << d.gatewareTargetBoard << endl;
    cout << '\t' << "Hardware version\t: " << d.hardwareVersion << endl;
    cout << '\t' << "Protocol version\t: " << d.protocolVersion << endl;
    OEMData oemData;
    OEMDataStorage* oemStorage = device->GetOEMDataStorage();
    if (oemStorage && oemStorage->Read(oemData) == OpStatus::Success)
        cout << '\t' << "UUID\t\t\t: " << OEMData::ToString(oemData.uuid) << endl;
    else
        cout << '\t' << "Serial number\t\t: " << d.serialNumber << endl;
    cout << "\t" << "SPI slave devices\t:" << endl;
    for (const auto& nameIds : d.spiSlaveIds)
        cout << "\t\t\t\t  " << nameIds.first << endl;
    cout << "\t" << "Memory devices\t\t:" << endl;
    for (const auto& mem : d.memoryDevices)
        cout << "\t\t\t\t  " << mem.first << endl;
    for (size_t i = 0; i < d.rfSOC.size(); ++i)
    {
        const RFSOCDescriptor& soc = d.rfSOC[i];
        const std::string prefix = "\tRF SoC "s + std::to_string(i);
        cout << prefix << " channels\t: " << static_cast<int>(soc.channelCount) << endl;
        cout << prefix << " LO range\t: " << std::llround(soc.frequencyRange.min) << " - " << std::llround(soc.frequencyRange.max)
             << " Hz" << endl;
        for (const TRXDir dir : { TRXDir::Rx, TRXDir::Tx })
        {
            const auto paths = soc.pathNames.find(dir);
            if (paths == soc.pathNames.end())
                continue;
            cout << prefix << (dir == TRXDir::Rx ? " Rx" : " Tx") << " paths\t: ";
            for (size_t j = 0; j < paths->second.size(); ++j)
                cout << (j > 0 ? ", " : "") << paths->second[j];
            cout << endl;
        }
    }
    cout << "\t" << "GPS Lock:" << endl;
    GPS::Status gpsStatus;
    device->GetGPSLock(&gpsStatus);
    cout << gpsStatus.ToString();

    cout << "\n\tSensors:\n";
    for (size_t i = 0; i < d.rfSOC.size(); ++i)
        cout << "\t\tTemperature(LMS7002) : " << device->GetTemperature(i) << "°C" << endl;

    for (const auto& param : d.customParameters)
    {
        std::vector<CustomParameterIO> customValues;
        CustomParameterIO& io = customValues.emplace_back();
        io.id = param.id;
        device->CustomParameterRead(customValues);
        cout << "\t\t" << param.name << " : " << customValues.front().value << customValues.front().units << endl;
    }
}

static int ReadDeviceLog(const std::string& deviceName)
{
    SDRDevice* device = ConnectToFilteredOrDefaultDevice(deviceName);
    if (!device)
        return EXIT_FAILURE;

    std::string log;
    OpStatus status = device->ReadDeviceLog(log);
    DeviceRegistry::freeDevice(device);
    if (status != OpStatus::Success)
    {
        cerr << "Failed to read the device log: "sv << ToString(status) << endl;
        return EXIT_FAILURE;
    }
    cout << log;
    if (!log.empty() && log.back() != '\n')
        cout << endl;
    return EXIT_SUCCESS;
}

int main(int argc, char* argv[])
{
    args::ArgumentParser parser("limeDevice - Device operations", "");
    args::HelpFlag help(parser, "help", "Display this help menu", { 'h', "help" });
    args::Flag fullFlag(parser, "full", "Force print detailed device(s) info", { 'f', "full" });
    args::Flag readDevLogFlag(
        parser, "read-devlog", "Print the messages that the device's firmware logged since the previous read", { "read-devlog" });
    args::ValueFlag<std::string> deviceFlag(
        parser, "device", "Specifies which device(s) to list, or to use with --read-devlog", { 'd', "device" }, "");
    args::ValueFlag<std::string> logFlag(
        parser, "level", "Log verbosity: info, warning, error, verbose, debug", { 'l', "log" }, "warning");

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

    logVerbosity = strToLogLevel(args::get(logFlag));
    lime::registerLogHandler(lime::cli::LogCallback);

    if (readDevLogFlag)
        return ReadDeviceLog(args::get(deviceFlag));

    const std::string deviceArgument = args::get(deviceFlag);
    const auto handles = FindDevices(deviceArgument);
    if (handles.size() == 0)
    {
        if (deviceArgument.empty())
            cerr << "No devices found"sv << endl;
        else
            cerr << "No devices found that match: "sv << deviceArgument << endl;
        return -1;
    }
    cerr << "Found "sv << handles.size() << " device(s) :"sv << endl;
    for (uint32_t i = 0; i < handles.size(); i++)
    {
        cout << i << ": "sv << handles[i].Serialize() << endl;
        if (fullFlag)
        {
            SDRDevice* device = DeviceRegistry::makeDevice(handles.at(i));
            if (!device)
            {
                cerr << "\tFailed to connect"sv << endl;
                continue;
            }
            PrintDeviceDetails(device);
            DeviceRegistry::freeDevice(device);
        }
    }
    return EXIT_SUCCESS;
}
