#include <cstdlib>
#include "limesuiteng/LimePlugin.h"
#include <array>
#include <map>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <iostream>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string_view>
#include <cinttypes>
#include <cstdarg>

#include "streaming/StreamComposite.h"
#include "DeviceTreeNode.h"
#include "interface/IRFTiming.h"

#include "limesuiteng/IRFSOC.h"
#include "limesuiteng/IRFChannel.h"
#include "limesuiteng/IGainStage.h"
#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/StreamConfig.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/ToString.h"
#include "protocols/LMSBoards.h"

#ifdef _MSC_VER
    #define strncasecmp _strnicmp
    #define strcasecmp _stricmp
    #define setenv(name, value, overwrite) _putenv_s(name, value)
#endif

using namespace lime;
using namespace std;

static constexpr int LIME_MAX_UNIQUE_DEVICES = 16;
static constexpr int LIME_TRX_MAX_RF_PORT = 16;

static const char* DataFormatString(DataFormat fmt)
{
    switch (fmt)
    {
    case DataFormat::F32:
        return "F32";
    case DataFormat::I16:
        return "I16";
    case DataFormat::I12:
        return "I12";
    default:
        return "undefined";
    }
}

std::vector<std::string_view> splitString(std::string_view string, std::string_view delimiter)
{
    std::vector<std::string_view> ret;

    auto position = string.find(delimiter);

    while (position != std::string_view::npos)
    {
        if (position != 0)
        {
            ret.push_back(string.substr(0, position));
        }

        string = string.substr(position + 1);
        position = string.find(delimiter);
    }

    if (string.size() > 0)
    {
        ret.push_back(string);
    }
    return ret;
}

struct StreamStatus {
    lime::StreamStats rx;
    lime::StreamStats tx;
};

static std::mutex gainsMutex;
static std::array<StreamStatus, LIME_TRX_MAX_RF_PORT> portStreamStates;

static lime::SDRDevice::LogCallbackType hostCallback = nullptr;

DevNode::DevNode()
    : chipIndex(0)
    , device(nullptr)
{
}

LimePluginContext::LimePluginContext()
    : rfdev(LIME_MAX_UNIQUE_DEVICES)
    , config(nullptr)
    , samplesFormat(DataFormat::F32)
{
    ports.reserve(LIME_TRX_MAX_RF_PORT);
}

template<class T>
static bool GetSetting [[gnu::format(printf, 3, 4)]] (LimeSettingsProvider* settings, T* pval, const char* prop_name_format, ...)
{
    char name[256];
    va_list args;
    va_start(args, prop_name_format);
    std::vsnprintf(name, sizeof(name), prop_name_format, args);
    va_end(args);

    double val = 0;
    if (!settings->GetDouble(val, name))
        return false;
    *pval = val;
    return true;
}

template<>
bool GetSetting [[gnu::format(printf, 3, 4)]] (LimeSettingsProvider* settings, std::string* pval, const char* prop_name_format, ...)
{
    char name[256];
    va_list args;
    va_start(args, prop_name_format);
    std::vsnprintf(name, sizeof(name), prop_name_format, args);
    va_end(args);

    return settings->GetString(*pval, name);
}

template<class T>
static bool GetParam [[gnu::format(printf, 3, 4)]] (LimePluginContext* context, T& pval, const char* prop_name_format, ...)
{
    char name[256];
    va_list args;
    va_start(args, prop_name_format);
    std::vsnprintf(name, sizeof(name), prop_name_format, args);
    va_end(args);

    double val = 0;
    if (!context->config->GetDouble(val, name))
        return false;
    pval = val;
    return true;
}

static lime::LogLevel logVerbosity = lime::LogLevel::Info;

static void Log [[gnu::format(printf, 2, 3)]] (LogLevel lvl, const char* format, ...)
{
    if (lvl > logVerbosity)
        return;
    char msg[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);
    if (hostCallback)
        hostCallback(lvl, msg);
}

static void LogCallback(LogLevel lvl, const std::string& msg)
{
    if (lvl > logVerbosity)
        return;
    if (hostCallback)
        hostCallback(lvl, msg);
}

static auto lastStreamUpdate = std::chrono::steady_clock::now();
bool OnStreamStatusChange(bool isTx, const StreamStats* s, void* userData)
{
    StreamStatus& status = *static_cast<StreamStatus*>(userData);
    StreamStats& dest = isTx ? status.tx : status.rx;

    dest.FIFO = s->FIFO;
    dest.dataRate_Bps = s->dataRate_Bps;
    dest.overrun = s->overrun;
    dest.underrun = s->underrun;
    dest.loss = s->loss;
    if (!isTx) // Tx dropped packets are reported from Rx received packet flags
        status.tx.loss = s->late;

    // reporting every dropped packet can be quite spammy, so print info only periodically
    auto now = chrono::steady_clock::now();
    if (chrono::duration_cast<chrono::milliseconds>(now - lastStreamUpdate) > chrono::milliseconds(500) &&
        logVerbosity >= LogLevel::Warning)
    {
        stringstream ss;
        ss << "Rx| Loss: "sv << status.rx.loss << " overrun: "sv << status.rx.overrun << " rate: "sv << status.rx.dataRate_Bps / 1e6
           << " MB/s"sv << "\nTx| Late: "sv << status.tx.loss << " underrun: "sv << status.tx.underrun << " rate: "sv
           << status.tx.dataRate_Bps / 1e6 << " MB/s"sv;
        Log(LogLevel::Warning, "%s", ss.str().c_str());
        lastStreamUpdate = now;
    }
    return false;
}

/// @brief Finds a gain stage of a chip channel by its name.
/// @return The gain stage, or nullptr if the device, its chip or channel does not have it.
static IGainStage* FindGainStage(SDRDevice* device, uint8_t chipIndex, TRXDir dir, uint8_t channel, std::string_view name)
{
    IRFSOC* chip = device->GetRFSOC(chipIndex);
    if (!chip)
        return nullptr;
    IRFChannel* rfChannel = chip->GetChannel(dir, channel);
    if (!rfChannel)
        return nullptr;
    for (uint8_t i = 0; i < rfChannel->GetGainStageCount(); ++i)
    {
        IGainStage* stage = rfChannel->GetGainStage(i);
        if (stage && stage->GetName() == name)
            return stage;
    }
    return nullptr;
}

/// @brief Sets the gain of the named gain stage, logging an error if it fails.
static void SetGainStage(SDRDevice* device, uint8_t chipIndex, TRXDir dir, uint8_t channel, std::string_view name, double value_dB)
{
    IGainStage* stage = FindGainStage(device, chipIndex, dir, channel, name);
    if (!stage)
    {
        Log(LogLevel::Error,
            "chip%i %s ch%i has no %.*s gain stage",
            chipIndex,
            ToString(dir).c_str(),
            channel,
            static_cast<int>(name.size()),
            name.data());
        return;
    }
    if (stage->SetValue(value_dB) != OpStatus::Success)
        Log(LogLevel::Error,
            "chip%i %s ch%i failed to set %.*s gain",
            chipIndex,
            ToString(dir).c_str(),
            channel,
            static_cast<int>(name.size()),
            name.data());
}

// The gains are set with the RF SoC "Generic" gain stage, which distributes the overall channel gain between its stages.
//min gain 0
//max gain ~70-76 (higher will probably degrade signal quality to much)
void LimePlugin_SetTxGain(LimePluginContext* context, double gain, int channel_num)
{
    std::lock_guard<std::mutex> lk(gainsMutex);

    SDRDevice* device = context->txChannels[channel_num].parent->device;
    const uint8_t chipIndex = context->txChannels[channel_num].parent->chipIndex;
    const uint8_t chipChannel = context->txChannels[channel_num].chipChannel;
    SetGainStage(device, chipIndex, TRXDir::Tx, chipChannel, "Generic"sv, gain);
    Log(LogLevel::Debug, "chip%i ch%i Tx gain set: %g dB", chipIndex, chipChannel, gain);
}

void LimePlugin_SetRxGain(LimePluginContext* context, double gain, int channel_num)
{
    std::lock_guard<std::mutex> lk(gainsMutex);

    SDRDevice* device = context->rxChannels[channel_num].parent->device;
    const uint8_t chipIndex = context->rxChannels[channel_num].parent->chipIndex;
    const uint8_t chipChannel = context->rxChannels[channel_num].chipChannel;
    SetGainStage(device, chipIndex, TRXDir::Rx, chipChannel, "Generic"sv, gain);
    Log(LogLevel::Debug, "chip%i ch%i Rx gain set: %g dB", chipIndex, chipChannel, gain);
}

static void ConfigGains(
    LimePluginContext* context, const LimeRuntimeParameters* params, std::vector<ChannelData>& channelMapping, bool isTx)
{
    for (size_t ch = 0; ch < channelMapping.size(); ++ch)
    {
        if (isTx)
            LimePlugin_SetTxGain(context, params->tx.gain[ch], ch);
        else
            LimePlugin_SetRxGain(context, params->rx.gain[ch], ch);
    }
}

static OpStatus MapChannelsToDevices(
    std::vector<ChannelData>& channels, std::vector<PortData>& ports, const LimeRuntimeParameters& params, TRXDir dir)
{
    channels.clear();
    for (uint32_t p = 0; p < params.rf_ports.size(); ++p)
    {
        int port_channel_count = dir == TRXDir::Tx ? params.rf_ports[p].tx_channel_count : params.rf_ports[p].rx_channel_count;

        std::deque<DevNode*> assignedDevices;
        for (const auto& iter : ports[p].nodes)
            assignedDevices.push_back(iter);

        if (assignedDevices.empty())
        {
            Log(LogLevel::Error, "No devices are assigned to ports.");
            return OpStatus::Error;
        }

        int remainingChannels = assignedDevices.front()->configInputs.maxChannelsToUse;
        int chipRelativeChannelIndex = 0;

        for (int i = 0; i < port_channel_count; ++i)
        {
            if (remainingChannels == 0)
            {
                assignedDevices.pop_front();
                if (assignedDevices.empty())
                {
                    Log(LogLevel::Error, "port%i requires more channels than assigned devices have.", p);
                    return OpStatus::Error;
                }
                remainingChannels = assignedDevices.front()->configInputs.maxChannelsToUse;
                chipRelativeChannelIndex = 0;
            }
            ChannelData lane{};
            lane.chipChannel = chipRelativeChannelIndex;
            ++chipRelativeChannelIndex;
            lane.parent = assignedDevices.front();
            lane.parent->assignedToPort = true;
            --remainingChannels;
            // Log(LogLevel::Debug,
            //     "%s Channel%i : dev%i chipIndex:%i, chipChannel:%i",
            //     ToCString(dir),
            //     static_cast<int>(channels.size()),
            //     lane.parent->devIndex,
            //     lane.parent->chipIndex,
            //     lane.chipChannel);
            channels.push_back(lane);
        }
    }
    return OpStatus::Success;
}

static void ParseFPGARegistersWrites(LimePluginContext* context, int devIndex)
{
    std::string varname = "dev"s + std::to_string(devIndex) + "_writeRegisters"s;
    std::string value;

    if (!context->config->GetString(value, varname.c_str()))
    {
        return;
    }

    std::string_view writeRegistersStr{ value };
    const auto tokens = splitString(writeRegistersStr, ";"sv);
    for (const auto& token : tokens)
    {
        uint32_t spiVal = 0;
        std::stringstream sstream{ std::string{ token } };
        sstream >> std::hex >> spiVal;
        context->rfdev.at(devIndex).fpgaRegisterWrites.push_back(spiVal | (1 << 31)); // adding spi write bit for convenience
    }
}

int LimePlugin_Stop(LimePluginContext* context)
{
    for (auto& port : context->ports)
    {
        if (port.stream)
        {
            port.stream->Stop();
            port.stream.reset();
        }
        // release the calibration stream too, otherwise it outlives the devices it
        // references and LimePlugin_Destroy frees them from under it
        if (port.calibrationStream)
        {
            port.calibrationStream->Stop();
            port.calibrationStream.reset();
        }
    }
    return 0;
}

int LimePlugin_Destroy(LimePluginContext* context)
{
    LimePlugin_Stop(context);
    for (auto& iter : context->uniqueDevices)
        DeviceRegistry::freeDevice(iter.second);
    return 0;
}

static bool FuzzyHandleMatch(const DeviceHandle& handle, const std::string& text)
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

static int FilterHandles(
    const std::string& text, const std::vector<DeviceHandle>& handles, std::vector<DeviceHandle>& filteredHandles)
{
    if (handles.empty())
        return 0;

    DeviceHandle deserializedHandle(text);
    filteredHandles.clear();
    for (const DeviceHandle& h : handles)
    {
        // compare hint as if it was in serialized handle form.
        // if it's not, compare using basic text search among handle fields
        if (h.IsEqualIgnoringEmpty(deserializedHandle) || FuzzyHandleMatch(h, text))
            filteredHandles.push_back(h);
    }

    return filteredHandles.size();
}

static bool IsDevAssignedToAnyPort(const std::vector<PortData>& ports, int devIndex)
{
    for (const auto& port : ports)
    {
        for (const auto& dev : port.nodes)
        {
            if (dev->devIndex == devIndex && dev->assignedToPort)
                return true;
        }
    }
    return false;
}

static OpStatus ConnectInitializeDevices(LimePluginContext* context)
{
    // Collect and connect specified unique nodes
    std::vector<DeviceHandle> fullHandles = DeviceRegistry::enumerate();
    for (int i = 0; i < LIME_MAX_UNIQUE_DEVICES; ++i)
    {
        DevNode& node = context->rfdev.at(i);
        std::vector<DeviceHandle> filteredHandles;

        if (node.handleString.empty())
        {
            // dev%i handle was not specified, by default connect to any single available device.
            // Before connecting check if it actually is used by any port.
            if (!IsDevAssignedToAnyPort(context->ports, i))
                continue;

            filteredHandles = fullHandles;
        }
        else
        {
            FilterHandles(node.handleString, fullHandles, filteredHandles);
        }

        if (filteredHandles.size() > 1)
        {
            if (!node.handleString.empty())
            {
                Log(LogLevel::Error, "%s : ambiguous handle, matches multiple devices.", node.handleString.c_str());
                return OpStatus::InvalidValue;
            }
            // dev%i not specified: use the first available device that is not already used by another dev%i.
            const auto unused = std::find_if(filteredHandles.begin(), filteredHandles.end(), [&](const DeviceHandle& h) {
                return context->uniqueDevices.find(h.Serialize()) == context->uniqueDevices.end();
            });
            const DeviceHandle selected = unused != filteredHandles.end() ? *unused : filteredHandles.front();
            filteredHandles = { selected };
            Log(LogLevel::Info, "dev%i not specified, using first available device: %s", i, selected.Serialize().c_str());
        }
        if (filteredHandles.empty())
        {
            Log(LogLevel::Error, "No device found to match handle: %s.", node.handleString.c_str());
            return OpStatus::InvalidValue;
        }
        auto iter = context->uniqueDevices.find(filteredHandles.at(0).Serialize());
        if (iter != context->uniqueDevices.end())
        {
            node.device = iter->second;
            continue; // skip if the device already exists
        }

        SDRDevice* device = DeviceRegistry::makeDevice(filteredHandles.at(0));
        if (device != nullptr)
            Log(LogLevel::Info, "Connected: %s", filteredHandles.at(0).Serialize().c_str());
        else
        {
            Log(LogLevel::Error, "Failed to connect: %s", filteredHandles.at(0).Serialize().c_str());
            return OpStatus::Error;
        }

        // Initialize device to default settings
        lime::registerLogHandler(LogCallback);
        device->SetMessageLogCallback(LogCallback);
        device->EnableCache(false);
        device->Init();
        context->uniqueDevices[filteredHandles.at(0).Serialize()] = device;
        node.device = device;
    }
    return OpStatus::Success;
}

static OpStatus LoadDevicesConfigurationFile(LimePluginContext* context)
{
    for (size_t i = 0; i < context->rfdev.size(); ++i)
    {
        DevNode& node = context->rfdev.at(i);
        if (node.device == nullptr)
            continue;

        const auto& desc = node.device->GetDescriptor();
        if (node.chipIndex >= desc.rfSOC.size())
        {
            Log(LogLevel::Error,
                "Invalid chipIndex (%i). dev%" PRIuPTR " has only %" PRIuPTR " chips.",
                node.chipIndex,
                i,
                desc.rfSOC.size());
            return OpStatus::OutOfRange;
        }

        if (node.configInputs.iniFilename.empty())
            continue;

        IRFSOC* chip = node.device->GetRFSOC(node.chipIndex);
        if (!chip)
        {
            Log(LogLevel::Error, "dev%" PRIuPTR " chip%i RF SoC not available", i, node.chipIndex);
            return OpStatus::Error;
        }

        std::string configFilepath;
        if (node.configInputs.iniFilename[0] != '/') // is not global path
            configFilepath += context->currentWorkingDirectory + "/"s;

        configFilepath += node.configInputs.iniFilename;

        if (chip->LoadConfig(configFilepath, false) != OpStatus::Success)
        {
            Log(LogLevel::Error, "dev%" PRIuPTR " chip%i Error loading file: %s", i, node.chipIndex, configFilepath.c_str());
            return OpStatus::Error;
        }

        node.config.skipDefaults = true;
        Log(LogLevel::Info, "dev%" PRIuPTR " chip%i loaded with: %s", i, node.chipIndex, configFilepath.c_str());
    }
    return OpStatus::Success;
}

static OpStatus AssignDevicesToPorts(LimePluginContext* context)
{
    for (int p = 0; p < LIME_TRX_MAX_RF_PORT; ++p)
    {
        PortData& port = context->ports.at(p);

        std::string_view devices{ port.deviceNames };
        const auto tokens = splitString(devices, ","sv);
        for (auto token : tokens)
        {
            if (token.find("dev"sv) != 0) // token.starts_with in C++20
            {
                // invalid device name
                Log(LogLevel::Error, "Port%i assigned invalid (%s) device.", p, std::string{ token }.c_str());
                return OpStatus::InvalidValue;
            }

            int devIndex = 0;
            token.remove_prefix(3);
            std::stringstream sstream{ std::string{ token } };
            sstream >> devIndex;
            if (sstream.fail() || devIndex < 0 || devIndex >= static_cast<int>(context->rfdev.size()))
            {
                Log(LogLevel::Error, "Port%i assigned invalid device index (dev%s).", p, std::string{ token }.c_str());
                return OpStatus::InvalidValue;
            }
            DevNode* assignedDevice = &context->rfdev.at(devIndex);
            port.nodes.push_back(assignedDevice);
            assignedDevice->portIndex = p;
            assignedDevice->assignedToPort = true;

            // copy port's config parameters to each assigned device to form base
            // which will later be modified by individual device parameter overrides
            assignedDevice->configInputs = port.configInputs;
        }
        // assign calibration device
        if (!port.calibrationDeviceName.empty())
        {
            std::string_view token{ port.calibrationDeviceName };
            if (token.find("dev"sv) != 0)
            {
                // invalid device name
                Log(LogLevel::Error, "Port%i assigned invalid calibration device (%s).", p, std::string{ token }.c_str());
                return OpStatus::InvalidValue;
            }
            token.remove_prefix(3);
            std::stringstream sstream{ std::string{ token } };
            int devIndex = 0;
            sstream >> devIndex;
            if (sstream.fail() || devIndex < 0 || devIndex >= static_cast<int>(context->rfdev.size()))
            {
                Log(LogLevel::Error, "Port%i assigned invalid calibration device index (dev%s).", p, std::string{ token }.c_str());
                return OpStatus::InvalidValue;
            }
            DevNode* assignedDevice = &context->rfdev.at(devIndex);
            port.calibrationNode = assignedDevice;
            assignedDevice->portIndex = p;
            assignedDevice->assignedToPort = true;
        }
    }
    return OpStatus::Success;
}

static void GatherEnvironmentSettings(LimePluginContext* context, LimeSettingsProvider* configProvider)
{
    int val = 0;
    if (GetParam(context, val, "logLevel"))
        logVerbosity = std::min(static_cast<LogLevel>(val), LogLevel::Debug);
}

static void GatherDirectionalSettings(LimeSettingsProvider* settings, DirectionalSettings* dir, const char* varPrefix)
{
    GetSetting(settings, &dir->antenna, "%s_path", varPrefix);
    GetSetting(settings, &dir->lo_override, "%s_lo_override", varPrefix);
    GetSetting(settings, &dir->gfir_enable, "%s_gfir_enable", varPrefix);
    GetSetting(settings, &dir->gfir_bandwidth, "%s_gfir_bandwidth", varPrefix);
    if (GetSetting(settings, &dir->power_dBm, "%s_power_dBm", varPrefix))
    {
        dir->powerAvailable = true;
    }
    GetSetting(settings, &dir->calibration, "%s_calibration", varPrefix);
    GetSetting(settings, &dir->oversample, "%s_oversample", varPrefix);
    GetSetting(settings, &dir->samplerate, "%s_samplerate", varPrefix);
    GetSetting(settings, &dir->samplesInPacket, "%s_samplesInPacket", varPrefix);
    GetSetting(settings, &dir->packetsInBatch, "%s_packetsInBatch", varPrefix);
    GetSetting(settings, &dir->latency, "%s_latency", varPrefix);
    GetSetting(settings, &dir->workers, "%s_workers", varPrefix);
}

static void GatherConfigSettings(ConfigSettings* param, LimeSettingsProvider* settings, const char* prefix)
{
    GetSetting(settings, &param->referenceClockFreq, "%s_reference_clock", prefix);
    std::string refClkSource;
    GetSetting(settings, &refClkSource, "%s_reference_clock_source", prefix);
    if (refClkSource == "internal")
        param->referenceClockSource = 0;
    else if (refClkSource == "external")
        param->referenceClockSource = 1;
    else
    {
        if (!refClkSource.empty())
            Log(LogLevel::Warning, "Unknown value of reference clock source (%s), defaulting to 'internal'", refClkSource.c_str());
        param->referenceClockSource = 0;
    }
    GetSetting(settings, &param->iniFilename, "%s_ini", prefix);
    GetSetting(settings, &param->lpfBandwidthScale, "%s_lpf_bandwidth_scale", prefix);
    GetSetting(settings, &param->maxChannelsToUse, "%s_max_channels_to_use", prefix);
    if (param->maxChannelsToUse < 0 || param->maxChannelsToUse > lime::SDRConfig::MAX_CHANNEL_COUNT)
    {
        Log(LogLevel::Error,
            "max_channels_to_use (%i) out of range, clamping to %i",
            param->maxChannelsToUse,
            lime::SDRConfig::MAX_CHANNEL_COUNT);
        param->maxChannelsToUse = std::clamp<int>(param->maxChannelsToUse, 0, lime::SDRConfig::MAX_CHANNEL_COUNT);
    }
    GetSetting(settings, &param->double_freq_conversion_to_lower_side, "%s_double_freq_conversion_to_lower_side", prefix);
    std::string linkFormatStr;
    if (GetSetting(settings, &linkFormatStr, "%s_linkFormat", prefix))
    {
        if (linkFormatStr == "I16"s)
            param->linkFormat = lime::DataFormat::I16;
        else if (linkFormatStr == "I12"s)
            param->linkFormat = lime::DataFormat::I12;
        else
        {
            Log(LogLevel::Warning, "Invalid link format (%s): falling back to I12", linkFormatStr.c_str());
            param->linkFormat = lime::DataFormat::I12;
        }
    }
    GetSetting(settings, &param->syncPPS, "%s_syncPPS", prefix);
    GetSetting(settings, &param->rxPacketsInBatch, "%s_rx_packets_in_batch", prefix);
    GetSetting(settings, &param->txPacketsInBatch, "%s_tx_packets_in_batch", prefix);

    char dirPrefix[32];
    std::snprintf(dirPrefix, sizeof(dirPrefix), "%s_rx", prefix);
    GatherDirectionalSettings(settings, &param->rx, dirPrefix);
    std::snprintf(dirPrefix, sizeof(dirPrefix), "%s_tx", prefix);
    GatherDirectionalSettings(settings, &param->tx, dirPrefix);
}

// Fixed DC / IQ imbalance corrections per device node, from devN_{rx,tx}_dc_i/_q (analog DC DAC codes) and
// devN_{rx,tx}_iq_gain_db/_iq_phase_deg (digital IQ correction), applied right after Configure(). Kept here instead
// of in DirectionalSettings so that the public plugin structs (compiled into applications) do not change.
struct FixedCorrection {
    bool dcSet{ false };
    double dcI{ 0 }, dcQ{ 0 };
    bool iqSet{ false };
    double gainDb{ 0 }, phaseDeg{ 0 };
};
static std::map<int, std::array<FixedCorrection, 2>> fixedCorrections; // [dev index][0 = rx, 1 = tx]

// Automatic Rx DC offset correction: portN_rx_dc_tracking, overridden by devN_rx_dc_tracking (0/1). Not set: on, if the
// device supports it. Kept here for the same reason as the fixed corrections.
struct RxDCTrackingSetting {
    bool isSet{ false };
    bool enable{ true };
};
static std::map<int, RxDCTrackingSetting> rxDCTrackingSettings; // [dev index]

static void GatherRxDCTrackingSetting(LimeSettingsProvider* settings, int devIndex, int portIndex)
{
    RxDCTrackingSetting s;
    s.isSet = GetSetting(settings, &s.enable, "port%i_rx_dc_tracking", portIndex);
    s.isSet |= GetSetting(settings, &s.enable, "dev%i_rx_dc_tracking", devIndex);
    rxDCTrackingSettings[devIndex] = s;
}

/// Configure() may reset the tracking, call it afterwards
static void ApplyRxDCTrackingSetting(const DevNode& node)
{
    const RxDCTrackingSetting s = rxDCTrackingSettings[node.devIndex];
    for (int ch = 0; ch < node.configInputs.maxChannelsToUse; ++ch)
    {
        if (!node.config.channel[ch].rx.enabled)
            continue;
        const OpStatus status = node.device->SetDCOffsetMode(node.chipIndex, TRXDir::Rx, ch, s.enable);
        if (status == OpStatus::Success)
            Log(LogLevel::Verbose, "dev%i Rx ch%i DC tracking: %s", node.devIndex, ch, s.enable ? "on" : "off");
        else if (s.isSet && s.enable)
            Log(LogLevel::Warning, "dev%i Rx ch%i DC tracking not available: %s", node.devIndex, ch, ToString(status).c_str());
        else
            Log(LogLevel::Debug, "dev%i Rx ch%i DC tracking not available: %s", node.devIndex, ch, ToString(status).c_str());
    }
}

static void GatherFixedCorrections(LimeSettingsProvider* settings, int devIndex)
{
    for (int d = 0; d < 2; ++d)
    {
        const char* dir = d == 0 ? "rx" : "tx";
        FixedCorrection c;
        const bool hasI = GetSetting(settings, &c.dcI, "dev%i_%s_dc_i", devIndex, dir);
        const bool hasQ = GetSetting(settings, &c.dcQ, "dev%i_%s_dc_q", devIndex, dir);
        c.dcSet = hasI || hasQ;
        const bool hasG = GetSetting(settings, &c.gainDb, "dev%i_%s_iq_gain_db", devIndex, dir);
        const bool hasP = GetSetting(settings, &c.phaseDeg, "dev%i_%s_iq_phase_deg", devIndex, dir);
        c.iqSet = hasG || hasP;
        fixedCorrections[devIndex][d] = c;
    }
    std::string unused;
    if (GetSetting(settings, &unused, "dev%i_calibration", devIndex))
        Log(LogLevel::Warning,
            "dev%i_calibration is not a valid key and is ignored; use dev%i_rx_calibration / dev%i_tx_calibration",
            devIndex,
            devIndex,
            devIndex);
}

static void FindRFTimingNodes(const std::shared_ptr<DeviceTreeNode>& node, std::vector<IRFTiming*>& timings)
{
    if (!node)
        return;
    if (node->moduleClass == IRFTiming::DeviceTreeClass && node->module)
        timings.push_back(static_cast<IRFTiming*>(node->module));
    for (const auto& child : node->children)
        FindRFTimingNodes(child, timings);
}

static std::string JoinRFTimingTriggers(const std::vector<std::string>& values)
{
    std::string text;
    for (const std::string& value : values)
        text += (text.empty() ? "" : ", ") + value;
    return text;
}

struct RFTimingSetting {
    IRFTiming* timing{ nullptr };
    IRFTiming::ControlDescriptor desc;
    bool hasStart{ false }, hasEnd{ false }, hasStartAction{ false }, hasEndAction{ false };
    double startOffset{ 0 }, endOffset{ 0 };
    std::string startAction, endAction;
};
static std::map<int, std::vector<RFTimingSetting>> rfTimingSettings; // [dev index]

static void GatherRFTimingSettings(LimeSettingsProvider* settings, int devIndex, SDRDevice* device)
{
    std::vector<RFTimingSetting>& timingcache = rfTimingSettings[devIndex];
    timingcache.clear();
    std::vector<IRFTiming*> timings;
    FindRFTimingNodes(device->GetDescriptor().socTree, timings);
    for (IRFTiming* timing : timings)
    {
        const char* dir = timing->GetDirection() == TRXDir::Rx ? "rx" : "tx";
        for (const IRFTiming::ControlDescriptor& desc : timing->GetControls())
        {
            const char* name = desc.name.c_str();
            RFTimingSetting s;
            s.hasStart = GetSetting(settings, &s.startOffset, "dev%i_%s_timing_%s_start", devIndex, dir, name);
            s.hasEnd = GetSetting(settings, &s.endOffset, "dev%i_%s_timing_%s_end", devIndex, dir, name);
            s.hasStartAction = GetSetting(settings, &s.startAction, "dev%i_%s_timing_%s_start_action", devIndex, dir, name);
            s.hasEndAction = GetSetting(settings, &s.endAction, "dev%i_%s_timing_%s_end_action", devIndex, dir, name);
            if (!s.hasStart && !s.hasEnd && !s.hasStartAction && !s.hasEndAction)
                continue;
            s.timing = timing;
            s.desc = desc;
            timingcache.push_back(std::move(s));
        }
    }
}

static void ApplyRFTimingSettings(int devIndex)
{
    const auto iter = rfTimingSettings.find(devIndex);
    if (iter == rfTimingSettings.end())
        return;
    for (const RFTimingSetting& s : iter->second)
    {
        IRFTiming* timing = s.timing;
        const IRFTiming::ControlDescriptor& desc = s.desc;
        const char* dir = timing->GetDirection() == TRXDir::Rx ? "rx" : "tx";
        const char* name = desc.name.c_str();

        IRFTiming::Control control;
        OpStatus status = timing->GetControl(desc.name, control);
        if (status != OpStatus::Success)
        {
            Log(LogLevel::Error, "dev%i %s timing %s: not available (%s)", devIndex, dir, name, ToString(status).c_str());
            continue;
        }

        if (s.hasStart)
            control.start.offset = static_cast<int32_t>(std::lround(s.startOffset));
        if (s.hasEnd)
            control.end.offset = static_cast<int32_t>(std::lround(s.endOffset));
        if (desc.sharedOffset && s.hasStart != s.hasEnd)
            control.start.offset = control.end.offset = s.hasStart ? control.start.offset : control.end.offset;

        if ((s.hasStartAction || s.hasEndAction) && !desc.configurableTriggers)
            Log(LogLevel::Warning, "dev%i %s timing %s: actions are fixed by the device, ignoring them", devIndex, dir, name);
        if (s.hasStartAction)
            control.start.trigger = s.startAction;
        if (s.hasEndAction)
            control.end.trigger = s.endAction;

        status = timing->SetControl(desc.name, control);
        if (status != OpStatus::Success)
        {
            Log(LogLevel::Error,
                "dev%i %s timing %s: start %i (%s), end %i (%s) failed (%s), offset range [%i, %i], actions (%s)",
                devIndex,
                dir,
                name,
                control.start.offset,
                control.start.trigger.c_str(),
                control.end.offset,
                control.end.trigger.c_str(),
                ToString(status).c_str(),
                desc.offsetRange.min,
                desc.offsetRange.max,
                JoinRFTimingTriggers(desc.triggerValues).c_str());
            continue;
        }
        timing->GetControl(desc.name, control);
        Log(LogLevel::Info,
            "dev%i %s timing %s: start %i (%s), end %i (%s)",
            devIndex,
            dir,
            name,
            control.start.offset,
            control.start.trigger.c_str(),
            control.end.offset,
            control.end.trigger.c_str());
    }
}

static void GatherDeviceTreeNodeSettings(LimePluginContext* context, LimeSettingsProvider* settings)
{
    for (uint32_t i = 0; i < context->rfdev.size(); ++i)
    {
        DevNode& dev = context->rfdev.at(i);
        char devPrefix[16];
        std::snprintf(devPrefix, sizeof(devPrefix), "dev%i", i);
        GetSetting(settings, &dev.handleString, "%s", devPrefix);
        GetSetting(settings, &dev.chipIndex, "%s_chip_index", devPrefix);

        GatherConfigSettings(&dev.configInputs, settings, devPrefix);
        GatherFixedCorrections(settings, i);
        GatherRxDCTrackingSetting(settings, i, dev.portIndex);
        ParseFPGARegistersWrites(context, i);
    }
}

static OpStatus GatherPortSettings(LimePluginContext* context, LimeSettingsProvider* settings)
{
    int specifiedPortsCount = 0;
    for (uint32_t i = 0; i < context->ports.size(); ++i)
    {
        PortData& port = context->ports.at(i);
        char portPrefix[16];
        std::snprintf(portPrefix, sizeof(portPrefix), "port%i", i);
        GatherConfigSettings(&port.configInputs, settings, portPrefix);
        GetSetting(settings, &port.calibrationDeviceName, "%s_calibration_dev", portPrefix);
        if (GetSetting(settings, &port.deviceNames, "%s", portPrefix))
            ++specifiedPortsCount;
    }

    if (specifiedPortsCount == 0)
    {
        // No port%i specified: assign the first specified dev%i (or dev0 if none are specified) to port0.
        int devIndex = 0;
        for (int i = 0; i < LIME_MAX_UNIQUE_DEVICES; ++i)
        {
            std::string handle;
            if (GetSetting(settings, &handle, "dev%i", i))
            {
                devIndex = i;
                break;
            }
        }
        context->ports.at(0).deviceNames = "dev"s + std::to_string(devIndex);
        Log(LogLevel::Info, "No ports have been specified, using port0=dev%i.", devIndex);
    }
    return AssignDevicesToPorts(context);
}

static OpStatus TransferDeviceDirectionalSettings(
    DevNode& node, const DirectionalSettings& settings, ChannelConfig::Direction& trx, TRXDir dir)
{
    trx.enabled = false;
    trx.oversample = settings.oversample;
    trx.sampleRate = settings.samplerate;
    trx.gfir.enabled = settings.gfir_enable;
    trx.gfir.bandwidth = settings.gfir_bandwidth;

    const auto& desc = node.device->GetDescriptor().rfSOC[node.chipIndex];
    const auto& paths = desc.pathNames.at(dir);
    trx.path = 0;

    if (!settings.antenna.empty())
    {
        bool match = false;
        for (size_t j = 0; j < paths.size(); ++j)
        {
            if (strcasecmp(paths[j].c_str(), settings.antenna.c_str()) == 0)
            {
                trx.path = j;
                match = true;
                break;
            }
        }
        if (!match)
        {
            Log(LogLevel::Error, "%s path not found. Available: ", settings.antenna.c_str());
            for (const auto& iter : paths)
                Log(LogLevel::Error, "\"%s\" ", iter.c_str());
            return OpStatus::InvalidValue;
        }
    }

    if (settings.lo_override > 0)
        trx.centerFrequency = settings.lo_override;

    if (!settings.calibration.empty())
    {
        int flag = CalibrationFlag::NONE;
        const std::map<std::string, uint32_t> options = { { "none", CalibrationFlag::NONE },
            { "dciq", CalibrationFlag::DCIQ },
            { "bb_gain", CalibrationFlag::FILTER },
            { "all", CalibrationFlag::DCIQ | CalibrationFlag::FILTER },
            { "force", CalibrationFlag::DCIQ | CalibrationFlag::FILTER } };
        for (const auto& option : options)
        {
            std::size_t found = settings.calibration.find(option.first);
            if (found != std::string::npos)
                flag |= option.second;
        }
        trx.calibrate = static_cast<CalibrationFlag>(flag);
    }

    // copy setting to all channels
    for (int i = 0; i < 2; ++i)
    {
        if (dir == TRXDir::Tx)
            node.config.channel[i].tx = trx;
        else
            node.config.channel[i].rx = trx;
    }
    return OpStatus::Success;
}

static OpStatus TransferSettingsToDevicesConfig(std::vector<DevNode>& nodes, LimeSettingsProvider* settings)
{
    for (size_t i = 0; i < nodes.size(); ++i)
    {
        DevNode& node = nodes.at(i);
        if (!node.device)
            continue;
        node.devIndex = i;
        node.assignedToPort = false;

        if (node.configInputs.referenceClockFreq != 0)
            node.config.referenceClockFreq = node.configInputs.referenceClockFreq;
        node.config.referenceClockSource = node.configInputs.referenceClockSource;

        for (int ch = 0; ch < node.configInputs.maxChannelsToUse; ++ch)
        {
            OpStatus status = TransferDeviceDirectionalSettings(node, node.configInputs.rx, node.config.channel[ch].rx, TRXDir::Rx);
            if (status != OpStatus::Success)
                return status;
            status = TransferDeviceDirectionalSettings(node, node.configInputs.tx, node.config.channel[ch].tx, TRXDir::Tx);
            if (status != OpStatus::Success)
                return status;
        }

        // devN_tdd_own_sxr = 1: in TDD (Rx LO == Tx LO) keep the own Rx synthesizer (SXR) running instead of feeding the
        // Rx mixer from SXT through the LO buffer (LOCH_T2RBUF). On the LimeSDR-Micro at 3.6 GHz that buffer gives a poor
        // Rx quadrature (Q branch 14-18 dB below I, image about 0 dBc). Passed to LMS7002LOConfigure() via
        // LIME_TDD_OWN_SXR, so the public plugin structs do not change.
        int ownSxr = 0;
        if (GetSetting(settings, &ownSxr, "dev%i_tdd_own_sxr", node.devIndex) && ownSxr)
        {
            setenv("LIME_TDD_OWN_SXR", "1", 1);
            Log(LogLevel::Info, "dev%i: TDD with own Rx synthesizer (dev%i_tdd_own_sxr = 1)", node.devIndex, node.devIndex);
        }

        for (int ch = 0; ch < 2; ++ch)
        {
            double dac = 0;
            if (GetSetting(settings, &dac, "dev%i_ch%i_pa_dac", node.devIndex, ch))
            {
                node.config.channel[ch].tx.gain[lime::eGainTypes::PA] = dac;
            }
            double gain = 0;
            if (GetSetting(settings, &gain, "dev%i_ch%i_iamp", node.devIndex, ch))
                node.config.channel[ch].tx.gain[lime::eGainTypes::IAMP] = gain;
            if (GetSetting(settings, &gain, "dev%i_ch%i_tia", node.devIndex, ch))
                node.config.channel[ch].tx.gain[lime::eGainTypes::TIA] = gain;
        }
    }
    return OpStatus::Success;
}

int LimePlugin_Init(LimePluginContext* context, lime::SDRDevice::LogCallbackType logFptr, LimeSettingsProvider* configProvider)
{
    context->hostLog = logFptr;
    hostCallback = logFptr;
    context->config = configProvider;
    context->ports.resize(LIME_TRX_MAX_RF_PORT);
    context->rfdev.resize(LIME_MAX_UNIQUE_DEVICES);

    GatherEnvironmentSettings(context, configProvider);

    // first gather port settings, they will be base for each device
    if (GatherPortSettings(context, configProvider) != OpStatus::Success)
        return -1;

    // gather each device settings and override values set by port
    GatherDeviceTreeNodeSettings(context, configProvider);

    try
    {
        // Enumerate devices
        std::vector<DeviceHandle> devHandles = DeviceRegistry::enumerate();
        if (devHandles.empty())
        {
            Log(LogLevel::Error, "No connected devices discovered.");
            return -1;
        }
        else
        {
            Log(LogLevel::Debug, "Available devices:");
            for (const auto& dev : devHandles)
                Log(LogLevel::Debug, "\t\"%s\"", dev.Serialize().c_str());
        }

        // Collect and initialize specified unique devices
        if (ConnectInitializeDevices(context) != OpStatus::Success)
            return -1;

        // Load configuration files for each chip if specified
        if (LoadDevicesConfigurationFile(context) != OpStatus::Success)
            return -1;

        TransferSettingsToDevicesConfig(context->rfdev, configProvider);

        for (size_t i = 0; i < context->rfdev.size(); ++i)
        {
            const DevNode& node = context->rfdev[i];
            if (node.device != nullptr)
                GatherRFTimingSettings(configProvider, static_cast<int>(i), node.device);
        }
    } catch (std::logic_error& e)
    {
        fprintf(stderr, "Logic error: %s", e.what());
        return -1;
    } catch (std::runtime_error& e)
    {
        fprintf(stderr, "Runtime error: %s", e.what());
        return -1;
    }
    return 0;
}

static void TransferRuntimeParametersToConfig(
    const LimeRuntimeParameters& runtimeParams, const std::vector<ChannelData>& channelMap, TRXDir dir)
{
    const bool isTx = dir == TRXDir::Tx;
    const LimeRuntimeParameters::ChannelParams& params = isTx ? runtimeParams.tx : runtimeParams.rx;
    for (size_t i = 0; i < params.freq.size(); ++i)
    {
        ChannelConfig::Direction& trxConfig = dir == TRXDir::Tx
                                                  ? channelMap[i].parent->config.channel[channelMap[i].chipChannel].tx
                                                  : channelMap[i].parent->config.channel[channelMap[i].chipChannel].rx;
        trxConfig.enabled = true;
        const int portIndex = channelMap[i].parent->portIndex;
        if (trxConfig.sampleRate <= 0)
            trxConfig.sampleRate = runtimeParams.rf_ports[portIndex].sample_rate;
        if (trxConfig.centerFrequency == 0)
            trxConfig.centerFrequency = params.freq[i];
        else
        {
            char loFreqStr[1024];
            std::snprintf(loFreqStr,
                sizeof(loFreqStr),
                "%s channel%i expectedLO: %.3f MHz [override: %.3f (diff:%+.3f) MHz]",
                (dir == TRXDir::Rx ? "Rx" : "Tx"),
                static_cast<int>(i),
                params.freq[i] / 1.0e6,
                trxConfig.centerFrequency / 1.0e6,
                (trxConfig.centerFrequency - params.freq[i]) / 1.0e6);
            Log(LogLevel::Info, "%s", loFreqStr);
        }

        if (trxConfig.gfir.bandwidth == 0) // update only if not set by settings file
            trxConfig.gfir.bandwidth = params.bandwidth[i];
        trxConfig.lpf = params.bandwidth[i];
        trxConfig.lpf *= channelMap[i].parent->configInputs.lpfBandwidthScale;
        trxConfig.gain[eGainTypes::GENERIC] = params.gain[i];

        const int chipIndex = channelMap[i].parent->chipIndex;
        const auto& desc = channelMap[i].parent->device->GetDescriptor().rfSOC[chipIndex];
        const auto& paths = desc.pathNames.at(isTx ? TRXDir::Tx : TRXDir::Rx);

        // path not specified in the configuration: select it from the center frequency
        const auto& dirInputs = isTx ? channelMap[i].parent->configInputs.tx : channelMap[i].parent->configInputs.rx;
        if (dirInputs.antenna.empty())
        {
            const int path = desc.SelectAntenna(dir, trxConfig.centerFrequency);
            if (path >= 0)
            {
                trxConfig.path = path;
                Log(LogLevel::Info,
                    "%s channel%i path not specified, auto selected '%s' for %.3f MHz",
                    isTx ? "Tx" : "Rx",
                    static_cast<int>(i),
                    paths[path].c_str(),
                    trxConfig.centerFrequency / 1e6);
            }
        }

        Log(LogLevel::Verbose,
            "%s channel%" PRIuPTR ": dev%i chip%i ch%i , LO: %.3lf MHz SR: %.3f MHz BW: %.3f MHz | path: %i('%s')",
            isTx ? "Tx" : "Rx",
            i,
            channelMap[i].parent->devIndex,
            channelMap[i].parent->chipIndex,
            channelMap[i].chipChannel,
            trxConfig.centerFrequency / 1e6,
            trxConfig.sampleRate / 1e6,
            params.bandwidth[i] / 1e6,
            trxConfig.path,
            paths[trxConfig.path].c_str());
    }
}

OpStatus ConfigureStreaming(LimePluginContext* context, const LimeRuntimeParameters* params)
{
    for (size_t p = 0; p < context->ports.size(); ++p)
    {
        PortData& port = context->ports[p];
        if (port.nodes.empty())
            continue;

        std::unique_ptr<StreamComposite> composite = std::make_unique<StreamComposite>();

        // std::vector<std::unique_ptr<RFStream>> aggregates;
        StreamConfig streamCfg;
        streamCfg.linkFormat = port.configInputs.linkFormat;
        streamCfg.format = context->samplesFormat;
        streamCfg.extraConfig.negateQ = port.configInputs.double_freq_conversion_to_lower_side;
        streamCfg.extraConfig.waitPPS = port.configInputs.syncPPS;
        streamCfg.extraConfig.rx.samplesInPacket = 0;
        streamCfg.extraConfig.rx.packetsInBatch = port.configInputs.rxPacketsInBatch;
        streamCfg.extraConfig.tx.packetsInBatch = port.configInputs.txPacketsInBatch;
        streamCfg.extraConfig.tx.samplesInPacket = 0;
        streamCfg.statusCallback = OnStreamStatusChange;
        streamCfg.userData = static_cast<void*>(&portStreamStates[p]);
        streamCfg.hintSampleRate = params->rf_ports[p].sample_rate;

        int rx_channel_remaining = params->rf_ports[p].rx_channel_count;
        int tx_channel_remaining = params->rf_ports[p].tx_channel_count;

        for (auto& dev : port.nodes)
        {
            if (!dev->assignedToPort)
                continue;

            streamCfg.extraConfig.rx.samplesInPacket = 0;
            streamCfg.extraConfig.rx.packetsInBatch = 0;
            streamCfg.extraConfig.tx.packetsInBatch = 0;
            streamCfg.extraConfig.tx.samplesInPacket = 0;

            if (dev->configInputs.rx.samplesInPacket)
                streamCfg.extraConfig.rx.samplesInPacket = dev->configInputs.rx.samplesInPacket;
            if (dev->configInputs.rx.packetsInBatch)
                streamCfg.extraConfig.rx.packetsInBatch = dev->configInputs.rx.packetsInBatch;

            if (dev->configInputs.tx.samplesInPacket)
                streamCfg.extraConfig.tx.samplesInPacket = dev->configInputs.tx.samplesInPacket;
            if (dev->configInputs.tx.packetsInBatch)
                streamCfg.extraConfig.tx.packetsInBatch = dev->configInputs.tx.packetsInBatch;

            if (dev->configInputs.tx.latency)
                streamCfg.extraConfig.tx.latency = std::chrono::microseconds(dev->configInputs.tx.latency);
            if (dev->configInputs.rx.latency)
                streamCfg.extraConfig.rx.latency = std::chrono::microseconds(dev->configInputs.rx.latency);

            if (dev->configInputs.tx.workers)
                streamCfg.extraConfig.tx.workerCount = dev->configInputs.tx.workers;
            if (dev->configInputs.rx.workers)
                streamCfg.extraConfig.rx.workerCount = dev->configInputs.rx.workers;

            streamCfg.channels[TRXDir::Rx].clear();
            for (int i = 0; i < dev->configInputs.maxChannelsToUse && rx_channel_remaining > 0; ++i)
            {
                streamCfg.channels[TRXDir::Rx].push_back(i);
                --rx_channel_remaining;
            }

            streamCfg.channels[TRXDir::Tx].clear();
            for (int i = 0; i < dev->configInputs.maxChannelsToUse && tx_channel_remaining > 0; ++i)
            {
                streamCfg.channels[TRXDir::Tx].push_back(i);
                --tx_channel_remaining;
            }

            std::unique_ptr<RFStream> rfstream = dev->device->StreamCreate(streamCfg, dev->chipIndex);
            if (!rfstream)
                return OpStatus::Error;

            composite->Add(std::move(rfstream));
        }

        streamCfg.channels[TRXDir::Rx].clear();
        const int rx_required = params->rf_ports[p].rx_channel_count;
        for (int ch = 0; ch < rx_required; ++ch)
            streamCfg.channels[TRXDir::Rx].push_back(ch);

        streamCfg.channels[TRXDir::Tx].clear();
        const int tx_required = params->rf_ports[p].tx_channel_count;
        for (int ch = 0; ch < tx_required; ++ch)
            streamCfg.channels[TRXDir::Tx].push_back(ch);

        Log(LogLevel::Debug,
            "Port[%" PRIuPTR "] Stream samples format: %s , link: %s %s",
            p,
            DataFormatString(streamCfg.format),
            DataFormatString(streamCfg.linkFormat),
            (streamCfg.extraConfig.negateQ ? ", Negating Q samples" : ""));
        if (composite->Setup(streamCfg) != OpStatus::Success)
        {
            Log(LogLevel::Error, "Port%" PRIuPTR " stream setup failed.", p);
            return OpStatus::Error;
        }
        port.stream = std::move(composite);

        if (port.calibrationNode)
        {
            StreamConfig streamCfg;
            // stream.channels[TRXDir::Rx].resize(params->rf_ports[p].rx_channel_count);
            // stream.channels[TRXDir::Tx].resize(params->rf_ports[p].tx_channel_count);
            streamCfg.linkFormat = port.configInputs.linkFormat;
            streamCfg.format = context->samplesFormat;
            streamCfg.extraConfig.negateQ = port.configInputs.double_freq_conversion_to_lower_side;
            streamCfg.extraConfig.waitPPS = port.configInputs.syncPPS;
            streamCfg.extraConfig.rx.samplesInPacket = 0;
            streamCfg.extraConfig.rx.packetsInBatch = port.configInputs.rxPacketsInBatch;
            streamCfg.extraConfig.tx.packetsInBatch = port.configInputs.txPacketsInBatch;
            streamCfg.extraConfig.tx.samplesInPacket = 0;

            streamCfg.channels[TRXDir::Rx].push_back(0);
            streamCfg.channels[TRXDir::Tx].push_back(0);

            // streamCfg.statusCallback = OnStreamStatusChange;
            // streamCfg.userData = static_cast<void*>(&portStreamStates[p]);
            streamCfg.hintSampleRate = params->rf_ports[p].sample_rate;

            std::unique_ptr<RFStream> rfstream =
                port.calibrationNode->device->StreamCreate(streamCfg, port.calibrationNode->chipIndex);
            if (!rfstream)
                return OpStatus::Error;
            port.calibrationStream = std::move(rfstream);
        }
    }
    return OpStatus::Success;
}

static void SetCalibrationDevicesParams(LimePluginContext* context, const LimeRuntimeParameters* params)
{
    for (const auto& channel : context->rxChannels)
    {
        const int portIndex = channel.parent->portIndex;
        if (!context->ports[portIndex].calibrationNode)
            continue;

        const lime::SDRConfig& srcConfig = channel.parent->config;

        lime::SDRConfig& calibrationConfig = context->ports[portIndex].calibrationNode->config;
        ChannelConfig::Direction& rxCfg = calibrationConfig.channel[0].rx;
        rxCfg.enabled = true;
        rxCfg.lpf = srcConfig.channel[0].rx.lpf;
        rxCfg.centerFrequency = srcConfig.channel[0].tx.centerFrequency;
    }
    for (const auto& channel : context->txChannels)
    {
        const int portIndex = channel.parent->portIndex;
        if (!context->ports[portIndex].calibrationNode)
            continue;

        const lime::SDRConfig& srcConfig = channel.parent->config;

        lime::SDRConfig& calibrationConfig = context->ports[portIndex].calibrationNode->config;
        ChannelConfig::Direction& txCfg = calibrationConfig.channel[0].tx;
        txCfg.enabled = true;
        txCfg.lpf = srcConfig.channel[0].tx.lpf;

        txCfg.centerFrequency = srcConfig.channel[0].rx.centerFrequency;
    }
}

static OpStatus ConfigureCalibrationDevices(LimePluginContext* context)
{
    OpStatus status = OpStatus::Success;
    for (auto& port : context->ports)
    {
        if (port.calibrationNode)
        {
            status = port.calibrationNode->device->Configure(port.calibrationNode->config, port.calibrationNode->chipIndex);
            if (status != OpStatus::Success)
                return status;
            ApplyRxDCTrackingSetting(*port.calibrationNode);
        }
    }
    return OpStatus::Success;
}

int LimePlugin_Setup(LimePluginContext* context, const LimeRuntimeParameters* params)
{
    OpStatus status = MapChannelsToDevices(context->rxChannels, context->ports, *params, TRXDir::Rx);
    if (status != OpStatus::Success)
        return -1;
    status = MapChannelsToDevices(context->txChannels, context->ports, *params, TRXDir::Tx);
    if (status != OpStatus::Success)
        return -1;

    TransferRuntimeParametersToConfig(*params, context->rxChannels, TRXDir::Rx);
    TransferRuntimeParametersToConfig(*params, context->txChannels, TRXDir::Tx);

    SetCalibrationDevicesParams(context, params);

    try
    {
        // configure all devices
        for (size_t i = 0; i < context->rfdev.size(); ++i)
        {
            DevNode& node = context->rfdev[i];
            if (node.device == nullptr)
                continue;
            else if (node.device != nullptr && !node.assignedToPort)
            {
                Log(LogLevel::Warning, "dev%" PRIuPTR " is not assigned to any port.", i);
                continue;
            }
            try
            {
                Log(LogLevel::Debug, "dev%" PRIuPTR " configure.", i);
                OpStatus status = node.device->Configure(node.config, node.chipIndex);
                if (status != OpStatus::Success)
                    return -1;
                const auto fc = fixedCorrections.find(static_cast<int>(i));
                if (fc != fixedCorrections.end())
                {
                    for (int d = 0; d < 2; ++d)
                    {
                        const FixedCorrection& c = fc->second[d];
                        const TRXDir dir = d == 0 ? TRXDir::Rx : TRXDir::Tx;
                        const char* dname = d == 0 ? "rx" : "tx";
                        if (c.dcSet)
                        {
                            OpStatus st = node.device->SetDCOffset(node.chipIndex, dir, 0, complex64f_t(c.dcI, c.dcQ));
                            Log(st == OpStatus::Success ? LogLevel::Info : LogLevel::Error,
                                "dev%" PRIuPTR " %s DC correction I=%g Q=%g: %s",
                                i,
                                dname,
                                c.dcI,
                                c.dcQ,
                                st == OpStatus::Success ? "ok" : "failed");
                        }
                        if (c.iqSet)
                        {
                            OpStatus st = node.device->SetIQBalance(node.chipIndex, dir, 0, complex64f_t(c.gainDb, c.phaseDeg));
                            Log(st == OpStatus::Success ? LogLevel::Info : LogLevel::Error,
                                "dev%" PRIuPTR " %s IQ correction gain=%g dB phase=%g deg: %s",
                                i,
                                dname,
                                c.gainDb,
                                c.phaseDeg,
                                st == OpStatus::Success ? "ok" : "failed");
                        }
                    }
                }
                ApplyRxDCTrackingSetting(node);
                ApplyRFTimingSettings(static_cast<int>(i));
            } catch (...)
            {
                return -1;
            }

            if (node.fpgaRegisterWrites.size() > 0)
            {
                const auto slaves = node.device->GetDescriptor().spiSlaveIds;
                int spiid = 0;
                std::string spiname = "FPGA";
                if (node.device->GetDescriptor().name == GetDeviceName(LMS_DEV_LIMESDR_MMX8))
                {
                    spiname += "@" + std::to_string(node.chipIndex + 1);
                }
                const auto spiiter = slaves.find(spiname);
                if (spiiter != slaves.end())
                    spiid = spiiter->second;
                else
                    spiid = slaves.at("FPGA"s);

                {
                    std::stringstream ss;
                    for (const auto& reg : node.fpgaRegisterWrites)
                    {
                        char datastring[64];
                        snprintf(datastring, sizeof(datastring), " %08X", reg);
                        ss << datastring;
                    }
                    Log(LogLevel::Info, "SPI write[%s](%s)", spiname.c_str(), ss.str().c_str());
                }
                node.device->SPI(spiid, node.fpgaRegisterWrites.data(), nullptr, node.fpgaRegisterWrites.size());
            }
        }

        if (ConfigureCalibrationDevices(context) != OpStatus::Success)
        {
            log(LogLevel::Error, "Failed to configure calibration devices");
            return -1;
        }

        // override gains after device Configure
        ConfigGains(context, params, context->rxChannels, false);
        ConfigGains(context, params, context->txChannels, true);
        if (ConfigureStreaming(context, params) != OpStatus::Success)
            return -1;
    } // try
    catch (std::logic_error& e)
    {
        Log(LogLevel::Error, "logic_error: %s", e.what());
        return -1;
    } catch (std::runtime_error& e)
    {
        Log(LogLevel::Error, "runtime_error: %s", e.what());
        return -1;
    }
    return 0;
}

int LimePlugin_Start(LimePluginContext* context)
{
    for (auto& port : context->ports)
    {
        if (port.stream)
            port.stream->StageStart();
    }
    for (auto& port : context->ports)
    {
        if (port.stream)
            port.stream->Start();
    }
    return 0;
}

template<class T>
static int LimePlugin_Write(LimePluginContext* context, const T* const* samples, int count, int port, StreamTxMeta& meta)
{
    if (!samples) // Nothing to transmit
        return 0;

    int samplesConsumed = context->ports[port].stream->Transmit(samples, count, &meta);
    if (logVerbosity == LogLevel::Debug && samplesConsumed != count)
    {
        if (samplesConsumed < 0) // hardware timestamp is already ahead of meta.timestamp by (-samplesConsumed)
        {
            ++portStreamStates[port].tx.underrun;
            Log(LogLevel::Debug, "StreamTx: discarded samples write that is already late by (%i samples)", -samplesConsumed);
        }
        else
            Log(LogLevel::Warning, "Tx not full consumed %i/%i", samplesConsumed, count);
    }
    return samplesConsumed;
}

int LimePlugin_Write_complex32f(
    LimePluginContext* context, const lime::complex32f_t* const* samples, int count, int port, StreamTxMeta& meta)
{
    return LimePlugin_Write(context, samples, count, port, meta);
}

int LimePlugin_Write_complex16(
    LimePluginContext* context, const lime::complex16_t* const* samples, int count, int port, StreamTxMeta& meta)
{
    return LimePlugin_Write(context, samples, count, port, meta);
}

int LimePlugin_Write_complex12(
    LimePluginContext* context, const lime::complex12_t* const* samples, int count, int port, StreamTxMeta& meta)
{
    return LimePlugin_Write(context, samples, count, port, meta);
}

template<class T> static int LimePlugin_Read(LimePluginContext* context, T* const* samples, int count, int port, StreamRxMeta& meta)
{
    int samplesGot = context->ports[port].stream->Receive(samples, count, &meta);

    if (samplesGot == 0)
    {
        // If the device is misconfigured it might not produce data for Rx
        // in that case the host will be stuck in loop attempting to read.
        // terminate the process to avoid freeze, since samples will never arrive.
        ++portStreamStates[port].tx.underrun;
        Log(LogLevel::Error, "Read timeout for Port[%i], device might be configured incorrectly.", port);
    }
    else if (samplesGot < 0)
    {
        Log(LogLevel::Error, "Error reading samples for Port[%i]: error code %i", port, samplesGot);
    }
    return samplesGot;
}

int LimePlugin_Read_complex32f(
    LimePluginContext* context, lime::complex32f_t* const* samples, int count, int port, StreamRxMeta& meta)
{
    return LimePlugin_Read(context, samples, count, port, meta);
}

int LimePlugin_Read_complex16(
    LimePluginContext* context, lime::complex16_t* const* samples, int count, int port, StreamRxMeta& meta)
{
    return LimePlugin_Read(context, samples, count, port, meta);
}

int LimePlugin_Read_complex12(
    LimePluginContext* context, lime::complex12_t* const* samples, int count, int port, StreamRxMeta& meta)
{
    return LimePlugin_Read(context, samples, count, port, meta);
}

int LimePlugin_GetTxSamplesInBatch(LimePluginContext* context, int port)
{
    if (!context || port < 0 || static_cast<size_t>(port) >= context->ports.size() || !context->ports[port].stream)
        return 0;
    return context->ports[port].stream->GetTxMTU();
}
